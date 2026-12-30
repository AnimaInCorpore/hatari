/*
  Hatari - videl.c

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  Falcon Videl emulation. The Videl is the graphics shifter chip of the Falcon.
  It supports free programmable resolutions with 1, 2, 4, 8 or 16 bits per
  pixel.

  This file originally came from the Aranym project and has been heavily
  modified to work for Hatari (but the kudos for the great Videl emulation
  code goes to the people from the Aranym project of course).

  Videl can run at 2 frequencies : 25.175 Mhz or 32 MHz

  Hardware I/O registers:

	$FFFF8006 (byte) : monitor type

	$FFFF8201 (byte) : VDL_VBH - Video Base Hi
	$FFFF8203 (byte) : VDL_VBM - Video Base Mi
	$FFFF8205 (byte) : VDL_VCH - Video Count Hi
	$FFFF8207 (byte) : VDL_VCM - Video Count Mi
	$FFFF8209 (byte) : VDL_VCL - Video Count Lo
	$FFFF820A (byte) : VDL_SYM - Sync mode
	$FFFF820D (byte) : VDL_VBL - Video Base Lo
	$FFFF820E (word) : VDL_LOF - Offset to next line
	$FFFF8210 (word) : VDL_LWD - Line Wide in Words

	$FFFF8240 (word) : VDL_STC - ST Palette Register 00
	.........
	$FFFF825E (word) : VDL_STC - ST Palette Register 15

	$FFFF8260 (byte) : ST shift mode
	$FFFF8264 (byte) : Horizontal scroll register shadow register
	$FFFF8265 (byte) : Horizontal scroll register
	$FFFF8266 (word) : Falcon shift mode

	$FFFF8280 (word) : HHC - Horizontal Hold Counter
	$FFFF8282 (word) : HHT - Horizontal Hold Timer
	$FFFF8284 (word) : HBB - Horizontal Border Begin
	$FFFF8286 (word) : HBE - Horizontal Border End
	$FFFF8288 (word) : HDB - Horizontal Display Begin
	$FFFF828A (word) : HDE - Horizontal Display End
	$FFFF828C (word) : HSS - Horizontal SS
	$FFFF828E (word) : HFS - Horizontal FS
	$FFFF8290 (word) : HEE - Horizontal EE

	$FFFF82A0 (word) : VFC - Vertical Frequency Counter
	$FFFF82A2 (word) : VFT - Vertical Frequency Timer
	$FFFF82A4 (word) : VBB - Vertical Border Begin
	$FFFF82A6 (word) : VBE - Vertical Border End
	$FFFF82A8 (word) : VDB - Vertical Display Begin
	$FFFF82AA (word) : VDE - Vertical Display End
	$FFFF82AC (word) : VSS - Vertical SS

	$FFFF82C0 (word) : VCO - Video control
	$FFFF82C2 (word) : VMD - Video mode

	$FFFF9800 (long) : VDL_PAL - Videl palette Register 000
	...........
	$FFFF98FC (long) : VDL_PAL - Videl palette Register 255
*/

const char VIDEL_fileid[] = "Hatari videl.c";

#include "main.h"
#include "configuration.h"
#include "conv_gen.h"
#include "memorySnapShot.h"
#include "ioMem.h"
#include "log.h"
#include "screen.h"
#include "statusbar.h"
#include "stMemory.h"
#include "tos.h"
#include "videl.h"
#include "combel.h"
#include "clocks_timings.h"
#include "video.h"				/* for bUseHighRes variable */
#include "vdi.h"				/* for bUseVDIRes variable */
#include "m68000.h"				/* for nCpuFreqShift */
#include <limits.h>

#define VIDEL_COLOR_REGS_BEGIN	0xff9800

/* A 15 kHz Falcon RGB/TV frame is presented through the full logical raster.
 * The 256x224 arcade ports in this tree use the same 384x264 raw timing as
 * their original CRT targets (for example MAME's Nemesis set_raw timing).
 * Videl's border registers describe where the active area starts, but some
 * carefully tuned programs intentionally set the border begin/end pairs so
 * that Hatari's derived border sizes are zero.  Keep the raw frame here and
 * use the register-derived position inside it. */
#define FALCON_RGB_OVERSCAN_WIDTH	384
#define FALCON_RGB_OVERSCAN_HEIGHT	264


struct videl_s {
	uint8_t  reg_ffff8006_save;		/* save reg_ffff8006 as it's a read only register */
	uint8_t  monitor_type;			/* 00 Monochrome (SM124) / 01 Color (SC1224) / 10 VGA Color / 11 Television ($FFFF8006) */

	uint16_t vertFreqCounter;		/* Counter for VFC register $ff82a0, restarted on each VBL */
	uint32_t videoRaster;			/* Video raster offset, restarted on each VBL */

	int16_t leftBorderSize;			/* Size of the left border */
	int16_t rightBorderSize;		/* Size of the right border */
	int16_t upperBorderSize;		/* Size of the upper border */
	int16_t lowerBorderSize;		/* Size of the lower border */
	uint16_t XSize;				/* X size of the graphical area */
	uint16_t YSize;				/* Y size of the graphical area */

	uint16_t save_scrWidth;			/* save screen width to detect a change of X resolution */
	uint16_t save_scrHeight;		/* save screen height to detect a change of Y resolution */
	uint16_t save_scrBpp;			/* save screen Bpp to detect a change of bitplan mode */
	uint8_t  hdbPixelShift;			/* source pixel hidden by the odd-pixel HDB phase */

	bool hostColorsSync;			/* Sync palette with host's */
	bool bUseSTShifter;			/* whether to use ST or Falcon palette */
};

static struct videl_s videl;


/*
 * Per-line Videl state (--videl-raster).
 *
 * Hatari otherwise converts a Falcon frame once, at the VBL, from the base
 * address, so a program that rewrites the video counter ($ff8205/07/09), the
 * fine scroll ($ff8265), the line offset ($ff820e) or colours part way down
 * the frame (a raster split) shows none of it.  A real Falcon030 (RGB, R-Type
 * port's status bar test, 2026-12-01): a counter write in the blank after a
 * line's end makes the next line come from the address written, the whole
 * line, and Timer B in event-count mode counts every displayed Videl line
 * (256 in that 384x256 mode), not the ST's 200.
 *
 * Model: the Videl's display lines are VDB..VDE (half lines, as the Videl
 * counts them), placed in Hatari's HBL grid from the VBL, which comes at the
 * half line after VSS: Videl_RasterGeometry().  A line's data are fetched in
 * bursts, the first ones before its display starts (combel.c has the times).
 * With a line's first burst it latches the counter, the fine scroll and (when
 * it changed) the palette.  Register writes first latch the lines whose fetch
 * has started, with the old values; so a write made before that shows from
 * that line, a later one from the next.
 *   The counter (FALCREF 2.2 on two Falcons, $ff8209 sampled along lines 100
 * on and across writes to it): it is the address of the line's first byte
 * plus what was fetched so far (combel.c), plus 2 while no burst runs.  A write changes
 * the line's address, also amid the line, and what was fetched stays added.
 * After the last burst the line's address steps by line width + line offset
 * (+ one group of planes with a fine scroll).  In the vertical blank it stays
 * where the last frame left it; the base is loaded with the first line's
 * first burst, unless the counter was written since the VBL (this exception
 * is older than those measurements and not among them).
 *   Line doubling: a source line is shown on scan lines 2k and 2k+1 of the
 * display and fetched for both.  Timer B counts the first of them only, and the
 * last scan line of all: 101 events for 200 lines.  The counter goes back to
 * the line's address after the first and steps on after the second.  Both are
 * decided at that moment, so a switch amid the frame or the line counts from
 * there.
 *   Interlaced: the counter steps by two lines, and the field that starts in
 * mid-line (every other VBL) begins one line down.  The picture is still
 * converted once, at the VBL.
 *   Interrupts: Timer B counts the ends of the display and the HBL ($68) comes
 * with them, a fixed time after HDE; of the horizontal registers HDE is the
 * only one that moves the HBL.
 *   Not modelled: a change within a line (the picture has the address the line
 * began with), drop-outs from palette writes during the display, a picture
 * with line doubling in one part of it.
 */
/* The HBL and Timer B after HDE, in cycles at 8 MHz.  Calibrated with FALCREF
 * 2.2's rows "HBL entry": the handler's read of HHC comes 75 to 78 clocks at
 * 16 MHz after HDE in four modes. */
#define VIDEL_HBL_AFTER_HDE	5

/* VFC steps so many cycles at 8 MHz after HHC starts again, the VBL comes just
 * behind (FALCREF 2.2's rows "HBL pend", "VBL pend": 95 to 136 clocks at 16 MHz
 * in four modes). */
#define VIDEL_VFC_AFTER_HHC	56

#define VIDEL_RASTER_MAX_LINES	( MAX_SCANLINES_PER_FRAME - 1 )

static struct {
	int latched;				/* source lines latched in this frame */
	int scan;				/* scan lines whose fetch time has come */
	bool fetching;				/* the last one's bursts are not over */
	int fetchStart;				/* the first one's time (clocks from the VBL's line) */
	uint32_t counter;			/* the video counter without them: that line's or the next one's address */
	bool counterWritten;			/* written since the VBL */
	bool palDirty;				/* a colour written since the last latch */
	uint32_t base;				/* the registers as the Videl uses them: screen base */
	uint8_t hscroll;
	uint16_t lineOffset;
	uint16_t lineWidth;
	uint16_t mode;				/* VMD */
	uint8_t falconPal[0x400];
	uint16_t stPal[16];
	uint32_t addr[VIDEL_RASTER_MAX_LINES];	/* each line's first byte */
	uint8_t hs[VIDEL_RASTER_MAX_LINES];	/* each line's fine scroll */
	uint32_t native[256];
} vr;

static uint16_t VIDEL_getScreenBpp(void);
static bool Videl_GetPixelCyclesAndDivider(int *cyc_per_pixel, int *divider);

/* The registers' values from I/O memory (reset, memory snapshot) */
static void Videl_RasterLoadShadows(void)
{
	int i;

	vr.base = Video_GetScreenBaseAddr();
	vr.hscroll = IoMem_ReadByte(0xff8265);
	vr.lineOffset = IoMem_ReadWord(0xff820e);
	vr.lineWidth = IoMem_ReadWord(0xff8210);
	vr.mode = IoMem_ReadWord(0xff82c2);
	memcpy(vr.falconPal, &IoMem[0xff9800], sizeof(vr.falconPal));
	for (i = 0; i < 16; i++)
		vr.stPal[i] = IoMem_ReadWord(0xff8240 + 2 * i);
	vr.palDirty = true;
}

/* Is the Videl followed line by line (not: option off, VDI) ? */
static bool Videl_RasterActive(void)
{
	return ConfigureParams.Screen.bVidelRaster && !bUseVDIRes && Config_IsMachineFalcon();
}

/**
 * The line grid of a VGA monitor from the Videl's registers: the lines of a
 * frame and the cycles at 8 MHz each takes, 525 and 255 in TOS's modes.  A logic
 * analyzer on a Falcon in 640x480 has an HBL (HINT) on each of the 525 and a
 * display end (DE, Timer B's input) on 480.  Without this Hatari counts pairs of
 * them, 263 lines at 60 Hz.  false: another monitor, or registers half written.
 */
bool VIDEL_GetLineGrid(int *lines, int *cycles)
{
	int units = (IoMem_ReadWord(0xff8282) & 0x1ff) + 2;
	int cycPerPixel, divider;
	int64_t clocks;

	if (!Videl_RasterActive() || videl.monitor_type != FALCON_MONITOR_VGA
	    || !Videl_GetPixelCyclesAndDivider(&cycPerPixel, &divider))
		return false;
	clocks = (int64_t)(MachineClocks.CPU_Freq_Emul >> nCpuFreqShift) * 2 * divider * units;
	*cycles = (int)((2 * clocks / (IoMem_ReadWord(0xff82c0) & 4 ? 25175000 : 32084988) + 1) / 2);
	*lines = ((IoMem_ReadWord(0xff82a2) & 0x07ff) + 1) / 2;
	return *cycles >= 200 && *cycles <= 320 && *lines >= 400 && *lines < MAX_SCANLINES_PER_FRAME;
}

static bool Videl_RasterInterlaced(void)
{
	return (IoMem_ReadWord(0xff82c2) & 0x02) != 0;
}

/**
 * Does the frame that VBL 'vbl' starts begin in the middle of a line ?  The
 * VBL comes at the half line after VSS, a scan line starts at an even one, and
 * an interlaced field has an odd number of them, so there every other VBL does.
 */
static bool Videl_RasterMidLine(int vbl)
{
	bool mid = (IoMem_ReadWord(0xff82ac) & 1) == 0;

	return Videl_RasterInterlaced() ? mid != ((vbl & 1) == 0) : mid;
}

/* A field that ends in mid-line has one line less than the one before it */
bool VIDEL_IsShortField(int vbl)
{
	return Videl_RasterInterlaced() && !Videl_RasterMidLine(vbl);
}

/**
 * Where VBL 'vbl' comes in the line, from its place in a frame that begins with
 * a line (cycles at 8 MHz).  That is 64 cycles into the line, on RGB and VGA
 * alike, and at its start on a mono monitor (VSYNC in a logic analyzer's
 * captures of five modes).
 */
int VIDEL_GetVblDelay(int vbl)
{
	int delay;

	if (!Videl_RasterActive())
		return 0;
	delay = videl.monitor_type == FALCON_MONITOR_MONO ? -64 : 0;
	return Videl_RasterMidLine(vbl) ? delay + (nCyclesPerLine >> nCpuFreqShift) / 2 : delay;
}

/**
 * The display lines of this frame in Hatari's HBL grid: the first one's HBL
 * and their number.  false: not handled per line, or no display.
 * The VBL comes at VFC = VSS + 1 (Videl_ReadBeam()), so VDB is VFT - VSS + VDB
 * half lines behind it: with VSS 619, VDB 70 on RGB, Timer B's 33rd line ends at
 * VFC 135 or 136 on real Falcons (measured by EvilFranky).
 */
static bool Videl_RasterGeometry(int *first, int *lines)
{
	int vft, vss, vdb, vde, scans, f;

	if (!Videl_RasterActive())
		return false;
	vft = IoMem_ReadWord(0xff82a2) & 0x07ff;
	vdb = IoMem_ReadWord(0xff82a8) & 0x07ff;
	vde = IoMem_ReadWord(0xff82aa) & 0x07ff;
	vss = IoMem_ReadWord(0xff82ac) & 0x07ff;
	if (vde <= vdb || vdb > vft || nScanlinesPerFrame < 4)
		return false;

	scans = (vde - vdb) >> 1;
	f = vdb + (vss <= vft ? vft - vss : 0) + Videl_RasterMidLine(nVBLs);
	f = (f + 1) >> 1;
	if (f < 1)
		f = 1;
	if (scans > nScanlinesPerFrame - 2)
		scans = nScanlinesPerFrame - 2;
	if (f + scans > nScanlinesPerFrame - 1)
		f = nScanlinesPerFrame - 1 - scans;

	*first = f;
	*lines = scans < VIDEL_RASTER_MAX_LINES ? scans : VIDEL_RASTER_MAX_LINES;
	return scans > 0;
}

/**
 * HDE in the HBL grid (cycles of the CPU's clock from the line's start); -1: it
 * is never reached.  HHT + 2 units of the horizontal registers are half a line,
 * and HDE belongs to the second half.
 */
static int Videl_RasterDisplayEnd(void)
{
	int units = (IoMem_ReadWord(0xff8282) & 0x1ff) + 2;
	int hde = IoMem_ReadWord(0xff828a) & 0x1ff;
	int half = nCyclesPerLine / 2;

	return hde < units ? half + hde * half / units : -1;
}

/* The time a line's pixels take (cycles of the CPU's clock) */
static int Videl_RasterDisplayLength(void)
{
	int units = (IoMem_ReadWord(0xff8282) & 0x1ff) + 2;
	int pixels = (vr.lineWidth & 0x03ff) * 16 / VIDEL_getScreenBpp();
	int cycPerPixel, divider;

	if (!Videl_GetPixelCyclesAndDivider(&cycPerPixel, &divider))
		return 0;
	return pixels * cycPerPixel * (nCyclesPerLine / 2) / (units * divider);
}

/**
 * The place in the line where the display ends for Timer B and the HBL
 * interrupt, or starts (cycles at 8 MHz).  -1: not known here (the caller keeps
 * the ST's).
 */
int VIDEL_GetDisplayPos(bool start)
{
	int pos, cycles;

	if (!Videl_RasterActive() || (pos = Videl_RasterDisplayEnd()) < 0)
		return -1;
	if (start)
		pos -= Videl_RasterDisplayLength();
	pos = (pos >> nCpuFreqShift) + VIDEL_HBL_AFTER_HDE;
	cycles = nCyclesPerLine >> nCpuFreqShift;
	return pos < 4 ? 4 : pos > cycles - 4 ? cycles - 4 : pos;
}

/* The host colours of the palette the Videl has now; returns their count */
static int Videl_RasterPalette(uint32_t *native)
{
	int bpp = VIDEL_getScreenBpp();
	int colors, i, r, g, b;

	/* (a mono monitor: the frame's, colour writes do not get here) */
	if (bpp > 8 || videl.monitor_type == FALCON_MONITOR_MONO)
		return 0;
	colors = 1 << bpp;
	for (i = 0; i < colors; i++)
	{
		if (!videl.bUseSTShifter)
		{
			const uint8_t *c = &vr.falconPal[i << 2];
			r = c[0] & 0xfc;
			r |= r >> 6;
			g = c[1] & 0xfc;
			g |= g >> 6;
			b = c[3] & 0xfc;
			b |= b >> 6;
		}
		else
		{
			uint16_t c = vr.stPal[i & 15];
			r = (c >> 8) & 0x0f;
			r = ((r & 7) << 1) | (r >> 3);
			r |= r << 4;
			g = (c >> 4) & 0x0f;
			g = ((g & 7) << 1) | (g >> 3);
			g |= g << 4;
			b = c & 0x0f;
			b = ((b & 7) << 1) | (b >> 3);
			b |= b << 4;
		}
		native[i] = Screen_MapRGB(r, g, b);
	}
	return colors;
}

/* The scan line's last burst has gone: on to the next line's address */
static void Videl_RasterLineDone(void)
{
	int words = (vr.lineWidth & 0x03ff) + (vr.lineOffset & 0x01ff);

	vr.fetching = false;
	if ((vr.mode & 1) && (vr.scan & 1))	/* the first showing of a doubled line (vr.scan: the next one) */
		return;
	if (vr.latched > 0 && vr.hs[vr.latched - 1])
		words += VIDEL_getScreenBpp();	/* the extra group read for the fine scroll */
	if (Videl_RasterInterlaced())
		words *= 2;			/* the other field's line */
	vr.counter = (vr.counter + 2 * words) & 0xffffff;
	videl.videoRaster = vr.counter;
}

/* Source line k's first burst comes now */
static void Videl_RasterLatch(int k)
{
	int bpp = VIDEL_getScreenBpp();

	if (k == 0)
	{
		if (!vr.counterWritten)
		{
			vr.counter = vr.base;
			if (Videl_RasterInterlaced() && Videl_RasterMidLine(nVBLs))
				vr.counter += 2 * ((vr.lineWidth & 0x03ff) + (vr.lineOffset & 0x01ff));
		}
		vr.palDirty = true;		/* every frame's first line has its palette */
	}
	vr.addr[k] = vr.counter;
	vr.hs[k] = bpp < 16 ? (vr.hscroll & 0x0f) : 0;

	if (vr.palDirty && !Videl_RasterInterlaced())
	{
		int n = Videl_RasterPalette(vr.native);
		if (n > 0)
			ConvGen_SetLinePaletteNative(k, vr.native, n);
		vr.palDirty = false;
	}
}

/**
 * Follow the lines up to HBL hbl, cycle cyc.  Returns the bytes fetched of a
 * line that has bursts to come (vr.counter is its address); *busy: one runs.
 */
static uint32_t Videl_RasterSyncTo(int hbl, int cyc, bool *busy)
{
	int first, lines, start, now;
	uint32_t fetched = 0;
	bool done;

	*busy = false;
	if (!Videl_RasterGeometry(&first, &lines))
		return 0;
	start = Combel_Video_FirstBurst(LINE_START_CYCLE_50 << nCpuFreqShift);
	now = hbl * nCyclesPerLine + cyc;
	while (vr.scan < lines)
	{
		int at = (first + vr.scan) * nCyclesPerLine + start;

		if (at > now)
			break;
		if (vr.fetching)
			Videl_RasterLineDone();
		if (!(vr.mode & 1) || !(vr.scan & 1))	/* (else: the second showing of a doubled line) */
			Videl_RasterLatch(vr.latched++);
		vr.fetching = true;
		vr.fetchStart = at;
		vr.scan++;
	}
	if (vr.fetching)
	{
		fetched = Combel_Video_Fetched(now - vr.fetchStart, busy, &done);
		if (done)
		{
			Videl_RasterLineDone();
			fetched = 0;
		}
	}
	return fetched;
}

/* Before a register write takes effect: the lines due so far keep the old values */
static void Videl_RasterSyncOnWrite(void)
{
	int frameCycles, hbl, cyc;
	bool busy;

	if (!Videl_RasterActive())
		return;
	Video_GetPosition_OnWriteAccess(&frameCycles, &hbl, &cyc);
	Videl_RasterSyncTo(hbl, cyc, &busy);
}

/**
 * Timer B's event source with --videl-raster: 1 if HBL hbl is one of the
 * Videl's display lines, 0 if not, -1 if this mode is not handled per line
 * (the caller keeps the ST's display lines).
 */
int VIDEL_RasterIsDisplayLine(int hbl)
{
	int first, lines;

	if (!Videl_RasterGeometry(&first, &lines))
		return -1;
	hbl -= first;
	if (hbl < 0 || hbl >= lines)
		return 0;
	return !(IoMem_ReadWord(0xff82c2) & 1) || (hbl & 1) == 0 || hbl == lines - 1;
}

static void Videl_SetDefaultSavedRes(void)
{
	/* Default resolution to boot with */
	videl.save_scrWidth = 640;
	videl.save_scrHeight = 480;
	videl.save_scrBpp = 4;
}

/**
 * Called upon startup (and via VIDEL_reset())
 */
void Videl_Init(void)
{
	videl.hostColorsSync = false;
	Videl_SetDefaultSavedRes();
}

/**
 *  Called when CPU encounters a RESET instruction.
 */
void VIDEL_reset(void)
{
	Videl_Init();
	ConvGen_SetSize(videl.save_scrWidth, videl.save_scrHeight, false);

	videl.bUseSTShifter = false;				/* Use Falcon color palette by default */
	videl.reg_ffff8006_save = IoMem_ReadByte(0xff8006);
	videl.monitor_type = videl.reg_ffff8006_save & 0xc0;

	VIDEL_RestartVideoCounter();

	/* Reset IO register (some are not initialized by TOS) */
	IoMem_WriteWord(0xff820e, 0);    /* Line offset */
	IoMem_WriteWord(0xff8264, 0);    /* Horizontal scroll */

	Videl_RasterLoadShadows();

	Combel_Reset();
}

/**
 * Save/Restore snapshot of local variables ('MemorySnapShot_Store' handles type)
 */
void VIDEL_MemorySnapShot_Capture(bool bSave)
{
	/* Save/Restore details */
	MemorySnapShot_Store(&videl, sizeof(videl));

	/* Make sure that the save_scr* variables match the ones during reset,
	 * so that resolution changes get evaluated properly (e.g. to set the
	 * right zooming variables */
	if (!bSave)
	{
		Videl_SetDefaultSavedRes();
		Videl_RasterLoadShadows();
	}
}


static bool Videl_GetPixelCyclesAndDivider(int *cyc_per_pixel, int *divider)
{
	uint16_t vdm = IoMem_ReadWord(0xff82c2) & 0xc;

	/* Compute cycles per pixel */
	if (vdm == 0)
		*cyc_per_pixel = 4;
	else if (vdm == 4)
		*cyc_per_pixel = 2;
	else
		*cyc_per_pixel = 1;

	/* Compute the divider */
	if (videl.monitor_type == FALCON_MONITOR_VGA) {
		if (vdm == 0)
			*divider = 4;
		else
			*divider = 2;
	}
	else if (videl.bUseSTShifter == true) {
		*divider = 16;
	}
	else {
		*divider = *cyc_per_pixel;
	}

	return vdm != 0xc;	/* Return whether it is a valid setting */
}


/**
 * Return the vertical refresh rate for the current video mode
 * We use the following formula :
 *   VFreq = ( HFreq / (VFT+1) ) * 2
 * HFreq is 15625 Hz in RGB/TV mode or 31250 Hz in VGA mode (in VGA mode HFreq can take other values in the same range)
 *
 * Some VFT values set by TOS :
 *  - 320x200 16 colors, RGB : VFT = 625	-> 50 Hz
 *  - 320x200 16 colors, VGA : VFT = 1049	-> 60 Hz
 */
int VIDEL_Get_VFreq(void)
{
	static int prev_hfreq, prev_vfreq;
	int baseclock, hfreq, vfreq;
	int cyc_per_pixel, divider;
	int hht, vft;

	Videl_GetPixelCyclesAndDivider(&cyc_per_pixel, &divider);

	if ( IoMem_ReadWord(0xff82c0) & 4 )		/* VC0 : bit2=0 32 MHz   bit2=1 25 MHz */
	{
		baseclock = 25175000;
	}
	else
	{
		/* 32.084988 MHz for PAL and 32.215905 for NTSC systems? */
		baseclock = 32084988;
	}

	vft = IoMem_ReadWord(0xff82a2);
	if (vft < 2)			/* Avoid bad value */
		return 60;

	hht = IoMem_ReadWord(0xff8282);
	hfreq = baseclock / (2 * divider * (hht + 2));
	vfreq = round(2.0 * hfreq / (vft - !(IoMem_ReadWord(0xff82C2) & 2)));

	if (prev_hfreq != hfreq || prev_vfreq != vfreq)
	{
		Log_Printf(LOG_DEBUG, "Videl refresh rate changed: "
		                      "baseclock=%i hfreq=%i vfreq=%i\n",
		           baseclock, hfreq, vfreq);
		prev_hfreq = hfreq;
		prev_vfreq = vfreq;
	}

	return vfreq;
}


/**
 * Return the content of videl.bUseSTShifter.
 * This tells if the current video mode is compatible with ST/STE
 * video mode or not
 */
bool VIDEL_Use_STShifter(void)
{
	return videl.bUseSTShifter;
}


/**
 * Monitor write access to Falcon color palette registers
 */
void VIDEL_FalconColorRegsWrite(void)
{
	uint32_t addr = IoAccessBaseAddress & ~3;
	uint32_t last = (IoAccessBaseAddress + nIoMemAccessSize - 1) & ~3;

	Videl_RasterSyncOnWrite();		/* (the lines already shown keep their colours) */
	for (; addr <= last && addr < VIDEL_COLOR_REGS_BEGIN + 0x400; addr += 4)
	{
		uint32_t color = IoMem_ReadLong(addr);
		color &= 0xfcfc00fc;	/* Unused bits have to be set to 0 */
		IoMem_WriteLong(addr, color);
		memcpy(&vr.falconPal[addr - VIDEL_COLOR_REGS_BEGIN], &IoMem[addr], 4);
	}
	vr.palDirty = true;
	videl.hostColorsSync = false;
}

/**
 * VIDEL_Monitor_WriteByte : Contains memory and monitor configuration.
 *                           This register is read only.
 */
void VIDEL_Monitor_WriteByte(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8006 Monitor and memory conf write (Read only)\n");
	/* Restore hardware value */

	IoMem_WriteByte(0xff8006, videl.reg_ffff8006_save);
}

/**
 * VIDEL_SyncMode_WriteByte:
 * Videl synchronization mode. Bit 1 is used by TOS 4.04 to set either 50 Hz
 * (bit set) or 60 Hz (bit cleared).
 * Note: There are documentation files out there that claim that bit 1 is
 * used to distinguish between monochrome or color monitor, but these are
 * definitely wrong.
 */
void VIDEL_SyncMode_WriteByte(void)
{
	uint8_t syncMode = IoMem_ReadByte(0xff820a);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff820a Sync Mode write: 0x%02x\n", syncMode);

	syncMode &= 0x03;	/* Upper bits are hard-wired to 0 */

	IoMem_WriteByte(0xff820a, syncMode);
}

/**
 * Read video address counter and update ff8205/07/09
 */
void VIDEL_ScreenCounter_ReadByte(void)
{
	uint32_t addr = videl.videoRaster;

	if (Videl_RasterActive())
	{
		int frameCycles, hbl, cyc;
		bool busy;

		Video_GetPosition_OnReadAccess(&frameCycles, &hbl, &cyc);
		addr = Videl_RasterSyncTo(hbl, cyc, &busy);
		addr = (vr.counter + addr + (busy ? 0 : 2)) & 0xffffff;
	}
	IoMem[0xff8205] = ( addr >> 16 ) & 0xff;
	IoMem[0xff8207] = ( addr >> 8 ) & 0xff;
	IoMem[0xff8209] = addr & 0xff;

	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8205/07/09 Sync Mode read: 0x%08x\n", addr);
}

/**
 * Write video address counter
 */
void VIDEL_ScreenCounter_WriteByte(void)
{
	uint32_t addr_new = videl.videoRaster;
	uint8_t AddrByte = IoMem[ IoAccessCurrentAddress ];
	bool raster = Videl_RasterActive();

	if (raster)
	{
		Videl_RasterSyncOnWrite();
		addr_new = vr.counter;
	}

	/* Compute the new video address with one modified byte */
	if ( IoAccessCurrentAddress == 0xff8205 )
		addr_new = ( addr_new & 0x00ffff ) | ( AddrByte << 16 );
	else if ( IoAccessCurrentAddress == 0xff8207 )
		addr_new = ( addr_new & 0xff00ff ) | ( AddrByte << 8 );
	else if ( IoAccessCurrentAddress == 0xff8209 )
		addr_new = ( addr_new & 0xffff00 ) | ( AddrByte );

	videl.videoRaster = addr_new;
	if (raster)
	{
		vr.counter = addr_new;		/* the address of the line being fetched, or the next */
		vr.counterWritten = true;
	}
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8205/07/09 Sync Mode write: 0x%08x\n", addr_new);
}

/**
 * VIDEL_LineOffset_ReadWord: $FFFF820E [R/W] W _______876543210  Line Offset
 * How many words are added to the end of display line, i.e. how many words are
 * 'behind' the display.
 */
void VIDEL_LineOffset_ReadWord(void)
{
	/* Unused bits in the first byte are read as zero, so mask them */
	IoMem[0xff820e] &= 0x01;
}

/**
 * VIDEL_LineOffset_WriteWord: $FFFF820E [R/W] W _______876543210  Line Offset
 * How many words are added to the end of display line, i.e. how many words are
 * 'behind' the display.
 */
void VIDEL_LineOffset_WriteWord(void)
{
	Videl_RasterSyncOnWrite();
	vr.lineOffset = IoMem_ReadWord(0xff820e);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff820e Line Offset write: 0x%04x\n",
	          IoMem_ReadWord(0xff820e));
}

/**
 * VIDEL_Line_Width_WriteWord: $FFFF8210 [R/W] W ______9876543210 Line Width (VWRAP)
 * Length of display line in words.Or, how many words should be added to
 * vram counter after every display line.
 */
void VIDEL_Line_Width_WriteWord(void)
{
	Videl_RasterSyncOnWrite();
	vr.lineWidth = IoMem_ReadWord(0xff8210);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8210 Line Width write: 0x%04x\n",
	          IoMem_ReadWord(0xff8210));
}

/**
 * Write to video address base high, med and low register (0xff8201/03/0d).
 * On Falcon, when a program writes to high or med registers, base low register
 * is reset to zero.
 */
void VIDEL_ScreenBase_WriteByte(void)
{
	Videl_RasterSyncOnWrite();		/* (a frame whose fetch has begun keeps the old base) */

	if ((IoAccessCurrentAddress == 0xff8201) || (IoAccessCurrentAddress == 0xff8203)) {
		/* Reset screen base low register */
		IoMem[0xff820d] = 0;
	}
	vr.base = Video_GetScreenBaseAddr();

	LOG_TRACE(TRACE_VIDEL, "Videl : $%04x Screen base write: 0x%02x\t (screen: 0x%04x)\n",
	          IoAccessCurrentAddress, IoMem[IoAccessCurrentAddress],
	          (IoMem[0xff8201]<<16) + (IoMem[0xff8203]<<8) + IoMem[0xff820d]);
}

/**
    VIDEL_ST_ShiftModeWriteByte :
	$FFFF8260 [R/W] B  ______10  ST Shift Mode
	                         ||
	                         ||                           others   vga
	                         ||                  $FF8210 $FF82C2 $FF82C2
	                         00--4BP/320 Pixels=> $0050   $0000   $0005
	                         01--2BP/640 Pixels=> $0050   $0004   $0009
	                         10--1BP/640 Pixels=> $0028   $0006   $0008
	                         11--???/320 Pixels=> $0050   $0000   $0000

	Writing to this register does the following things:
		- activate STE palette
		- sets line width ($ffff8210)
		- sets video mode in $ffff82c2 (double lines/interlace & cycles/pixel)
 */
void VIDEL_ST_ShiftModeWriteByte(void)
{
	uint16_t line_width, video_mode;
	uint8_t st_shiftMode;

	st_shiftMode = IoMem_ReadByte(0xff8260);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8260 ST Shift Mode (STSHIFT) write: 0x%02x\n", st_shiftMode);

	/* Bits 2-7 are set to 0 */
	IoMem_WriteByte(0xff8260, st_shiftMode & 3);

	/* Activate STE palette */
	videl.bUseSTShifter = true;

	/*  Compute line width and video mode */
	switch (st_shiftMode & 0x3) {
		case 0:	/* 4BP/320 Pixels */
			line_width = 0x50;
			/* half pixels + double lines vs. no scaling */
			video_mode = videl.monitor_type == FALCON_MONITOR_VGA ? 0x5 : 0x0;
			break;
		case 1:	/* 2BP/640 Pixels */
			line_width = 0x50;
			/* quarter pixels + double lines vs. half pixels */
			video_mode = videl.monitor_type == FALCON_MONITOR_VGA ? 0x9 : 0x4;
			break;
		case 2:	/* 1BP/640 Pixels */
			line_width = 0x28;
			if (videl.monitor_type == FALCON_MONITOR_MONO) {
				video_mode = 0x0;
				break;
			}
			/* quarter pixels vs. half pixels + interlace */
			video_mode = videl.monitor_type == FALCON_MONITOR_VGA ? 0x8 : 0x6;
			break;
		case 3:	/* ???/320 Pixels */
		default:
			line_width = 0x50;
			video_mode = 0x0;
			break;
	}

	/* Set line width ($FFFF8210) */
	Videl_RasterSyncOnWrite();
	IoMem_WriteWord(0xff8210, line_width);
	vr.lineWidth = line_width;

	/* Set video mode ($FFFF82C2) */
	IoMem_WriteWord(0xff82c2, video_mode);

	/* Hack for Sparrow-TOS (which does not know about Videl registers): */
	if (TosVersion == 0x207)
	{
		if (st_shiftMode == 2)  /* Mono? */
		{
			IoMem_WriteWord(0xff82a4, 0);
			IoMem_WriteWord(0xff82a6, 0);
			IoMem_WriteWord(0xff82a8, 0x43);
			IoMem_WriteWord(0xff82aa, 0x363);
		}
		else if (ConfigureParams.Screen.nMonitorType == MONITOR_TYPE_VGA)
		{
			IoMem_WriteWord(0xff82a4, 0x3af);
			IoMem_WriteWord(0xff82a6, 0x8f);
			IoMem_WriteWord(0xff82a8, 0x8f);
			IoMem_WriteWord(0xff82aa, 0x3af);
		}
		else
		{
			IoMem_WriteWord(0xff82a4, 0x20e);
			IoMem_WriteWord(0xff82a6, 0x7e);
			IoMem_WriteWord(0xff82a8, 0x7e);
			IoMem_WriteWord(0xff82aa, 0x20e);
		}
	}
}

/**
    VIDEL_HorScroll64_WriteByte : Horizontal scroll register (0-15)
		$FFFF8264 [R/W] ________  ................................ H-SCROLL HI
				    ||||  [ Shadow register for $FFFF8265 ]
				    ++++--Pixel shift [ 0:normal / 1..15:Left shift ]
					[ Change in line-width NOT required ]
 */
void VIDEL_HorScroll64_WriteByte(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8264 Horizontal scroll 64 write: 0x%02x\n",
	          IoMem_ReadByte(0xff8264));
}

/**
    VIDEL_HorScroll65_WriteByte : Horizontal scroll register (0-15)
		$FFFF8265 [R/W] ____3210  .................................H-SCROLL LO
				    ||||
				    ++++--Pixel [ 0:normal / 1..15:Left shift ]
					[ Change in line-width NOT required ]
 */
void VIDEL_HorScroll65_WriteByte(void)
{
	Videl_RasterSyncOnWrite();
	vr.hscroll = IoMem_ReadByte(0xff8265);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8265 Horizontal scroll 65 write: 0x%02x\n",
	          IoMem_ReadByte(0xff8265));
}

/**
    VIDEL_Falcon_ShiftMode_WriteWord :
	$FFFF8266 [R/W] W  _____A98_6543210  Falcon Shift Mode (SPSHIFT)
	                        ||| |||||||
	                        ||| |||++++- 0..15: Colourbank choice from 256-colour table in 16 colour multiples
	                        ||| ||+----- 8 Bitplanes mode (256 Colors) [0:off / 1:on]
	                        ||| |+------ Vertical Sync [0: internal / 1: external]
	                        ||| +------- Horizontal Sync [0: internal / 1: external]
	                        ||+--------- True-Color-Mode [0:off / 1:on]
	                        |+---------- Overlay-Mode [0:off / 1:on]
	                        +----------- 0: 2-Color-Mode [0:off / 1:on]

	Writing to this register does the following things:
		- activate Falcon palette
		- if you set Bits A/8/4 == 0, it selects 16-Color-Falcon-Mode (NOT the
		  same as ST LOW since Falcon palette is used!)
		- $8260 register is ignored, you don't need to write here anything

	Note: 4-Color-Mode isn't realisable with Falcon palette.
 */
void VIDEL_Falcon_ShiftMode_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8266 Falcon Shift Mode (SPSHIFT) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8266));

	videl.bUseSTShifter = false;
}

/**
 *  Write Horizontal Hold Counter (HHC)
 */
void VIDEL_HHC_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8280 Horizontal Hold Counter (HHC) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8280));
}

/**
 *  Write Horizontal Hold Timer (HHT)
 */
void VIDEL_HHT_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8282 Horizontal Hold Timer (HHT) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8282));
}

/**
 *  Write Horizontal Border Begin (HBB)
 */
void VIDEL_HBB_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8284 Horizontal Border Begin (HBB) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8284));
}

/**
 *  Write Horizontal Border End (HBE)
 */
void VIDEL_HBE_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8286 Horizontal Border End (HBE) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8286));
}

/**
 *  Write Horizontal Display Begin (HDB)
	$FFFF8288 [R/W] W ______9876543210  Horizontal Display Begin (HDB)
				|
				+---------- Display will start in [0: 1st halfline / 1: 2nd halfline]
 */
void VIDEL_HDB_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8288 Horizontal Display Begin (HDB) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8288));
}

/**
 *  Write Horizontal Display End (HDE)
 */
void VIDEL_HDE_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff828a Horizontal Display End (HDE) write: 0x%04x\n",
	          IoMem_ReadWord(0xff828a));
}

/**
 *  Write Horizontal SS (HSS)
 */
void VIDEL_HSS_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff828c Horizontal SS (HSS) write: 0x%04x\n",
	          IoMem_ReadWord(0xff828c));
}

/**
 *  Write Horizontal FS (HFS)
 */
void VIDEL_HFS_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff828e Horizontal FS (HFS) write: 0x%04x\n",
	          IoMem_ReadWord(0xff828e));
}

/**
 *  Write Horizontal EE (HEE)
 */
void VIDEL_HEE_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8290 Horizontal EE (HEE) write: 0x%04x\n",
	          IoMem_ReadWord(0xff8290));
}

/**
 * The beam's place in half lines: HHC counts 0 .. HHT+1 along each of them, VFC
 * counts them, 0 .. VFT.  The VBL comes at VFC = VSS + 1 (both Falcons of
 * FALCREF 2.2, all modes).
 */
static void Videl_ReadBeam(uint16_t *vfc, uint16_t *hhc)
{
	int units = (IoMem_ReadWord(0xff8282) & 0x1ff) + 2;
	int vft = IoMem_ReadWord(0xff82a2) & 0x07ff;
	int vss = IoMem_ReadWord(0xff82ac) & 0x07ff;
	int half = nCyclesPerLine / 2;
	int frameCycles, hbl, cyc;

	Video_GetPosition_OnReadAccess(&frameCycles, &hbl, &cyc);
	*hhc = cyc % half * units / half;
	cyc += half - (VIDEL_VFC_AFTER_HHC << nCpuFreqShift);
	*vfc = (vss + vft + 1 - Videl_RasterMidLine(nVBLs) + 2 * hbl + cyc / half) % (vft + 1);
}

/**
 *  Read Horizontal Hold Counter (HHC)
 */
void VIDEL_HHC_ReadWord(void)
{
	uint16_t vfc, hhc;

	if (Videl_RasterActive())
	{
		Videl_ReadBeam(&vfc, &hhc);
		IoMem_WriteWord(0xff8280, hhc);
	}
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff8280 Horizontal Hold Counter (HHC) read: 0x%04x\n",
	          IoMem_ReadWord(0xff8280));
}

/**
 *  Read Vertical Frequency Counter (VFC)
 */
void VIDEL_VFC_ReadWord(void)
{
	uint16_t vfc = videl.vertFreqCounter, hhc;

	if (Videl_RasterActive())
		Videl_ReadBeam(&vfc, &hhc);
	else
		videl.vertFreqCounter++;
	IoMem_WriteWord(0xff82a0, vfc);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82a0 Vertical Frequency Counter (VFC) read: 0x%04x\n", vfc);
}

/**
 *  Write Vertical Frequency Timer (VFT)
 */
void VIDEL_VFT_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82a2 Vertical Frequency Timer (VFT) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82a2));
}

/**
 *  Write Vertical Border Begin (VBB)
 */
void VIDEL_VBB_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82a4 Vertical Border Begin (VBB) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82a4));
}

/**
 *  Write Vertical Border End (VBE)
 */
void VIDEL_VBE_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82a6 Vertical Border End (VBE) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82a6));
}

/**
 *  Write Vertical Display Begin (VDB)
 */
void VIDEL_VDB_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82a8 Vertical Display Begin (VDB) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82a8));
}

/**
 *  Write Vertical Display End (VDE)
 */
void VIDEL_VDE_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82aa Vertical Display End (VDE) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82aa));
}

/**
 *  Write Vertical SS (VSS)
 */
void VIDEL_VSS_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82ac Vertical SS (VSS) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82ac));
}

/**
 *  Write Video Control (VCO)
 */
void VIDEL_VCO_WriteWord(void)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82c0 Video control (VCO) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82c0));
}

/**
 *  Write Video Mode (VDM)
 */
void VIDEL_VMD_WriteWord(void)
{
	Videl_RasterSyncOnWrite();
	vr.mode = IoMem_ReadWord(0xff82c2);
	LOG_TRACE(TRACE_VIDEL, "Videl : $ff82c2 Video Mode (VDM) write: 0x%04x\n",
	          IoMem_ReadWord(0xff82c2));
}


/**
 * Reset appropriate registers on VBL etc
 */
void VIDEL_RestartVideoCounter(void)
{
	videl.videoRaster = Video_GetScreenBaseAddr();
	/* counter for VFC register $ff82a0 */
	videl.vertFreqCounter = 0;

	/* A new frame for the per-line state (after VIDEL_renderScreen) */
	vr.latched = 0;
	vr.scan = 0;
	vr.fetching = false;
	vr.counterWritten = false;
	if (ConfigureParams.Screen.bVidelRaster && !bUseVDIRes)
		ConvGen_TTBeginFrame(VIDEL_RASTER_MAX_LINES);
}

/**
 * Increment appropriate registers on HBL
 */
void VIDEL_VideoRasterHBL(void)
{
	int lineoffset = IoMem_ReadWord(0xff820e) & 0x01ff; /* 9 bits */
	int linewidth = IoMem_ReadWord(0xff8210) & 0x03ff;  /* 10 bits */

	videl.videoRaster += linewidth + lineoffset;

	/* (without --videl-raster; see VIDEL_VFC_ReadWord() for the rest) */
	videl.vertFreqCounter++;

	/* Tell COMBEL what Videl will be asking ST-RAM for */
	VIDEL_UpdateBusDemand();
}


static uint16_t VIDEL_getScreenBpp(void)
{
	uint16_t f_shift = IoMem_ReadWord(0xff8266);
	uint16_t bits_per_pixel;
	uint8_t  st_shift = IoMem_ReadByte(0xff8260);

	/* to get bpp, we must examine f_shift and st_shift.
	 * f_shift is valid if any of bits no. 10, 8 or 4 is set.
	 * Priority in f_shift is: 10 ">" 8 ">" 4, i.e.
	 * if bit 10 set then bit 8 and bit 4 don't care...
	 * If all these bits are 0 and ST shifter is written
	 * after Falcon one, get display depth from st_shift
	 * (as for ST and STE)
	 */
	if (f_shift & 0x400)		/* Falcon: 2 colors */
		bits_per_pixel = 1;
	else if (f_shift & 0x100)	/* Falcon: hicolor */
		bits_per_pixel = 16;
	else if (f_shift & 0x010)	/* Falcon: 8 bitplanes */
		bits_per_pixel = 8;
	else if (!videl.bUseSTShifter)	/* Falcon: 4 bitplanes */
		bits_per_pixel = 4;
	else if (st_shift == 0)
		bits_per_pixel = 4;
	else if (st_shift == 0x01)
		bits_per_pixel = 2;
	else /* if (st_shift == 0x02) */
		bits_per_pixel = 1;

/*	LOG_TRACE(TRACE_VIDEL, "Videl works in %d bpp, f_shift=%04x, st_shift=%d", bits_per_pixel, f_shift, st_shift); */

	return bits_per_pixel;
}

/**
 *  VIDEL_getScreenWidth : returns the visible X resolution
 *	left border + graphic area + right border
 *	left border  : hdb - hbe-offset
 *	right border : hbb - hde-offset
 *	Graphics display : starts at cycle HDB and ends at cycle HDE.
 */
static float crtPixelNs = 4.0e9f / 32084988.0f;

/**
 * How long a video pixel of the current mode lasts, in nanoseconds (the
 * pixel clock's period), for the CRT display shaders.
 */
float VIDEL_GetCrtPixelNs(void)
{
	return crtPixelNs;
}

static int VIDEL_getScreenWidth(void)
{
	uint16_t hbb, hbe, hdb, hde, hht;
	int16_t hdb_offset, hde_offset;
	int16_t leftBorder, rightBorder;
	uint16_t bpp = VIDEL_getScreenBpp();
	int cycPerPixel, divider, pad;

	/* X Size of the Display area */
	videl.XSize = (IoMem_ReadWord(0xff8210) & 0x03ff) * 16 / bpp;

	/* Sanity check - don't use unsupported texture sizes for SDL2:
	 *   http://answers.unity3d.com/questions/563094/mobile-max-texture-size.html
	 * (largest currently known real Videl width is ~1600)
	 */
	while (videl.XSize > 2048)
		videl.XSize /= 2;

	/* Interlace mode stores vertical timing in full lines; otherwise it is in
	 * half-lines.  The RGB/TV frame margins are retained below even when the
	 * legacy border checkbox is disabled. */
	/* The Falcon display is presented as the complete SC1224 raster.  Keep
	 * the overscan border in the framebuffer even when the legacy GUI toggle
	 * is off; cropping it changes the Videl mode's visible geometry. */

	/* According to Aura and Animal Mine doc about Videl, if a monochrome monitor is connected,
	 * HDB and HDE have no significance and no border is displayed.
	 */
	if (videl.monitor_type == FALCON_MONITOR_MONO) {
		videl.leftBorderSize = 0;
		videl.rightBorderSize = 0;
		videl.hdbPixelShift = 0;
		return videl.XSize;
	}

	hbb = IoMem_ReadWord(0xff8284) & 0x01ff;
	hbe = IoMem_ReadWord(0xff8286) & 0x01ff;
	hdb = IoMem_ReadWord(0xff8288) & 0x01ff;
	hde = IoMem_ReadWord(0xff828a) & 0x01ff;
	hht = IoMem_ReadWord(0xff8282) & 0x1ff;

	Videl_GetPixelCyclesAndDivider(&cycPerPixel, &divider);
	/* Kept for VIDEL_GetCrtPixelNs(), like crtScansPerLine. */
	crtPixelNs = cycPerPixel * 1.0e9f /
	             ((IoMem_ReadWord(0xff82c0) & 4) ? 25175000.0f : 32084988.0f);

	/* Compute hdb_offset and hde_offset */
	if (videl.bUseSTShifter == false) {
		if (bpp < 16) {
			/* falcon mode bpp */
			hdb_offset = ((64+(128/bpp + 16 + 2) * cycPerPixel) / divider ) + 1;
			hde_offset = ((128/bpp + 2) * cycPerPixel) / divider;
		}
		else {
			/* falcon mode true color */
			hdb_offset = ((64 + 16 * cycPerPixel) / divider ) + 1;
			hde_offset = 0;
		}
	}
	else {
		/* ST bitplan mode */
		hdb_offset = ((128+(128/bpp + 2) * cycPerPixel) / divider ) + 1;
		hde_offset = ((128/bpp + 2) * cycPerPixel) / divider;
	}

	LOG_TRACE(TRACE_VIDEL, "hdb_offset=%04x,    hde_offset=%04x\n", hdb_offset, hde_offset);

	/* Compute left border size in cycles */
	if (IoMem_ReadWord(0xff8288) & 0x0200)
		leftBorder = hdb - hbe + hdb_offset - hht - 2;
	else
		leftBorder = hdb - hbe + hdb_offset;

	/* Compute right border size in cycles */
	rightBorder = hbb - hde_offset - hde;

	/* In Falcon true-colour mode, a base address is aligned to four bytes.
	 * Programs can recover the missing odd pixel by starting the display one
	 * HDB cycle earlier.  The aligned base then points at the preceding pixel;
	 * consume that pixel here so the converted framebuffer starts at the
	 * program's intended (unaligned) address. */
	videl.hdbPixelShift = 0;
	if (bpp == 16) {
		int nominal_hdb = hbe - hdb_offset;
		int hdb_register = IoMem_ReadWord(0xff8288);

		if (hdb_register & 0x0200)
			nominal_hdb += hht + 2;
		if (hdb == nominal_hdb - 1)
			videl.hdbPixelShift = 1;
		if (videl.hdbPixelShift)
			LOG_TRACE(TRACE_VIDEL,
			          "Videl : true-colour HDB odd-pixel source shift (HDB=%03x)\n",
			          hdb);
	}

	/* HDB/HDE units as pixels rather than cycles (--videl-hdb-pixels).
	 *
	 * The division below is what discards the pacmania odd-pixel scroll: a
	 * program that keeps a 4-byte-aligned screen base and compensates the
	 * dropped pixel by moving HDB one unit produces a one-CYCLE border
	 * change, which at 4 cycles/pixel truncates to zero. The base then still
	 * steps two pixels at a time and a one-pixel-per-frame scroll comes out
	 * as 0, 2, 0, 2 -- the picture wobbles instead of scrolling.
	 *
	 * With this on, one HDB unit moves the display one pixel, which is what
	 * such a program assumes. Whether that is what real Videl does is NOT
	 * established here -- it is the program's interpretation, made available
	 * so the emulator can match it. */
	if (ConfigureParams.Screen.bVidelHdbPixels) {
		videl.leftBorderSize = leftBorder;
		videl.rightBorderSize = rightBorder;
	} else {
		videl.leftBorderSize = leftBorder / cycPerPixel;
		videl.rightBorderSize = rightBorder / cycPerPixel;
	}
	LOG_TRACE(TRACE_VIDEL, "left border size=%04x,    right border size=%04x\n", videl.leftBorderSize, videl.rightBorderSize);

	/* Fixed-frame border padding (--videl-border-pad).
	 *
	 * The border sizes above follow HDB/HDE, so a program that rewrites HDB
	 * every frame -- the pacmania odd-pixel scroll, where a 4-byte-aligned
	 * screen base is compensated by shifting HDB -- moves them every frame
	 * too. In a window whose borders compute to 0 (or negative, and so get
	 * clamped flat below) there is nothing for the picture to move inside,
	 * so it jitters against the window edge instead.
	 *
	 * With a pad the visible frame is pad + XSize + pad wide whatever HDB
	 * does; the computed border only chooses where the picture sits inside
	 * it. The frame never resizes and the whole display, borders included,
	 * stays on screen. */
	pad = ConfigureParams.Screen.nVidelBorderPad;
	if (ConfigureParams.Screen.bVidelHdbPixels && pad < 1)
		pad = 1;	/* the fine shift needs a pixel to move into */

	if (pad > 0) {
		int left = videl.leftBorderSize + pad;

		if (left < 0)
			left = 0;
		else if (left > 2 * pad)
			left = 2 * pad;

		videl.leftBorderSize = left;
		videl.rightBorderSize = 2 * pad - left;
	}

	if (videl.leftBorderSize < 0) {
//		fprintf(stderr, "BORDER LEFT < 0   %d\n", videl.leftBorderSize);
		videl.leftBorderSize = 0;
	}
	if (videl.rightBorderSize < 0) {
//		fprintf(stderr, "BORDER RIGHT < 0   %d\n", videl.rightBorderSize);
		videl.rightBorderSize = 0;
	}

	/* RGB/TV output is a 15 kHz CRT raster, not a cropped game viewport.
	 * Always retain the complete overscan frame.  When the programmed Videl
	 * timing supplies less border than that frame needs, add the missing
	 * raster symmetrically.  Any positive register-derived offset is retained,
	 * so intentionally shifted displays still land at their Videl position;
	 * the common zero-border case consequently becomes centered. */
	if (videl.monitor_type == FALCON_MONITOR_RGB ||
	    videl.monitor_type == FALCON_MONITOR_TV) {
		int frame_width = videl.XSize + videl.leftBorderSize +
		                  videl.rightBorderSize;

		if (frame_width < FALCON_RGB_OVERSCAN_WIDTH) {
			int extra = FALCON_RGB_OVERSCAN_WIDTH - frame_width;
			videl.leftBorderSize += extra / 2;
			videl.rightBorderSize += extra - extra / 2;
		}
	}

	return videl.leftBorderSize + videl.XSize + videl.rightBorderSize;
}

/**
 * How an RGB/TV monitor shows the lines of the current mode, for the CRT
 * display shaders: 1 = one scanline per line, 2 = every line on two
 * scanlines (line doubling), 0 = interlaced (both fields fill the gaps
 * between the scanlines of the other).
 */
static int crtScansPerLine = 1;

int VIDEL_GetCrtScansPerLine(void)
{
	return crtScansPerLine;
}

/**
 *  VIDEL_getScreenHeight : returns the visible Y resolution
 *	upper border + graphic area + lower border
 *	upper border : vdb - vbe
 *	lower border : vbb - vde
 *	Graphics display : starts at line VDB and ends at line VDE.
 *	If interlace mode off unit of VC-registers is half lines, else lines.
 */
static int VIDEL_getScreenHeight(void)
{
	uint16_t vbb = IoMem_ReadWord(0xff82a4) & 0x07ff;
	uint16_t vbe = IoMem_ReadWord(0xff82a6) & 0x07ff;
	uint16_t vdb = IoMem_ReadWord(0xff82a8) & 0x07ff;
	uint16_t vde = IoMem_ReadWord(0xff82aa) & 0x07ff;
	uint16_t vmode = IoMem_ReadWord(0xff82c2);

	/* Kept for VIDEL_GetCrtScansPerLine(), which runs when I/O memory
	 * may not exist yet. */
	crtScansPerLine = (vmode & 0x02) ? 0 : (vmode & 0x01) ? 2 : 1;

	/* According to Aura and Animal Mine doc about Videl, if a monochrome monitor is connected,
	 * VDB and VDE have no significance and no border is displayed.
	 */
	if (videl.monitor_type == FALCON_MONITOR_MONO) {
		videl.upperBorderSize = 0;
		videl.lowerBorderSize = 0;
	}
	else {
		/* We must take the positive value only, as a program like AceTracker starts the */
		/* graphical area 1 line before the end of the upper border */
		videl.upperBorderSize = vdb - vbe > 0 ? vdb - vbe : 0;
		videl.lowerBorderSize = vbb - vde > 0 ? vbb - vde : 0;
	}

	/* Y Size of the Display area */
	if (vde >= vdb) {
		videl.YSize = vde - vdb;
	}
	else {
		LOG_TRACE(TRACE_VIDEL, "WARNING: vde=0x%x is less than vdb=0x%x\n",
		          vde, vdb);
	}

	/* If the user disabled the borders display from the gui, we suppress them */
	if (!(vmode & 0x02)){		/* interlace */
		videl.YSize >>= 1;
		videl.upperBorderSize >>= 1;
		videl.lowerBorderSize >>= 1;
	}

	if (vmode & 0x01) {		/* double */
		videl.YSize >>= 1;
		videl.upperBorderSize >>= 1;
		videl.lowerBorderSize >>= 1;
	}

	/* Fixed-frame border padding -- the vertical half of --videl-border-pad
	 * (see VIDEL_getScreenWidth). A mode whose VDB/VBE and VBB/VDE coincide
	 * reports 0/0 here, so without this the picture fills the window edge to
	 * edge and there is no border to see. */
	if (ConfigureParams.Screen.nVidelBorderPad > 0 &&
	    videl.monitor_type != FALCON_MONITOR_MONO) {
		int pad = ConfigureParams.Screen.nVidelBorderPad;
		int upper = videl.upperBorderSize + pad;

		if (upper < 0)
			upper = 0;
		else if (upper > 2 * pad)
			upper = 2 * pad;

		videl.upperBorderSize = upper;
		videl.lowerBorderSize = 2 * pad - upper;
	}

	/* Keep the complete 15 kHz RGB/TV vertical raster too.  As horizontally,
	 * the Videl-derived margins win when present and the missing margin is
	 * split around the active area when a port deliberately reports 0/0. */
	if (videl.monitor_type == FALCON_MONITOR_RGB ||
	    videl.monitor_type == FALCON_MONITOR_TV) {
		int frame_height = videl.YSize + videl.upperBorderSize +
		                   videl.lowerBorderSize;

		if (frame_height < FALCON_RGB_OVERSCAN_HEIGHT) {
			int extra = FALCON_RGB_OVERSCAN_HEIGHT - frame_height;
			videl.upperBorderSize += extra / 2;
			videl.lowerBorderSize += extra - extra / 2;
		}
	}

	return videl.upperBorderSize + videl.YSize + videl.lowerBorderSize;
}


/*-----------------------------------------------------------------------*/
/*
 * Report Videl's appetite for source data to COMBEL, which owns the ST-RAM
 * schedule (see falcon/combel.c).  Videl drains its FIFO at the pixel rate and
 * raises VREQ when it needs more; everything below is the geometry that sets
 * that rate, read straight out of the Videl timing registers.  (Hatari's grid
 * of lines has the same period: from these registers on VGA, see
 * VIDEL_GetLineGrid(), and a constant that agrees with them on RGB and mono.)
 *
 * Called on every HBL, which is how a mode change part way down a frame gets
 * picked up.
 */
void VIDEL_UpdateBusDemand(void)
{
	COMBEL_VIDEO_DEMAND demand;
	int cycPerPixel, divider, baseclock, hfreq;
	uint32_t linewidth, hht, vdb, vde, line_units, win_units;
	uint32_t hdb, hde, bpp, xsize;
	int hlshift, first, lines;

	if (!Config_IsMachineFalcon() || bUseVDIRes) {
		Combel_Video_Idle();
		return;
	}

	memset(&demand, 0, sizeof(demand));

	/* Words of source data Videl reads per line.  The line offset register
	 * ($ff820e) is skipped rather than read, so it plays no part. */
	linewidth = IoMem_ReadWord(0xff8210) & 0x03ff;
	if (linewidth == 0 || !Videl_GetPixelCyclesAndDivider(&cycPerPixel, &divider)) {
		Combel_Video_Idle();
		return;
	}

	if (IoMem_ReadWord(0xff82c0) & 4)	/* VC0 bit 2: 25 MHz, else 32 MHz */
		baseclock = 25175000;
	else
		baseclock = 32084988;

	hht = IoMem_ReadWord(0xff8282) & 0x1ff;
	hfreq = baseclock / (2 * divider * ((int)hht + 2));

	/* TOS walks the Videl timing registers through incoherent intermediate
	 * states while it switches modes, and a half-written HHT reads back as a
	 * line rate no CRT ever ran at.  Taking such a state at face value builds
	 * a schedule that stalls the CPU almost solid, so require a line rate a
	 * real Videl can produce: 15.6 kHz RGB/TV, 31.25 kHz VGA and 35.7 kHz
	 * mono all sit comfortably inside this. */
	if (hfreq < 10000 || hfreq > 100000) {
		Combel_Video_Idle();
		return;
	}
	demand.line_cycles = MachineClocks.CPU_Freq_Emul / hfreq;
	/* The refills must keep to the lines Timer B and the HBL count.  The
	 * 1026 clocks of a mode with HHT $1ff against 1024 of video.c's took
	 * them 200 clocks, a fifth of a line, off by mid-display (f030probe's
	 * "prof" rows of modes $xA and $xB). */
	if (abs((int)demand.line_cycles - nCyclesPerLine) * 50 < nCyclesPerLine)
		demand.line_cycles = nCyclesPerLine;

	/* Lines of source data, from VDB/VDE.  Both count half lines, in an
	 * interlaced mode too: TOS 4's 640x400 RGB modes program VFT $270 (624
	 * half lines, 312 per field) and VDB/VDE $7E/$20E, 200 lines a field,
	 * each fetching one full source line -- f030probe measured their bus
	 * steal following the bytes per scanned line like any other mode
	 * (2026-11-23).  Counting whole lines here made every interlaced mode
	 * fail the 40 Hz check below and switched contention off.  A
	 * line-doubled mode reads its source line on both scan lines that show
	 * it (combel.c). */
	vdb = IoMem_ReadWord(0xff82a8) & 0x07ff;
	vde = IoMem_ReadWord(0xff82aa) & 0x07ff;
	hlshift = 1;
	if (vde <= vdb) {
		Combel_Video_Idle();
		return;
	}
	demand.first_line = Videl_RasterGeometry(&first, &lines) ? (uint32_t)first : vdb >> hlshift;
	demand.lines = (vde - vdb) >> hlshift;
	if (demand.lines == 0
	    || demand.first_line + demand.lines
	       > MachineClocks.CPU_Freq_Emul / demand.line_cycles / 40) {
		/* No display, or more scan lines than the line rate leaves room
		 * for at 40 Hz -- another half-written state. */
		Combel_Video_Idle();
		return;
	}

	bpp = VIDEL_getScreenBpp();
	xsize = linewidth * 16 / bpp;
	if (vr.hscroll && bpp < 16)
		linewidth += bpp;		/* the extra group of planes */
	demand.longs_per_line = (linewidth * 2 + 3) / 4;

	/* Where in the line the pixels are output.  One HHT/HDB register unit is
	 * 'divider' ticks of the video base clock -- that is what makes the
	 * hfreq formula above come out -- and one pixel is 'cycPerPixel' of the
	 * same ticks, so a line is 2*(HHT+2) units and the displayed part of it
	 * is xsize*cycPerPixel/divider units.  Checked against three modes: VGA
	 * 640x480 gives 320 of 400 units, 15 kHz RGB 320x200 gives 80 of 128,
	 * and mono gives units == pixels.  (Note this disagrees by a factor of
	 * 'divider' with the pixel conversion in VIDEL_getScreenWidth, whose own
	 * comment says that interpretation is not established.) */
	line_units = 2 * (hht + 2);
	win_units = xsize * cycPerPixel / divider;
	if (win_units == 0 || win_units > line_units)
		win_units = line_units;		/* programming we cannot place */
	demand.display_cycles = (uint32_t)((uint64_t)win_units * demand.line_cycles / line_units);

	/* The Videl begins to fill its FIFO at HDB and drains it up to HDE.  A
	 * logic analyzer on a Falcon has DE fall at HDE and rise a line's pixels
	 * before that, and the first burst within a clock or two of HDB, 48 to
	 * 103 before DE, in five modes: 640x480 in 256 colours on VGA; 320x200
	 * and 640x400i in 256, ST medium on RGB; 640x400 on a mono monitor. */
	hdb = IoMem_ReadWord(0xff8288);
	hde = IoMem_ReadWord(0xff828a) & 0x1ff;
	if (hde >= hht + 2)
		hde = hht + 1;
	demand.display_start = (int)((line_units / 2 + hde) * demand.line_cycles / line_units)
			       - (int)demand.display_cycles;
	demand.fill_start = (int)((hdb & 0x1ff) * demand.line_cycles / line_units)
			    - (hdb & 0x200 ? (int)demand.line_cycles / 2 : 0);
	if (demand.fill_start > demand.display_start
	    || demand.display_start - demand.fill_start > (int)demand.line_cycles / 4)
		demand.fill_start = demand.display_start - (100 << nCpuFreqShift) / 2;

	Combel_Video_SetDemand(&demand);
}


/**
 * Map the correct colortable into the correct pixel format
 */
void VIDEL_UpdateColors(void)
{
	int i, r, g, b, colors = 1 << videl.save_scrBpp;

	if (videl.hostColorsSync)
		return;

#define F_COLORS(i) IoMem_ReadByte(VIDEL_COLOR_REGS_BEGIN + (i))
#define STE_COLORS(i)	IoMem_ReadByte(0xff8240 + (i))

	/* True color mode ? */
	if (videl.save_scrBpp > 8) {
		/* Videl color 0 ($ffff9800) must be taken into account as it is the border color in true color mode */
		r = F_COLORS(0) & 0xfc;
		r |= r>>6;
		g = F_COLORS(0 + 1) & 0xfc;
		g |= g>>6;
		b = F_COLORS(0 + 3) & 0xfc;
		b |= b>>6;
		ConvGen_SetPaletteColor(0, r,g,b);
		return;
	}

	if (!videl.bUseSTShifter) {
		for (i = 0; i < colors; i++) {
			int offset = i << 2;
			r = F_COLORS(offset) & 0xfc;
			r |= r>>6;
			g = F_COLORS(offset + 1) & 0xfc;
			g |= g>>6;
			b = F_COLORS(offset + 3) & 0xfc;
			b |= b>>6;
			ConvGen_SetPaletteColor(i, r,g,b);
		}
	} else {
		for (i = 0; i < colors; i++) {
			int offset = i << 1;
			r = STE_COLORS(offset) & 0x0f;
			r = ((r & 7)<<1)|(r>>3);
			r |= r<<4;
			g = (STE_COLORS(offset + 1)>>4) & 0x0f;
			g = ((g & 7)<<1)|(g>>3);
			g |= g<<4;
			b = STE_COLORS(offset + 1) & 0x0f;
			b = ((b & 7)<<1)|(b>>3);
			b |= b<<4;
			ConvGen_SetPaletteColor(i, r,g,b);
		}
	}

	videl.hostColorsSync = true;
}


void Videl_ScreenModeChanged(bool bForceChange)
{
	LOG_TRACE(TRACE_VIDEL, "Videl : video mode change to %dx%d@%d\n",
	          videl.save_scrWidth, videl.save_scrHeight, videl.save_scrBpp);

	ConvGen_SetSize(videl.save_scrWidth, videl.save_scrHeight, bForceChange);
}


bool VIDEL_renderScreen(void)
{
	/* Atari screen infos */
	int vw	 = VIDEL_getScreenWidth();
	int vh	 = VIDEL_getScreenHeight();
	int vbpp = VIDEL_getScreenBpp();

	int lineoffset = IoMem_ReadWord(0xff820e) & 0x01ff; /* 9 bits */
	int linewidth = IoMem_ReadWord(0xff8210) & 0x03ff;  /* 10 bits */
	int hscrolloffset = IoMem_ReadByte(0xff8265) & 0x0f;
	int nextline;

	bool change = false;

	uint32_t videoBase = Video_GetScreenBaseAddr();

	if (vbpp == 16 && videl.hdbPixelShift)
		videoBase = (videoBase + 2 * videl.hdbPixelShift) & 0xffffff;

	if (vw > 0 && vw != videl.save_scrWidth) {
		LOG_TRACE(TRACE_VIDEL, "Videl : width change from %d to %d\n", videl.save_scrWidth, vw);
		videl.save_scrWidth = vw;
		change = true;
	}
	if (vh > 0 && vh != videl.save_scrHeight) {
		LOG_TRACE(TRACE_VIDEL, "Videl : height change from %d to %d\n", videl.save_scrHeight, vh);
		videl.save_scrHeight = vh;
		change = true;
	}
	if (vbpp != videl.save_scrBpp) {
		LOG_TRACE(TRACE_VIDEL, "Videl : bpp change from %d to %d\n", videl.save_scrBpp, vbpp);
		videl.save_scrBpp = vbpp;
		change = true;
	}
	if (change) {
		Videl_ScreenModeChanged(false);
	}

	if (vw < 32 || vh < 32) {
		LOG_TRACE(TRACE_VIDEL, "Videl : %dx%d screen size, not drawing\n", vw, vh);
		return false;
	}

	if (!Screen_Lock())
		return false;

	/*
	   I think this implementation is naive:
	   indeed, I suspect that we should instead skip lineoffset
	   words each time we have read "more" than linewidth words
	   (possibly "more" because of the number of bit planes).
	   Moreover, the 1 bit plane mode is particular;
	   while doing some experiments on my Falcon, it seems to
	   behave like the 4 bit planes mode.
	   At last, we have also to take into account the 4 bits register
	   located at the word $ffff8264 (bit offset). This register makes
	   the semantics of the lineoffset register change a little.
	   int bitoffset = IoMem_ReadWord(0xff8264) & 0x000f;
	   The meaning of this register in True Color mode is not clear
	   for me at the moment (and my experiments on the Falcon don't help
	   me).
	*/
	nextline = linewidth + lineoffset;

	VIDEL_UpdateColors();

	/* Per-line Videl state: the frame's lines not latched yet follow the
	 * registers as they are now (the VBL comes after the last line) */
	{
		int first, lines, k;

		if (!Videl_RasterInterlaced() && Videl_RasterGeometry(&first, &lines))
		{
			bool busy;

			Videl_RasterSyncTo(nScanlinesPerFrame + 1, 0, &busy);
			if (vbpp == 16 && videl.hdbPixelShift)
				for (k = 0; k < vr.latched; k++)
					vr.addr[k] = (vr.addr[k] + 2 * videl.hdbPixelShift) & 0xffffff;
			ConvGen_SetLineSources(vr.addr, vr.hs, vr.latched);
		}
	}

	ConvGen_Convert(videoBase, &STRam[videoBase], videl.XSize, videl.YSize,
	                videl.save_scrBpp, nextline, hscrolloffset,
	                videl.leftBorderSize, videl.rightBorderSize,
	                videl.upperBorderSize, videl.lowerBorderSize);
	ConvGen_SetLineSources(NULL, NULL, 0);

	Screen_UnLock();
	Screen_GenConvUpdate(true);

	return true;
}


/**
 * Write to videl ST palette registers (0xff8240-0xff825e)
 *
 * Note that there's a special "strange" case when writing only to the upper byte
 * of the color reg (instead of writing 16 bits at once with .W/.L).
 * In that case, the byte written to address x is automatically written
 * to address x+1 too (but we shouldn't copy x in x+1 after masking x ; we apply the mask at the end)
 * Similarly, when writing a byte to address x+1, it's also written to address x
 * So :	move.w #0,$ff8240	-> color 0 is now $000
 *	move.b #7,$ff8240	-> color 0 is now $707 !
 *	move.b #$55,$ff8241	-> color 0 is now $555 !
 *	move.b #$71,$ff8240	-> color 0 is now $171 (bytes are first copied, then masked)
 */
static void Videl_ColorReg_WriteWord(void)
{
	uint16_t col;
	uint32_t addr = IoAccessCurrentAddress;

	videl.hostColorsSync = false;

	if (bUseHighRes || bUseVDIRes)               /* Don't store if hi-res or VDI resolution */
		return;

	/* Handle special case when writing only to the lower or
	 * upper byte of the color reg: copy written byte also
	 * to the other byte before masking the color value.
	 */
	if (nIoMemAccessSize == SIZE_BYTE)
		col = (IoMem_ReadByte(addr) << 8) + IoMem_ReadByte(addr);
	/* Usual case, writing a word or a long (2 words) */
	else
		col = IoMem_ReadWord(addr);

	col &= 0xfff;				/* Mask off to 4096 palette */

	addr &= 0xfffffffe;			/* Ensure addr is even to store the 16 bit color */

	Videl_RasterSyncOnWrite();		/* (the lines already shown keep their colours) */
	IoMem_WriteWord(addr, col);
	vr.stPal[((addr - 0xff8240) >> 1) & 15] = col;
	vr.palDirty = true;
}

/*
 * [NP] TODO : due to how .L accesses are handled in ioMem.c, we can't call directly
 * Video_ColorReg_WriteWord from ioMemTabFalcon.c, we must use an intermediate
 * function, else .L accesses will not change 2 .W color regs, but only one.
 * This should be changed in ioMem.c to do 2 separate .W accesses, as would do a real 68000
 */

void Videl_Color0_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color1_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color2_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color3_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color4_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color5_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color6_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color7_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color8_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color9_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color10_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color11_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color12_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color13_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color14_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

void Videl_Color15_WriteWord(void)
{
	Videl_ColorReg_WriteWord();
}

/**
 * display Videl registers values (for debugger info command)
 */
void Videl_Info(FILE *fp, uint32_t dummy)
{
	if (ConfigureParams.System.nMachineType != MACHINE_FALCON) {
		fprintf(fp, "Not Falcon - no Videl!\n");
		return;
	}

	fprintf(fp, "$FF8006.b : monitor type                     : %02x\n", IoMem_ReadByte(0xff8006));
	fprintf(fp, "$FF8201.b : Video Base Hi                    : %02x\n", IoMem_ReadByte(0xff8201));
	fprintf(fp, "$FF8203.b : Video Base Mi                    : %02x\n", IoMem_ReadByte(0xff8203));
	fprintf(fp, "$FF8205.b : Video Count Hi                   : %02x\n", IoMem_ReadByte(0xff8205));
	fprintf(fp, "$FF8207.b : Video Count Mi                   : %02x\n", IoMem_ReadByte(0xff8207));
	fprintf(fp, "$FF8209.b : Video Count Lo                   : %02x\n", IoMem_ReadByte(0xff8209));
	fprintf(fp, "$FF820A.b : Sync mode                        : %02x\n", IoMem_ReadByte(0xff820a));
	fprintf(fp, "$FF820D.b : Video Base Lo                    : %02x\n", IoMem_ReadByte(0xff820d));
	fprintf(fp, "$FF820E.w : offset to next line              : %04x\n", IoMem_ReadWord(0xff820e));
	fprintf(fp, "$FF8210.w : VWRAP - line width               : %04x\n", IoMem_ReadWord(0xff8210));
	fprintf(fp, "$FF8260.b : ST shift mode                    : %02x\n", IoMem_ReadByte(0xff8260));
	fprintf(fp, "$FF8264.w : Horizontal scroll register       : %04x\n", IoMem_ReadWord(0xff8264));
	fprintf(fp, "$FF8266.w : Falcon shift mode                : %04x\n", IoMem_ReadWord(0xff8266));
	fprintf(fp, "\n");
	fprintf(fp, "$FF8280.w : HHC - Horizontal Hold Counter    : %04x\n", IoMem_ReadWord(0xff8280));
	fprintf(fp, "$FF8282.w : HHT - Horizontal Hold Timer      : %04x\n", IoMem_ReadWord(0xff8282));
	fprintf(fp, "$FF8284.w : HBB - Horizontal Border Begin    : %04x\n", IoMem_ReadWord(0xff8284));
	fprintf(fp, "$FF8286.w : HBE - Horizontal Border End      : %04x\n", IoMem_ReadWord(0xff8286));
	fprintf(fp, "$FF8288.w : HDB - Horizontal Display Begin   : %04x\n", IoMem_ReadWord(0xff8288));
	fprintf(fp, "$FF828A.w : HDE - Horizontal Display End     : %04x\n", IoMem_ReadWord(0xff828a));
	fprintf(fp, "$FF828C.w : HSS - Horizontal SS              : %04x\n", IoMem_ReadWord(0xff828c));
	fprintf(fp, "$FF828E.w : HFS - Horizontal FS              : %04x\n", IoMem_ReadWord(0xff828e));
	fprintf(fp, "$FF8290.w : HEE - Horizontal EE              : %04x\n", IoMem_ReadWord(0xff8290));
	fprintf(fp, "\n");
	fprintf(fp, "$FF82A0.w : VFC - Vertical Frequency Counter : %04x\n", IoMem_ReadWord(0xff82a0));
	fprintf(fp, "$FF82A2.w : VFT - Vertical Frequency Timer   : %04x\n", IoMem_ReadWord(0xff82a2));
	fprintf(fp, "$FF82A4.w : VBB - Vertical Border Begin      : %04x\n", IoMem_ReadWord(0xff82a4));
	fprintf(fp, "$FF82A6.w : VBE - Vertical Border End        : %04x\n", IoMem_ReadWord(0xff82a6));
	fprintf(fp, "$FF82A8.w : VDB - Vertical Display Begin     : %04x\n", IoMem_ReadWord(0xff82a8));
	fprintf(fp, "$FF82AA.w : VDE - Vertical Display End       : %04x\n", IoMem_ReadWord(0xff82aa));
	fprintf(fp, "$FF82AC.w : VSS - Vertical SS                : %04x\n", IoMem_ReadWord(0xff82ac));
	fprintf(fp, "\n");
	fprintf(fp, "$FF82C0.w : VCO - Video control              : %04x\n", IoMem_ReadWord(0xff82c0));
	fprintf(fp, "$FF82C2.w : VMD - Video mode                 : %04x\n", IoMem_ReadWord(0xff82c2));
	fprintf(fp, "\n-------------------------\n");

	fprintf(fp, "Video base  : %08x\n",
		(IoMem_ReadByte(0xff8201)<<16) +
		(IoMem_ReadByte(0xff8203)<<8)  +
		 IoMem_ReadByte(0xff820d));
	fprintf(fp, "Video count : %08x\n",
		(IoMem_ReadByte(0xff8205)<<16) +
		(IoMem_ReadByte(0xff8207)<<8)  +
		 IoMem_ReadByte(0xff8209));

	fprintf(fp, "Palette type: %s\n", videl.bUseSTShifter ?
		"ST/STE compat ($FF8240)" :
		"Falcon ($FF9800)");

	fprintf(fp, "\n-------------------------\n");
	Combel_Info(fp, 0);
}
