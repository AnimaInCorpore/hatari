/*
  Hatari - fixedclock.c

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  A clock that does not depend on the host, for runs that must repeat.

  Hatari takes the time from the host in four places :
   - the NVRAM clock of the TT and the Falcon is set from localtime() when
     emulation starts, and again when the guest changes its data mode or its
     12/24 hour mode
   - the Mega ST / Mega STE clock answers every read from localtime()
   - the files of a GEMDOS drive carry the dates of the host's file system
   - the random numbers are seeded with time() when Hatari starts (the delay
     of an IKBD reply, where the floppy's index pulse is when the motor
     starts, the wakeup state of an STF)

  So two runs of one program differ by the second they start in, and not
  only in the dates they read. TOS 4.04 reads the NVRAM clock once when it
  boots, and its own clock (GEMDOS's, in steps of 2 seconds) then carries
  into the next minute in another VBL. From that VBL on the VBL interrupt
  arrives at another cycle of the program in the two runs, and every count
  the program takes against a timer can land one to the side. (The seed
  made no difference in those runs : nothing there waits for the IKBD or
  the floppy.)

  With the environment variable HATARI_FIXED_CLOCK set, none of the four uses
  the host's time. The clocks start at the given time and advance with the
  emulated time (the duration of each VBL, as the IKBD's and the NVRAM's own
  clocks do), every file of a GEMDOS drive reads as last changed at that
  start time, and the random numbers are seeded with it. Without the
  variable nothing changes.

	HATARI_FIXED_CLOCK=2026-01-01T12:00:00	start at this date and time
	HATARI_FIXED_CLOCK=2026-01-01		the same day, 00:00:00
	HATARI_FIXED_CLOCK=1			FIXEDCLOCK_DEFAULT_* below
	not set, empty, "0" or "off"		the host's clock, as before

  Any character may stand between the date and the time. The year must be
  1980 - 2079 (as for --rtc-year). The time has no time zone and no daylight
  saving.

  HATARI_RAND_SEED=n seeds the random numbers with n instead, with or without
  a fixed clock : the same clock with another seed shows how much of a result
  depends on those delays.

  The time that passed is not part of a memory snapshot : after a restore the
  fixed clock goes on from the time of the running Hatari. (The NVRAM's and
  the IKBD's clocks keep their own registers in the snapshot.)
*/

const char FixedClock_fileid[] = "Hatari fixedclock.c";

#include <time.h>

#include "main.h"
#include "configuration.h"
#include "clocks_timings.h"
#include "fixedclock.h"
#include "log.h"
#include "video.h"


#define	FIXEDCLOCK_DEFAULT_YEAR		2026		/* HATARI_FIXED_CLOCK=1 : 2026-01-01 12:00:00 */
#define	FIXEDCLOCK_DEFAULT_MONTH	1
#define	FIXEDCLOCK_DEFAULT_DAY		1
#define	FIXEDCLOCK_DEFAULT_HOUR		12

#define	FIXEDCLOCK_YEAR_MIN		1980
#define	FIXEDCLOCK_YEAR_MAX		2079


static int	FixedClock_State = -1;		/* -1 = environment not read yet, 0 = host's clock, 1 = fixed clock */
static bool	FixedClock_BadValue;		/* HATARI_FIXED_CLOCK was not understood, the default is used */
static int64_t	FixedClock_Start;		/* Start time in seconds since 1970-01-01 00:00:00 */
static int64_t	FixedClock_Micro;		/* Emulated time since Hatari started, in microseconds */

static bool	FixedClock_SeedRead;
static bool	FixedClock_SeedSet;		/* HATARI_RAND_SEED is used */
static unsigned int FixedClock_Seed;



/*-----------------------------------------------------------------------*/
/**
 * Number of days between 1970-01-01 and the given date
 * (the proleptic Gregorian calendar, month 1-12, day 1-31)
 */
static int64_t	FixedClock_DateToDays ( int year , int month , int day )
{
	int	era , yoe , doy , doe;

	if ( month <= 2 )
		year--;
	era = ( year >= 0 ? year : year - 399 ) / 400;
	yoe = year - era * 400;						/* 0 - 399 */
	doy = ( 153 * ( month > 2 ? month - 3 : month + 9 ) + 2 ) / 5 + day - 1;	/* 0 - 365, year starts in march */
	doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;			/* 0 - 146096 */

	return (int64_t)era * 146097 + doe - 719468;
}


/*-----------------------------------------------------------------------*/
/**
 * Fill a 'struct tm' from a number of seconds since 1970-01-01 00:00:00
 * (the opposite of FixedClock_DateToDays, with the time of the day)
 */
static void	FixedClock_SecondsToTm ( int64_t seconds , struct tm *pTm )
{
	static const int	DaysBeforeMonth[ 12 ] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
	int64_t	days;
	int	rem , era , doe , yoe , doy , mp;
	int	year , month , day;

	days = seconds / 86400;
	rem = (int)( seconds % 86400 );
	if ( rem < 0 )
	{
		rem += 86400;
		days--;
	}

	pTm->tm_hour = rem / 3600;
	pTm->tm_min = ( rem / 60 ) % 60;
	pTm->tm_sec = rem % 60;
	pTm->tm_wday = (int)( ( days % 7 + 11 ) % 7 );			/* 1970-01-01 was a thursday (4) */

	days += 719468;
	era = (int)( ( days >= 0 ? days : days - 146096 ) / 146097 );
	doe = (int)( days - (int64_t)era * 146097 );			/* 0 - 146096 */
	yoe = ( doe - doe / 1460 + doe / 36524 - doe / 146096 ) / 365;	/* 0 - 399 */
	doy = doe - ( 365 * yoe + yoe / 4 - yoe / 100 );		/* 0 - 365, year starts in march */
	mp = ( 5 * doy + 2 ) / 153;					/* 0 = march ... 11 = february */
	day = doy - ( 153 * mp + 2 ) / 5 + 1;
	month = mp < 10 ? mp + 3 : mp - 9;
	year = yoe + era * 400 + ( month <= 2 ? 1 : 0 );

	pTm->tm_mday = day;
	pTm->tm_mon = month - 1;
	pTm->tm_year = year - 1900;
	pTm->tm_yday = DaysBeforeMonth[ month - 1 ] + day - 1;
	if ( ( month > 2 ) && ( ( year % 4 ) == 0 ) && ( ( ( year % 100 ) != 0 ) || ( ( year % 400 ) == 0 ) ) )
		pTm->tm_yday++;
	pTm->tm_isdst = 0;
}


/*-----------------------------------------------------------------------*/
/**
 * Read HATARI_FIXED_CLOCK once
 */
static void	FixedClock_ReadEnv ( void )
{
	const char	*env = getenv ( "HATARI_FIXED_CLOCK" );
	int		year , month , day , hour = 0 , min = 0 , sec = 0;
	int		n;
	struct tm	check;

	FixedClock_State = 0;
	if ( ( env == NULL ) || ( *env == '\0' ) || ( strcmp ( env , "0" ) == 0 ) || ( strcmp ( env , "off" ) == 0 ) )
		return;

	FixedClock_State = 1;
	FixedClock_Start = FixedClock_DateToDays ( FIXEDCLOCK_DEFAULT_YEAR , FIXEDCLOCK_DEFAULT_MONTH , FIXEDCLOCK_DEFAULT_DAY ) * 86400
		+ FIXEDCLOCK_DEFAULT_HOUR * 3600;
	if ( ( strcmp ( env , "1" ) == 0 ) || ( strcmp ( env , "on" ) == 0 ) )
		return;

	n = sscanf ( env , "%d-%d-%d%*c%d:%d:%d" , &year , &month , &day , &hour , &min , &sec );
	if ( ( ( n == 3 ) || ( n == 6 ) )
	  && ( year >= FIXEDCLOCK_YEAR_MIN ) && ( year <= FIXEDCLOCK_YEAR_MAX )
	  && ( month >= 1 ) && ( month <= 12 ) && ( day >= 1 ) && ( day <= 31 )
	  && ( hour >= 0 ) && ( hour <= 23 ) && ( min >= 0 ) && ( min <= 59 ) && ( sec >= 0 ) && ( sec <= 59 ) )
	{
		/* Refuse a day the month does not have (the date would come back as another one) */
		FixedClock_SecondsToTm ( FixedClock_DateToDays ( year , month , day ) * 86400 , &check );
		if ( ( check.tm_mday == day ) && ( check.tm_mon == month - 1 ) )
		{
			FixedClock_Start = FixedClock_DateToDays ( year , month , day ) * 86400 + hour * 3600 + min * 60 + sec;
			return;
		}
	}

	FixedClock_BadValue = true;		/* Reported by FixedClock_LogInfo(), once logging is set up */
}


/*-----------------------------------------------------------------------*/
/**
 * Return true if the emulated clocks must not use the host's time
 */
bool	FixedClock_Enabled ( void )
{
	if ( FixedClock_State < 0 )
		FixedClock_ReadEnv ();

	return FixedClock_State == 1;
}


/*-----------------------------------------------------------------------*/
/**
 * Return the fixed clock's current time : the start time plus the emulated
 * time that passed. This replaces localtime ( time ( NULL ) ) and the result
 * is overwritten by the next call in the same way.
 * Only valid if FixedClock_Enabled()
 */
struct tm	*FixedClock_GetTime ( void )
{
	static struct tm	Tm;

	FixedClock_SecondsToTm ( FixedClock_Start + FixedClock_Micro / 1000000 , &Tm );
	return &Tm;
}


/*-----------------------------------------------------------------------*/
/**
 * Return the time the fixed clock started at, which is also the date of
 * every file of a GEMDOS drive : a file copied or written a moment ago has
 * the host's current time, and that must not reach the guest either.
 * Only valid if FixedClock_Enabled()
 */
struct tm	*FixedClock_GetStartTime ( void )
{
	static struct tm	Tm;

	FixedClock_SecondsToTm ( FixedClock_Start , &Tm );
	return &Tm;
}


/*-----------------------------------------------------------------------*/
/**
 * Advance the fixed clock by one VBL, as IKBD_UpdateClockOnVBL() and
 * NvRam_Clock_Update() do for their clocks
 */
void	FixedClock_UpdateOnVBL ( void )
{
	if ( FixedClock_State != 1 )
		return;

	FixedClock_Micro += ClocksTimings_GetVBLDuration_micro ( ConfigureParams.System.nMachineType , nScreenRefreshRate );
}


/*-----------------------------------------------------------------------*/
/**
 * Return the seed for Hatari_srand() : HATARI_RAND_SEED if it is a number,
 * else the fixed clock's start time, else the host's time
 */
unsigned int	FixedClock_GetRandSeed ( void )
{
	const char	*env;
	char		*end;
	unsigned long	val;

	if ( !FixedClock_SeedRead )
	{
		FixedClock_SeedRead = true;
		env = getenv ( "HATARI_RAND_SEED" );
		if ( ( env != NULL ) && ( *env != '\0' ) )
		{
			val = strtoul ( env , &end , 0 );
			if ( *end == '\0' )
			{
				FixedClock_SeedSet = true;
				FixedClock_Seed = (unsigned int)val;
			}
		}
	}

	if ( FixedClock_SeedSet )
		return FixedClock_Seed;
	if ( FixedClock_Enabled () )
		return (unsigned int)FixedClock_Start;
	return time ( NULL );
}


/*-----------------------------------------------------------------------*/
/**
 * Say in the log what the run's clock and random numbers are made of, so
 * that a log shows whether the variables reached this Hatari
 */
void	FixedClock_LogInfo ( void )
{
	struct tm	*pTm;
	unsigned int	seed = FixedClock_GetRandSeed ();

	if ( FixedClock_Enabled () )
	{
		pTm = FixedClock_GetStartTime ();
		if ( FixedClock_BadValue )
			Log_Printf ( LOG_WARN , "HATARI_FIXED_CLOCK='%s' is not a date (YYYY-MM-DD[THH:MM:SS], year %d-%d), using the default\n" ,
				getenv ( "HATARI_FIXED_CLOCK" ) , FIXEDCLOCK_YEAR_MIN , FIXEDCLOCK_YEAR_MAX );
		Log_Printf ( LOG_INFO , "HATARI_FIXED_CLOCK: clocks start at %04d-%02d-%02d %02d:%02d:%02d, random seed %u\n" ,
			pTm->tm_year + 1900 , pTm->tm_mon + 1 , pTm->tm_mday , pTm->tm_hour , pTm->tm_min , pTm->tm_sec , seed );
	}
	else if ( FixedClock_SeedSet )
		Log_Printf ( LOG_INFO , "HATARI_RAND_SEED: random seed %u, the clocks are the host's\n" , seed );
}
