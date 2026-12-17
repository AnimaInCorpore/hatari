/*
  Hatari - fixedclock.h

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.
*/

#ifndef HATARI_FIXEDCLOCK_H
#define HATARI_FIXEDCLOCK_H

#include <stdbool.h>
#include <time.h>

extern bool		FixedClock_Enabled ( void );
extern struct tm	*FixedClock_GetTime ( void );
extern struct tm	*FixedClock_GetStartTime ( void );
extern void		FixedClock_UpdateOnVBL ( void );
extern unsigned int	FixedClock_GetRandSeed ( void );
extern void		FixedClock_LogInfo ( void );

#endif
