/* ================================================================== */
/*  SelfTest.h — on-target self-tests                                 */
/*                                                                    */
/*  Flash tests (sota/fwup) only touch the last 16 KB sector of the   */
/*  inactive bank, and only if that sector reads blank.  Swap is a    */
/*  DFlash metadata round-trip.  Production and bench builds behave   */
/*  the same; there is no SELFTEST_ALLOW_DESTRUCTIVE flag.            */
/* ================================================================== */
#ifndef SELFTEST_H
#define SELFTEST_H


#include "Ifx_Types.h"
#include "Ipc.h"        
#include "DFlash.h"
#include "PFlash.h"
#include "Tlf35585.h"
#include "Uart_Debug.h"
#include "Ipc.h"
#include "NvLog.h"
#include "PowerManager.h"
#include "Stm_Timer.h"
#include "BootValid.h"


void prv_PaceLoop(uint32 loopStartMs);

void prv_ForwardTlfEvents(void);

void prv_ForwardVoltageFaults(void);

void prv_ForwardVoltageWarnings(void);

void prv_CommitSotaOnce(void);

boolean prv_WaitForCores(uint32 timeoutMs);

uint32 SelfTest_RunAll(void);

/** Returned instead of 0 when a test is skipped (not a pass, not a fail). */
#define SELFTEST_SKIP           0xFFFFFFFFu

/** Individual tests — return 0 on pass, SELFTEST_SKIP if skipped, else fail count. */
uint32 SelfTest_Crc(void);
uint32 SelfTest_Sota(void);
uint32 SelfTest_Swap(void);
uint32 SelfTest_Fusa(void);
uint32 SelfTest_Pm(void);
uint32 SelfTest_UsbPd(void);
uint32 SelfTest_FwUpdate(void);
uint32 SelfTest_UsbPdCfg(void);
uint32 SelfTest_UsbPdHpd(void);
uint32 SelfTest_UsbPdTopology(void); 
uint32 SelfTest_UsbPdEdgeCases(void);
uint32 SelfTest_UsbPdLive(void);
uint32 SelfTest_UsbPdHandoff(void);
uint32 SelfTest_NvLogStress(void);

/** Cross-reboot NvLog check, step 1: write markers (and seal unless
 *  seal == FALSE), then the operator resets the AURIX. */
uint32 SelfTest_NvLogArm(boolean seal);

/** Step 2, after the reset: the previous slot must hold the markers and
 *  end CLEAN (sealed) or UNCLEAN (crash case), as armed. */
uint32 SelfTest_NvLogVerify(void);

/** Phase-2 in-slot ring: write more records than a slot holds and check
 *  the boot head is kept, the ring recycles, and reads stay in order. */
uint32 SelfTest_NvLogRing(void);

/** CLI dispatch — called from DebugCli when user types "selftest ..." */
void SelfTest_CliDispatch(const char *args);

/* Write/read/erase cycle on the SOTA metadata sector in DFlash.
 * Call after NvLog_Init(). Prints [DFLASH] PASSED/FAILED. */
void SelfTest_DFlash(void);

/* Erase/write/verify one page in the inactive PFlash bank.
 * Call after PFlash_Init() + POST. Prints [PFLASH] PASSED/FAIL. */
void SelfTest_PFlash(void);


#endif /* SELFTEST_H */