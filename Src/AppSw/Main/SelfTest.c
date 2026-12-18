/* ================================================================== */
/*  SelfTest.c — on-target self-tests                                 */
/*                                                                    */
/*  Flash tests (sota/fwup) only touch the last 16 KB of the inactive */
/*  bank, and only if that sector is already blank.  Left erased.     */
/*  Swap is a DFlash metadata round-trip.  Same on every build.       */
/* ================================================================== */
#include "SelfTest.h"
#include "Crc32.h"
#include "DFlash.h"
#include "PFlash.h"
#include "BootValid.h"
#include "Swap.h"
#include "NvLog.h"
#include "FusaSpi.h"
#include "Bist.h"
#include "PowerManager.h"
#include "Tlf35585.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include <string.h>
#include "UsbPd_ApuProxy.h"
#include "UsbPd_Hpi.h"
#include "UsbPd_Manager.h"
#include "UsbPd_Hpd.h"
#include "UsbPd_Handoff.h"
#include "UsbPd_Cfg.h"
#include "Platform_Cfg.h"


static const char *prv_Result(uint32 err)
{
    return (err == 0u) ? "PASS" : "FAIL";
}
 
static boolean prv_StrEq(const char *a, const char *b)
{
    while (*a && *b) { if (*a != *b) return FALSE; a++; b++; }
    return (*a == *b);
}
 
static const char *prv_SkipSpaces(const char *s)
{
    while (*s == ' ') s++;
    return s;
}

/* ------------------------------------------------------------------ */
/*  TLF keep-alive that respects WDT ownership                        */
/* ------------------------------------------------------------------ */
static void prv_ServiceWdtIfOwner(void)
{
    if (g_wdtOwner == 0u)
    {
        Tlf35585_ServiceWdt();
    }
}

/* ------------------------------------------------------------------ */
/*  Last 16 KB of the inactive bank — the only PFlash test window.    */
/*                                                                    */
/*  A valid image never occupies that tail, so a blank sector can be  */
/*  erased without touching the rollback copy.  Returns 0 to skip.    */
/* ------------------------------------------------------------------ */
static uint32 prv_BankSize(uint32 base)
{
    if (base == PFLASH_BANK_A_BASE) { return PFLASH_BANK_A_SIZE; }
    if (base == PFLASH_BANK_B_BASE) { return PFLASH_BANK_B_SIZE; }
    return 0u;
}

static uint32 prv_InactiveTailOrSkip(const char *tag)
{
    DFlash_SotaMeta_t meta;
    uint32 base;
    uint32 size;
    uint32 tail;
    uint32 logAddr;

    base = Swap_GetInactiveBase();
    size = prv_BankSize(base);
    if ((base == 0u) || (size < PFLASH_SECTOR_SIZE))
    {
        Debug_Printf("[TEST:%s] SKIP: active bank unknown (ADDRCFG) - "
                     "not erasing\r\n", tag);
        return 0u;
    }

    if ((DFlash_ReadSotaMeta(&meta) == DFLASH_OK) &&
        (meta.magic == DFLASH_SOTA_MAGIC) && (meta.pendingUpdate != 0u))
    {
        Debug_Printf("[TEST:%s] SKIP: an update is pending - not erasing\r\n",
                     tag);
        return 0u;
    }

    tail = (base + size) - PFLASH_SECTOR_SIZE;
    logAddr = Swap_InactivePhysToLogical(tail);
    if (logAddr == 0u)
    {
        Debug_Printf("[TEST:%s] SKIP: logical map unknown\r\n", tag);
        return 0u;
    }

    if (!PFlash_IsSectorErased(tail))
    {
        Debug_Printf("[TEST:%s] SKIP: last sector 0x%08X is not blank - "
                     "not erasing a live image tail\r\n",
                     tag, (unsigned)tail);
        return 0u;
    }

    Debug_Printf("[TEST:%s] Using blank tail sector 0x%08X\r\n",
                 tag, (unsigned)tail);
    return tail;
}

/* ------------------------------------------------------------------ */
/*  DFlash: SOTA metadata write / read-back / erase cycle             */
/* ------------------------------------------------------------------ */
void SelfTest_DFlash(void)
{
    DFlash_SotaMeta_t writeData;
    DFlash_SotaMeta_t readBack;
    DFlash_Status_t   status;
    uint32            errors = 0u;

    writeData.magic         = DFLASH_SOTA_MAGIC;
    writeData.pendingUpdate = 1u;
    writeData.bootCounter   = 42u;
    writeData.reserved0     = 0u;
    writeData.imageCrc      = 0xDEADBEEFu;
    writeData.activeBank    = SWAP_BANK_A;
    writeData.reserved1     = 0u;
    writeData.reserved2     = 0u;

    status = DFlash_WriteSotaMeta(&writeData);
    if (status != DFLASH_OK) errors++;

    status = DFlash_ReadSotaMeta(&readBack);
    if (status != DFLASH_OK)                    errors++;
    if (readBack.magic != DFLASH_SOTA_MAGIC)    errors++;
    if (readBack.pendingUpdate != 1u)           errors++;
    if (readBack.bootCounter != 42u)            errors++;
    if (readBack.imageCrc != 0xDEADBEEFu)       errors++;
    if (readBack.activeBank != SWAP_BANK_A)           errors++;

    DFlash_EraseSectors(DFLASH_SOTA_ADDR, 1u);
    DFlash_ReadSotaMeta(&readBack);
    if (readBack.magic != 0u)       errors++;
    if (readBack.bootCounter != 0u) errors++;

    /* Leave clean metadata behind */
    writeData.pendingUpdate = 0u;
    writeData.bootCounter   = 0u;
    writeData.imageCrc      = 0u;
    DFlash_WriteSotaMeta(&writeData);

    Debug_Printf("[DFLASH] %s (%u errors)\r\n",
                 (errors == 0u) ? "PASSED" : "FAILED", (unsigned)errors);
}

/* ------------------------------------------------------------------ */
/*  PFlash: erase / write / verify one page in the inactive bank      */
/* ------------------------------------------------------------------ */
void SelfTest_PFlash(void)
{
    uint8  testBuf[PFLASH_PAGE_SIZE] __attribute__((aligned(4)));
    uint32 i;
    PFlash_Status_t s;

    for (i = 0u; i < PFLASH_PAGE_SIZE; i++)
    {
        testBuf[i] = (uint8)(i & 0xFFu);
    }

    uint32 tail = prv_InactiveTailOrSkip("PFLASH");
    if (tail == 0u)
    {
        return;
    }

    s = PFlash_EraseSector(tail);
    if (s != PFLASH_OK)
    {
        Debug_Printf("[PFLASH] FAIL: erase (%u)\r\n", (unsigned)s);
        return;
    }
    prv_ServiceWdtIfOwner();

    s = PFlash_WritePage256(tail, testBuf);
    if (s != PFLASH_OK)
    {
        Debug_Printf("[PFLASH] FAIL: write (%u)\r\n", (unsigned)s);
        (void)PFlash_EraseSector(tail);
        return;
    }

    {
        uint32 logAddr = Swap_InactivePhysToLogical(tail);
        if (logAddr == 0u)
        {
            Debug_Print("[PFLASH] SKIP: logical map unknown, not verifying\r\n");
            (void)PFlash_EraseSector(tail);
            return;
        }
        s = PFlash_VerifyPage256(logAddr, testBuf);
    }
    if (s != PFLASH_OK)
    {
        Debug_Printf("[PFLASH] FAIL: verify (%u)\r\n", (unsigned)s);
        (void)PFlash_EraseSector(tail);
        return;
    }

    /* Leave the tail erased so a valid image still has a blank last sector. */
    s = PFlash_EraseSector(tail);
    Debug_Printf("[PFLASH] %s\r\n", (s == PFLASH_OK) ? "PASSED" : "FAILED");
    prv_ServiceWdtIfOwner();
}




/* ================================================================== */
/*  Local helpers — Phase 3 (core release / WDT handover)             */
/* ================================================================== */

/* Wait for CPU1/CPU2/CPU3 ready flags, servicing the TLF WDT while CPU0
 * still owns it and draining core log rings so init output appears
 * live. Returns TRUE if all three came up within timeoutMs. */
boolean prv_WaitForCores(uint32 timeoutMs)
{
    uint32 waitStart = Stm_GetTimeMs();

    while (!g_ipcShared.cpu1Ready || !g_ipcShared.cpu2Ready || !g_ipcShared.cpu3Ready)
    {
        if (g_wdtOwner == 0u)
        {
            Tlf35585_ServiceWdt();
        }
        Debug_DrainRings();

        if ((Stm_GetTimeMs() - waitStart) > timeoutMs)
        {
            Debug_Print("[SYS] ERROR: core init timeout\r\n");
            if (!g_ipcShared.cpu1Ready)
            {
                Debug_Print("[SYS]   CPU1 (PMC) not ready\r\n");
            }
            if (!g_ipcShared.cpu2Ready)
            {
                Debug_Print("[SYS]   CPU2 not ready\r\n");
            }
            if (!g_ipcShared.cpu3Ready)
            {
                Debug_Print("[SYS]   CPU3 (USB-PD) not ready\r\n");
            }
            return FALSE;
        }
    }
    return TRUE;
}


/* ================================================================== */
/*  Local helpers — main loop                                         */
/* ================================================================== */

/* One-shot SOTA commit once the PMC reports the platform is ON. */
#define COMMIT_RETRY_MS     5000u

void prv_CommitSotaOnce(void)
{
    static boolean s_committed     = FALSE;
    static boolean s_blockLogged   = FALSE;
    static uint32  s_blockedResult = 0u;
    static uint32  s_lastTryMs     = 0u;
    Bist_Stats_t   bist;
    uint32         now;

    if (s_committed || (g_ipcShared.pmc.pmState != (uint32)PM_STATE_ON))
    {
        return;
    }

    /* While the running image is an update on trial, commit only after the
     * power-on CRC check passed.  A failed check, a skipped check (e.g. the
     * revert could not arm the swap) or one that has not run all leave the
     * update pending, so the boot counter runs out and rolls back.  Boots with
     * no pending update keep the normal no-op path. */
    Bist_GetStats(&bist);
    if ((bist.postResult != BIST_OK) && BootValid_IsUpdatePending())
    {
        if (!s_blockLogged || (s_blockedResult != (uint32)bist.postResult))
        {
            s_blockLogged    = TRUE;
            s_blockedResult  = (uint32)bist.postResult;
            Debug_Printf("[BOOT] update pending, POST result %u - not committing\r\n",
                         (unsigned)bist.postResult);
        }
        return;
    }

    now = Stm_GetTimeMs();
    if ((s_lastTryMs != 0u) && ((now - s_lastTryMs) < COMMIT_RETRY_MS))
    {
        return;
    }
    s_lastTryMs = now | 1u;     /* never 0: 0 means "not tried yet" */

    /* Mark done only when the commit succeeded; otherwise retry. */
    if (BootValid_CommitUpdate() == BOOTVALID_OK)
    {
        s_committed = TRUE;
    }
    else
    {
        Debug_Print("[BOOT] commit failed - will retry\r\n");
    }
}

/* NV-log voltage faults published by CPU2, rate-limited: log on
 * change, or re-log the same persisting fault at most every 10 s. */
void prv_ForwardVoltageFaults(void)
{
    static uint32 s_lastLoggedSeq = 0u;
    uint32 seq = g_ipcShared.fusa.faultSeq;

    if (seq != s_lastLoggedSeq)
    {
        uint32 code = g_ipcShared.fusa.faultCode;

        s_lastLoggedSeq = seq;              /* consume ALWAYS, even when skipping */

        if (code >= (uint32)IPC_FAULT_PMIC) /* TLF-origin: already logged via
                                             * the tlfEvtSeq pipe — skip here */
            return;

        {
            uint32 nvData[4] = { code,
                                 g_ipcShared.fusa.faultChannel,
                                 g_ipcShared.fusa.faultMv,
                                 seq };
            NvLog_Write(NVLOG_EVT_FAULT_VOLTAGE, NVLOG_SRC_VOLTAGE,
                        NVLOG_SEV_ERROR, nvData);
        }
    }
}

void prv_ForwardVoltageWarnings(void)
{
    static uint32 s_lastWarnSeq = 0u;
    uint32 seq = g_ipcShared.fusa.warnSeq;

    if (seq != s_lastWarnSeq)
    {
        NvLog_WriteU32(NVLOG_EVT_FAULT_VOLTAGE, NVLOG_SRC_VOLTAGE,
                       NVLOG_SEV_WARNING,
                       (g_ipcShared.fusa.warnChannel << 16u) |
                       (g_ipcShared.fusa.warnMv & 0xFFFFu));
        s_lastWarnSeq = seq;
    }
}

/* Print + NV-log TLF events published by CPU0 after the UART handoff
 * (seq/data in IPC).  One print and one NV entry per new event; CPU0
 * must not touch NvLog once CPU2 owns it (see Tlf35585_LogEvent). */
void prv_ForwardTlfEvents(void)
{
    static uint32 s_lastTlfEvtSeq = 0u;

    uint32 seq = g_ipcShared.fusa.tlfEvtSeq;

    if (seq != s_lastTlfEvtSeq)
    {
        uint32 pmicData[4] = { g_ipcShared.fusa.tlfEvtData[0],   /* SYSSF   */
                               g_ipcShared.fusa.tlfEvtData[1],   /* MONSF1  */
                               g_ipcShared.fusa.tlfEvtData[2],   /* MONSF2  */
                               g_ipcShared.fusa.tlfEvtData[3] }; /* DEVSTAT */

        Debug_Printf("[TLF] EVT seq=%u SYSSF=0x%02X M1=0x%02X M2=0x%02X DEV=0x%02X\r\n",
                     (unsigned)seq,
                     (unsigned)pmicData[0], (unsigned)pmicData[1],
                     (unsigned)pmicData[2], (unsigned)pmicData[3]);

        NvLog_Write(NVLOG_EVT_PMIC_FAULT, NVLOG_SRC_PMIC,
                    NVLOG_SEV_ERROR, pmicData);
        s_lastTlfEvtSeq = seq;
    }
}

/* CPU0 loop pacing. FuSa runs every pass (5 ms). Firmware-management
 * work is called once per 10 passes by the caller, so it stays ~50 ms. */
void prv_PaceLoop(uint32 loopStartMs)
{
    static uint32 s_lastOverrunLogMs = 0u;

    uint32 elapsedMs = Stm_GetTimeMs() - loopStartMs;

    if (elapsedMs < MAIN_LOOP_PERIOD_MS)
    {
        Stm_DelayMs(MAIN_LOOP_PERIOD_MS - elapsedMs);
    }
    else
    {
        uint32 nowMs = Stm_GetTimeMs();
        if ((nowMs - s_lastOverrunLogMs) >= MAIN_LOOP_OVERRUN_LOG_INTERVAL_MS)
        {
            s_lastOverrunLogMs = nowMs;
            Debug_Printf("[CPU0] loop overrun: %ums\r\n", (unsigned)elapsedMs);
        }
    }
}


 
/* ================================================================== */
/*  TEST: CRC-32 known test vector                                    */
/* ================================================================== */
 
uint32 SelfTest_Crc(void)
{
    /* IEEE 802.3 check value: CRC32("123456789") = 0xCBF43926 */
    const uint8 testVec[] = "123456789";
    uint32 expected = 0xCBF43926u;
    uint32 computed;
    uint32 err = 0u;
 
    Debug_Print("[TEST:CRC] Computing CRC32(\"123456789\")...\r\n");
 
    computed = Crc32_Calc(testVec, 9u);
 
    Debug_Printf("[TEST:CRC] Computed=0x%08X Expected=0x%08X\r\n",
                 (unsigned)computed, (unsigned)expected);
 
    if (computed != expected)
    {
        Debug_Print("[TEST:CRC] FAIL: mismatch\r\n");
        err = 1u;
    }
 
    /* Incremental test: same result via Init/Update/Final */
    {
        uint32 crc = Crc32_Init();
        crc = Crc32_Update(crc, testVec, 4u);      /* "1234" */
        crc = Crc32_Update(crc, &testVec[4], 5u);  /* "56789" */
        uint32 incr = Crc32_Final(crc);
 
        Debug_Printf("[TEST:CRC] Incremental=0x%08X\r\n", (unsigned)incr);
        if (incr != expected)
        {
            Debug_Print("[TEST:CRC] FAIL: incremental mismatch\r\n");
            err = 1u;
        }
    }
 
    Debug_Printf("[TEST:CRC] %s\r\n", prv_Result(err));
    return err;
}
 
/* ================================================================== */
/*  TEST: SOTA flash path — erase / program / CRC on the blank tail   */
/* ================================================================== */
 
uint32 SelfTest_Sota(void)
{
    uint32 tail;
    uint32 logAddr;
    uint32 i;
    uint32 crcFlash;
    uint32 crcExpect;
    uint8  testBuf[PFLASH_BURST_SIZE] __attribute__((aligned(4)));
    PFlash_Status_t ps;

    Debug_Print("[TEST:SOTA] Erase/program/CRC on last 16 KB of inactive bank...\r\n");

    tail = prv_InactiveTailOrSkip("SOTA");
    if (tail == 0u) { return SELFTEST_SKIP; }

    logAddr = Swap_InactivePhysToLogical(tail);
    if (logAddr == 0u)
    {
        Debug_Print("[TEST:SOTA] SKIP: logical map unknown\r\n");
        return SELFTEST_SKIP;
    }

    Debug_Print("[TEST:SOTA] Erasing tail sector...\r\n");
    ps = PFlash_EraseSector(tail);
    if (ps != PFLASH_OK)
    {
        Debug_Printf("[TEST:SOTA] FAIL: erase %u\r\n", (unsigned)ps);
        return 1u;
    }
    prv_ServiceWdtIfOwner();

    for (i = 0u; i < PFLASH_BURST_SIZE; i++)
    {
        testBuf[i] = (uint8)(i & 0xFFu);
    }

    ps = PFlash_WritePage256(tail, testBuf);
    if (ps != PFLASH_OK)
    {
        Debug_Printf("[TEST:SOTA] FAIL: write %u\r\n", (unsigned)ps);
        (void)PFlash_EraseSector(tail);
        return 1u;
    }
    prv_ServiceWdtIfOwner();

    crcExpect = Crc32_Calc(testBuf, PFLASH_BURST_SIZE);
    crcFlash  = Crc32_Calc((const uint8 *)logAddr, PFLASH_BURST_SIZE);
    Debug_Printf("[TEST:SOTA] CRC flash=0x%08X expect=0x%08X (phys 0x%08X)\r\n",
                 (unsigned)crcFlash, (unsigned)crcExpect, (unsigned)tail);
    if (crcFlash != crcExpect)
    {
        Debug_Print("[TEST:SOTA] FAIL: CRC mismatch\r\n");
        (void)PFlash_EraseSector(tail);
        return 1u;
    }

    ps = PFlash_EraseSector(tail);
    if ((ps != PFLASH_OK) || !PFlash_IsSectorErased(tail))
    {
        Debug_Print("[TEST:SOTA] FAIL: tail not left erased\r\n");
        return 1u;
    }

    Debug_Print("[TEST:SOTA] PASS\r\n");
    return 0u;
}
 
/* ================================================================== */
/*  TEST: Swap bank reporting                                         */
/* ================================================================== */
 
uint32 SelfTest_Swap(void)
{
    DFlash_SotaMeta_t meta;
    DFlash_SotaMeta_t savedMeta;
    DFlash_Status_t ds;
    uint32 err = 0u;
 
    Debug_Print("[TEST:SWAP] Testing bank ID reporting...\r\n");
 
    /* Report the live swap map (no PFlash erase here — DFlash metadata
     * round-trip only).  The active/inactive pair proves the A/B helpers
     * the destructive tests rely on are sane before anything is erased. */
    {
        uint8  activeBank = Swap_GetActiveBank();
        uint32 inactive   = Swap_GetInactiveBase();
        Debug_Printf("[TEST:SWAP] Active bank=0x%02X, inactive base=0x%08X\r\n",
                     (unsigned)activeBank, (unsigned)inactive);
        if ((activeBank == 0u) || (inactive == 0u))
        {
            Debug_Print("[TEST:SWAP] SKIP: swap map unknown (ADDRCFG)\r\n");
            return SELFTEST_SKIP;
        }
    }

    /* Do not rewrite SOTA metadata while an OTA is pending. */
    {
        DFlash_SotaMeta_t pending;
        if ((DFlash_ReadSotaMeta(&pending) == DFLASH_OK) &&
            (pending.magic == DFLASH_SOTA_MAGIC) &&
            (pending.pendingUpdate != 0u))
        {
            Debug_Print("[TEST:SWAP] SKIP: an update is pending - not rewriting metadata\r\n");
            return SELFTEST_SKIP;
        }
    }

    /* Save current metadata */
    ds = DFlash_ReadSotaMeta(&savedMeta);
 
    /* Test bank 0x55 */
    memset(&meta, 0, sizeof(meta));
    meta.magic      = DFLASH_SOTA_MAGIC;
    meta.activeBank = SWAP_BANK_A;
    DFlash_WriteSotaMeta(&meta);
    Tlf35585_ServiceWdt();
 
    DFlash_ReadSotaMeta(&meta);
    Debug_Printf("[TEST:SWAP] Wrote BANK_A(0x%02X), read back 0x%02X\r\n",
                (unsigned)SWAP_BANK_A, (unsigned)meta.activeBank);
    if (meta.activeBank != SWAP_BANK_A) { err++; Debug_Print("[TEST:SWAP] FAIL: bank 0x55\r\n"); }
 
    /* Test bank 0xAA */
    meta.activeBank = SWAP_BANK_B;
    DFlash_WriteSotaMeta(&meta);
    Tlf35585_ServiceWdt();
 
    DFlash_ReadSotaMeta(&meta);
    Debug_Printf("[TEST:SWAP] Wrote 0xAA, read back 0x%02X\r\n",
                 (unsigned)meta.activeBank);
    if (meta.activeBank != SWAP_BANK_B) { err++; Debug_Print("[TEST:SWAP] FAIL: bank 0xAA\r\n"); }
 
    /* Restore original */
    if (ds == DFLASH_OK)
        DFlash_WriteSotaMeta(&savedMeta);
    else
    {
        memset(&meta, 0, sizeof(meta));
        meta.magic      = DFLASH_SOTA_MAGIC;
        meta.activeBank = SWAP_BANK_A;
        DFlash_WriteSotaMeta(&meta);
    }
 
    Debug_Printf("[TEST:SWAP] %s\r\n", prv_Result(err));
    return err;
}
 
/* ================================================================== */
/*  TEST: FUSA_SPI register map                                       */
/* ================================================================== */
 
uint32 SelfTest_Fusa(void)
{
    const uint32 *regMap;
    uint32 err = 0u;
 
    Debug_Print("[TEST:FUSA] Verifying register map...\r\n");
 
    /* Force an update */
    FusaSpi_Update();
 
    regMap = FusaSpi_GetRegMap();
    if (regMap == NULL_PTR)
    {
        Debug_Print("[TEST:FUSA] FAIL: GetRegMap returned NULL\r\n");
        return 1u;
    }
 
    /* Check identity registers */
    if (regMap[FUSA_REG_MAGIC] != FUSA_MAGIC)
    {
        Debug_Printf("[TEST:FUSA] FAIL: MAGIC=0x%08X (expect 0x%08X)\r\n",
                     (unsigned)regMap[FUSA_REG_MAGIC], (unsigned)FUSA_MAGIC);
        err++;
    }
    else
    {
        Debug_Print("[TEST:FUSA] MAGIC OK\r\n");
    }
 
    if (regMap[FUSA_REG_MAP_VERSION] != FUSA_MAP_VERSION_PACKED)
    {
        Debug_Printf("[TEST:FUSA] FAIL: VERSION=0x%08X\r\n",
                     (unsigned)regMap[FUSA_REG_MAP_VERSION]);
        err++;
    }
    else
    {
        Debug_Print("[TEST:FUSA] VERSION OK\r\n");
    }
 
    if (regMap[FUSA_REG_FW_VERSION] != FUSA_FW_VERSION)
    {
        Debug_Printf("[TEST:FUSA] FAIL: FW_VER=0x%08X\r\n",
                     (unsigned)regMap[FUSA_REG_FW_VERSION]);
        err++;
    }
    else
    {
        Debug_Print("[TEST:FUSA] FW_VERSION OK\r\n");
    }
 
    /* Build config should have at least TLF + SOTA enabled */
    uint32 buildCfg = regMap[FUSA_REG_BUILD_CONFIG];
    Debug_Printf("[TEST:FUSA] BUILD_CONFIG=0x%08X\r\n", (unsigned)buildCfg);
    if (!(buildCfg & FUSA_CFG_TLF_ENABLED))
    {
        Debug_Print("[TEST:FUSA] FAIL: TLF_ENABLED not set\r\n");
        err++;
    }
    if (!(buildCfg & FUSA_CFG_SOTA))
    {
        Debug_Print("[TEST:FUSA] FAIL: SOTA not set\r\n");
        err++;
    }
 
    /* Uptime should be nonzero */
    if (regMap[FUSA_REG_UPTIME_S] == 0u)
    {
        Debug_Print("[TEST:FUSA] WARN: UPTIME_S=0 (boot just started?)\r\n");
    }
    else
    {
        Debug_Printf("[TEST:FUSA] UPTIME=%u s OK\r\n",
                     (unsigned)regMap[FUSA_REG_UPTIME_S]);
    }
 
    /* PM state should be a valid enum value */
    uint32 pmState = regMap[FUSA_REG_POWER_STATE];
    if (pmState > 15u)
    {
        Debug_Printf("[TEST:FUSA] FAIL: PM_STATE=%u out of range\r\n",
                     (unsigned)pmState);
        err++;
    }
    else
    {
        Debug_Printf("[TEST:FUSA] PM_STATE=%u OK\r\n", (unsigned)pmState);
    }
 
    /* Full dump */
    FusaSpi_DumpRegMap();
 
    Debug_Printf("[TEST:FUSA] %s\r\n", prv_Result(err));
    return err;
}
 
/* ================================================================== */
/*  TEST: PowerManager state transitions                              */
/* ================================================================== */
 
uint32 SelfTest_Pm(void)
{
    uint32 err = 0u;
    PM_State_t state;
 
    Debug_Print("[TEST:PM] Testing state transitions...\r\n");
 
    /* Should start in OFF */
    state = PowerManager_GetState();
    Debug_Printf("[TEST:PM] Initial state: %u\r\n", (unsigned)state);
    if (state != PM_STATE_OFF)
    {
        Debug_Print("[TEST:PM] SKIP: not in OFF — cannot run transition test safely\r\n");
        return SELFTEST_SKIP;  /* CR-1289305: skipped, not a pass */
    }
 
    /* Request power on — will fail at PG timeout since no APU */
    Debug_Print("[TEST:PM] Requesting poweron (expect PG timeout)...\r\n");
    PowerManager_RequestPowerOn();
 
    /* Run the PM loop a few times to let it attempt sequencing */
    {
        uint32 i;
        for (i = 0u; i < 200u; i++)
        {
            PowerManager_Run();
            Tlf35585_ServiceWdt();
            Stm_DelayMs(10u);
 
            state = PowerManager_GetState();
            if (state == PM_STATE_FAULT)
            {
                Debug_Printf("[TEST:PM] Reached FAULT at iteration %u — expected\r\n",
                             (unsigned)i);
                break;
            }
            if (state == PM_STATE_ON)
            {
                Debug_Print("[TEST:PM] Reached ON — unexpected on eval board!\r\n");
                break;
            }
        }
    }
 
    /* Verify we're in FAULT state */
    state = PowerManager_GetState();
    if (state == PM_STATE_FAULT)
    {
        Debug_Print("[TEST:PM] FAULT state confirmed\r\n");
 
        /* Check NvLog for the fault event */
        Debug_Print("[TEST:PM] Checking NvLog for fault event...\r\n");
        NvLog_DumpRecent(NVLOG_SLOT_ACTIVE, 3u);
 
        /* Clear the fault */
        Debug_Print("[TEST:PM] Clearing fault...\r\n");
        PowerManager_ClearFault();
        Stm_DelayMs(10u);
        PowerManager_Run();
 
        state = PowerManager_GetState();
        if (state == PM_STATE_OFF)
        {
            Debug_Print("[TEST:PM] Returned to OFF after clearfault — OK\r\n");
        }
        else
        {
            Debug_Printf("[TEST:PM] FAIL: state=%u after clearfault (expect OFF)\r\n",
                         (unsigned)state);
            err++;
        }
    }
    else
    {
        Debug_Printf("[TEST:PM] SKIP: state=%u — PG timeout didn't fire in 2s (inconclusive)\r\n",
                     (unsigned)state);
        return SELFTEST_SKIP;  /* CR-1289305: inconclusive, not a pass */
    }

    Debug_Printf("[TEST:PM] %s\r\n", prv_Result(err));
    return err;
}

#define NVLOG_TEST_COUNT        50u
#define NVLOG_TEST_TAG          0x4E565453u     /* "NVTS" in data[2] */
#define NVLOG_ARM_COUNT         8u
#define NVLOG_ARM_TAG           0x4E564152u     /* "NVAR" in data[1] */

/* Count MARKER records in a slot carrying (tagWord at tagIdx == tag) and
 * (data[keyIdx] == key), and check they appear with data[0] = 0,1,2,... */
static uint32 prv_NvCountMarkers(uint8 slot, uint32 tagIdx, uint32 tag,
                                 uint32 keyIdx, uint32 key, boolean *pInOrder)
{
    NvLog_SlotScan_t scan;
    NvLog_Event_t evt;
    uint32 n;
    uint32 found = 0u;

    *pInOrder = TRUE;
    (void)NvLog_ScanSlot(slot, &scan);
    for (n = 0u; n < scan.used; n++)
    {
        if ((NvLog_ReadRecord(slot, n, &evt) == NVLOG_REC_VALID) &&
            (evt.eventType == NVLOG_EVT_MARKER) &&
            (evt.data[tagIdx] == tag) && (evt.data[keyIdx] == key))
        {
            if (evt.data[0] != found) { *pInOrder = FALSE; }
            found++;
        }
    }
    return found;
}

/* Markers present, in order, and the slot's last valid record is SEALED. */
static uint32 prv_NvCheckSealedSlot(uint8 slot, uint32 token, const char *when)
{
    uint32 err = 0u;
    boolean inOrder;
    NvLog_SlotScan_t scan;
    NvLog_SlotHeader_t hdr;
    uint32 found = prv_NvCountMarkers(slot, 2u, NVLOG_TEST_TAG, 1u, token, &inOrder);

    (void)NvLog_ScanSlot(slot, &scan);
    (void)NvLog_ReadSlotHeader(slot, &hdr);

    Debug_Printf("[TEST:NVLOG] %s: slot %u markers=%u/%u%s last=0x%02X "
                 "valid=%u corrupt=%u hdr seal=%08X count=%u\r\n",
                 when, (unsigned)slot, (unsigned)found, (unsigned)NVLOG_TEST_COUNT,
                 inOrder ? "" : " (out of order)", (unsigned)scan.lastType,
                 (unsigned)scan.valid, (unsigned)scan.corrupt,
                 (unsigned)hdr.sealMagic, (unsigned)hdr.eventCount);

    if ((found != NVLOG_TEST_COUNT) || !inOrder)
    {
        err++;
        Debug_Printf("    FAIL: %s: markers missing or out of order\r\n", when);
    }
    if (scan.lastType != NVLOG_EVT_SLOT_SEALED)
    {
        err++;
        Debug_Printf("    FAIL: %s: last valid record is not SEALED\r\n", when);
    }
    if ((hdr.sealMagic != NVLOG_SLOT_SEALED) || (hdr.eventCount == 0u) ||
        (hdr.eventCount > scan.used))
    {
        err++;
        Debug_Printf("    FAIL: %s: header seal fields not written\r\n", when);
    }
    return err;
}

uint32 SelfTest_NvLogStress(void)
{
    uint32 err = 0u;
    NvLog_Stats_t before, after;
    uint32 token = Stm_GetTimeMs() | 1u;
    boolean inOrder;
    uint8 slotBefore;
    uint32 i;

    Debug_Print("[TEST:NVLOG] Write markers, flush, seal, re-init, read back...\r\n");
    NvLog_GetStats(&before);
    slotBefore = before.activeSlot;

    for (i = 0u; i < NVLOG_TEST_COUNT; i++)
    {
        uint32 d[4] = { i, token, NVLOG_TEST_TAG, 0u };
        (void)NvLog_Write(NVLOG_EVT_MARKER, NVLOG_SRC_DEBUG, NVLOG_SEV_INFO, d);
        if ((i % (NVLOG_RING_ENTRIES / 2u)) == ((NVLOG_RING_ENTRIES / 2u) - 1u))
        {
            (void)NvLog_Flush();        /* more markers than one ring holds */
        }
    }
    (void)NvLog_Flush();
    Tlf35585_ServiceWdt();

    if (prv_NvCountMarkers(slotBefore, 2u, NVLOG_TEST_TAG, 1u, token, &inOrder)
            != NVLOG_TEST_COUNT || !inOrder)
    {
        err++;
        Debug_Print("    FAIL: markers not read back from the active slot\r\n");
    }

    Debug_Print("[TEST:NVLOG] Sealing active slot...\r\n");
    if (NvLog_SealSlot(NVLOG_EVT_MARKER) != NVLOG_OK)
    {
        err++;
        Debug_Print("    FAIL: seal returned an error\r\n");
    }
    Tlf35585_ServiceWdt();
    err += prv_NvCheckSealedSlot(slotBefore, token, "after seal");

    /* Re-init moves to the next slot; the sealed slot must survive intact */
    (void)NvLog_Init();
    Tlf35585_ServiceWdt();
    NvLog_GetStats(&after);
    if (after.activeSlot == slotBefore)
    {
        err++;
        Debug_Print("    FAIL: slot didn't rotate\r\n");
    }
    if (after.ringDrops[2] != before.ringDrops[2])
    {
        err++;
        Debug_Printf("    FAIL: %u events dropped from the CPU2 ring\r\n",
                     (unsigned)(after.ringDrops[2] - before.ringDrops[2]));
    }
    err += prv_NvCheckSealedSlot(slotBefore, token, "after re-init");

    Debug_Print("[TEST:NVLOG] Sealed slot, last records:\r\n");
    NvLog_DumpRecent(slotBefore, 3u);

    Debug_Printf("[TEST:NVLOG] %s\r\n", prv_Result(err));
    return err;
}

uint32 SelfTest_NvLogArm(boolean seal)
{
    NvLog_Stats_t st;
    uint32 i;

    NvLog_GetStats(&st);
    for (i = 0u; i < NVLOG_ARM_COUNT; i++)
    {
        uint32 d[4] = { i, NVLOG_ARM_TAG, st.bootCounter, seal ? 0u : 1u };
        (void)NvLog_Write(NVLOG_EVT_MARKER, NVLOG_SRC_DEBUG, NVLOG_SEV_INFO, d);
    }
    if (seal)
    {
        (void)NvLog_SealSlot(NVLOG_EVT_MARKER);
    }
    else
    {
        (void)NvLog_Flush();
    }
    Debug_Printf("[TEST:NVLOG_ARM] %u markers in slot %u (boot %u), %s.\r\n"
                 "  Reset the AURIX now, then run: selftest nvlog-verify\r\n",
                 (unsigned)NVLOG_ARM_COUNT, (unsigned)st.activeSlot,
                 (unsigned)st.bootCounter, seal ? "sealed" : "NOT sealed (crash case)");
    return 0u;
}

uint32 SelfTest_NvLogVerify(void)
{
    uint32 err = 0u;
    NvLog_Stats_t st;
    NvLog_SlotHeader_t hdr;
    NvLog_SlotScan_t scan;
    NvLog_Event_t evt;
    boolean inOrder;
    boolean expectClean = TRUE;
    uint8 prev;
    uint32 found;
    uint32 n;

    NvLog_GetStats(&st);
    prev = (uint8)((st.activeSlot + SLOT_COUNT - 1u) % SLOT_COUNT);
    (void)NvLog_ReadSlotHeader(prev, &hdr);
    (void)NvLog_ScanSlot(prev, &scan);

    found = prv_NvCountMarkers(prev, 1u, NVLOG_ARM_TAG, 2u, hdr.bootCounter, &inOrder);
    if (found == 0u)
    {
        Debug_Printf("[TEST:NVLOG_VERIFY] SKIP: no armed markers in slot %u "
                     "(run selftest nvlog-arm, then reset)\r\n", (unsigned)prev);
        return SELFTEST_SKIP;
    }
    for (n = 0u; n < scan.used; n++)
    {
        if ((NvLog_ReadRecord(prev, n, &evt) == NVLOG_REC_VALID) &&
            (evt.eventType == NVLOG_EVT_MARKER) && (evt.data[1] == NVLOG_ARM_TAG))
        {
            expectClean = (evt.data[3] == 0u);
            break;
        }
    }

    Debug_Printf("[TEST:NVLOG_VERIFY] slot %u boot %u: markers=%u/%u last=0x%02X "
                 "valid=%u corrupt=%u, expecting %s\r\n",
                 (unsigned)prev, (unsigned)hdr.bootCounter, (unsigned)found,
                 (unsigned)NVLOG_ARM_COUNT, (unsigned)scan.lastType,
                 (unsigned)scan.valid, (unsigned)scan.corrupt,
                 expectClean ? "CLEAN" : "UNCLEAN");

    if ((found != NVLOG_ARM_COUNT) || !inOrder)
    {
        err++;
        Debug_Print("    FAIL: armed markers missing or out of order\r\n");
    }
    if (expectClean != (boolean)(scan.lastType == NVLOG_EVT_SLOT_SEALED))
    {
        err++;
        Debug_Print("    FAIL: clean/crash verdict does not match how it was armed\r\n");
    }
    if (expectClean && (hdr.sealMagic != NVLOG_SLOT_SEALED))
    {
        err++;
        Debug_Print("    FAIL: header seal fields missing\r\n");
    }

    Debug_Printf("[TEST:NVLOG_VERIFY] %s\r\n", prv_Result(err));
    return err;
}

#define NVLOG_RING_TEST_COUNT   2000u   /* > boot head + 2 full ring laps */
#define NVLOG_RING_TEST_TAG     0x4E56524Eu  /* "NVRN" in data[2] */

uint32 SelfTest_NvLogRing(void)
{
    uint32 err = 0u;
    NvLog_Stats_t before, after;
    NvLog_SlotScan_t scan;
    NvLog_Event_t buf[32];
    uint32 token = Stm_GetTimeMs() | 1u;
    uint32 got;
    uint32 i;
    uint8  slot;

    Debug_Printf("[TEST:NVLOG_RING] Writing %u markers to wrap the in-slot ring...\r\n",
                 (unsigned)NVLOG_RING_TEST_COUNT);
    NvLog_GetStats(&before);
    slot = before.activeSlot;

    for (i = 0u; i < NVLOG_RING_TEST_COUNT; i++)
    {
        uint32 d[4] = { i, token, NVLOG_RING_TEST_TAG, 0u };
        (void)NvLog_Write(NVLOG_EVT_MARKER, NVLOG_SRC_DEBUG, NVLOG_SEV_INFO, d);
        if ((i % (NVLOG_RING_ENTRIES / 2u)) == ((NVLOG_RING_ENTRIES / 2u) - 1u))
        {
            (void)NvLog_Flush();            /* keep the rings from overflowing */
            if ((i % 256u) == 255u) Tlf35585_ServiceWdt();
        }
    }
    (void)NvLog_Flush();
    Tlf35585_ServiceWdt();

    (void)NvLog_ScanSlot(slot, &scan);
    NvLog_GetStats(&after);

    /* Boot head (127) kept + ring recycled to 5-6 live sectors (640-768). */
    Debug_Printf("[TEST:NVLOG_RING] slot %u: valid=%u corrupt=%u (wrote %u)\r\n",
                 (unsigned)slot, (unsigned)scan.valid, (unsigned)scan.corrupt,
                 (unsigned)NVLOG_RING_TEST_COUNT);

    if (scan.valid >= (NVLOG_RING_TEST_COUNT + 1u))
    {
        err++;
        Debug_Print("    FAIL: ring did not recycle (nothing evicted)\r\n");
    }
    if ((scan.valid < (NVLOG_BOOTHEAD_RECORDS + 5u * NVLOG_RECORDS_PER_SECTOR))
        || (scan.valid > (NVLOG_BOOTHEAD_RECORDS + NVLOG_RING_RECORDS)))
    {
        err++;
        Debug_Printf("    FAIL: live count %u outside the expected %u..%u window\r\n",
                     (unsigned)scan.valid,
                     (unsigned)(NVLOG_BOOTHEAD_RECORDS + 5u * NVLOG_RECORDS_PER_SECTOR),
                     (unsigned)(NVLOG_BOOTHEAD_RECORDS + NVLOG_RING_RECORDS));
    }
    if (after.ringDrops[2] != before.ringDrops[2])
    {
        err++;
        Debug_Printf("    FAIL: %u events dropped from the CPU2 ring\r\n",
                     (unsigned)(after.ringDrops[2] - before.ringDrops[2]));
    }

    /* Oldest records: the boot head must still start at marker 0. */
    (void)NvLog_ReadSlot(slot, buf, 32u, &got);
    {
        boolean foundZero = FALSE;
        for (i = 0u; i < got; i++)
        {
            if ((buf[i].eventType == NVLOG_EVT_MARKER) &&
                (buf[i].data[2] == NVLOG_RING_TEST_TAG))
            {
                foundZero = (boolean)(buf[i].data[0] == 0u);
                break;
            }
        }
        if (!foundZero)
        {
            err++;
            Debug_Print("    FAIL: oldest marker (0) not retained in the boot head\r\n");
        }
    }

    /* Newest records: strictly increasing, ending at the last marker. */
    (void)NvLog_ReadRecent(slot, buf, 32u, &got);
    if ((got == 0u) || (buf[got - 1u].data[0] != (NVLOG_RING_TEST_COUNT - 1u)))
    {
        err++;
        Debug_Printf("    FAIL: newest marker is %u, expected %u\r\n",
                     (got == 0u) ? 0u : (unsigned)buf[got - 1u].data[0],
                     (unsigned)(NVLOG_RING_TEST_COUNT - 1u));
    }
    for (i = 1u; i < got; i++)
    {
        if (buf[i].data[0] <= buf[i - 1u].data[0])
        {
            err++;
            Debug_Print("    FAIL: recent markers not in chronological order\r\n");
            break;
        }
    }

    Debug_Print("[TEST:NVLOG_RING] Newest records:\r\n");
    NvLog_DumpRecent(slot, 4u);

    (void)NvLog_Init();                 /* rotate to a clean slot afterwards */
    Tlf35585_ServiceWdt();

    Debug_Printf("[TEST:NVLOG_RING] %s\r\n", prv_Result(err));
    return err;
}

uint32 SelfTest_FusaAlert(void)
{
    uint32 err = 0u;

    Debug_Print("[TEST:FUSA_ALERT] Testing ALERT# pin toggle...\r\n");

    /* Assert */
    FusaSpi_AssertAlert();
    boolean pinLow = (boolean)(IfxPort_getPinState(
        AppPin_GetPort(PIN_FUSA_SPI_ALERT.portIdx),
        PIN_FUSA_SPI_ALERT.pinIdx) == 0u);

    if (!pinLow)
    {
        err++;
        Debug_Print("    FAIL: ALERT# not LOW after assert\r\n");
    }
    else
    {
        Debug_Print("    ALERT# asserted (LOW) OK\r\n");
    }

    /* Deassert */
    FusaSpi_DeassertAlert();
    boolean pinHigh = (boolean)(IfxPort_getPinState(
        AppPin_GetPort(PIN_FUSA_SPI_ALERT.portIdx),
        PIN_FUSA_SPI_ALERT.pinIdx) == 1u);

    if (!pinHigh)
    {
        err++;
        Debug_Print("    FAIL: ALERT# not HIGH after deassert\r\n");
    }
    else
    {
        Debug_Print("    ALERT# deasserted (HIGH) OK\r\n");
    }

    Debug_Printf("[TEST:FUSA_ALERT] %s\r\n", prv_Result(err));
    return err;
}

uint32 SelfTest_FusaLive(void)
{
    uint32 err = 0u;
    const uint32 *regMap;

    Debug_Print("[TEST:FUSA_LIVE] Register map with live data...\r\n");

    FusaSpi_Update();
    regMap = FusaSpi_GetRegMap();

    /* On SoM, voltage channels should have nonzero values */
    uint32 nonZeroVolt = 0u;
    uint32 ch;
    for (ch = 0u; ch < 24u; ch++)
    {
        if (regMap[FUSA_REG_VOLT_CH_BASE + ch] > 0u)
            nonZeroVolt++;
    }

    Debug_Printf("    Voltage channels with data: %u\r\n",
                 (unsigned)nonZeroVolt);

    if (nonZeroVolt < 3u)
    {
        err++;
        Debug_Print("    FAIL: fewer than 3 voltage channels populated\r\n");
    }

    /* TLF state should be NORMAL (2) */
    if (regMap[FUSA_REG_TLF_STATE] != 2u)
    {
        err++;
        Debug_Printf("    FAIL: TLF state=%u (expect 2=NORMAL)\r\n",
                     (unsigned)regMap[FUSA_REG_TLF_STATE]);
    }
    else
    {
        Debug_Print("    TLF state = NORMAL OK\r\n");
    }

    /* PM state should be valid */
    if (regMap[FUSA_REG_POWER_STATE] == (uint32)PM_STATE_ON)
    {
        Debug_Print("    PM state = ON OK\r\n");
    }
    else
    {
        Debug_Printf("    PM state = %u (not ON — may be expected)\r\n",
                     (unsigned)regMap[FUSA_REG_POWER_STATE]);
    }

    /* Boot count should be nonzero */
    if (regMap[FUSA_REG_BOOT_COUNT] > 0u)
    {
        Debug_Printf("    Boot count = %u OK\r\n",
                     (unsigned)regMap[FUSA_REG_BOOT_COUNT]);
    }

    FusaSpi_DumpRegMap();

    Debug_Printf("[TEST:FUSA_LIVE] %s\r\n", prv_Result(err));
    return err;
}
 
/* ================================================================== */
/*  TEST: USB PD APU proxy packing                                    */
/* ================================================================== */
 
uint32 SelfTest_UsbPd(void)
{
    uint32 err = 0u;
    UsbPd_HpiState_t fakeHpi;
    UsbPd_CustomFields_t fakeCustom;
    const uint8 *regMap;
    uint64 packed;
    uint32 i;

    Debug_Print("[TEST:USBPD] APU proxy packing tests...\r\n");
    UsbPd_ApuProxy_Init();

    /* ---- Scenario 1: Full USB4 + DP + active cable ---- */
    Debug_Print("[TEST:USBPD] Scenario 1: USB4+DP, active cable, source\r\n");
    memset(&fakeHpi, 0, sizeof(fakeHpi));
    fakeHpi.typeCStatus     = HPI_TC_CONNECTED | HPI_TC_CC_POLARITY;
    fakeHpi.pdStatus        = HPI_PD_CONTRACT_EXISTS | HPI_PD_PORT_ROLE
                            | HPI_PD_EMCA_PRESENT | HPI_PD_CABLE_TYPE;
    fakeHpi.altModeStatus   = HPI_ALT_USB4_ACTIVE | HPI_ALT_DP_ACTIVE;
    fakeHpi.currentCableVdo = 0x00000003u;
    fakeHpi.actCblVdo2      = (1u << 9u);
    fakeHpi.connected       = TRUE;
    fakeHpi.contractValid   = TRUE;

    memset(&fakeCustom, 0, sizeof(fakeCustom));
    fakeCustom.dpUhbr135    = TRUE;
    fakeCustom.dpUhbrCap    = 0x02u;
    fakeCustom.cableVersion = 0x31u;
    fakeCustom.bidirRetimer = TRUE;
    fakeCustom.cableClx     = TRUE;
    fakeCustom.dpLaneMode   = 4u;

    UsbPd_ApuProxy_Pack(0u, &fakeHpi, &fakeCustom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    if (regMap == NULL_PTR) { Debug_Print("[TEST:USBPD] FAIL: NULL regMap\r\n"); return 1u; }

    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    Debug_Printf("[TEST:USBPD]   Packed: 0x%02X_%08X\r\n",
                 (unsigned)(uint32)(packed >> 32u), (unsigned)(uint32)(packed));

    if (!(packed & (1ULL << 32u))) { err++; Debug_Print("    FAIL: TypeC\r\n"); }
    if (!(packed & (1ULL << 12u))) { err++; Debug_Print("    FAIL: Orientation\r\n"); }
    if (!(packed & (1ULL << 15u))) { err++; Debug_Print("    FAIL: PortRole\r\n"); }
    if (!(packed & (1ULL << 16u))) { err++; Debug_Print("    FAIL: USB4\r\n"); }
    if (packed & (1ULL << 17u)) { err++; Debug_Print("    FAIL: TBT3 should be 0\r\n"); }
    if (!(packed & (1ULL << 18u))) { err++; Debug_Print("    FAIL: CableClx\r\n"); }
    if (!(packed & (1ULL << 19u))) { err++; Debug_Print("    FAIL: RetimedActive\r\n"); }
    if (!(packed & (1ULL << 20u))) { err++; Debug_Print("    FAIL: BidirRetimer\r\n"); }
    if (!(packed & (1ULL << 21u))) { err++; Debug_Print("    FAIL: CableGen3\r\n"); }
    if (!(packed & (1ULL << 23u))) { err++; Debug_Print("    FAIL: ActiveCable\r\n"); }
    if (!(packed & (1ULL << 39u))) { err++; Debug_Print("    FAIL: UHBR13.5\r\n"); }

    if (((packed >> 24u) & 0xFFu) != 0x31u)
    { err++; Debug_Printf("    FAIL: CableVer=0x%02X\r\n", (unsigned)((packed >> 24u) & 0xFFu)); }

    if (((packed >> 37u) & 0x03u) != 0x02u)
    { err++; Debug_Printf("    FAIL: UHBRCap=%u\r\n", (unsigned)((packed >> 37u) & 0x03u)); }

    if ((packed & 0xFFu) != 0u)
    { err++; Debug_Printf("    FAIL: Index=%u (expect 0)\r\n", (unsigned)(packed & 0xFFu)); }

    if (err == 0u) Debug_Print("    All bits OK\r\n");
    UsbPd_ApuProxy_DumpPort(0u);

    /* ---- Scenario 2: TBT3 only, sink, CC1 ---- */
    Debug_Print("[TEST:USBPD] Scenario 2: TBT3 only, sink, CC1\r\n");
    memset(&fakeHpi, 0, sizeof(fakeHpi));
    fakeHpi.typeCStatus   = HPI_TC_CONNECTED;  /* CC1, no polarity bit */
    fakeHpi.pdStatus      = HPI_PD_CONTRACT_EXISTS; /* sink = bit6 clear */
    fakeHpi.altModeStatus = HPI_ALT_TBT3_ACTIVE;
    fakeHpi.connected     = TRUE;
    fakeHpi.contractValid = TRUE;

    memset(&fakeCustom, 0, sizeof(fakeCustom));

    UsbPd_ApuProxy_Pack(1u, &fakeHpi, &fakeCustom);
    regMap = UsbPd_ApuProxy_GetRegMap(1u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    Debug_Printf("[TEST:USBPD]   Packed: 0x%02X_%08X\r\n",
                 (unsigned)(uint32)(packed >> 32u), (unsigned)(uint32)(packed));

    if (!(packed & (1ULL << 32u)))  { err++; Debug_Print("    FAIL: TypeC\r\n"); }
    if (packed & (1ULL << 12u))     { err++; Debug_Print("    FAIL: Orient should be 0\r\n"); }
    if (packed & (1ULL << 15u))     { err++; Debug_Print("    FAIL: Role should be sink\r\n"); }
    if (packed & (1ULL << 16u))     { err++; Debug_Print("    FAIL: USB4 should be 0\r\n"); }
    if (!(packed & (1ULL << 17u)))  { err++; Debug_Print("    FAIL: TBT3\r\n"); }
    if ((packed & 0xFFu) != 1u)    { err++; Debug_Print("    FAIL: Index should be 1\r\n"); }

    if (err == 0u) Debug_Print("    All bits OK\r\n");
    UsbPd_ApuProxy_DumpPort(1u);

    /* ---- Scenario 3: Detached (all zeros except index) ---- */
    Debug_Print("[TEST:USBPD] Scenario 3: Detached port\r\n");
    memset(&fakeHpi, 0, sizeof(fakeHpi));
    memset(&fakeCustom, 0, sizeof(fakeCustom));

    UsbPd_ApuProxy_Pack(0u, &fakeHpi, &fakeCustom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    Debug_Printf("[TEST:USBPD]   Packed: 0x%02X_%08X\r\n",
                 (unsigned)(uint32)(packed >> 32u), (unsigned)(uint32)(packed));

    if (packed & (1ULL << 32u)) { err++; Debug_Print("    FAIL: TypeC should be 0\r\n"); }
    if (packed & ~0xFFULL)      { err++; Debug_Print("    FAIL: non-index bits set on detached\r\n"); }
    if ((packed & 0xFFu) != 0u) { err++; Debug_Print("    FAIL: Index should be 0\r\n"); }

    if (err == 0u) Debug_Print("    All bits OK\r\n");

    /* ---- Scenario 4: DP-only 2-lane, no active cable ---- */
    Debug_Print("[TEST:USBPD] Scenario 4: DP 2-lane, passive cable\r\n");
    memset(&fakeHpi, 0, sizeof(fakeHpi));
    fakeHpi.typeCStatus   = HPI_TC_CONNECTED | HPI_TC_CC_POLARITY;
    fakeHpi.pdStatus      = HPI_PD_CONTRACT_EXISTS | HPI_PD_PORT_ROLE;
    fakeHpi.altModeStatus = HPI_ALT_DP_ACTIVE;
    fakeHpi.connected     = TRUE;
    fakeHpi.contractValid = TRUE;

    memset(&fakeCustom, 0, sizeof(fakeCustom));
    fakeCustom.dpLaneMode = 2u;

    UsbPd_ApuProxy_Pack(0u, &fakeHpi, &fakeCustom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    Debug_Printf("[TEST:USBPD]   Packed: 0x%02X_%08X\r\n",
                 (unsigned)(uint32)(packed >> 32u), (unsigned)(uint32)(packed));

    if (!(packed & (1ULL << 32u))) { err++; Debug_Print("    FAIL: TypeC\r\n"); }
    if (packed & (1ULL << 16u))    { err++; Debug_Print("    FAIL: USB4 should be 0\r\n"); }
    if (packed & (1ULL << 17u))    { err++; Debug_Print("    FAIL: TBT3 should be 0\r\n"); }
    if (packed & (1ULL << 23u))    { err++; Debug_Print("    FAIL: ActiveCable should be 0\r\n"); }
    if (packed & (1ULL << 21u))    { err++; Debug_Print("    FAIL: Gen3 should be 0\r\n"); }
    if (!(packed & (1ULL << 15u))) { err++; Debug_Print("    FAIL: PortRole source\r\n"); }

    uint8 mode = (uint8)((packed >> 8u) & 0x0Fu);
    if (!(mode & 0x01u)) { err++; Debug_Printf("    FAIL: Mode=%u, DP bit missing\r\n", mode); }

    if (err == 0u) Debug_Print("    All bits OK\r\n");

    Debug_Printf("[TEST:USBPD] %s (%u scenarios, %u errors)\r\n",
                 prv_Result(err), 4u, (unsigned)err);
    return err;
}

#define HPD_CHECK(cond, msg) \
    do { if (!(cond)) { err++; Debug_Print("    FAIL: " msg "\r\n"); } \
         else { Debug_Print("    OK  : " msg "\r\n"); } } while (0)

/* Drives the real HPD pins: a live DP link on either port will blink.
 * The PD's desired level is cleared; the gates are re-synced at the end. */
uint32 SelfTest_UsbPdHpd(void)
{
    uint32 err = 0u;
    UsbPd_HpdStatus_t st;

    Debug_Print("[TEST:HPD] gated virtual-HPD tests...\r\n");

    UsbPd_Hpd_Init();

    /* Gates closed: a PD request is stored but the pin stays low. */
    UsbPd_Hpd_ProcessEvent(0u, HPD_EVENT_HIGH);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u), "0xE1 with gates closed keeps HPD low");

    UsbPd_Hpd_SetSocOn(TRUE);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u), "SoC on but crossbar not in DP keeps HPD low");

    UsbPd_Hpd_SetCrossbarDp(0u, TRUE);
    UsbPd_Hpd_GetStatus(0u, &st);
    HPD_CHECK(UsbPd_Hpd_GetLevel(0u) && (st.deferredRaises == 1u),
              "deferred raise once the crossbar is confirmed in DP");

    /* Each IRQ is its own pulse; the first goes out at once. */
    Stm_DelayMs(3u);
    UsbPd_Hpd_ProcessEvent(0u, HPD_EVENT_IRQ);
    UsbPd_Hpd_ProcessEvent(0u, HPD_EVENT_IRQ);
    UsbPd_Hpd_GetStatus(0u, &st);
    HPD_CHECK((st.irqSent == 1u) && (st.irqQueued == 1u), "two IRQs: one sent, one queued");
    Stm_DelayMs(3u);
    UsbPd_Hpd_Run();
    UsbPd_Hpd_GetStatus(0u, &st);
    HPD_CHECK((st.irqSent == 2u) && (st.irqQueued == 0u) && UsbPd_Hpd_GetLevel(0u),
              "second IRQ sent on the next pass, HPD high again");

    /* Any new APU write closes the crossbar gate at once. */
    UsbPd_Hpd_SetCrossbarDp(0u, FALSE);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u), "crossbar leaves DP: HPD low at once");
    UsbPd_Hpd_SetCrossbarDp(0u, TRUE);
    HPD_CHECK(UsbPd_Hpd_GetLevel(0u), "back in DP with PD still high: HPD high");

    /* IRQ while low is absorbed, not raised. */
    UsbPd_Hpd_SetSocOn(FALSE);
    UsbPd_Hpd_ProcessEvent(0u, HPD_EVENT_IRQ);
    UsbPd_Hpd_GetStatus(0u, &st);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u) && (st.irqAbsorbed == 1u),
              "SoC off: HPD low, IRQ absorbed");
    UsbPd_Hpd_SetSocOn(TRUE);

    /* 0xE2 lowers immediately; a later gate change does not raise. */
    UsbPd_Hpd_ProcessEvent(0u, HPD_EVENT_LOW);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u), "0xE2 lowers HPD");
    UsbPd_Hpd_SetCrossbarDp(0u, FALSE);
    UsbPd_Hpd_SetCrossbarDp(0u, TRUE);
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u), "gate change with PD low does not raise");

    /* Port independence. */
    UsbPd_Hpd_SetCrossbarDp(1u, TRUE);
    UsbPd_Hpd_ProcessEvent(1u, HPD_EVENT_HIGH);
    HPD_CHECK(UsbPd_Hpd_GetLevel(1u) && !UsbPd_Hpd_GetLevel(0u), "port 1 independent of port 0");

    UsbPd_Hpd_DeassertAll();
    HPD_CHECK(!UsbPd_Hpd_GetLevel(0u) && !UsbPd_Hpd_GetLevel(1u), "DeassertAll lowers both");

    UsbPd_Hpd_Init();
    UsbPdManager_ResyncHpd();

    Debug_Printf("[TEST:HPD] %s (%u errors)\r\n", prv_Result(err), (unsigned)err);
    return err;
}
#undef HPD_CHECK

/* ================================================================== */
/*  TEST: Config topology switching                                   */
/* ================================================================== */

uint32 SelfTest_UsbPdTopology(void)
{
    uint32 err = 0u;
    const UsbPd_SysCfg_t *cfg;

    Debug_Print("[TEST:TOPO] Topology config tests...\r\n");

    /* Save current config */
    UsbPd_SysCfg_t savedCfg;
    cfg = UsbPd_Cfg_GetSysCfg();
    savedCfg = *cfg;

    /* Test 1: Default dual CYPD6129 */
    Debug_Print("    Testing dual CYPD6129 defaults...\r\n");
    UsbPd_Cfg_ResetDefaults();
    cfg = UsbPd_Cfg_GetSysCfg();

    if (cfg->topology != USBPD_TOPO_DUAL_SINGLE_PORT)
    {
        err++;
        Debug_Print("    FAIL: topology not DUAL_SINGLE_PORT\r\n");
    }
    if (cfg->numControllers != 2u)
    {
        err++;
        Debug_Printf("    FAIL: numControllers=%u (expect 2)\r\n",
                     (unsigned)cfg->numControllers);
    }
    if (cfg->numTotalPorts != 2u)
    {
        err++;
        Debug_Printf("    FAIL: numTotalPorts=%u (expect 2)\r\n",
                     (unsigned)cfg->numTotalPorts);
    }
    if (cfg->apuSlvAddr0 != 0x54u || cfg->apuSlvAddr1 != 0x58u)
    {
        err++;
        Debug_Print("    FAIL: APU slave addresses wrong\r\n");
    }

    if (err == 0u) Debug_Print("    Dual CYPD6129 defaults OK\r\n");

    /* Test 2: Save → load round-trip */
    Debug_Print("    Testing DFlash round-trip...\r\n");
    Tlf35585_ServiceWdt();

    uint8 saveResult = UsbPd_Cfg_SaveToDFlash();
    if (saveResult != 0u)
    {
        err++;
        Debug_Printf("    FAIL: save returned %u\r\n", (unsigned)saveResult);
    }
    else
    {
        uint8 loadResult = UsbPd_Cfg_LoadFromDFlash();
        if (loadResult != 0u)
        {
            err++;
            Debug_Printf("    FAIL: load returned %u\r\n", (unsigned)loadResult);
        }
        else
        {
            cfg = UsbPd_Cfg_GetSysCfg();
            if (cfg->magic != USBPD_CFG_MAGIC)
            {
                err++;
                Debug_Print("    FAIL: magic mismatch after round-trip\r\n");
            }
            else
            {
                Debug_Print("    DFlash round-trip OK\r\n");
            }
        }
    }

    /* Test 3: Corrupt checksum → load should fail */
    Debug_Print("    Testing corrupt config rejection...\r\n");
    {
        UsbPd_SysCfg_t corrupt;
        DFlash_Read(DFLASH_USBCFG_ADDR, &corrupt, sizeof(corrupt));
        corrupt.checksum ^= 0xDEADu;
        DFlash_EraseSectors(DFLASH_USBCFG_ADDR, 1u);
        DFlash_Write(DFLASH_USBCFG_ADDR, &corrupt, sizeof(corrupt));
        Tlf35585_ServiceWdt();

        uint8 loadResult = UsbPd_Cfg_LoadFromDFlash();
        if (loadResult == 0u)
        {
            err++;
            Debug_Print("    FAIL: corrupt config accepted\r\n");
        }
        else
        {
            Debug_Printf("    Corrupt config rejected (err=%u) OK\r\n",
                         (unsigned)loadResult);
        }
    }

    /* Restore original config */
    DFlash_EraseSectors(DFLASH_USBCFG_ADDR, 1u);
    DFlash_Write(DFLASH_USBCFG_ADDR, &savedCfg, sizeof(savedCfg));

    Debug_Printf("[TEST:TOPO] %s (%u errors)\r\n", prv_Result(err), (unsigned)err);
    return err;
}

/* ================================================================== */
/*  TEST: APU proxy edge cases                                        */
/* ================================================================== */

uint32 SelfTest_UsbPdEdgeCases(void)
{
    uint32 err = 0u;
    UsbPd_HpiState_t hpi;
    UsbPd_CustomFields_t custom;
    const uint8 *regMap;
    uint64 packed;
    uint32 i;

    Debug_Print("[TEST:USBPD_EDGE] Edge case packing tests...\r\n");
    UsbPd_ApuProxy_Init();

    /* Edge 1: All custom fields at max values */
    Debug_Print("    Edge 1: Max custom fields...\r\n");
    memset(&hpi, 0, sizeof(hpi));
    hpi.typeCStatus = HPI_TC_CONNECTED;
    hpi.connected   = TRUE;

    memset(&custom, 0, sizeof(custom));
    custom.dpUhbr135    = TRUE;
    custom.dpUhbrCap    = 0x03u;   /* Max 2-bit */
    custom.cableVersion = 0xFFu;   /* Max 8-bit */
    custom.bidirRetimer = TRUE;
    custom.cableClx     = TRUE;
    custom.dataReset    = TRUE;
    custom.dpLaneMode   = 4u;

    UsbPd_ApuProxy_Pack(0u, &hpi, &custom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    Debug_Printf("    Packed: 0x%02X_%08X\r\n",
                 (unsigned)(uint32)(packed >> 32u),
                 (unsigned)(uint32)(packed));

    if (((packed >> 24u) & 0xFFu) != 0xFFu)
    {
        err++;
        Debug_Print("    FAIL: CableVer not 0xFF\r\n");
    }
    if (((packed >> 37u) & 0x03u) != 0x03u)
    {
        err++;
        Debug_Print("    FAIL: UHBRCap not 0x03\r\n");
    }
    if (!(packed & (1ULL << 14u)))
    {
        err++;
        Debug_Print("    FAIL: DataReset not set\r\n");
    }
    if (err == 0u) Debug_Print("    Max custom fields OK\r\n");

    /* Edge 2: EMCA present but low-speed cable (Gen1) */
    Debug_Print("    Edge 2: EMCA Gen1 cable...\r\n");
    memset(&hpi, 0, sizeof(hpi));
    hpi.typeCStatus     = HPI_TC_CONNECTED;
    hpi.pdStatus        = HPI_PD_EMCA_PRESENT;
    hpi.currentCableVdo = 0x00000001u;   /* Gen1 speed code = 1 */
    hpi.connected       = TRUE;

    memset(&custom, 0, sizeof(custom));
    UsbPd_ApuProxy_Pack(0u, &hpi, &custom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    if (packed & (1ULL << 21u))
    {
        err++;
        Debug_Print("    FAIL: Gen3 set for Gen1 cable\r\n");
    }
    else
    {
        Debug_Print("    Gen1 cable: Gen3 bit correctly clear\r\n");
    }

    /* Edge 3: EMCA not present — Gen3 bit should be 0 regardless of VDO */
    Debug_Print("    Edge 3: No EMCA, VDO has Gen3 data...\r\n");
    memset(&hpi, 0, sizeof(hpi));
    hpi.typeCStatus     = HPI_TC_CONNECTED;
    hpi.pdStatus        = HPI_PD_CONTRACT_EXISTS;   /* No EMCA bit */
    hpi.currentCableVdo = 0x00000003u;   /* Gen3 speed, but no EMCA */
    hpi.connected       = TRUE;

    memset(&custom, 0, sizeof(custom));
    UsbPd_ApuProxy_Pack(0u, &hpi, &custom);
    regMap = UsbPd_ApuProxy_GetRegMap(0u);
    packed = 0u;
    for (i = 0u; i < 5u; i++) packed |= ((uint64)regMap[i]) << (i * 8u);

    if (packed & (1ULL << 21u))
    {
        err++;
        Debug_Print("    FAIL: Gen3 set without EMCA\r\n");
    }
    else
    {
        Debug_Print("    No EMCA: Gen3 bit correctly gated\r\n");
    }

    /* Edge 4: Port index preserved across re-pack */
    Debug_Print("    Edge 4: Port index stability...\r\n");
    memset(&hpi, 0, sizeof(hpi));
    memset(&custom, 0, sizeof(custom));

    UsbPd_ApuProxy_Pack(0u, &hpi, &custom);
    UsbPd_ApuProxy_Pack(1u, &hpi, &custom);

    const uint8 *reg0 = UsbPd_ApuProxy_GetRegMap(0u);
    const uint8 *reg1 = UsbPd_ApuProxy_GetRegMap(1u);

    if (reg0[0] != 0u || reg1[0] != 1u)
    {
        err++;
        Debug_Printf("    FAIL: Index[0]=%u Index[1]=%u\r\n",
                     (unsigned)reg0[0], (unsigned)reg1[0]);
    }
    else
    {
        Debug_Print("    Port indices 0/1 OK\r\n");
    }

    /* Edge 5: Invalid port index — should not crash */
    Debug_Print("    Edge 5: Invalid port index...\r\n");
    UsbPd_ApuProxy_Pack(2u, &hpi, &custom);
    const uint8 *regInvalid = UsbPd_ApuProxy_GetRegMap(2u);
    if (regInvalid != NULL_PTR)
    {
        err++;
        Debug_Print("    FAIL: port 2 returned non-NULL\r\n");
    }
    else
    {
        Debug_Print("    Invalid port rejected OK\r\n");
    }

    Debug_Printf("[TEST:USBPD_EDGE] %s (%u errors)\r\n",
                 prv_Result(err), (unsigned)err);
    return err;
}
 
/* ================================================================== */
/*  TEST: FwUpdate protocol emulation (no UART)                       */
/* ================================================================== */
 
uint32 SelfTest_FwUpdate(void)
{
    uint32 err = 0u;
    uint32 tail;
    uint32 logBase;
    uint32 i;
    uint8  testImage[512] __attribute__((aligned(4)));
    uint32 imageSize = 512u;
    uint32 imageCrc;
    uint32 numChunks;
    uint32 writeAddr;
    uint32 runningCrc;
    PFlash_Status_t ps;

    Debug_Print("[TEST:FWUP] Erase/program/CRC on last 16 KB of inactive bank...\r\n");

    for (i = 0u; i < imageSize; i++)
    {
        testImage[i] = (uint8)((i * 7u + 13u) & 0xFFu);
    }
    imageCrc  = Crc32_Calc(testImage, imageSize);
    numChunks = imageSize / PFLASH_BURST_SIZE;

    Debug_Printf("[TEST:FWUP] Image: %u bytes, %u chunks, CRC=0x%08X\r\n",
                 (unsigned)imageSize, (unsigned)numChunks, (unsigned)imageCrc);

    tail = prv_InactiveTailOrSkip("FWUP");
    if (tail == 0u) { return SELFTEST_SKIP; }

    logBase = Swap_InactivePhysToLogical(tail);
    if (logBase == 0u)
    {
        Debug_Print("[TEST:FWUP] SKIP: logical map unknown\r\n");
        return SELFTEST_SKIP;
    }

    Debug_Print("[TEST:FWUP] Erasing tail sector...\r\n");
    ps = PFlash_EraseSector(tail);
    if (ps != PFLASH_OK)
    {
        Debug_Printf("[TEST:FWUP] FAIL: erase %u\r\n", (unsigned)ps);
        return 1u;
    }
    prv_ServiceWdtIfOwner();

    writeAddr = tail;
    runningCrc = Crc32_Init();

    for (i = 0u; i < numChunks; i++)
    {
        uint8 *pChunk = &testImage[i * PFLASH_BURST_SIZE];
        uint32 chunkCrc = Crc32_Calc(pChunk, PFLASH_BURST_SIZE);
        uint32 logAddr;

        if (Crc32_Calc(pChunk, PFLASH_BURST_SIZE) != chunkCrc)
        {
            Debug_Printf("[TEST:FWUP] FAIL: chunk %u CRC mismatch\r\n", (unsigned)i);
            err++;
            break;
        }

        ps = PFlash_WritePage256(writeAddr, pChunk);
        if (ps != PFLASH_OK)
        {
            Debug_Printf("[TEST:FWUP] FAIL: write chunk %u, err=%u\r\n",
                         (unsigned)i, (unsigned)ps);
            err++;
            break;
        }

        logAddr = Swap_InactivePhysToLogical(writeAddr);
        if (logAddr == 0u)
        {
            Debug_Print("[TEST:FWUP] FAIL: logical map unknown\r\n");
            err++;
            break;
        }
        ps = PFlash_VerifyPage256(logAddr, pChunk);
        if (ps != PFLASH_OK)
        {
            Debug_Printf("[TEST:FWUP] FAIL: verify chunk %u\r\n", (unsigned)i);
            err++;
            break;
        }

        runningCrc = Crc32_Update(runningCrc, pChunk, PFLASH_BURST_SIZE);
        writeAddr += PFLASH_BURST_SIZE;
        Debug_Printf("[TEST:FWUP] Chunk %u OK\r\n", (unsigned)i);
        prv_ServiceWdtIfOwner();
    }

    {
        uint32 finalCrc = Crc32_Final(runningCrc);
        Debug_Printf("[TEST:FWUP] Final CRC=0x%08X expected=0x%08X\r\n",
                     (unsigned)finalCrc, (unsigned)imageCrc);
        if (finalCrc != imageCrc)
        {
            Debug_Print("[TEST:FWUP] FAIL: full image CRC mismatch\r\n");
            err++;
        }
    }

    ps = PFlash_EraseSector(tail);
    if ((ps != PFLASH_OK) || !PFlash_IsSectorErased(tail))
    {
        Debug_Print("[TEST:FWUP] FAIL: tail not left erased\r\n");
        err++;
    }

    Debug_Printf("[TEST:FWUP] %s\r\n", prv_Result(err));
    return err;
}
 

uint32 SelfTest_UsbPdLive(void)
{
    uint32 err = 0u;
    uint8 i;

    Debug_Print("[TEST:USBPD_LIVE] Probing PD controllers on I2C0...\r\n");

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        uint8 devIntr = 0u;
        uint8 result = UsbPd_Hpi_ReadDevIntr(CYPD_DEVICES[i].i2cAddr,
                                              &devIntr);
        if (result == 0u)
        {
            Debug_Printf("    %s (0x%02X): responded, intr=0x%02X\r\n",
                         CYPD_DEVICES[i].name,
                         (unsigned)CYPD_DEVICES[i].i2cAddr,
                         (unsigned)devIntr);
        }
        else
        {
            err++;
            Debug_Printf("    %s (0x%02X): FAIL — no I2C response\r\n",
                         CYPD_DEVICES[i].name,
                         (unsigned)CYPD_DEVICES[i].i2cAddr);
        }
    }

    /* If controllers responded, try full HPI state read */
    if (err == 0u)
    {
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            UsbPd_HpiState_t hpiState;
            uint8 addr = CYPD_DEVICES[i].i2cAddr;
            uint16 portBase = 0x1000u;

            uint8 rd = UsbPd_Hpi_ReadPortState(addr, portBase, &hpiState);
            if (rd == 0u)
            {
                Debug_Printf("    Port %u: TYPE_C=0x%08X PD=0x%08X ALT=0x%02X %s\r\n",
                             (unsigned)i,
                             (unsigned)hpiState.typeCStatus,
                             (unsigned)hpiState.pdStatus,
                             (unsigned)hpiState.altModeStatus,
                             hpiState.connected ? "CONNECTED" : "detached");

                /* Pack into APU proxy to verify the live pipeline */
                UsbPd_ApuProxy_Pack(i, &hpiState, NULL_PTR);
                UsbPd_ApuProxy_DumpPort(i);
            }
            else
            {
                err++;
                Debug_Printf("    Port %u: FAIL — HPI read error\r\n",
                             (unsigned)i);
            }
            Tlf35585_ServiceWdt();
        }
    }

    Debug_Printf("[TEST:USBPD_LIVE] %s\r\n", prv_Result(err));
    return err;
}

/* ================================================================== */
/*  Run all                                                           */
/* ================================================================== */
 
uint32 SelfTest_RunAll(void)
{
    uint32 total = 0u;
    uint32 pass  = 0u;
    uint32 fail  = 0u;
    uint32 skip  = 0u;
 
    Debug_Print("\r\n========================================\r\n");
    Debug_Print(" SELF-TEST SUITE\r\n");
    Debug_Print("========================================\r\n\r\n");
 
#define RUN_TEST(name, fn) \
    do { \
        uint32 _r; \
        total++; \
        _r = (fn)(); \
        if (_r == SELFTEST_SKIP) { skip++; } \
        else if (_r == 0u) { pass++; } \
        else { fail++; } \
        Debug_Print("\r\n"); \
        Tlf35585_ServiceWdt(); \
    } while (0)
 
    RUN_TEST("CRC",     SelfTest_Crc);
    RUN_TEST("SWAP",    SelfTest_Swap);
    RUN_TEST("FUSA",    SelfTest_Fusa);
    RUN_TEST("SOTA",    SelfTest_Sota);
    RUN_TEST("FWUP",    SelfTest_FwUpdate);
    RUN_TEST("USBPD",   SelfTest_UsbPd);
    RUN_TEST("PM",      SelfTest_Pm);
    RUN_TEST("HPD",       SelfTest_UsbPdHpd);
    RUN_TEST("TOPO",      SelfTest_UsbPdTopology);
    RUN_TEST("USBPD_EDGE", SelfTest_UsbPdEdgeCases);
    RUN_TEST("USBPD_LIVE",  SelfTest_UsbPdLive);
    RUN_TEST("HANDOFF",     SelfTest_UsbPdHandoff);
 
#undef RUN_TEST
 
    Debug_Print("========================================\r\n");
    Debug_Printf(" RESULTS: %u/%u passed, %u skipped, %u failed\r\n",
                 (unsigned)pass, (unsigned)total, (unsigned)skip, (unsigned)fail);
    Debug_Print("========================================\r\n");
 
    return fail;
}
 

uint32 SelfTest_UsbPdCfg(void)
{
    uint32 err = 0u;

    Debug_Print("[TEST:USBPD_CFG] Config save/load round-trip...\r\n");

    /* Save current config */
    uint8 saveResult = UsbPd_Cfg_SaveToDFlash();
    if (saveResult != 0u)
    {
        Debug_Printf("[TEST:USBPD_CFG] FAIL: save returned %u\r\n",
                     (unsigned)saveResult);
        return 1u;
    }

    /* Load it back */
    uint8 loadResult = UsbPd_Cfg_LoadFromDFlash();
    if (loadResult != 0u)
    {
        Debug_Printf("[TEST:USBPD_CFG] FAIL: load returned %u\r\n",
                     (unsigned)loadResult);
        return 1u;
    }

    /* Verify fields */
    const UsbPd_SysCfg_t *cfg = UsbPd_Cfg_GetSysCfg();
    if (cfg->magic != USBPD_CFG_MAGIC) { err++; Debug_Print("    FAIL: magic\r\n"); }
    if (cfg->apuSlvAddr0 != 0x54u)     { err++; Debug_Print("    FAIL: slvAddr0\r\n"); }
    if (cfg->apuSlvAddr1 != 0x58u)     { err++; Debug_Print("    FAIL: slvAddr1\r\n"); }

    UsbPd_Cfg_Dump();

    Debug_Printf("[TEST:USBPD_CFG] %s\r\n", prv_Result(err));
    return err;
}


/*
 * Phase 3: exercise the 0xE0 PD-to-EC hand-off state machine against the APU
 * stub, with zero stub delay so the request completes within this call.
 *
 * This is a bench self-test: it injects synthetic requests (testBypass path,
 * no I2C) and steps UsbPd_Handoff_Run() by hand, so it must not be run while
 * live PD traffic is driving the same per-port records.
 *
 *   1. Stub = COMPLETE, delay 0: inject -> Run -> expect IDLE, completions+1.
 *   2. Stub = TIMEOUT,  delay 0: inject -> Run -> expect IDLE, timeouts+1.
 */
uint32 SelfTest_UsbPdHandoff(void)
{
    uint32 err = 0u;
    uint8  i;
    UsbPd_HofStatus_t before;
    UsbPd_HofStatus_t after;
    uint8  pl[USBPD_HOF_PAYLOAD_LEN] = { 0u, 0x01u, 0x00u, 0x00u, 0x00u };

    Debug_Print("[TEST:HOF] 0xE0 hand-off state machine (APU stubbed)...\r\n");

    /* --- Completion path --- */
    UsbPd_Handoff_GetStatus(0u, &before);
    UsbPd_Handoff_SetApuStub(USBPD_APU_STUB_COMPLETE, 0u);
    UsbPd_Handoff_InjectRequest(0u, pl);
    for (i = 0u; i < 4u; i++) { UsbPd_Handoff_Run(); }
    UsbPd_Handoff_GetStatus(0u, &after);
    if (after.state != USBPD_HOF_IDLE)
    {
        err++;
        Debug_Printf("    FAIL complete: state=%u (want IDLE)\r\n",
                     (unsigned)after.state);
    }
    if (after.completions != (before.completions + 1u))
    {
        err++;
        Debug_Print("    FAIL: completion not counted\r\n");
    }

    /* --- Timeout path --- */
    UsbPd_Handoff_GetStatus(0u, &before);
    UsbPd_Handoff_SetApuStub(USBPD_APU_STUB_TIMEOUT, 0u);
    UsbPd_Handoff_InjectRequest(0u, pl);
    for (i = 0u; i < 4u; i++) { UsbPd_Handoff_Run(); }
    UsbPd_Handoff_GetStatus(0u, &after);
    if (after.state != USBPD_HOF_IDLE)
    {
        err++;
        Debug_Printf("    FAIL timeout: state=%u (want IDLE)\r\n",
                     (unsigned)after.state);
    }
    if (after.timeouts != (before.timeouts + 1u))
    {
        err++;
        Debug_Print("    FAIL: timeout not counted\r\n");
    }

    /* Restore the default stub (complete, 20 ms) so later tests/live use
     * the normal behaviour. */
    UsbPd_Handoff_SetApuStub(USBPD_APU_STUB_COMPLETE, 20u);

    Debug_Printf("[TEST:HOF] %s\r\n", prv_Result(err));
    return err;
}




/* ================================================================== */
/*  CLI dispatch                                                      */
/* ================================================================== */
 
void SelfTest_CliDispatch(const char *args)
{
    args = prv_SkipSpaces(args);
 
    if (*args == '\0' || prv_StrEq(args, "all"))
        SelfTest_RunAll();
    else if (prv_StrEq(args, "crc"))
        SelfTest_Crc();
    else if (prv_StrEq(args, "sota"))
        SelfTest_Sota();
    else if (prv_StrEq(args, "swap"))
        SelfTest_Swap();
    else if (prv_StrEq(args, "fusa"))
        SelfTest_Fusa();
    else if (prv_StrEq(args, "pm"))
        SelfTest_Pm();
    else if (prv_StrEq(args, "usbpd"))
        SelfTest_UsbPd();
    else if (prv_StrEq(args, "fusa-live"))
        SelfTest_FusaLive();
    else if (prv_StrEq(args, "fusa-alert"))
        SelfTest_FusaAlert();
    else if (prv_StrEq(args, "fwup"))
        SelfTest_FwUpdate();
    else if (prv_StrEq(args, "updconf"))
        SelfTest_UsbPdCfg();
    else if (prv_StrEq(args, "usbpd_live"))
        SelfTest_UsbPdLive();
    else if (prv_StrEq(args, "handoff"))
        SelfTest_UsbPdHandoff();
    else if (prv_StrEq(args, "nvlog"))
        SelfTest_NvLogStress();
    else if (prv_StrEq(args, "nvlog-arm"))
        SelfTest_NvLogArm(TRUE);
    else if (prv_StrEq(args, "nvlog-arm-crash"))
        SelfTest_NvLogArm(FALSE);
    else if (prv_StrEq(args, "nvlog-verify"))
        SelfTest_NvLogVerify();
    else if (prv_StrEq(args, "nvlog-ring"))
        SelfTest_NvLogRing();
    else
        Debug_Print("  Usage: selftest [all|crc|sota|swap|fusa|pm|usbpd|fusa-live|fusa-alert|fwup|updconf|usbpd_live|handoff"
                    "|nvlog|nvlog-arm|nvlog-arm-crash|nvlog-verify|nvlog-ring]\r\n");
}