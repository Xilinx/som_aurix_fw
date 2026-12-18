/**
 * @file    DFlash.c
 * @brief   DFlash0 read/write/erase driver for TC387
 *
 * Implementation follows the iLLD Flash_Programming code example
 * pattern from [CODE-EX].  DFlash operations do NOT require
 * relocation to PSPR (unlike PFlash) because the DMU command
 * interface for DFlash is independent of the PFlash bank the
 * CPU is executing from.
 *
 * Command sequences (TC3xx UM Part 1, DMU chapter):
 *   Write page : D0BUSY clear? -> Clear Status -> Enter Page Mode ->
 *                wait DFPAGE (fail on SQER/PROER) -> Load Page ->
 *                Write Page -> wait OPERATION.PROG or D0BUSY ->
 *                >= 2 fFSI cycles -> wait D0BUSY = 0 (2 ms) ->
 *                ERRSR OPER/SQER/PROER/PVER clear?
 *   Write call : all pages, then read the range back and compare.
 *   Erase      : D0BUSY clear? -> Clear Status -> Erase Logical Sector
 *                Range -> wait OPERATION.ERASE or D0BUSY ->
 *                >= 2 fFSI cycles -> wait D0BUSY = 0 (2 s) ->
 *                ERRSR OPER/SQER/PROER/EVER clear?
 *   Read       : direct memory-mapped access (pointer dereference)
 *
 * After a failed command the DMU is returned to read mode (Reset to
 * Read).  After a timeout nothing is issued: the driver latches
 * degraded and every later command returns DFLASH_ERR_BUSY until the
 * DMU stops reporting D0BUSY.
 */

#include "DFlash.h"
#include "IfxFlash.h"
#include "IfxDmu_reg.h"
#include "IfxScuWdt.h"
#include "IfxCpu.h"
#include "Stm_Timer.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/*  Private constants                                                 */
/* ------------------------------------------------------------------ */
#define FLASH_MODULE        0                       /* PMU module 0   */

#define ERRSR_OPER          0x01U
#define ERRSR_SQER          0x02U
#define ERRSR_PROER         0x04U
#define ERRSR_PVER          0x08U
#define ERRSR_EVER          0x10U
#define ERRSR_SEQ_FAIL      (ERRSR_SQER | ERRSR_PROER)
#define ERRSR_PROG_FAIL     (ERRSR_OPER | ERRSR_SQER | ERRSR_PROER | ERRSR_PVER)
#define ERRSR_ERASE_FAIL    (ERRSR_OPER | ERRSR_SQER | ERRSR_PROER | ERRSR_EVER)

#define OPERATION_PROG      0x01U
#define OPERATION_ERASE     0x02U

#define NO_CORE             0xFFU
#define KEEPALIVE_PERIOD_US 1000U

/* ------------------------------------------------------------------ */
/*  Shared state (all cores; .ipc_shared is non-cached, not zeroed)   */
/* ------------------------------------------------------------------ */
typedef struct
{
    IfxCpu_mutexLock lock;          /* 0 = free, 1 = held             */
    volatile uint32  lockCore;      /* holder, NO_CORE when free      */
    volatile uint32  owner;         /* DFlash0 command owner core     */
    volatile uint32  degraded;      /* 1 after any DMU timeout        */
    volatile uint32  lastErrsr;     /* ERRSR at the last failure      */
} DFlash_Shared_t;

static DFlash_Shared_t g_dflash __attribute__((section(".ipc_shared")));

static void (*s_keepAlive)(void) = NULL_PTR;   /* CPU0 only */
static uint64 s_lastKeepAliveUs   = 0U;        /* CPU0 only */

/* Saved DMU_HF_ECCC across an ECC guard (owner core, scan only) */
static uint32 s_ecccSaved = 0U;

/* ------------------------------------------------------------------ */
/*  Private helpers                                                   */
/* ------------------------------------------------------------------ */

/** Check that an address falls within the DFlash0 user data region. */
static boolean isInRange(uint32 addr, uint32 len)
{
    if (addr < DFLASH0_BASE)                return FALSE;
    if ((addr + len) > DFLASH0_END)         return FALSE;
    return TRUE;
}

/** Check 8-byte page alignment. */
static boolean isPageAligned(uint32 addr)
{
    return ((addr & (DFLASH0_PAGE_SIZE - 1U)) == 0U);
}

/** Check 4 KB sector alignment. */
static boolean isSectorAligned(uint32 addr)
{
    return ((addr & (DFLASH0_SECTOR_SIZE - 1U)) == 0U);
}

static boolean prv_D0Busy(void)
{
    return (DMU_HF_STATUS.B.D0BUSY != 0U);
}

static void prv_KeepAlive(uint64 nowUs)
{
    if ((s_keepAlive != NULL_PTR) && (IfxCpu_getCoreIndex() == 0U)
        && ((nowUs - s_lastKeepAliveUs) >= KEEPALIVE_PERIOD_US))
    {
        s_lastKeepAliveUs = nowUs;
        s_keepAlive();
    }
}

/** Wait for D0BUSY = 0 for at most limitUs.  FALSE on timeout. */
static boolean prv_WaitIdle(uint32 limitUs)
{
    uint64 start = Stm_GetTimeMicros();

    while (prv_D0Busy())
    {
        uint64 now = Stm_GetTimeMicros();

        if ((now - start) > (uint64)limitUs)
        {
            return FALSE;
        }
        prv_KeepAlive(now);
    }
    return TRUE;
}

/**
 * Wait until the DMU has accepted a Write Page / Erase command:
 * OPERATION.PROG / ERASE set (or D0BUSY already up).  FALSE on a
 * sequence or protection error, or if nothing starts within 2 ms.
 */
static boolean prv_WaitStarted(uint32 opBit)
{
    uint64 start = Stm_GetTimeMicros();

    for (;;)
    {
        if (((DMU_HF_OPERATION.U & opBit) != 0U) || prv_D0Busy())
        {
            break;
        }
        if ((DMU_HF_ERRSR.U & ERRSR_SEQ_FAIL) != 0U)
        {
            return FALSE;
        }
        if ((Stm_GetTimeMicros() - start) > (uint64)DFLASH_PAGE_TIMEOUT_US)
        {
            return FALSE;
        }
    }

    /* D0BUSY may lag the command by up to 2 fFSI cycles; two SPB
     * register reads take longer than that.                          */
    (void)DMU_HF_STATUS.U;
    (void)DMU_HF_STATUS.U;
    return TRUE;
}

/** Record the failure and put the DMU back in read mode. */
static DFlash_Status_t prv_Fail(DFlash_Status_t status)
{
    g_dflash.lastErrsr = DMU_HF_ERRSR.U;
    if (!prv_D0Busy())
    {
        IfxFlash_resetToRead(FLASH_MODULE);
    }
    return status;
}

static DFlash_Status_t prv_Timeout(void)
{
    g_dflash.lastErrsr = DMU_HF_ERRSR.U;
    g_dflash.degraded  = 1U;
    return DFLASH_ERR_TIMEOUT;
}

/**
 * Claim the DMU for one write/erase call.  The lock holder (NvLog
 * pass or CPU0 fallback) passes straight through; otherwise only the
 * owner core may take the lock.
 */
static DFlash_Status_t prv_Begin(boolean *pTook)
{
    uint32 core = IfxCpu_getCoreIndex();

    *pTook = FALSE;
    if ((g_dflash.lock != 0U) && (g_dflash.lockCore == core))
    {
        return DFLASH_OK;
    }
    if (core != g_dflash.owner)
    {
        return DFLASH_ERR_OWNER;
    }
    if (!IfxCpu_acquireMutex(&g_dflash.lock))
    {
        return DFLASH_ERR_BUSY;
    }
    g_dflash.lockCore = core;
    *pTook = TRUE;
    return DFLASH_OK;
}

static void prv_End(boolean took)
{
    if (took)
    {
        DFlash_Unlock();
    }
}

/**
 * @brief  Program one 8-byte page.  The caller holds the lock and
 *         has made sure the page is erased.
 */
static DFlash_Status_t prv_ProgramPage(uint32 pageAddr, uint32 wordL, uint32 wordU)
{
    uint16 password = IfxScuWdt_getSafetyWatchdogPassword();
    uint64 start;

    if (prv_D0Busy())
    {
        return DFLASH_ERR_BUSY;
    }

    IfxFlash_clearStatus(FLASH_MODULE);
    (void)IfxFlash_enterPageMode(pageAddr);

    start = Stm_GetTimeMicros();
    while (DMU_HF_STATUS.B.DFPAGE == 0U)
    {
        if ((DMU_HF_ERRSR.U & ERRSR_SEQ_FAIL) != 0U)
        {
            return prv_Fail(DFLASH_ERR_WRITE);
        }
        if ((Stm_GetTimeMicros() - start) > (uint64)DFLASH_PAGE_TIMEOUT_US)
        {
            return prv_Fail(DFLASH_ERR_WRITE);
        }
    }

    IfxFlash_loadPage2X32(pageAddr, wordL, wordU);

    IfxScuWdt_clearSafetyEndinit(password);
    IfxFlash_writePage(pageAddr);
    IfxScuWdt_setSafetyEndinit(password);

    if (!prv_WaitStarted(OPERATION_PROG))
    {
        return prv_Fail(DFLASH_ERR_WRITE);
    }
    if (!prv_WaitIdle(DFLASH_PAGE_TIMEOUT_US))
    {
        return prv_Timeout();
    }
    if ((DMU_HF_ERRSR.U & ERRSR_PROG_FAIL) != 0U)
    {
        return prv_Fail(DFLASH_ERR_WRITE);
    }
    return DFLASH_OK;
}

/* ------------------------------------------------------------------ */
/*  Public API                                                        */
/* ------------------------------------------------------------------ */

void DFlash_Init(void)
{
    g_dflash.lockCore  = NO_CORE;
    g_dflash.owner     = 0U;
    g_dflash.degraded  = 0U;
    g_dflash.lastErrsr = 0U;
    g_dflash.lock      = 0U;
}

void DFlash_SetOwner(uint32 coreIdx)
{
    if (IfxCpu_getCoreIndex() == g_dflash.owner)
    {
        g_dflash.owner = coreIdx;
    }
}

uint32 DFlash_GetOwner(void)
{
    return g_dflash.owner;
}

boolean DFlash_TryLock(void)
{
    uint32 core = IfxCpu_getCoreIndex();

    if ((g_dflash.lock != 0U) && (g_dflash.lockCore == core))
    {
        return TRUE;
    }
    if ((core != g_dflash.owner) && (core != 0U))
    {
        return FALSE;
    }
    if (!IfxCpu_acquireMutex(&g_dflash.lock))
    {
        return FALSE;
    }
    g_dflash.lockCore = core;
    return TRUE;
}

void DFlash_Unlock(void)
{
    if (g_dflash.lockCore == IfxCpu_getCoreIndex())
    {
        g_dflash.lockCore = NO_CORE;
        IfxCpu_releaseMutex(&g_dflash.lock);
    }
}

boolean DFlash_IsLockedByOther(void)
{
    return ((g_dflash.lock != 0U) && (g_dflash.lockCore != IfxCpu_getCoreIndex()));
}

boolean DFlash_BreakLock(void)
{
    if (IfxCpu_getCoreIndex() != 0U)
    {
        return FALSE;
    }
    if (!prv_WaitIdle(DFLASH_ERASE_TIMEOUT_US))
    {
        (void)prv_Timeout();
        return FALSE;
    }
    (void)IfxCpu_acquireMutex(&g_dflash.lock);   /* held: take it over */
    g_dflash.lockCore = 0U;

    IfxFlash_clearStatus(FLASH_MODULE);
    IfxFlash_resetToRead(FLASH_MODULE);
    return TRUE;
}

void DFlash_RegisterKeepAlive(void (*cb)(void))
{
    s_keepAlive = cb;
}

boolean DFlash_IsDegraded(void)
{
    return (g_dflash.degraded != 0U);
}

uint32 DFlash_GetLastErrsr(void)
{
    return g_dflash.lastErrsr;
}

void DFlash_EccGuardBegin(void)
{
    Ifx_DMU_HF_ECCC tmp;

    s_ecccSaved = DMU_HF_ECCC.U;
    tmp.U = s_ecccSaved;
    tmp.B.TRAPDIS = 3U;     /* 0b11: uncorrectable ECC read does not trap */
    DMU_HF_ECCC.U = tmp.U;
}

void DFlash_EccGuardEnd(void)
{
    DMU_HF_ECCC.U = s_ecccSaved;
}

DFlash_Status_t DFlash_Read(uint32 addr, void *pDest, uint32 len)
{
    if (!isInRange(addr, len))
    {
        return DFLASH_ERR_RANGE;
    }

    /* DFlash is memory-mapped; a simple memcpy is sufficient.
     * Erased DFlash reads as 0x00 without ECC errors.              */
    memcpy(pDest, (const void *)addr, len);

    return DFLASH_OK;
}

DFlash_Status_t DFlash_Write(uint32 addr, const void *pSrc, uint32 len)
{
    const uint8 *src = (const uint8 *)pSrc;
    uint32 remaining = len;
    uint32 currentAddr = addr;
    DFlash_Status_t status;
    boolean took;

    /* Validate inputs */
    if (!isPageAligned(addr))
    {
        return DFLASH_ERR_ALIGN;
    }
    /* Round up len to full pages for range check */
    uint32 totalLen = ((len + DFLASH0_PAGE_SIZE - 1U) / DFLASH0_PAGE_SIZE) * DFLASH0_PAGE_SIZE;
    if (!isInRange(addr, totalLen))
    {
        return DFLASH_ERR_RANGE;
    }

    status = prv_Begin(&took);
    if (status != DFLASH_OK)
    {
        return status;
    }

    /* Write page by page (8 bytes each) */
    while (remaining > 0U)
    {
        uint32 wordL = 0U;
        uint32 wordU = 0U;
        uint32 chunk = (remaining >= DFLASH0_PAGE_SIZE) ? DFLASH0_PAGE_SIZE : remaining;

        /* Pack up to 8 bytes into two 32-bit words.
         * If fewer than 8 bytes remain, the rest stays 0x00
         * (which is the erase value, so no ECC issue).              */
        memcpy(&wordL, src, (chunk > 4U) ? 4U : chunk);
        if (chunk > 4U)
        {
            memcpy(&wordU, src + 4U, chunk - 4U);
        }

        status = prv_ProgramPage(currentAddr, wordL, wordU);
        if (status != DFLASH_OK)
        {
            break;
        }

        currentAddr += DFLASH0_PAGE_SIZE;
        src         += DFLASH0_PAGE_SIZE;
        remaining   -= chunk;
    }

    if ((status == DFLASH_OK) && (memcmp((const void *)addr, pSrc, len) != 0))
    {
        status = DFLASH_ERR_VERIFY;
    }

    prv_End(took);
    return status;
}

DFlash_Status_t DFlash_EraseSectors(uint32 addr, uint32 numSectors)
{
    uint16 password;
    DFlash_Status_t status;
    boolean took;

    if (!isSectorAligned(addr))                             return DFLASH_ERR_ALIGN;
    if (!isInRange(addr, numSectors * DFLASH0_SECTOR_SIZE)) return DFLASH_ERR_RANGE;

    status = prv_Begin(&took);
    if (status != DFLASH_OK)
    {
        return status;
    }

    if (prv_D0Busy())
    {
        status = DFLASH_ERR_BUSY;
    }
    else
    {
        password = IfxScuWdt_getSafetyWatchdogPassword();

        IfxFlash_clearStatus(FLASH_MODULE);
        IfxScuWdt_clearSafetyEndinit(password);
        IfxFlash_eraseMultipleSectors(addr, numSectors);
        IfxScuWdt_setSafetyEndinit(password);

        if (!prv_WaitStarted(OPERATION_ERASE))
        {
            status = prv_Fail(DFLASH_ERR_ERASE);
        }
        else if (!prv_WaitIdle(DFLASH_ERASE_TIMEOUT_US))
        {
            status = prv_Timeout();
        }
        else if ((DMU_HF_ERRSR.U & ERRSR_ERASE_FAIL) != 0U)
        {
            status = prv_Fail(DFLASH_ERR_ERASE);
        }
        else
        {
            status = DFLASH_OK;
        }
    }

    prv_End(took);
    return status;
}

DFlash_Status_t DFlash_ReadSotaMeta(DFlash_SotaMeta_t *pMeta)
{
    return DFlash_Read(DFLASH_SOTA_ADDR, pMeta, sizeof(DFlash_SotaMeta_t));
}

DFlash_Status_t DFlash_WriteSotaMeta(const DFlash_SotaMeta_t *pMeta)
{
    DFlash_Status_t status;

    status = DFlash_EraseSectors(DFLASH_SOTA_ADDR, 1U);
    if (status != DFLASH_OK) return status;

    /* DFlash_Write reads the range back before returning OK.  Callers
     * (FwUpdate, BootValid) rely on this result to decide whether an
     * update is staged or committed.                                  */
    return DFlash_Write(DFLASH_SOTA_ADDR, pMeta, sizeof(DFlash_SotaMeta_t));
}
