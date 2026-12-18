/**
 * @file    NvLog.c
 * @brief   Non-volatile event logging to DFlash0
 *
 * See NvLog.h for architecture description and DFlash layout.
 */

#include "NvLog.h"
#include "DFlash.h"
#include "Ipc.h"
#include "IfxCpu.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include <string.h>

/* ================================================================== */
/*  Internal constants                                                */
/* ================================================================== */

/* Byte offset within a slot where events start (after header) */
#define EVENTS_OFFSET       HEADER_SIZE

/* Header pages for the two-step write (see NvLog.h). */
#define HDR_OFS_COUNT       8u      /* eventCount, sealMagic        */
#define HDR_OFS_SEALTIME    16u     /* sealTimestamp, shutdownType  */

/* BOOT event payload: data[1] previous slot, data[2] how it ended */
#define NVLOG_PREV_NONE         0xFFu
#define NVLOG_VERDICT_UNCLEAN   0u
#define NVLOG_VERDICT_CLEAN     1u
#define NVLOG_VERDICT_EMPTY     2u
#define NVLOG_VERDICT_SUSPECT   3u   /* corrupt records present: do not trust clean/crash */

#define NVLOG_NUM_CORES         4u
#define RING_MASK               (NVLOG_RING_ENTRIES - 1u)
#define NVLOG_SHARED_MAGIC      0x4E565348u     /* "NVSH" */

/* nvlogOwner states (same pattern as uartOwner) */
#define OWN_CPU0                0u
#define OWN_CPU2_REQ            1u
#define OWN_CPU0_RELEASED       2u
#define OWN_CPU2                3u

/* Events written per pass.  CPU0 also serves the TLF window, so it
 * takes small batches (about 0.3-0.5 ms per event). */
#define DRAIN_MAX_CPU0          16u
#define DRAIN_MAX               (NVLOG_NUM_CORES * NVLOG_RING_ENTRIES)

#ifndef NVLOG_FLUSH_RETRY_MAX
#define NVLOG_FLUSH_RETRY_MAX   3u   /* positions tried per event before dropping it */
#endif

typedef char NvLog_AssertRingPow2[((NVLOG_RING_ENTRIES & RING_MASK) == 0u) ? 1 : -1];

/* ================================================================== */
/*  Shared state: per-core rings (.ipc_shared, non-cached, not zeroed) */
/* ================================================================== */

/*
 * Each field has exactly one writer:
 *   producer core   head, drops, highWater, pushed, rateLimited,
 *                   urgentSeq, flushSeq, sealSeq/Type/Ms, sessionSeals
 *   consumer        tail, urgentAck, flushAck, sealAck
 * The consumer is whichever core holds the DFlash lock while draining.
 */
typedef struct
{
    volatile uint32 head;
    volatile uint32 tail;
    volatile uint32 drops;
    volatile uint32 highWater;
    volatile uint32 pushed;
    volatile uint32 rateLimited;
    volatile uint32 urgentSeq;
    volatile uint32 urgentAck;
    volatile uint32 flushSeq;
    volatile uint32 flushAck;
    volatile uint32 sealSeq;
    volatile uint32 sealType;
    volatile uint32 sealMs;
    volatile uint32 sealAck;
    volatile uint32 sessionSeals;
    volatile uint32 reportedDrops;
    NvLog_Event_t   buf[NVLOG_RING_ENTRIES];
} NvLog_Ring_t;

typedef struct
{
    volatile uint32 magic;
    volatile uint32 cpu2HbMs;        /* CPU2: last NvLog activity        */
    volatile uint32 fallbackSeq;     /* CPU0 fallback: bumped per batch  */
    volatile uint32 fallbackWrites;  /* CPU0 fallback                    */
    volatile uint32 fallbackSkips;   /* CPU0 fallback                    */
    volatile uint32 inlineSeals;     /* owner                            */
    NvLog_Ring_t    ring[NVLOG_NUM_CORES];
} NvLog_Shared_t;

static NvLog_Shared_t g_nvShared __attribute__((section(".ipc_shared")));

/* ================================================================== */
/*  Consumer state (touched only while holding the DFlash lock, or by  */
/*  the owner during Init)                                            */
/* ================================================================== */

static volatile boolean s_initialised   = FALSE;
static uint8            s_activeSlot    = 0u;
static uint32           s_bootCounter   = 0u;
static uint32           s_eventsInSlot  = 0u;   /* Records written to active slot this session */
static uint32           s_writePos      = 0u;   /* Physical record position of the next write */
static uint32           s_seq32         = 0u;   /* 32-bit record sequence (stamped into reserved) */
static boolean          s_wrapped       = FALSE; /* ring has recycled at least once */
static boolean          s_hdrSealed     = FALSE; /* header seal pages programmed */
static uint32           s_seenFallback  = 0u;   /* fallbackSeq the owner last re-scanned at */

static uint32           s_lastFlushMs   = 0u;
static uint32           s_flushCount    = 0u;
static uint32           s_flushErrors   = 0u;
static uint32           s_writeDrops    = 0u;
static uint32           s_slotFullDrops = 0u;
static volatile uint8   s_lastEvtType   = 0u;

/* CPU0 fallback timer */
static boolean          s_fbArmed       = FALSE;
static uint32           s_fbSinceMs     = 0u;

/* ================================================================== */
/*  Rate limit (per event type; each type has a single producer core)  */
/* ================================================================== */
typedef struct
{
    uint8  type;
    uint32 minMs;
} NvLog_RateCfg_t;

static const NvLog_RateCfg_t s_rateCfg[] =
{
    { NVLOG_EVT_USBPD_HPD,         NVLOG_RATE_HPD_MS     },
    { NVLOG_EVT_THERMAL_WARN,      NVLOG_RATE_THERMAL_MS },
    { NVLOG_EVT_THERMAL_CLEAR,     NVLOG_RATE_THERMAL_MS },
    { NVLOG_EVT_THERMAL_APML_FAIL, NVLOG_RATE_THERMAL_MS },
};
#define RATE_COUNT  (sizeof(s_rateCfg) / sizeof(s_rateCfg[0]))

static boolean s_rateArmed[RATE_COUNT];
static uint32  s_rateLastMs[RATE_COUNT];
static uint32  s_rateSuppressed[RATE_COUNT];

/* ================================================================== */
/*  Private helpers                                                   */
/* ================================================================== */

typedef char NvLog_AssertEvt32[(sizeof(NvLog_Event_t)   == 32u) ? 1 : -1];
typedef char NvLog_AssertHdr32[(sizeof(NvLog_SlotHeader_t) == 32u) ? 1 : -1];

/** Get the DFlash base address for a given slot index. */
static uint32 prv_SlotAddr(uint8 slotIdx)
{
    return DFLASH_CRASHLOG_ADDR + ((uint32)slotIdx * SLOT_SIZE);
}

/* ------------------------------------------------------------------ */
/*  Ring geometry helpers (ring positions are NVLOG_RING_FIRST..LAST) */
/* ------------------------------------------------------------------ */

/** Ring sector (1..7) that holds a ring position. */
static uint32 prv_RingSec(uint32 pos)
{
    return (pos + 1u) / NVLOG_RECORDS_PER_SECTOR;
}

/** TRUE if a ring position is the first record of its sector. */
static boolean prv_RingSectorStart(uint32 pos)
{
    return (((pos + 1u) % NVLOG_RECORDS_PER_SECTOR) == 0u);
}

/** Next ring position, wrapping NVLOG_RING_LAST -> NVLOG_RING_FIRST. */
static uint32 prv_RingNext(uint32 pos)
{
    return (pos >= NVLOG_RING_LAST) ? NVLOG_RING_FIRST : (pos + 1u);
}

/** Previous ring position, wrapping NVLOG_RING_FIRST -> NVLOG_RING_LAST. */
static uint32 prv_RingPrev(uint32 pos)
{
    return (pos <= NVLOG_RING_FIRST) ? NVLOG_RING_LAST : (pos - 1u);
}

/** XOR of every 32-bit word of the record except the checksum itself. */
static uint32 prv_Checksum(const NvLog_Event_t *pEvt)
{
    const uint32 *w = (const uint32 *)pEvt;
    uint32 sum = 0u;
    uint32 i;
    for (i = 0u; i < (sizeof(NvLog_Event_t) / 4u); i++)
    {
        if (&w[i] != &pEvt->checksum)      /* skip the field, wherever it is */
            sum ^= w[i];
    }
    return sum;
}

static void prv_CopyEvent(volatile uint32 *dst, const volatile uint32 *src)
{
    uint32 i;
    for (i = 0u; i < (sizeof(NvLog_Event_t) / 4u); i++)
    {
        dst[i] = src[i];
    }
}

/** Read a slot header from DFlash. */
static NvLog_Status_t prv_ReadSlotHeader(uint8 slotIdx, NvLog_SlotHeader_t *pHdr)
{
    uint32 addr = prv_SlotAddr(slotIdx);
    DFlash_Status_t ds = DFlash_Read(addr, pHdr, HEADER_SIZE);
    return (ds == DFLASH_OK) ? NVLOG_OK : NVLOG_ERR_DFLASH;
}

/** Program header bytes 0-7 (magic, boot counter) of a freshly erased slot. */
static NvLog_Status_t prv_WriteHeaderBoot(uint8 slotIdx, uint32 bootCounter)
{
    uint32 page[2] = { NVLOG_SLOT_MAGIC, bootCounter };
    DFlash_Status_t ds = DFlash_Write(prv_SlotAddr(slotIdx), page, sizeof(page));
    return (ds == DFLASH_OK) ? NVLOG_OK : NVLOG_ERR_DFLASH;
}

/**
 * Program the header seal fields, once per slot: bytes 16-23 first, then
 * bytes 8-15 (with the seal magic) in a separate call, so the magic is
 * the last thing written.  Pages that already hold data are left alone.
 */
static NvLog_Status_t prv_WriteHeaderSeal(uint8 shutdownType, uint32 sealMs)
{
    uint32 base = prv_SlotAddr(s_activeSlot);
    uint32 cur[4];
    uint32 timePage[2];
    uint32 countPage[2];

    if (s_hdrSealed) return NVLOG_OK;
    s_hdrSealed = TRUE;     /* a failed program is not retried on the same page */

    if (DFlash_Read(base + HDR_OFS_COUNT, cur, sizeof(cur)) != DFLASH_OK)
        return NVLOG_ERR_DFLASH;
    if ((cur[0] | cur[1] | cur[2] | cur[3]) != 0u)
        return NVLOG_OK;

    timePage[0]  = sealMs;
    timePage[1]  = (uint32)shutdownType;
    countPage[0] = s_eventsInSlot;
    countPage[1] = NVLOG_SLOT_SEALED;

    if (DFlash_Write(base + HDR_OFS_SEALTIME, timePage, sizeof(timePage)) != DFLASH_OK)
        return NVLOG_ERR_DFLASH;
    if (DFlash_Write(base + HDR_OFS_COUNT, countPage, sizeof(countPage)) != DFLASH_OK)
        return NVLOG_ERR_DFLASH;
    return NVLOG_OK;
}

/** Erase all sectors in a slot (one multi-sector command). */
static NvLog_Status_t prv_EraseSlot(uint8 slotIdx)
{
    uint32 addr = prv_SlotAddr(slotIdx);
    DFlash_Status_t ds = DFlash_EraseSectors(addr, SECTORS_PER_SLOT);
    return (ds == DFLASH_OK) ? NVLOG_OK : NVLOG_ERR_DFLASH;
}

/** Get event type name for debug printing. */
static const char *prv_EventName(uint8 evt)
{
    switch (evt)
    {
        case NVLOG_EVT_BOOT:              return "BOOT";
        case NVLOG_EVT_SHUTDOWN_GRACEFUL: return "SHUT_GRACE";
        case NVLOG_EVT_SHUTDOWN_FORCED:   return "SHUT_FORCE";
        case NVLOG_EVT_SHUTDOWN_WDT:      return "SHUT_WDT";
        case NVLOG_EVT_SHUTDOWN_FAULT:    return "SHUT_FAULT";
        case NVLOG_EVT_SHUTDOWN_THERMAL:  return "SHUT_THERM";
        case NVLOG_EVT_SHUTDOWN_OPERATOR: return "SHUT_OPER";
        case NVLOG_EVT_SESSION_START:     return "SESSION";
        case NVLOG_EVT_STATE_CHANGE:      return "STATE";
        case NVLOG_EVT_RESET_COLD:        return "RST_COLD";
        case NVLOG_EVT_RESET_WARM:        return "RST_WARM";
        case NVLOG_EVT_RESET_CF9:         return "RST_CF9";
        case NVLOG_EVT_FAULT_PG_TIMEOUT:  return "PG_TIMEOUT";
        case NVLOG_EVT_FAULT_PG_LOSS:     return "PG_LOSS";
        case NVLOG_EVT_FAULT_VOLTAGE:     return "VOLT_FAULT";
        case NVLOG_EVT_FAULT_THERMTRIP:   return "THERMTRIP";
        case NVLOG_EVT_FAULT_BIOS:        return "BIOS_FAIL";
        case NVLOG_EVT_FAULT_RETRY:       return "RETRY";
        case NVLOG_EVT_FAULT_LATCHOFF:    return "LATCHOFF";
        case NVLOG_EVT_THERMAL_WARN:      return "THERM_WARN";
        case NVLOG_EVT_THERMAL_ERROR:     return "THERM_ERR";
        case NVLOG_EVT_THERMAL_CLEAR:     return "THERM_CLR";
        case NVLOG_EVT_THERMAL_APML_FAIL: return "APML_FAIL";
        case NVLOG_EVT_PMIC_FAULT:        return "PMIC_FAULT";
        case NVLOG_EVT_PMIC_WDT_MISS:     return "PMIC_WDT";
        case NVLOG_EVT_PMIC_SAFE_STATE:   return "PMIC_SS";
        case NVLOG_EVT_PMIC_STATE_CHANGE: return "PMIC_STATE";
        case NVLOG_EVT_USBPD_ATTACH:      return "PD_ATTACH";
        case NVLOG_EVT_USBPD_DETACH:      return "PD_DETACH";
        case NVLOG_EVT_USBPD_CONTRACT:    return "PD_CONTRACT";
        case NVLOG_EVT_USBPD_FAULT:       return "PD_FAULT";
        case NVLOG_EVT_USBPD_HPD:         return "PD_HPD";
        case NVLOG_EVT_MISC_RAPID_SHDN:   return "RAPID_SHDN";
        case NVLOG_EVT_MISC_LID:          return "LID";
        case NVLOG_EVT_MISC_TAMPER:       return "TAMPER";
        case NVLOG_EVT_COMHPC_WDT:        return "COMHPC_WDT";
        case NVLOG_EVT_FWUPDATE_START:    return "FWUP_START";
        case NVLOG_EVT_FWUPDATE_OK:       return "FWUP_OK";
        case NVLOG_EVT_FWUPDATE_FAIL:     return "FWUP_FAIL";
        case NVLOG_EVT_SWAP_TABLE_RESET:  return "SWAP_RESET";
        case NVLOG_EVT_LOG_DROPPED:       return "LOG_DROPPED";
        case NVLOG_EVT_SLOT_SEALED:       return "SEALED";
        case NVLOG_EVT_MARKER:            return "MARKER";
        default:                          return "UNKNOWN";
    }
}

static void prv_ReadEvent(uint8 slot, uint32 idx, NvLog_Event_t *evt)
{
    uint32 addr = prv_SlotAddr(slot) + NVLOG_HEADER_SIZE
                + (idx * (uint32)sizeof(NvLog_Event_t));
    (void)DFlash_Read(addr, evt, sizeof(NvLog_Event_t));
}

static boolean prv_IsBlank(const NvLog_Event_t *pEvt)
{
    const uint32 *w = (const uint32 *)pEvt;
    uint32 i;
    for (i = 0u; i < (sizeof(NvLog_Event_t) / 4u); i++)
    {
        if (w[i] != 0u) return FALSE;
    }
    return TRUE;
}

/* An erased record XORs to 0 and would pass the checksum, so a valid
 * record must also have a non-zero type. */
static NvLog_RecState_t prv_Classify(const NvLog_Event_t *pEvt)
{
    if (prv_IsBlank(pEvt))
        return NVLOG_REC_BLANK;
    if ((pEvt->eventType != 0u) && (pEvt->checksum == prv_Checksum(pEvt)))
        return NVLOG_REC_VALID;
    return NVLOG_REC_CORRUPT;
}

/**
 * Extended scan of one slot.  Walks every record position (never stops at
 * the first blank), so it works for a wrapped ring as well as a linear
 * slot.  The newest record is the one with the highest sequence number;
 * for a Phase-1 slot (all reserved == 0) the ">=" test makes the last
 * valid record in physical order win, preserving Phase-1 behaviour.
 */
typedef struct
{
    uint32  valid;
    uint32  corrupt;
    uint32  bootValid;      /* valid records in the boot head (pos < RING_FIRST) */
    uint32  ringValid;      /* valid records in the ring                          */
    uint8   lastType;       /* type of the newest valid record                    */
    uint32  newestPos;      /* physical position of the newest valid record       */
    uint32  newestSeq;      /* its sequence number                                */
    boolean hasValid;
    boolean wrapped;        /* ring recycled: a ring blank precedes ring data     */
    uint32  firstBlank;     /* first blank position (NVLOG_EVENTS_PER_SLOT = none) */
    uint32  oldestRingPos;  /* first live ring record after the gap (if wrapped)   */
} NvLog_ScanEx_t;

static void prv_ScanEx(uint8 slot, NvLog_ScanEx_t *sx)
{
    uint32 p;
    boolean seenRingBlank = FALSE;
    NvLog_Event_t evt;

    memset(sx, 0, sizeof(*sx));
    sx->firstBlank    = NVLOG_EVENTS_PER_SLOT;
    sx->oldestRingPos = NVLOG_RING_FIRST;

    for (p = 0u; p < NVLOG_EVENTS_PER_SLOT; p++)
    {
        NvLog_RecState_t cls;
        prv_ReadEvent(slot, p, &evt);
        cls = prv_Classify(&evt);

        if (cls == NVLOG_REC_BLANK)
        {
            if (sx->firstBlank == NVLOG_EVENTS_PER_SLOT) sx->firstBlank = p;
            if (p >= NVLOG_RING_FIRST) seenRingBlank = TRUE;
            continue;
        }

        /* non-blank: valid data at a ring position after a ring blank
         * means the ring has recycled at least once */
        if ((p >= NVLOG_RING_FIRST) && seenRingBlank) sx->wrapped = TRUE;

        if (cls == NVLOG_REC_VALID)
        {
            uint32 seq = evt.reserved;
            sx->valid++;
            if (p < NVLOG_RING_FIRST) sx->bootValid++;
            else                      sx->ringValid++;
            if (!sx->hasValid || ((sint32)(seq - sx->newestSeq) >= 0))
            {
                sx->hasValid  = TRUE;
                sx->newestSeq = seq;
                sx->newestPos = p;
                sx->lastType  = evt.eventType;
            }
        }
        else
        {
            sx->corrupt++;
        }
    }

    /* Find the oldest live ring record: the first valid ring position
     * whose ring-predecessor is blank (the single gap->data boundary). */
    if (sx->wrapped && (sx->ringValid > 0u))
    {
        for (p = NVLOG_RING_FIRST; p <= NVLOG_RING_LAST; p++)
        {
            NvLog_Event_t pe;
            prv_ReadEvent(slot, p, &evt);
            if (prv_Classify(&evt) != NVLOG_REC_VALID) continue;
            prv_ReadEvent(slot, prv_RingPrev(p), &pe);
            if (prv_Classify(&pe) == NVLOG_REC_BLANK)
            {
                sx->oldestRingPos = p;
                break;
            }
        }
    }
}

static void prv_Scan(uint8 slot, NvLog_SlotScan_t *pScan)
{
    NvLog_ScanEx_t sx;
    prv_ScanEx(slot, &sx);
    pScan->valid    = sx.valid;
    pScan->corrupt  = sx.corrupt;
    pScan->lastType = sx.lastType;
    pScan->used     = sx.wrapped ? NVLOG_EVENTS_PER_SLOT : sx.firstBlank;
}

/** Visitor for a chronological walk; chronoIdx 0 is the oldest record. */
typedef void (*NvLog_Emit_t)(void *ctx, uint32 chronoIdx, uint32 physPos,
                             const NvLog_Event_t *pEvt);

/**
 * Visit every valid record of a slot oldest-first: boot head in physical
 * order, then the ring.  A linear ring is read physically up to the first
 * blank; a wrapped ring is read circularly from just after the gap, so a
 * mid-ring blank does not end the walk.  Returns the number of records.
 */
static uint32 prv_WalkChrono(uint8 slot, const NvLog_ScanEx_t *sx,
                             NvLog_Emit_t emit, void *ctx)
{
    uint32 idx = 0u;
    uint32 p;
    NvLog_Event_t evt;

    for (p = 0u; p < NVLOG_RING_FIRST; p++)
    {
        prv_ReadEvent(slot, p, &evt);
        if (prv_Classify(&evt) == NVLOG_REC_VALID)
        {
            emit(ctx, idx, p, &evt);
            idx++;
        }
    }

    if (sx->ringValid == 0u) return idx;

    if (!sx->wrapped)
    {
        for (p = NVLOG_RING_FIRST; p <= NVLOG_RING_LAST; p++)
        {
            NvLog_RecState_t cls;
            prv_ReadEvent(slot, p, &evt);
            cls = prv_Classify(&evt);
            if (cls == NVLOG_REC_BLANK) break;
            if (cls == NVLOG_REC_VALID) { emit(ctx, idx, p, &evt); idx++; }
        }
    }
    else
    {
        uint32 steps;
        p = sx->oldestRingPos;
        for (steps = 0u; steps < NVLOG_RING_RECORDS; steps++)
        {
            NvLog_RecState_t cls;
            prv_ReadEvent(slot, p, &evt);
            cls = prv_Classify(&evt);
            if (cls == NVLOG_REC_BLANK) break;
            if (cls == NVLOG_REC_VALID) { emit(ctx, idx, p, &evt); idx++; }
            p = prv_RingNext(p);
        }
    }
    return idx;
}

/** TRUE if the active slot's record position reads back all-zero (erased). */
static boolean prv_PosBlank(uint32 pos)
{
    NvLog_Event_t e;
    prv_ReadEvent(s_activeSlot, pos, &e);
    return prv_IsBlank(&e);
}

static const char *prv_Verdict(const NvLog_SlotScan_t *pScan)
{
    if (pScan->valid == 0u)    return "EMPTY";
    if (pScan->corrupt != 0u)  return "SUSPECT";   /* torn/corrupt records: unreliable */
    return (pScan->lastType == NVLOG_EVT_SLOT_SEALED) ? "CLEAN" : "UNCLEAN";
}

/** Advance the write cursor one position (boot head linear, then ring). */
static void prv_AdvanceCursor(void)
{
    if (s_writePos < NVLOG_RING_FIRST)
    {
        s_writePos++;                       /* 126 -> 127 enters the ring */
    }
    else
    {
        uint32 nxt = prv_RingNext(s_writePos);
        if (nxt == NVLOG_RING_FIRST) s_wrapped = TRUE;
        s_writePos = nxt;
    }
}

/**
 * Keep a blank sector ready ahead of the cursor.  When the cursor sits on
 * the first record of a ring sector, erase the NEXT ring sector if it still
 * holds data (idempotent: a sector already blank is skipped, which saves
 * erase cycles on the first lap).  The single-sector erase blocks the owner
 * for up to ~0.5 s; events produced meanwhile wait in the per-core rings,
 * and no concurrent program is possible on the one DFlash0 bank anyway.
 */
static NvLog_Status_t prv_EnsureWritable(void)
{
    uint32 curSec;
    uint32 nextSec;
    uint32 nextFirstPos;

    if (s_writePos < NVLOG_RING_FIRST)      return NVLOG_OK;   /* boot head */
    if (!prv_RingSectorStart(s_writePos))   return NVLOG_OK;   /* mid-sector */

    curSec       = prv_RingSec(s_writePos);                 /* 1..7 */
    nextSec      = (curSec % NVLOG_RING_SECTORS) + 1u;      /* 7 -> 1 */
    nextFirstPos = (nextSec * NVLOG_RECORDS_PER_SECTOR) - 1u;
    if (prv_PosBlank(nextFirstPos)) return NVLOG_OK;        /* already clear */

    {
        uint32 secAddr = prv_SlotAddr(s_activeSlot) + (nextSec * SECTOR_SIZE);
        DFlash_Status_t ds = DFlash_EraseSectors(secAddr, 1u);
        if ((ds == DFLASH_ERR_BUSY) || (ds == DFLASH_ERR_OWNER))
        {
            return NVLOG_ERR_BUSY;          /* retry on the next pass */
        }
        if (ds != DFLASH_OK)
        {
            Debug_Printf("[NVLOG] ring erase-ahead sec %u failed %u errsr=%02X\r\n",
                         (unsigned)nextSec, (unsigned)ds,
                         (unsigned)DFlash_GetLastErrsr());
            /* degraded: leave it; the later write into that sector fails
             * and the position is skipped */
        }
    }
    return NVLOG_OK;
}

/**
 * Write one record at the current cursor position.
 * NVLOG_ERR_BUSY: nothing was issued, position unchanged (retry later).
 * NVLOG_ERR_DFLASH: the position may be partly programmed and is skipped;
 * the next attempt goes to the following position.
 */
static NvLog_Status_t prv_WriteEventToDFlash(const NvLog_Event_t *evt)
{
    uint32 addr;
    DFlash_Status_t ds;
    NvLog_Status_t es;

    es = prv_EnsureWritable();
    if (es == NVLOG_ERR_BUSY)
    {
        return NVLOG_ERR_BUSY;
    }

    addr = prv_SlotAddr(s_activeSlot) + NVLOG_HEADER_SIZE
         + (s_writePos * (uint32)sizeof(NvLog_Event_t));

    ds = DFlash_Write(addr, evt, sizeof(NvLog_Event_t));
    if ((ds == DFLASH_ERR_BUSY) || (ds == DFLASH_ERR_OWNER))
    {
        return NVLOG_ERR_BUSY;
    }
    if (ds != DFLASH_OK)
    {
        Debug_Printf("[NVLOG] wr fail %u: slot=%u pos=%u errsr=%02X\r\n",
                     (unsigned)ds, (unsigned)s_activeSlot,
                     (unsigned)s_writePos, (unsigned)DFlash_GetLastErrsr());
        prv_AdvanceCursor();                /* skip the bad position */
        return NVLOG_ERR_DFLASH;
    }

    prv_AdvanceCursor();
    s_eventsInSlot++;
    return NVLOG_OK;
}

/** Assign sequence number and checksum, then write, moving past a failure. */
static NvLog_Status_t prv_Commit(NvLog_Event_t *pEvt)
{
    NvLog_Status_t st = NVLOG_ERR_DFLASH;
    uint32 tries;

    pEvt->seqNum   = (uint8)s_seq32;
    pEvt->reserved = s_seq32;
    pEvt->checksum = prv_Checksum(pEvt);

    for (tries = 0u; tries < NVLOG_FLUSH_RETRY_MAX; tries++)
    {
        st = prv_WriteEventToDFlash(pEvt);
        if (st != NVLOG_ERR_DFLASH) break;
    }
    if (st == NVLOG_OK)
    {
        s_seq32++;
    }
    return st;
}

static void prv_Heartbeat(void)
{
    if (IfxCpu_getCoreIndex() == 2u)
    {
        g_nvShared.cpu2HbMs = Stm_GetTimeMs();
    }
}

/** Oldest pending event across all rings (optionally stamped <= upToMs). */
static boolean prv_PeekOldest(uint32 *pCore, uint32 *pTail, NvLog_Event_t *pEvt,
                              boolean useLimit, uint32 upToMs)
{
    boolean found = FALSE;
    uint32 bestTs = 0u;
    uint32 c;

    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        NvLog_Ring_t *r = &g_nvShared.ring[c];
        uint32 tail = r->tail;
        uint32 ts;

        if (tail == r->head) continue;
        ts = r->buf[tail & RING_MASK].timestamp;
        if (useLimit && ((sint32)(ts - upToMs) > 0)) continue;
        if (!found || ((sint32)(ts - bestTs) < 0))
        {
            found   = TRUE;
            bestTs  = ts;
            *pCore  = c;
            *pTail  = tail;
        }
    }
    if (found)
    {
        prv_CopyEvent((volatile uint32 *)pEvt,
                      (const volatile uint32 *)&g_nvShared.ring[*pCore].buf[*pTail & RING_MASK]);
    }
    return found;
}

typedef enum
{
    DRAIN_EMPTY,    /* nothing (eligible) left        */
    DRAIN_LIMIT,    /* batch limit reached            */
    DRAIN_STALLED,  /* DMU busy/locked, events remain */
} NvLog_Drain_t;

/** Consumer only (DFlash lock held). */
static NvLog_Drain_t prv_Drain(uint32 maxEvents, boolean useLimit, uint32 upToMs,
                               uint32 *pWritten)
{
    uint32 n;

    for (n = 0u; n < maxEvents; n++)
    {
        NvLog_Event_t evt;
        uint32 core = 0u;
        uint32 tail = 0u;
        NvLog_Status_t st;

        if (!prv_PeekOldest(&core, &tail, &evt, useLimit, upToMs))
        {
            return DRAIN_EMPTY;
        }

        st = prv_Commit(&evt);
        if (st == NVLOG_ERR_BUSY)
        {
            s_flushErrors++;
            return DRAIN_STALLED;
        }
        if (st == NVLOG_OK)
        {
            if (pWritten != NULL_PTR) (*pWritten)++;
        }
        else if (st == NVLOG_ERR_FULL)
        {
            s_slotFullDrops++;
        }
        else
        {
            s_writeDrops++;
            s_flushErrors++;
        }
        g_nvShared.ring[core].tail = tail + 1u;
        prv_Heartbeat();
    }
    return DRAIN_LIMIT;
}

/** Consumer only: log ring overflow counts once draining works again. */
static void prv_ReportDrops(void)
{
    uint32 data[4];
    uint32 total = 0u;
    boolean changed = FALSE;
    uint32 c;

    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        data[c] = g_nvShared.ring[c].drops;
        total  += data[c];
        if (data[c] != g_nvShared.ring[c].reportedDrops) changed = TRUE;
    }
    if (!changed) return;

    {
        NvLog_Event_t evt;
        evt.timestamp = Stm_GetTimeMs();
        evt.eventType = NVLOG_EVT_LOG_DROPPED;
        evt.severity  = NVLOG_SEV_WARNING;
        evt.source    = NVLOG_SRC_SYSTEM;
        evt.data[0]   = data[0];
        evt.data[1]   = data[1];
        evt.data[2]   = data[2];
        evt.data[3]   = data[3];
        if (prv_Commit(&evt) == NVLOG_OK)
        {
            for (c = 0u; c < NVLOG_NUM_CORES; c++)
            {
                g_nvShared.ring[c].reportedDrops = data[c];
            }
            Debug_Printf("[NVLOG] %u events lost to full rings so far\r\n", (unsigned)total);
        }
    }
}

/** Re-derive the write cursor, sequence and wrap state from flash.
 *  Used after a CPU0 fallback batch, and whenever ownership changes
 *  (the consumer state statics are per-core and resynced from flash). */
static void prv_Rescan(void)
{
    NvLog_ScanEx_t sx;
    prv_ScanEx(s_activeSlot, &sx);

    s_wrapped = sx.wrapped;
    if (!sx.hasValid)
    {
        s_writePos = 0u;
        s_seq32    = 0u;
    }
    else if (!sx.wrapped)
    {
        s_writePos = sx.firstBlank;             /* next free position */
        s_seq32    = sx.newestSeq + 1u;
    }
    else
    {
        s_writePos = prv_RingNext(sx.newestPos);/* just past the newest */
        s_seq32    = sx.newestSeq + 1u;
    }
    s_eventsInSlot = sx.valid + sx.corrupt;
    s_seenFallback = g_nvShared.fallbackSeq;
}

/** Consumer only: drain up to sealMs, then append SEALED and seal the header. */
static NvLog_Status_t prv_SealLocked(uint8 shutdownType, boolean useLimit, uint32 sealMs)
{
    NvLog_Status_t status;
    uint32 nowMs;

    while (prv_Drain(DRAIN_MAX, useLimit, sealMs, NULL_PTR) == DRAIN_LIMIT) { }
    nowMs = Stm_GetTimeMs();

    /* SEALED record: data = shutdown type, positions used before it */
    {
        NvLog_Event_t evt;
        evt.timestamp = useLimit ? sealMs : nowMs;
        evt.eventType = NVLOG_EVT_SLOT_SEALED;
        evt.severity  = NVLOG_SEV_INFO;
        evt.source    = NVLOG_SRC_SYSTEM;
        evt.data[0]   = (uint32)shutdownType;
        evt.data[1]   = s_eventsInSlot;
        evt.data[2]   = 0u;
        evt.data[3]   = 0u;
        status = prv_Commit(&evt);
    }

    if (prv_WriteHeaderSeal(shutdownType, nowMs) != NVLOG_OK)
    {
        status = NVLOG_ERR_DFLASH;
    }

    Debug_Printf("[NVLOG] Slot %u sealed (%u records)%s\r\n",
                 (unsigned)s_activeSlot, (unsigned)s_eventsInSlot,
                 (status == NVLOG_OK) ? "" : " - write error");
    return status;
}

/** Consumer only: process queued seal requests in order of request time. */
static void prv_ServiceSealRequests(void)
{
    for (;;)
    {
        uint32 best = NVLOG_NUM_CORES;
        uint32 c;

        for (c = 0u; c < NVLOG_NUM_CORES; c++)
        {
            NvLog_Ring_t *r = &g_nvShared.ring[c];
            if (r->sealSeq == r->sealAck) continue;
            if ((best == NVLOG_NUM_CORES)
                || ((sint32)(r->sealMs - g_nvShared.ring[best].sealMs) < 0))
            {
                best = c;
            }
        }
        if (best == NVLOG_NUM_CORES) return;

        {
            NvLog_Ring_t *r = &g_nvShared.ring[best];
            uint32 seq = r->sealSeq;
            __dsync();
            (void)prv_SealLocked((uint8)r->sealType, TRUE, r->sealMs);
            r->sealAck = seq;
        }
    }
}

static boolean prv_AnyPending(void)
{
    uint32 c;
    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        if (g_nvShared.ring[c].head != g_nvShared.ring[c].tail) return TRUE;
    }
    return FALSE;
}

static boolean prv_UrgentPending(void)
{
    uint32 c;
    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        NvLog_Ring_t *r = &g_nvShared.ring[c];
        if ((r->urgentSeq != r->urgentAck) || (r->sealSeq != r->sealAck)) return TRUE;
    }
    return FALSE;
}

/**
 * One consumer pass: seal requests, then a batch of events.  Requests
 * seen before the pass are acknowledged only if the rings emptied.
 */
static uint32 prv_ConsumerPass(uint32 maxEvents)
{
    uint32 urgentSnap[NVLOG_NUM_CORES];
    uint32 flushSnap[NVLOG_NUM_CORES];
    uint32 written = 0u;
    uint32 c;

    if (g_nvShared.fallbackSeq != s_seenFallback)
    {
        prv_Rescan();
    }
    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        urgentSnap[c] = g_nvShared.ring[c].urgentSeq;
        flushSnap[c]  = g_nvShared.ring[c].flushSeq;
    }
    __dsync();

    prv_ServiceSealRequests();
    if (prv_Drain(maxEvents, FALSE, 0u, &written) == DRAIN_EMPTY)
    {
        for (c = 0u; c < NVLOG_NUM_CORES; c++)
        {
            g_nvShared.ring[c].urgentAck = urgentSnap[c];
            g_nvShared.ring[c].flushAck  = flushSnap[c];
        }
    }
    prv_ReportDrops();

    s_flushCount++;
    s_lastFlushMs = Stm_GetTimeMs();
    return written;
}

static boolean prv_IsOwner(void)
{
    uint32 core = IfxCpu_getCoreIndex();
    uint32 own  = g_ipcShared.nvlogOwner;

    if (core == 0u) return (own == OWN_CPU0) || (own == OWN_CPU2_REQ);
    if (core == 2u) return (own == OWN_CPU2);
    return FALSE;
}

/** Owner: drain when something asks for it or the timer runs out. */
static void prv_OwnerService(void)
{
    uint32 nowMs = Stm_GetTimeMs();
    boolean due  = FALSE;
    uint32 c;

    if (!s_initialised) return;

    if (g_nvShared.fallbackSeq != s_seenFallback) due = TRUE;
    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        NvLog_Ring_t *r = &g_nvShared.ring[c];
        if ((r->urgentSeq != r->urgentAck) || (r->flushSeq != r->flushAck)
            || (r->sealSeq != r->sealAck)
            || ((r->head - r->tail) >= (NVLOG_RING_ENTRIES / 2u)))
        {
            due = TRUE;
        }
    }
    if (!due && ((nowMs - s_lastFlushMs) >= NVLOG_FLUSH_INTERVAL_MS))
    {
        if (prv_AnyPending()) due = TRUE;
        else                  s_lastFlushMs = nowMs;
    }
    if (!due) return;

    if (!DFlash_TryLock()) return;      /* CPU0 fallback is writing */
    (void)prv_ConsumerPass((IfxCpu_getCoreIndex() == 0u) ? DRAIN_MAX_CPU0 : DRAIN_MAX);
    DFlash_Unlock();
}

/** CPU0, nvlogOwner == 1: last drain, hand DFlash0 to CPU2, ack. */
static void prv_Release(void)
{
    if (s_initialised && DFlash_TryLock())
    {
        (void)prv_ConsumerPass(DRAIN_MAX_CPU0);
        DFlash_Unlock();
    }
    DFlash_SetOwner(2u);
    g_nvShared.cpu2HbMs = Stm_GetTimeMs();
    __dsync();
    g_ipcShared.nvlogOwner = OWN_CPU0_RELEASED;
    __dsync();
}

/** CPU0 after the handoff: write urgent events if CPU2 has stopped. */
static void prv_FallbackService(void)
{
    uint32 nowMs = Stm_GetTimeMs();
    uint32 written;

    if (!s_initialised || !prv_UrgentPending())
    {
        s_fbArmed = FALSE;
        return;
    }
    if (!s_fbArmed)
    {
        s_fbArmed   = TRUE;
        s_fbSinceMs = nowMs;
        return;
    }
    if ((nowMs - s_fbSinceMs) < NVLOG_FALLBACK_DELAY_MS) return;
    if ((nowMs - g_nvShared.cpu2HbMs) <= NVLOG_CPU2_STALE_MS) return;

    s_fbSinceMs = nowMs;    /* at most one batch per delay period */

    if (!DFlash_TryLock() && !DFlash_BreakLock())
    {
        g_nvShared.fallbackSkips++;
        return;
    }

    prv_Rescan();
    written = prv_ConsumerPass(DRAIN_MAX_CPU0);
    g_nvShared.fallbackWrites += written;
    g_nvShared.fallbackSeq++;
    s_seenFallback = g_nvShared.fallbackSeq;
    __dsync();
    DFlash_Unlock();

    Debug_Printf("[NVLOG] CPU2 stalled: CPU0 wrote %u events\r\n", (unsigned)written);
}

/** Producer: TRUE if this event is suppressed by its type's rate limit. */
static boolean prv_RateLimited(NvLog_Event_t *pEvt)
{
    uint32 i;

    for (i = 0u; i < RATE_COUNT; i++)
    {
        if (s_rateCfg[i].type != pEvt->eventType) continue;

        if (s_rateArmed[i] && ((pEvt->timestamp - s_rateLastMs[i]) < s_rateCfg[i].minMs))
        {
            s_rateSuppressed[i]++;
            return TRUE;
        }
        s_rateArmed[i]  = TRUE;
        s_rateLastMs[i] = pEvt->timestamp;
        if (s_rateSuppressed[i] != 0u)
        {
            pEvt->data[3]       = s_rateSuppressed[i];
            s_rateSuppressed[i] = 0u;
        }
        return FALSE;
    }
    return FALSE;
}

/** Producer: push into the calling core's ring. */
static boolean prv_Push(NvLog_Ring_t *r, const NvLog_Event_t *pEvt)
{
    boolean ie = IfxCpu_disableInterrupts();
    uint32 head = r->head;
    uint32 used = head - r->tail;
    boolean ok  = FALSE;

    if (used >= NVLOG_RING_ENTRIES)
    {
        r->drops++;
    }
    else
    {
        prv_CopyEvent((volatile uint32 *)&r->buf[head & RING_MASK],
                      (const volatile uint32 *)pEvt);
        __dsync();
        r->head = head + 1u;
        r->pushed++;
        if ((used + 1u) > r->highWater) r->highWater = used + 1u;
        ok = TRUE;
    }
    IfxCpu_restoreInterrupts(ie);
    return ok;
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void NvLog_EarlyInit(void)
{
    memset((void *)&g_nvShared, 0, sizeof(g_nvShared));
    __dsync();
    g_nvShared.magic = NVLOG_SHARED_MAGIC;
    __dsync();
}

NvLog_Status_t NvLog_Init(void)
{
    NvLog_SlotHeader_t hdr;
    uint32 highestBoot = 0u;
    uint8  bestSlot    = 0u;
    boolean foundValid = FALSE;
    uint8  i;
    uint32 bootData[4] = { 0u, NVLOG_PREV_NONE, NVLOG_VERDICT_EMPTY, 0u };

    if (!prv_IsOwner()) return NVLOG_ERR_NOT_OWNER;
    if (!DFlash_TryLock()) return NVLOG_ERR_BUSY;

    /* On a re-init (self-test) events still in the rings go to the new
     * slot, so a slot sealed just before stays sealed. */
    s_initialised = FALSE;

    Debug_Print("[NVLOG] Init: scanning slots...\r\n");

    /* Scan all 4 slots to find the one with the highest boot counter */
    for (i = 0u; i < SLOT_COUNT; i++)
    {
        if (prv_ReadSlotHeader(i, &hdr) == NVLOG_OK)
        {
            if (hdr.magic == NVLOG_SLOT_MAGIC)
            {
                Debug_Printf("[NVLOG]   Slot %u: boot=%u%s\r\n",
                             (unsigned)i, (unsigned)hdr.bootCounter,
                             (hdr.sealMagic == NVLOG_SLOT_SEALED) ? " (header sealed)" : "");

                if (hdr.bootCounter >= highestBoot)
                {
                    highestBoot = hdr.bootCounter;
                    bestSlot = i;
                    foundValid = TRUE;
                }
            }
            else
            {
                Debug_Printf("[NVLOG]   Slot %u: empty/invalid (magic=0x%08X)\r\n",
                             (unsigned)i, (unsigned)hdr.magic);
            }
        }
        else
        {
            Debug_Printf("[NVLOG]   Slot %u: read error\r\n", (unsigned)i);
        }
    }

    if (foundValid)
    {
        NvLog_SlotScan_t prev;

        /* Scan the previous boot's slot.  Trap-safe reading of a slot that
         * a power cut left half-erased during an erase-ahead is a separate,
         * target-validated task (see NvLog.h): records that do not read back
         * cleanly fail the checksum and are counted as corrupt, which makes
         * the verdict SUSPECT below rather than a confident CLEAN/UNCLEAN. */
        prv_Scan(bestSlot, &prev);
        bootData[1] = bestSlot;
        bootData[2] = (prev.valid == 0u)   ? NVLOG_VERDICT_EMPTY
                    : (prev.corrupt != 0u) ? NVLOG_VERDICT_SUSPECT
                    : (prev.lastType == NVLOG_EVT_SLOT_SEALED) ? NVLOG_VERDICT_CLEAN
                                                               : NVLOG_VERDICT_UNCLEAN;
        bootData[3] = prev.valid;
        Debug_Printf("[NVLOG] Previous boot (slot %u): %s, %u events%s\r\n",
                     (unsigned)bestSlot, prv_Verdict(&prev), (unsigned)prev.valid,
                     (prev.corrupt != 0u) ? ", has corrupt records" : "");

        s_activeSlot  = (bestSlot + 1u) % SLOT_COUNT;
        s_bootCounter = highestBoot + 1u;
    }
    else
    {
        /* No valid slots — first boot ever */
        s_activeSlot = 0u;
        s_bootCounter = 1u;
        Debug_Print("[NVLOG] No valid slots found, starting fresh at slot 0\r\n");
    }

    /* Erase the whole new slot, then program only the boot half of the header */
    Debug_Printf("[NVLOG] Erasing slot %u...\r\n", (unsigned)s_activeSlot);
    if (prv_EraseSlot(s_activeSlot) != NVLOG_OK)
    {
        Debug_Print("[NVLOG] ERROR: failed to erase active slot\r\n");
        DFlash_Unlock();
        return NVLOG_ERR_DFLASH;
    }
    if (prv_WriteHeaderBoot(s_activeSlot, s_bootCounter) != NVLOG_OK)
    {
        Debug_Print("[NVLOG] ERROR: failed to write slot header\r\n");
        DFlash_Unlock();
        return NVLOG_ERR_DFLASH;
    }

    s_eventsInSlot  = 0u;
    s_writePos      = 0u;
    s_seq32         = 0u;
    s_wrapped       = FALSE;
    s_hdrSealed     = FALSE;
    s_flushCount    = 0u;
    s_flushErrors   = 0u;
    s_writeDrops    = 0u;
    s_slotFullDrops = 0u;
    s_seenFallback  = g_nvShared.fallbackSeq;
    s_lastFlushMs   = Stm_GetTimeMs();
    s_initialised   = TRUE;
    DFlash_Unlock();

    Debug_Printf("[NVLOG] Active: slot %u, boot #%u\r\n",
                 (unsigned)s_activeSlot, (unsigned)s_bootCounter);

    /* BOOT: data = boot counter, previous slot, how it ended, its event count */
    bootData[0] = s_bootCounter;
    NvLog_Write(NVLOG_EVT_BOOT, NVLOG_SRC_SYSTEM, NVLOG_SEV_INFO, bootData);

    return NVLOG_OK;
}

NvLog_Status_t NvLog_Write(uint8 eventType, uint8 source, uint8 severity,
                           const uint32 *pData)
{
    NvLog_Event_t evt;
    uint32 core = IfxCpu_getCoreIndex();
    NvLog_Ring_t *r;

    if (g_nvShared.magic != NVLOG_SHARED_MAGIC) return NVLOG_ERR_NOT_INIT;
    if (core >= NVLOG_NUM_CORES) return NVLOG_ERR_PARAM;
    r = &g_nvShared.ring[core];

    evt.timestamp = Stm_GetTimeMs();
    evt.eventType = eventType;
    evt.severity  = severity;
    evt.source    = source;
    evt.seqNum    = 0u;                 /* assigned when written */
    evt.data[0]   = (pData != NULL_PTR) ? pData[0] : 0u;
    evt.data[1]   = (pData != NULL_PTR) ? pData[1] : 0u;
    evt.data[2]   = (pData != NULL_PTR) ? pData[2] : 0u;
    evt.data[3]   = (pData != NULL_PTR) ? pData[3] : 0u;
    evt.checksum  = 0u;
    evt.reserved  = 0u;

    if (prv_RateLimited(&evt))
    {
        r->rateLimited++;
        return NVLOG_OK;
    }
    if (!prv_Push(r, &evt))
    {
        return NVLOG_ERR_FULL;
    }

    s_lastEvtType = eventType;
    if (severity >= NVLOG_SEV_ERROR)
    {
        __dsync();
        r->urgentSeq++;
    }
    return NVLOG_OK;
}

NvLog_Status_t NvLog_WriteU32(uint8 eventType, uint8 source, uint8 severity,
                              uint32 value)
{
    uint32 data[4] = { value, 0u, 0u, 0u };
    return NvLog_Write(eventType, source, severity, data);
}

void NvLog_RequestFlush(void)
{
    uint32 core = IfxCpu_getCoreIndex();
    if ((g_nvShared.magic != NVLOG_SHARED_MAGIC) || (core >= NVLOG_NUM_CORES)) return;
    __dsync();
    g_nvShared.ring[core].flushSeq++;
}

NvLog_Status_t NvLog_Flush(void)
{
    NvLog_Drain_t res;

    if (!prv_IsOwner())
    {
        NvLog_RequestFlush();
        return NVLOG_OK;
    }
    if (!s_initialised) return NVLOG_ERR_NOT_INIT;
    if (!DFlash_TryLock()) return NVLOG_ERR_BUSY;

    do
    {
        res = prv_Drain(DRAIN_MAX, FALSE, 0u, NULL_PTR);
    } while (res == DRAIN_LIMIT);
    prv_ReportDrops();
    s_flushCount++;
    s_lastFlushMs = Stm_GetTimeMs();
    DFlash_Unlock();

    return (res == DRAIN_EMPTY) ? NVLOG_OK : NVLOG_ERR_BUSY;
}

void NvLog_Run(void)
{
    uint32 core = IfxCpu_getCoreIndex();
    uint32 own  = g_ipcShared.nvlogOwner;

    if (core == 2u)
    {
        g_nvShared.cpu2HbMs = Stm_GetTimeMs();
        if (own == OWN_CPU0)
        {
            g_ipcShared.nvlogOwner = OWN_CPU2_REQ;
            __dsync();
        }
        else if (own == OWN_CPU0_RELEASED)
        {
            g_ipcShared.nvlogOwner = OWN_CPU2;
            __dsync();
            Debug_Print("[NVLOG] CPU2 owns NvLog and DFlash0\r\n");
        }
        else if (own == OWN_CPU2)
        {
            prv_OwnerService();
        }
    }
    else if (core == 0u)
    {
        if (own == OWN_CPU0)          prv_OwnerService();
        else if (own == OWN_CPU2_REQ) prv_Release();
        else                          prv_FallbackService();
    }
}

boolean NvLog_HandoffDone(void)
{
    return (g_ipcShared.nvlogOwner == OWN_CPU2);
}

NvLog_Status_t NvLog_RequestSeal(uint8 shutdownType)
{
    uint32 core = IfxCpu_getCoreIndex();
    NvLog_Ring_t *r;

    if (g_nvShared.magic != NVLOG_SHARED_MAGIC) return NVLOG_ERR_NOT_INIT;
    if (core >= NVLOG_NUM_CORES) return NVLOG_ERR_PARAM;

    r = &g_nvShared.ring[core];
    r->sealType = shutdownType;
    r->sealMs   = Stm_GetTimeMs();
    __dsync();
    r->sealSeq++;
    return NVLOG_OK;
}

NvLog_Status_t NvLog_SealSlot(uint8 shutdownType)
{
    NvLog_Status_t status;

    if (!prv_IsOwner())
    {
        return NvLog_RequestSeal(shutdownType);
    }

    if (!s_initialised) return NVLOG_ERR_NOT_INIT;
    if (!DFlash_TryLock()) return NVLOG_ERR_BUSY;
    status = prv_SealLocked(shutdownType, FALSE, 0u);
    g_nvShared.inlineSeals++;
    DFlash_Unlock();
    return status;
}

NvLog_Status_t NvLog_SealSlotWait(uint8 shutdownType, uint32 timeoutMs)
{
    uint32 core = IfxCpu_getCoreIndex();
    uint32 startMs;
    uint32 seq;
    NvLog_Status_t status;

    if (prv_IsOwner() || (core >= NVLOG_NUM_CORES))
    {
        return NvLog_SealSlot(shutdownType);
    }

    status = NvLog_SealSlot(shutdownType);
    if (status != NVLOG_OK) return status;

    seq     = g_nvShared.ring[core].sealSeq;
    startMs = Stm_GetTimeMs();
    while ((sint32)(g_nvShared.ring[core].sealAck - seq) < 0)
    {
        if ((Stm_GetTimeMs() - startMs) >= timeoutMs) return NVLOG_ERR_TIMEOUT;
    }
    return NVLOG_OK;
}

void NvLog_NoteSessionStart(void)
{
    uint32 core = IfxCpu_getCoreIndex();
    uint32 seals;
    uint32 c;

    if ((g_nvShared.magic != NVLOG_SHARED_MAGIC) || (core >= NVLOG_NUM_CORES)) return;

    seals = g_nvShared.inlineSeals;
    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        seals += g_nvShared.ring[c].sealSeq;
    }
    if (seals != g_nvShared.ring[core].sessionSeals)
    {
        g_nvShared.ring[core].sessionSeals = seals;
        (void)NvLog_WriteU32(NVLOG_EVT_SESSION_START, NVLOG_SRC_SYSTEM, NVLOG_SEV_INFO, seals);
    }
}

/* Oldest-first reader: fill the buffer until it is full. */
typedef struct { NvLog_Event_t *buf; uint32 max; uint32 n; } NvLog_ReadCtx_t;

static void prv_EmitOldest(void *ctx, uint32 idx, uint32 pos, const NvLog_Event_t *pEvt)
{
    NvLog_ReadCtx_t *c = (NvLog_ReadCtx_t *)ctx;
    (void)idx; (void)pos;
    if (c->n < c->max) c->buf[c->n++] = *pEvt;
}

/* Newest-first reader: keep only records from chrono index >= skip. */
typedef struct { NvLog_Event_t *buf; uint32 max; uint32 n; uint32 skip; } NvLog_RecentCtx_t;

static void prv_EmitRecent(void *ctx, uint32 idx, uint32 pos, const NvLog_Event_t *pEvt)
{
    NvLog_RecentCtx_t *c = (NvLog_RecentCtx_t *)ctx;
    (void)pos;
    if ((idx >= c->skip) && (c->n < c->max)) c->buf[c->n++] = *pEvt;
}

NvLog_Status_t NvLog_ReadSlot(uint8 slotIdx, NvLog_Event_t *pEvents,
                              uint32 maxEvents, uint32 *pCount)
{
    NvLog_SlotHeader_t hdr;
    NvLog_ScanEx_t sx;
    NvLog_ReadCtx_t ctx;

    if (slotIdx >= SLOT_COUNT) return NVLOG_ERR_PARAM;
    if (pEvents == NULL_PTR || pCount == NULL_PTR) return NVLOG_ERR_PARAM;

    *pCount = 0u;

    if (prv_ReadSlotHeader(slotIdx, &hdr) != NVLOG_OK)
        return NVLOG_ERR_DFLASH;
    if (hdr.magic != NVLOG_SLOT_MAGIC)
        return NVLOG_OK;  /* Empty slot, count=0 */

    ctx.buf = pEvents;
    ctx.max = maxEvents;
    ctx.n   = 0u;
    prv_ScanEx(slotIdx, &sx);
    (void)prv_WalkChrono(slotIdx, &sx, prv_EmitOldest, &ctx);

    *pCount = ctx.n;
    return NVLOG_OK;
}

NvLog_Status_t NvLog_ReadRecent(uint8 slotIdx, NvLog_Event_t *pEvents,
                                uint32 maxEvents, uint32 *pCount)
{
    NvLog_SlotHeader_t hdr;
    NvLog_ScanEx_t sx;
    NvLog_RecentCtx_t ctx;

    if (slotIdx >= SLOT_COUNT) return NVLOG_ERR_PARAM;
    if (pEvents == NULL_PTR || pCount == NULL_PTR) return NVLOG_ERR_PARAM;

    *pCount = 0u;

    if (prv_ReadSlotHeader(slotIdx, &hdr) != NVLOG_OK)
        return NVLOG_ERR_DFLASH;
    if (hdr.magic != NVLOG_SLOT_MAGIC)
        return NVLOG_OK;

    prv_ScanEx(slotIdx, &sx);
    ctx.buf  = pEvents;
    ctx.max  = maxEvents;
    ctx.n    = 0u;
    ctx.skip = (sx.valid > maxEvents) ? (sx.valid - maxEvents) : 0u;
    (void)prv_WalkChrono(slotIdx, &sx, prv_EmitRecent, &ctx);

    *pCount = ctx.n;
    return NVLOG_OK;
}

NvLog_RecState_t NvLog_ReadRecord(uint8 slotIdx, uint32 idx, NvLog_Event_t *pEvt)
{
    if ((slotIdx >= SLOT_COUNT) || (idx >= NVLOG_EVENTS_PER_SLOT) || (pEvt == NULL_PTR))
        return NVLOG_REC_BLANK;
    prv_ReadEvent(slotIdx, idx, pEvt);
    return prv_Classify(pEvt);
}

NvLog_Status_t NvLog_ScanSlot(uint8 slotIdx, NvLog_SlotScan_t *pScan)
{
    if ((slotIdx >= SLOT_COUNT) || (pScan == NULL_PTR)) return NVLOG_ERR_PARAM;
    prv_Scan(slotIdx, pScan);
    return NVLOG_OK;
}

NvLog_Status_t NvLog_ReadSlotHeader(uint8 slotIdx, NvLog_SlotHeader_t *pHdr)
{
    if ((slotIdx >= SLOT_COUNT) || (pHdr == NULL_PTR)) return NVLOG_ERR_PARAM;
    return prv_ReadSlotHeader(slotIdx, pHdr);
}

void NvLog_GetStats(NvLog_Stats_t *pStats)
{
    uint32 c;
    uint32 buffered = 0u;
    uint32 pushed   = 0u;
    uint32 limited  = 0u;

    if (pStats == NULL_PTR) return;

    for (c = 0u; c < NVLOG_NUM_CORES; c++)
    {
        NvLog_Ring_t *r = &g_nvShared.ring[c];
        buffered += r->head - r->tail;
        pushed   += r->pushed;
        limited  += r->rateLimited;
        pStats->ringDrops[c]     = r->drops;
        pStats->ringHighWater[c] = r->highWater;
    }

    pStats->activeSlot        = s_activeSlot;
    pStats->bootCounter       = s_bootCounter;
    pStats->eventsInSlot      = s_eventsInSlot;
    pStats->eventsBuffered    = buffered;
    pStats->totalEventsLogged = pushed;
    pStats->flushCount        = s_flushCount;
    pStats->flushErrors       = s_flushErrors;
    pStats->lastEventType     = s_lastEvtType;
    pStats->owner             = (uint8)g_ipcShared.nvlogOwner;
    pStats->degraded          = DFlash_IsDegraded();
    pStats->ringEntries       = NVLOG_RING_ENTRIES;
    pStats->rateLimited       = limited;
    pStats->writeDrops        = s_writeDrops;
    pStats->slotFullDrops     = s_slotFullDrops;
    pStats->fallbackWrites    = g_nvShared.fallbackWrites;
    pStats->fallbackSkips     = g_nvShared.fallbackSkips;
}

void NvLog_DumpSlotInfo(void)
{
    NvLog_SlotHeader_t hdr;
    NvLog_Stats_t st;
    uint8 i;

    Debug_Print("[NVLOG] === Slot Summary ===\r\n");

    for (i = 0u; i < SLOT_COUNT; i++)
    {
        if (prv_ReadSlotHeader(i, &hdr) == NVLOG_OK && hdr.magic == NVLOG_SLOT_MAGIC)
        {
            NvLog_SlotScan_t scan;
            prv_Scan(i, &scan);

            Debug_Printf("[NVLOG] Slot %u: boot=%u events=%u corrupt=%u %s%s%s\r\n",
                         (unsigned)i,
                         (unsigned)hdr.bootCounter,
                         (unsigned)scan.valid,
                         (unsigned)scan.corrupt,
                         (i == s_activeSlot) ? "OPEN" : prv_Verdict(&scan),
                         (hdr.sealMagic == NVLOG_SLOT_SEALED) ? " hdr-sealed" : "",
                         (i == s_activeSlot) ? " <-- ACTIVE" : "");
        }
        else
        {
            Debug_Printf("[NVLOG] Slot %u: empty\r\n", (unsigned)i);
        }
    }

    NvLog_GetStats(&st);
    Debug_Printf("[NVLOG] Owner state %u, DFlash owner CPU%u%s\r\n",
                 (unsigned)st.owner, (unsigned)DFlash_GetOwner(),
                 st.degraded ? ", DFLASH DEGRADED" : "");
    Debug_Printf("[NVLOG] Rings (%u each): pending %u, high-water %u/%u/%u/%u, drops %u/%u/%u/%u\r\n",
                 (unsigned)st.ringEntries, (unsigned)st.eventsBuffered,
                 (unsigned)st.ringHighWater[0], (unsigned)st.ringHighWater[1],
                 (unsigned)st.ringHighWater[2], (unsigned)st.ringHighWater[3],
                 (unsigned)st.ringDrops[0], (unsigned)st.ringDrops[1],
                 (unsigned)st.ringDrops[2], (unsigned)st.ringDrops[3]);
    Debug_Printf("[NVLOG] Session: %u logged, %u passes, %u errors, %u rate-limited\r\n",
                 (unsigned)st.totalEventsLogged, (unsigned)st.flushCount,
                 (unsigned)st.flushErrors, (unsigned)st.rateLimited);
    Debug_Printf("[NVLOG] Dropped: %u write, %u slot-full; fallback %u written, %u skipped\r\n",
                 (unsigned)st.writeDrops, (unsigned)st.slotFullDrops,
                 (unsigned)st.fallbackWrites, (unsigned)st.fallbackSkips);
}

/* Print a record during a chronological dump (idx >= skip only). */
typedef struct { uint32 skip; } NvLog_DumpCtx_t;

static void prv_EmitDump(void *ctx, uint32 idx, uint32 pos, const NvLog_Event_t *pEvt)
{
    NvLog_DumpCtx_t *c = (NvLog_DumpCtx_t *)ctx;
    if (idx < c->skip) return;

    Debug_Printf("[NVLOG]   #%u @%u t=%ums %-12s sev=%u src=%u d0=%08X d1=%08X d2=%08X d3=%08X\r\n",
                 (unsigned)idx, (unsigned)pos, (unsigned)pEvt->timestamp,
                 prv_EventName(pEvt->eventType),
                 (unsigned)pEvt->severity, (unsigned)pEvt->source,
                 (unsigned)pEvt->data[0], (unsigned)pEvt->data[1],
                 (unsigned)pEvt->data[2], (unsigned)pEvt->data[3]);
}

void NvLog_DumpRecent(uint8 slot, uint32 count)
{
    NvLog_ScanEx_t sx;
    NvLog_SlotScan_t scan;
    NvLog_SlotHeader_t hdr;
    NvLog_DumpCtx_t ctx;

    if (!s_initialised) { Debug_Print("[NVLOG] not init\r\n"); return; }

    if (slot == NVLOG_SLOT_ACTIVE)
        slot = s_activeSlot;
    if (slot >= SLOT_COUNT)
        { Debug_Print("[NVLOG] bad slot\r\n"); return; }

    prv_ScanEx(slot, &sx);
    if (sx.valid == 0u)
    {
        Debug_Printf("[NVLOG] Slot %u: no events\r\n", (unsigned)slot);
        return;
    }
    if ((count == 0u) || (count > sx.valid)) count = sx.valid;
    ctx.skip = sx.valid - count;

    scan.valid    = sx.valid;
    scan.corrupt  = sx.corrupt;
    scan.lastType = sx.lastType;
    scan.used     = sx.wrapped ? NVLOG_EVENTS_PER_SLOT : sx.firstBlank;

    (void)prv_ReadSlotHeader(slot, &hdr);
    Debug_Printf("[NVLOG] Last %u of %u records (slot %u, boot %u, %s%s):\r\n",
                 (unsigned)count, (unsigned)sx.valid, (unsigned)slot,
                 (unsigned)hdr.bootCounter,
                 (slot == s_activeSlot) ? "OPEN" : prv_Verdict(&scan),
                 sx.wrapped ? ", wrapped" : "");

    (void)prv_WalkChrono(slot, &sx, prv_EmitDump, &ctx);
}
