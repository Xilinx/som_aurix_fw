/**
 * @file    NvLog.c
 * @brief   Non-volatile event logging to DFlash0
 *
 * See NvLog.h for architecture description and DFlash layout.
 */

#include "NvLog.h"
#include "DFlash.h"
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

/* ================================================================== */
/*  Driver state                                                      */
/* ================================================================== */

static boolean          s_initialised   = FALSE;
static uint8            s_activeSlot    = 0u;
static uint32           s_bootCounter   = 0u;
static uint32           s_eventsInSlot  = 0u;   /* Record positions used in active slot */
static uint8            s_seqNum        = 0u;
static boolean          s_hdrSealed     = FALSE; /* header seal pages programmed */

/* RAM event buffer (ring) */
static NvLog_Event_t    s_ramBuf[NVLOG_RAM_BUF_COUNT];
static uint32           s_ramHead       = 0u;   /* Next write position */
static uint32           s_ramCount      = 0u;   /* Events in buffer */

/* Flush timing */
static uint32           s_lastFlushMs   = 0u;

/* Statistics */
static uint32           s_totalLogged   = 0u;
static uint32           s_flushCount    = 0u;
static uint32           s_flushErrors   = 0u;
static volatile uint8   s_lastEvtType   = 0u;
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


/** Build an event record from parameters. */
static void prv_BuildEvent(NvLog_Event_t *pEvt, uint8 eventType, uint8 source,
                           uint8 severity, const uint32 *pData)
{
    pEvt->timestamp = Stm_GetTimeMs();
    pEvt->eventType = eventType;
    pEvt->severity  = severity;
    pEvt->source    = source;
    pEvt->seqNum    = s_seqNum++;

    if (pData != NULL_PTR)
    {
        pEvt->data[0] = pData[0];
        pEvt->data[1] = pData[1];
        pEvt->data[2] = pData[2];
        pEvt->data[3] = pData[3];
    }
    else
    {
        pEvt->data[0] = 0u;
        pEvt->data[1] = 0u;
        pEvt->data[2] = 0u;
        pEvt->data[3] = 0u;
    }

    pEvt->reserved = 0u;
    pEvt->checksum = prv_Checksum(pEvt);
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

static void prv_Scan(uint8 slot, NvLog_SlotScan_t *pScan)
{
    uint32 n;
    NvLog_Event_t evt;

    pScan->used     = 0u;
    pScan->valid    = 0u;
    pScan->corrupt  = 0u;
    pScan->lastType = 0u;

    for (n = 0u; n < NVLOG_EVENTS_PER_SLOT; n++)
    {
        prv_ReadEvent(slot, n, &evt);
        switch (prv_Classify(&evt))
        {
            case NVLOG_REC_BLANK:
                pScan->used = n;
                return;
            case NVLOG_REC_VALID:
                pScan->valid++;
                pScan->lastType = evt.eventType;
                break;
            default:
                pScan->corrupt++;
                break;
        }
    }
    pScan->used = n;
}

static const char *prv_Verdict(const NvLog_SlotScan_t *pScan)
{
    if (pScan->valid == 0u) return "EMPTY";
    return (pScan->lastType == NVLOG_EVT_SLOT_SEALED) ? "CLEAN" : "UNCLEAN";
}

static NvLog_Status_t prv_WriteEventToDFlash(const NvLog_Event_t *evt)
{
    uint32 addr;

    if (s_eventsInSlot >= NVLOG_EVENTS_PER_SLOT)
        return NVLOG_ERR_FULL;

    addr = prv_SlotAddr(s_activeSlot) + NVLOG_HEADER_SIZE
         + (s_eventsInSlot * (uint32)sizeof(NvLog_Event_t));

    if (DFlash_Write(addr, evt, sizeof(NvLog_Event_t)) != DFLASH_OK)
    {
        uint32 peek[2];
        DFlash_Read(addr, peek, 8u);
        Debug_Printf("[NVLOG] wr fail: slot=%u n=%u addr=%08X flash=%08X %08X\r\n",
                     (unsigned)s_activeSlot, (unsigned)s_eventsInSlot,
                     (unsigned)addr, (unsigned)peek[0], (unsigned)peek[1]);
        /* The record may be partly programmed: skip it, the retry goes
         * to the next position.  Readers report it as corrupt. */
        s_eventsInSlot++;
        return NVLOG_ERR_DFLASH;
    }

    s_eventsInSlot++;
    return NVLOG_OK;
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

NvLog_Status_t NvLog_Init(void)
{
    NvLog_SlotHeader_t hdr;
    uint32 highestBoot = 0u;
    uint8  bestSlot    = 0u;
    boolean foundValid = FALSE;
    uint8  i;
    uint32 bootData[4] = { 0u, NVLOG_PREV_NONE, NVLOG_VERDICT_EMPTY, 0u };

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

        prv_Scan(bestSlot, &prev);
        bootData[1] = bestSlot;
        bootData[2] = (prev.valid == 0u) ? NVLOG_VERDICT_EMPTY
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
        return NVLOG_ERR_DFLASH;
    }
    if (prv_WriteHeaderBoot(s_activeSlot, s_bootCounter) != NVLOG_OK)
    {
        Debug_Print("[NVLOG] ERROR: failed to write slot header\r\n");
        return NVLOG_ERR_DFLASH;
    }

    s_eventsInSlot = 0u;
    s_hdrSealed    = FALSE;
    s_ramHead      = 0u;
    s_ramCount     = 0u;
    s_seqNum       = 0u;
    s_totalLogged  = 0u;
    s_flushCount   = 0u;
    s_flushErrors  = 0u;
    s_lastEvtType  = 0u;
    s_lastFlushMs  = Stm_GetTimeMs();
    s_initialised  = TRUE;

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

    if (!s_initialised) return NVLOG_ERR_NOT_INIT;

    prv_BuildEvent(&evt, eventType, source, severity, pData);

    if (s_ramCount < NVLOG_RAM_BUF_COUNT)
    {
        s_ramBuf[s_ramHead] = evt;
        s_ramHead = (s_ramHead + 1u) % NVLOG_RAM_BUF_COUNT;
        s_ramCount++;
        s_totalLogged++;
    }
    else
    {
        /* Buffer full — flush immediately, then retry */
        NvLog_Flush();
        if (s_ramCount < NVLOG_RAM_BUF_COUNT)
        {
            s_ramBuf[s_ramHead] = evt;
            s_ramHead = (s_ramHead + 1u) % NVLOG_RAM_BUF_COUNT;
            s_ramCount++;
            s_totalLogged++;
        }
        else
        {
            /* Still full after flush — slot is full */
            return NVLOG_ERR_FULL;
        }
    }

    s_lastEvtType = eventType;

    if (severity >= NVLOG_SEV_ERROR)
    {
        (void)NvLog_Flush();
    }

    return NVLOG_OK;
}

NvLog_Status_t NvLog_WriteU32(uint8 eventType, uint8 source, uint8 severity,
                              uint32 value)
{
    uint32 data[4] = { value, 0u, 0u, 0u };
    return NvLog_Write(eventType, source, severity, data);
}
#ifndef NVLOG_FLUSH_RETRY_MAX
#define NVLOG_FLUSH_RETRY_MAX   3u   /* attempts per event before dropping it */
#endif

NvLog_Status_t NvLog_Flush(void)
{
    uint32 tail;
    uint32 count;
    uint32 i;
    uint32 written = 0u;
    NvLog_Status_t status = NVLOG_OK;

    static uint32 s_retryCount = 0u;   /* consecutive failures on the same
                                        * oldest event across Flush calls  */

    if (!s_initialised) return NVLOG_ERR_NOT_INIT;
    if (s_ramCount == 0u) return NVLOG_OK;

    count = s_ramCount;

    /* Oldest pending event position (head is next-free, so oldest is
     * head - count, modulo buffer size) */
    if (s_ramHead >= count)
        tail = s_ramHead - count;
    else
        tail = NVLOG_RAM_BUF_COUNT - (count - s_ramHead);

    for (i = 0u; i < count; i++)
    {
        uint32 idx = (tail + i) % NVLOG_RAM_BUF_COUNT;

        status = prv_WriteEventToDFlash(&s_ramBuf[idx]);
        if (status != NVLOG_OK)
        {
            s_flushErrors++;
            Debug_Printf("[NVLOG] Flush error at event %u: %u\r\n",
                         (unsigned)i, (unsigned)status);
            break;
        }
        written++;
    }

    /* ---- Book-keeping: keep what didn't make it to flash ---- */

    if (status == NVLOG_ERR_FULL)
    {
        /* Slot exhausted: nothing pending can ever be written this
         * power cycle. Dropping is a decision, made visibly. */
        Debug_Printf("[NVLOG] slot full, dropping %u pending events\r\n",
                     (unsigned)(count - written));
        s_ramCount   = 0u;
        s_ramHead    = 0u;
        s_retryCount = 0u;
    }
    else if (status != NVLOG_OK)
    {
        /* Write error: retain the failed event and everything after it;
         * the retry lands on the next record position. */
        s_ramCount -= written;              /* survivors stay; head unchanged,
                                             * so tail recomputes correctly
                                             * next call                     */
        if (written == 0u)
        {
            /* No progress at all — same oldest event failing repeatedly */
            s_retryCount++;
            if (s_retryCount >= NVLOG_FLUSH_RETRY_MAX)
            {
                Debug_Printf("[NVLOG] dropping unwritable event after %u tries\r\n",
                             (unsigned)s_retryCount);
                s_ramCount--;               /* skip the poisoned oldest event */
                s_retryCount = 0u;
            }
        }
        else
        {
            s_retryCount = 0u;              /* progress was made — reset */
        }
    }
    else
    {
        /* Clean flush */
        s_ramCount   = 0u;
        s_ramHead    = 0u;
        s_retryCount = 0u;
    }

    s_flushCount++;
    s_lastFlushMs = Stm_GetTimeMs();

    return status;
}

void NvLog_Run(void)
{
    if (!s_initialised) return;

    if ((Stm_GetTimeMs() - s_lastFlushMs) >= NVLOG_FLUSH_INTERVAL_MS)
    {
        if (s_ramCount > 0u)
        {
            NvLog_Flush();
        }
        else
        {
            s_lastFlushMs = Stm_GetTimeMs();
        }
    }
}

NvLog_Status_t NvLog_SealSlot(uint8 shutdownType)
{
    NvLog_Status_t status;
    uint32 sealMs;

    if (!s_initialised) return NVLOG_ERR_NOT_INIT;

    /* Flush any remaining RAM events */
    (void)NvLog_Flush();
    sealMs = Stm_GetTimeMs();

    /* SEALED record: data = shutdown type, positions used before it */
    {
        uint32 data[4] = { (uint32)shutdownType, s_eventsInSlot, 0u, 0u };
        NvLog_Event_t sealEvt;
        prv_BuildEvent(&sealEvt, NVLOG_EVT_SLOT_SEALED, NVLOG_SRC_SYSTEM,
                       NVLOG_SEV_INFO, data);
        status = prv_WriteEventToDFlash(&sealEvt);
        if (status == NVLOG_ERR_DFLASH)
        {
            status = prv_WriteEventToDFlash(&sealEvt);   /* next position */
        }
    }

    if (prv_WriteHeaderSeal(shutdownType, sealMs) != NVLOG_OK)
    {
        status = NVLOG_ERR_DFLASH;
    }

    Debug_Printf("[NVLOG] Slot %u sealed (%u records)%s\r\n",
                 (unsigned)s_activeSlot, (unsigned)s_eventsInSlot,
                 (status == NVLOG_OK) ? "" : " - write error");
    return status;
}

NvLog_Status_t NvLog_ReadSlot(uint8 slotIdx, NvLog_Event_t *pEvents,
                              uint32 maxEvents, uint32 *pCount)
{
    NvLog_SlotHeader_t hdr;
    uint32 n;
    uint32 got = 0u;

    if (slotIdx >= SLOT_COUNT) return NVLOG_ERR_PARAM;
    if (pEvents == NULL_PTR || pCount == NULL_PTR) return NVLOG_ERR_PARAM;

    *pCount = 0u;

    if (prv_ReadSlotHeader(slotIdx, &hdr) != NVLOG_OK)
        return NVLOG_ERR_DFLASH;

    if (hdr.magic != NVLOG_SLOT_MAGIC)
        return NVLOG_OK;  /* Empty slot, count=0 */

    for (n = 0u; (n < NVLOG_EVENTS_PER_SLOT) && (got < maxEvents); n++)
    {
        NvLog_RecState_t st;
        prv_ReadEvent(slotIdx, n, &pEvents[got]);
        st = prv_Classify(&pEvents[got]);
        if (st == NVLOG_REC_BLANK)
            break;
        if (st == NVLOG_REC_VALID)
            got++;
    }

    *pCount = got;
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
    if (pStats == NULL_PTR) return;

    pStats->activeSlot       = s_activeSlot;
    pStats->bootCounter      = s_bootCounter;
    pStats->eventsInSlot     = s_eventsInSlot;
    pStats->eventsBuffered   = s_ramCount;
    pStats->totalEventsLogged = s_totalLogged;
    pStats->flushCount       = s_flushCount;
    pStats->flushErrors      = s_flushErrors;
    pStats->lastEventType    = s_lastEvtType;
}

void NvLog_DumpSlotInfo(void)
{
    NvLog_SlotHeader_t hdr;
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

    Debug_Printf("[NVLOG] RAM buffer: %u/%u events pending\r\n",
                 (unsigned)s_ramCount, (unsigned)NVLOG_RAM_BUF_COUNT);
    Debug_Printf("[NVLOG] Session: %u logged, %u flushed, %u errors\r\n",
                 (unsigned)s_totalLogged, (unsigned)s_flushCount,
                 (unsigned)s_flushErrors);
}

void NvLog_DumpRecent(uint8 slot, uint32 count)
{
    NvLog_SlotScan_t scan;
    NvLog_SlotHeader_t hdr;
    uint32 start;
    uint32 i;

    if (!s_initialised) { Debug_Print("[NVLOG] not init\r\n"); return; }

    if (slot == NVLOG_SLOT_ACTIVE)
        slot = s_activeSlot;
    if (slot >= SLOT_COUNT)
        { Debug_Print("[NVLOG] bad slot\r\n"); return; }

    prv_Scan(slot, &scan);
    if (scan.used == 0u)
    {
        Debug_Printf("[NVLOG] Slot %u: no events\r\n", (unsigned)slot);
        return;
    }
    if (count > scan.used) count = scan.used;
    start = scan.used - count;

    (void)prv_ReadSlotHeader(slot, &hdr);
    Debug_Printf("[NVLOG] Last %u records (slot %u, boot %u, %s):\r\n",
                 (unsigned)count, (unsigned)slot, (unsigned)hdr.bootCounter,
                 (slot == s_activeSlot) ? "OPEN" : prv_Verdict(&scan));

    for (i = start; i < scan.used; i++)
    {
        NvLog_Event_t evt;
        prv_ReadEvent(slot, i, &evt);

        if (prv_Classify(&evt) != NVLOG_REC_VALID)
        {
            Debug_Printf("[NVLOG]   #%u: CORRUPTED\r\n", (unsigned)i);
            continue;
        }

        Debug_Printf("[NVLOG]   #%u t=%ums %-12s sev=%u src=%u d0=%08X d1=%08X d2=%08X d3=%08X\r\n",
                     (unsigned)i, (unsigned)evt.timestamp,
                     prv_EventName(evt.eventType),
                     (unsigned)evt.severity, (unsigned)evt.source,
                     (unsigned)evt.data[0], (unsigned)evt.data[1],
                     (unsigned)evt.data[2], (unsigned)evt.data[3]);
    }
}
