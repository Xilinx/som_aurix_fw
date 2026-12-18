/**
 * @file    NvLog.h
 * @brief   Non-volatile event logging to DFlash0
 *
 * Implements FW-MGMT-09 / PMC-DIA-004: 4× 32KB rotating crash-log
 * capture buffers in DFlash0.  Events are buffered in RAM and flushed
 * to DFlash periodically or on demand.
 *
 * DFlash0 layout (from DFlash.h):
 *   0xAF000000  SOTA metadata       4 KB   (1 sector)
 *   0xAF001000  Crash log slot 0   32 KB   (8 sectors)
 *   0xAF009000  Crash log slot 1   32 KB   (8 sectors)
 *   0xAF011000  Crash log slot 2   32 KB   (8 sectors)
 *   0xAF019000  Crash log slot 3   32 KB   (8 sectors)
 *   0xAF021000  USB carrier config 16 KB   (4 sectors)
 *
 * Each slot layout:
 *   Offset 0x0000: NvLog_SlotHeader_t  (32 bytes)
 *   Offset 0x0020: Event records       (32 bytes each)
 *   ...
 *   Offset 0x7FFF: End of slot
 *
 * Slot capacity: (32768 - 32) / 32 = 1023 events per slot.
 *
 * On boot, NvLog_Init scans the four slot headers, takes the one with
 * the highest boot counter as the previous boot, and starts this boot in
 * the next slot (one multi-sector erase).  One slot = one AURIX boot.
 *
 * Write strategy (Phase 2, in-slot ring):
 *   - Events are buffered in RAM and appended to the active slot.
 *   - Records fill the boot head (positions 0..126) linearly, then the
 *     ring (127..1022), wrapping 1022 -> 127.  The boot head is never
 *     recycled; the ring recycles oldest-first.  A 32-bit sequence number
 *     is stamped into each record's reserved field and preserved across
 *     wraps, giving a total order independent of physical position.
 *   - When the write cursor enters a new ring sector, the next ring sector
 *     is erased ("erase ahead") so a blank sector is always ready.  No
 *     8-byte page is programmed more than once between erases; a record
 *     whose write fails is skipped, never re-programmed.  Events produced
 *     while a sector erases wait in the per-core rings.
 *   - NvLog_SealSlot() appends a SEALED record.  It does not erase.
 *   - The whole slot is still erased once at init (one AURIX boot = one
 *     slot).  Phase-1 slots (reserved == 0) are read back by physical
 *     order for backward compatibility.
 *
 * Slot header, written in two steps (each 8-byte page programmed once):
 *   bytes  0- 7  magic, bootCounter            at slot init
 *   bytes 16-23  sealTimestamp, shutdownType   first seal, written first
 *   bytes  8-15  eventCount, sealMagic         first seal, written last
 *   bytes 24-31  reserved                      never programmed
 * Seal magic is programmed last, so a power cut mid-seal leaves the slot
 * looking unsealed rather than half-sealed.  A later seal in the same
 * slot only appends a SEALED record.  eventCount is advisory: readers
 * always count records by scanning.
 *
 * Reading rules:
 *   - A record whose 32 bytes are all zero (erased) is blank.  A non-blank
 *     record with eventType 0 or a bad checksum is reported as corrupt and
 *     skipped.
 *   - Chronological order is the boot head (physical order) followed by the
 *     ring.  If the ring never wrapped it is read in physical order up to
 *     the first blank; once wrapped it is read circularly starting just
 *     after the erased gap, so a blank in the middle does NOT end the scan.
 *   - Clean vs crash is decided by the newest valid record (highest
 *     sequence number), not by the header seal flag: a slot whose newest
 *     valid record is SEALED ended cleanly; anything else did not.  A slot
 *     that contains any corrupt record is reported SUSPECT instead, so a
 *     degraded read is never silently taken as CLEAN or UNCLEAN.
 *   - TODO (target-validated): trap-safe reading of a previous slot left
 *     half-erased by a power cut during an erase-ahead.  A half-erased
 *     sector read as all-zero looks blank; read with marginal ECC it fails
 *     the checksum (SUSPECT).  An uncorrectable-ECC CPU load can still trap;
 *     the proper fix (read that region via the DMU command interface, or a
 *     scoped trap handler) must be designed and proven with a bench power
 *     cut.  The earlier global DMU_HF_ECCC.TRAPDIS guard was removed: it
 *     corrupted reads of a healthy wrapped slot.
 *
 * Multicore (who writes what):
 *   - Any core may call NvLog_Write.  It only stamps the event and
 *     pushes it into that core's own ring in .ipc_shared (one producer
 *     per ring, interrupts masked for the push).  A full ring drops the
 *     event and counts it; producers never touch DFlash.
 *   - One core drains the rings into DFlash (the "owner"): CPU0 from
 *     boot, CPU2 after the nvlogOwner handshake (same 0-3 states as
 *     uartOwner: CPU2 requests, CPU0 does a last drain, hands DFlash0
 *     command ownership to CPU2 and acks, CPU2 owns).  Never two.
 *   - The owner merges the rings oldest-timestamp first and assigns
 *     seqNum and checksum.  It drains on a timer, when a ring is half
 *     full, on a flush request, and within one loop of an ERROR/FATAL
 *     event.
 *   - NvLog_Flush / NvLog_SealSlot run inline on the owner; on any
 *     other core they become requests.  A seal request drains events
 *     stamped up to the request, then appends SEALED.
 *   - If ERROR/FATAL events stay pending for 2 s and CPU2's heartbeat
 *     is 2 s old, CPU0 writes them itself (fallback): it takes the
 *     DFlash lock (breaking a stale one with Clear Status + Reset to
 *     Read), finds the append position by scanning for the first blank
 *     record, writes a bounded batch, and bumps fallbackSeq so CPU2
 *     re-scans before its next write.
 *   - HPD and thermal warning/clear events are rate limited per type;
 *     the number suppressed is carried in data[3] of the next one.
 *
 * The implementation does NOT migrate logs between slots.
 * Old slots are preserved until overwritten by rotation.
 */

#ifndef NVLOG_H
#define NVLOG_H

#include "Ifx_Types.h"
#include "DFlash.h"

/* ================================================================== */
/*  Event types                                                       */
/* ================================================================== */
typedef enum
{
    NVLOG_EVT_BOOT              = 0x01u,    /* System boot */
    NVLOG_EVT_SHUTDOWN_GRACEFUL = 0x02u,    /* Graceful shutdown */
    NVLOG_EVT_SHUTDOWN_FORCED   = 0x03u,    /* Forced shutdown (long press) */
    NVLOG_EVT_SHUTDOWN_WDT      = 0x04u,    /* Watchdog-induced shutdown */
    NVLOG_EVT_SHUTDOWN_FAULT    = 0x05u,    /* Fault-induced shutdown */
    NVLOG_EVT_SHUTDOWN_THERMAL  = 0x06u,    /* Thermal shutdown */
    NVLOG_EVT_SHUTDOWN_OPERATOR = 0x07u,    /* Operator-requested shutdown */
    NVLOG_EVT_SESSION_START     = 0x08u,    /* Power-on after a sealed shutdown, same AURIX boot */

    NVLOG_EVT_STATE_CHANGE      = 0x10u,    /* PM state transition */
    NVLOG_EVT_RESET_COLD        = 0x11u,    /* Cold reset */
    NVLOG_EVT_RESET_WARM        = 0x12u,    /* Warm reset */
    NVLOG_EVT_RESET_CF9         = 0x13u,    /* CF9 cold reset */

    NVLOG_EVT_FAULT_PG_TIMEOUT  = 0x20u,    /* Power good timeout */
    NVLOG_EVT_FAULT_PG_LOSS     = 0x21u,    /* Power good loss */
    NVLOG_EVT_FAULT_VOLTAGE     = 0x22u,    /* Voltage out of range */
    NVLOG_EVT_FAULT_THERMTRIP   = 0x23u,    /* THERMTRIP# asserted */
    NVLOG_EVT_FAULT_BIOS        = 0x24u,    /* BIOS validation fail */
    NVLOG_EVT_FAULT_RETRY       = 0x25u,    /* Retry attempt */
    NVLOG_EVT_FAULT_LATCHOFF    = 0x26u,    /* Latch-off after retries exhausted */

    NVLOG_EVT_THERMAL_WARN      = 0x30u,    /* Temperature warning threshold */
    NVLOG_EVT_THERMAL_ERROR     = 0x31u,    /* Temperature error threshold */
    NVLOG_EVT_THERMAL_CLEAR     = 0x32u,    /* Temperature dropped below hysteresis */
    NVLOG_EVT_THERMAL_APML_FAIL = 0x33u,    /* APML I2C read failure */

    NVLOG_EVT_PMIC_FAULT        = 0x40u,    /* TLF PMIC fault */
    NVLOG_EVT_PMIC_WDT_MISS     = 0x41u,    /* TLF WDT service missed */
    NVLOG_EVT_PMIC_SAFE_STATE   = 0x42u,    /* TLF entered safe state */
    NVLOG_EVT_PMIC_STATE_CHANGE = 0x43u,    /* TLF state transition */

    NVLOG_EVT_USBPD_ATTACH      = 0x50u,    /* USB-C attach */
    NVLOG_EVT_USBPD_DETACH      = 0x51u,    /* USB-C detach */
    NVLOG_EVT_USBPD_CONTRACT    = 0x52u,    /* PD contract negotiated */
    NVLOG_EVT_USBPD_FAULT       = 0x53u,    /* USB PD fault */
    NVLOG_EVT_USBPD_HPD         = 0x54u,    /* HPD event */

    NVLOG_EVT_MISC_RAPID_SHDN   = 0x60u,    /* RAPID_SHUTDOWN state change */
    NVLOG_EVT_MISC_LID          = 0x61u,    /* LID# state change */
    NVLOG_EVT_MISC_TAMPER       = 0x62u,    /* TAMPER# state change */

    NVLOG_EVT_COMHPC_WDT        = 0x70u,    /* COM-HPC watchdog event */

    NVLOG_EVT_FWUPDATE_START    = 0x80u,    /* FW update started */
    NVLOG_EVT_FWUPDATE_OK       = 0x81u,    /* FW update completed */
    NVLOG_EVT_FWUPDATE_FAIL     = 0x82u,    /* FW update failed */
    NVLOG_EVT_SWAP_TABLE_RESET  = 0x83u,    /* UCB_SWAP erased (user-confirmed); data = bank, 0x100/0x200 = COPY/ORIG fail */

    NVLOG_EVT_LOG_DROPPED       = 0xFDu,    /* Ring overflow; data[0..3] = drops per core so far */
    NVLOG_EVT_SLOT_SEALED       = 0xFEu,    /* Slot sealed (last event in slot) */
    NVLOG_EVT_MARKER            = 0xFFu,    /* Placeholder / marker */
} NvLog_EventType_t;

/* ================================================================== */
/*  Event severity                                                    */
/* ================================================================== */
typedef enum
{
    NVLOG_SEV_INFO    = 0u,
    NVLOG_SEV_WARNING = 1u,
    NVLOG_SEV_ERROR   = 2u,
    NVLOG_SEV_FATAL   = 3u,
} NvLog_Severity_t;

/* ================================================================== */
/*  Event source module                                               */
/* ================================================================== */
typedef enum
{
    NVLOG_SRC_SYSTEM    = 0u,
    NVLOG_SRC_POWER     = 1u,
    NVLOG_SRC_THERMAL   = 2u,
    NVLOG_SRC_VOLTAGE   = 3u,
    NVLOG_SRC_PMIC      = 4u,
    NVLOG_SRC_USBPD     = 5u,
    NVLOG_SRC_FWUPDATE  = 6u,
    NVLOG_SRC_COMHPC    = 7u,
    NVLOG_SRC_DEBUG     = 8u,
} NvLog_Source_t;

/* ================================================================== */
/*  Event record (32 bytes — aligned for DFlash write)                */
/* ================================================================== */
typedef struct
{
    uint32 timestamp;       /**< ms since boot */
    uint8  eventType;
    uint8  severity;
    uint8  source;
    uint8  seqNum;
    uint32 data[4];         /**< 16-byte payload */
    uint32 checksum;        /**< XOR of every other 32-bit word, reserved included */
    uint32 reserved;        /**< Phase-2: 32-bit record sequence number (0 in
                                 Phase-1 slots, so readers fall back to physical
                                 order).  Covered by the checksum. */
} NvLog_Event_t;

/* ================================================================== */
/*  Slot header (32 bytes — first record in each 32KB slot)           */
/* ================================================================== */
#define NVLOG_SLOT_MAGIC        0x4E564C47u     /* "NVLG" */
#define NVLOG_SLOT_SEALED       0x5345414Cu     /* "SEAL" */

typedef struct
{
    uint32 magic;           /**< [0]  NVLOG_SLOT_MAGIC, written at init */
    uint32 bootCounter;     /**< [4]  incremented each boot, written at init */
    uint32 eventCount;      /**< [8]  record positions used at first seal (advisory) */
    uint32 sealMagic;       /**< [12] NVLOG_SLOT_SEALED, programmed last at first seal */
    uint32 sealTimestamp;   /**< [16] ms since boot at first seal */
    uint32 shutdownType;    /**< [20] NvLog_EventType_t of the first seal */
    uint32 reserved[2];     /**< [24] never programmed */
} NvLog_SlotHeader_t;       /* 32 bytes */

/* ================================================================== */
/*  Configuration                                                     */
/* ================================================================== */

/** Events per core ring (power of two, 32 bytes each).  Must ride
 *  through the longest owner stall: a DFlash erase (up to 0.5 s, 1.5 s
 *  over-cycled) or a PFlash erase during OTA.  Final value = at least
 *  2x the high-water mark measured under dual-port attach/detach, an
 *  IRQ_HPD storm and an OTA (see NvLog_Stats_t.ringHighWater). */
#ifndef NVLOG_RING_ENTRIES
#define NVLOG_RING_ENTRIES          32u
#endif

/** Auto-flush interval (ms) — flushed from main loop */
#ifndef NVLOG_FLUSH_INTERVAL_MS
#define NVLOG_FLUSH_INTERVAL_MS     5000u
#endif

/** CPU0 fallback: urgent events pending this long AND CPU2 heartbeat
 *  older than NVLOG_CPU2_STALE_MS. */
#ifndef NVLOG_FALLBACK_DELAY_MS
#define NVLOG_FALLBACK_DELAY_MS     2000u
#endif
#ifndef NVLOG_CPU2_STALE_MS
#define NVLOG_CPU2_STALE_MS         2000u
#endif

/** Minimum spacing per event type for rate-limited sources. */
#ifndef NVLOG_RATE_HPD_MS
#define NVLOG_RATE_HPD_MS           1000u
#endif
#ifndef NVLOG_RATE_THERMAL_MS
#define NVLOG_RATE_THERMAL_MS       10000u
#endif

#define SLOT_COUNT          DFLASH_CRASHLOG_NUM_SLOTS    /* 4 */
#define SLOT_SIZE           DFLASH_CRASHLOG_SLOT_SIZE    /* 32 KB */
#define SECTOR_SIZE         DFLASH0_SECTOR_SIZE          /* 4 KB */
#define SECTORS_PER_SLOT    (SLOT_SIZE / SECTOR_SIZE)    /* 8 */
#define HEADER_SIZE         sizeof(NvLog_SlotHeader_t)   /* 32 */
#define EVENT_SIZE          sizeof(NvLog_Event_t)        /* 32 */

#define NVLOG_HEADER_SIZE   ((uint32)sizeof(NvLog_SlotHeader_t))

/** Maximum events per slot: (32768 - 32) / 32 = 1023 */
#define NVLOG_EVENTS_PER_SLOT  ((SLOT_SIZE - NVLOG_HEADER_SIZE) \
                                / (uint32)sizeof(NvLog_Event_t))

/* ================================================================== */
/*  Phase-2 in-slot ring geometry                                     */
/*                                                                    */
/*  A slot is 8 x 4 KB sectors.  Sector 0 holds the 32-byte header    */
/*  plus the "boot head": the first 127 records of the boot, which    */
/*  are never recycled.  Sectors 1-7 form a ring of 896 record        */
/*  positions that recycle oldest-first once full, so a long-running  */
/*  boot keeps its first 127 events plus the most recent ~640-768.    */
/*                                                                    */
/*  Record positions are numbered 0..1022 across the whole slot:      */
/*    0   .. 126   boot head  (sector 0, after the header)            */
/*    127 .. 1022  ring       (sectors 1-7, 128 records each)         */
/* ================================================================== */
#define NVLOG_RECORDS_PER_SECTOR  (SECTOR_SIZE / EVENT_SIZE)              /* 128 */
#define NVLOG_BOOTHEAD_RECORDS    ((SECTOR_SIZE - HEADER_SIZE) / EVENT_SIZE)/* 127 */
#define NVLOG_RING_FIRST          NVLOG_BOOTHEAD_RECORDS                  /* 127 */
#define NVLOG_RING_SECTORS        (SECTORS_PER_SLOT - 1u)                 /* 7   */
#define NVLOG_RING_RECORDS        (NVLOG_RING_SECTORS * NVLOG_RECORDS_PER_SECTOR) /* 896 */
#define NVLOG_RING_LAST           (NVLOG_RING_FIRST + NVLOG_RING_RECORDS - 1u)    /* 1022 */


#define NVLOG_SLOT_ACTIVE   0xFFu
/* ================================================================== */
/*  Status                                                            */
/* ================================================================== */
typedef enum
{
    NVLOG_OK            = 0u,
    NVLOG_ERR_DFLASH    = 1u,
    NVLOG_ERR_FULL      = 2u,   /* Active slot is full */
    NVLOG_ERR_NOT_INIT  = 3u,
    NVLOG_ERR_PARAM     = 4u,
    NVLOG_ERR_BUSY      = 5u,   /* DFlash busy/locked; nothing written, retry later */
    NVLOG_ERR_TIMEOUT   = 6u,   /* seal request not acknowledged in time */
    NVLOG_ERR_NOT_OWNER = 7u,   /* operation needs the NvLog owner core */
} NvLog_Status_t;

/* ================================================================== */
/*  Statistics (for debug CLI)                                        */
/* ================================================================== */
typedef struct
{
    uint8  activeSlot;          /**< Currently active slot (0-3) */
    uint32 bootCounter;         /**< Current boot counter */
    uint32 eventsInSlot;        /**< Events written to active slot this session */
    uint32 eventsBuffered;      /**< Events waiting in the core rings */
    uint32 totalEventsLogged;   /**< Events accepted into the rings since EarlyInit */
    uint32 flushCount;          /**< Number of drain passes */
    uint32 flushErrors;         /**< Drain passes stopped by a DFlash error */
    uint8  lastEventType;       /**< Event type of the last event accepted (0 = none) */
    uint8  owner;               /**< nvlogOwner handshake state (0-3) */
    boolean degraded;           /**< DFlash driver saw a DMU timeout */
    uint32 ringEntries;         /**< NVLOG_RING_ENTRIES */
    uint32 ringDrops[4];        /**< Events lost to a full ring, per core */
    uint32 ringHighWater[4];    /**< Highest ring occupancy seen, per core */
    uint32 rateLimited;         /**< Events suppressed by the per-type rate limit */
    uint32 writeDrops;          /**< Events dropped after repeated write failures */
    uint32 slotFullDrops;       /**< Events dropped because the slot was full */
    uint32 fallbackWrites;      /**< Events written by the CPU0 fallback */
    uint32 fallbackSkips;       /**< Fallback passes that could not get the DMU */
} NvLog_Stats_t;

/** Result of scanning one slot. */
typedef struct
{
    uint32 used;        /**< record positions in use: first blank position for a
                             linear (not-yet-wrapped) slot, else the whole slot */
    uint32 valid;       /**< records with a good checksum and non-zero type */
    uint32 corrupt;     /**< non-blank records that are not valid */
    uint8  lastType;    /**< eventType of the newest valid record (0 = none) */
} NvLog_SlotScan_t;

typedef enum
{
    NVLOG_REC_BLANK   = 0u,
    NVLOG_REC_VALID   = 1u,
    NVLOG_REC_CORRUPT = 2u,
} NvLog_RecState_t;

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

/**
 * @brief  Create the per-core rings (CPU0, from Ipc_Init).
 *
 * Runs before the other cores are released; after it NvLog_Write
 * works on every core, even before NvLog_Init.
 */
void NvLog_EarlyInit(void);

/**
 * @brief  Initialise the NV log system (owner core only).
 *
 * Scans all 4 slot headers to find the active slot (highest boot
 * counter).  If no valid slot is found, erases slot 0 and starts
 * fresh.  Increments the boot counter and queues a BOOT event.
 *
 * Must be called after DFlash_Init().
 */
NvLog_Status_t NvLog_Init(void);

/**
 * @brief  Log an event (any core, any time after NvLog_EarlyInit).
 *
 * Stamps the event and pushes it into the calling core's ring.  Never
 * touches DFlash.  ERROR/FATAL events ask the owner to drain within
 * one loop.
 *
 * @param  eventType  Event type code.
 * @param  source     Source module.
 * @param  severity   Event severity.
 * @param  pData      Optional 16-byte payload (4x uint32).
 *                    Pass NULL for events with no payload.
 * @return NVLOG_OK (also when rate limited), NVLOG_ERR_FULL if the
 *         ring was full and the event was dropped.
 */
NvLog_Status_t NvLog_Write(uint8 eventType, uint8 source, uint8 severity,
                           const uint32 *pData);

/**
 * @brief  Convenience: log with a single uint32 payload.
 */
NvLog_Status_t NvLog_WriteU32(uint8 eventType, uint8 source, uint8 severity,
                              uint32 value);

/**
 * @brief  Write pending events to DFlash.
 *
 * On the owner core this drains every ring now.  On any other core it
 * only requests a drain (same as NvLog_RequestFlush).
 */
NvLog_Status_t NvLog_Flush(void);

/** @brief  Ask the owner to drain on its next pass (any core). */
void NvLog_RequestFlush(void);

/**
 * @brief  Periodic service — call from the CPU0 and CPU2 main loops.
 *
 * Runs the nvlogOwner handshake.  On the owner it drains the rings
 * when due and processes seal requests.  On CPU0 after the handoff it
 * runs the fallback writer check.  Other cores: no-op.
 */
void NvLog_Run(void);

/** @brief  TRUE once CPU2 owns NvLog and DFlash0 (nvlogOwner == 3). */
boolean NvLog_HandoffDone(void);

/**
 * @brief  Seal the active slot.
 *
 * Drains pending events and appends a SLOT_SEALED record.  On the
 * first seal of the slot it also programs the header seal fields.
 * Nothing is erased; later events of the same boot are appended after
 * the SEALED record.  On a core that is not the owner this only
 * queues the request (see NvLog_SealSlotWait).
 *
 * @param  shutdownType  The event type that triggered the seal
 *                       (e.g. NVLOG_EVT_SHUTDOWN_FAULT).
 */
NvLog_Status_t NvLog_SealSlot(uint8 shutdownType);

/**
 * @brief  Queue a seal for the owner's next pass (any core, never
 *         blocks, also on the owner).  Events stamped up to now are
 *         written before the SEALED record.
 */
NvLog_Status_t NvLog_RequestSeal(uint8 shutdownType);

/**
 * @brief  Seal and wait until the owner has written it.
 * @return NVLOG_ERR_TIMEOUT if not acknowledged within timeoutMs.
 */
NvLog_Status_t NvLog_SealSlotWait(uint8 shutdownType, uint32 timeoutMs);

/**
 * @brief  Log SESSION_START if a seal was requested since the calling
 *         core last checked (power-on after a sealed shutdown).
 */
void NvLog_NoteSessionStart(void);

/**
 * @brief  Read the valid events of a slot, oldest first.
 *
 * Counts by scanning; corrupt records are skipped.
 *
 * @param  slotIdx    Slot index (0-3).
 * @param  pEvents    Output buffer for events.
 * @param  maxEvents  Maximum events to read.
 * @param  pCount     Output: actual number of events read.
 */
NvLog_Status_t NvLog_ReadSlot(uint8 slotIdx, NvLog_Event_t *pEvents,
                              uint32 maxEvents, uint32 *pCount);

/**
 * @brief  Read the most recent events of a slot, in chronological order.
 *
 * Returns up to maxEvents of the newest records (oldest of those first).
 * Handles a wrapped (recycled) ring correctly, unlike a physical read.
 *
 * @param  slotIdx    Slot index (0-3).
 * @param  pEvents    Output buffer for events.
 * @param  maxEvents  Maximum events to read.
 * @param  pCount     Output: actual number of events read.
 */
NvLog_Status_t NvLog_ReadRecent(uint8 slotIdx, NvLog_Event_t *pEvents,
                                uint32 maxEvents, uint32 *pCount);

/**
 * @brief  Read one record position of a slot.
 * @return NVLOG_REC_VALID, NVLOG_REC_CORRUPT or NVLOG_REC_BLANK
 *         (also BLANK for an out-of-range position).
 */
NvLog_RecState_t NvLog_ReadRecord(uint8 slotIdx, uint32 idx, NvLog_Event_t *pEvt);

/** @brief  Scan a slot: positions used, valid/corrupt records, last valid type. */
NvLog_Status_t NvLog_ScanSlot(uint8 slotIdx, NvLog_SlotScan_t *pScan);

/** @brief  Read a slot's 32-byte header. */
NvLog_Status_t NvLog_ReadSlotHeader(uint8 slotIdx, NvLog_SlotHeader_t *pHdr);

/**
 * @brief  Get current statistics.
 */
void NvLog_GetStats(NvLog_Stats_t *pStats);

/**
 * @brief  Print a summary of all slots to the debug UART.
 */
void NvLog_DumpSlotInfo(void);

/**
 * @brief  Print recent events from the active slot.
 *
 * @param  count  Number of most recent events to print (0 = all).
 */
void NvLog_DumpRecent(uint8 slot, uint32 maxEvents);



#endif /* NVLOG_H */