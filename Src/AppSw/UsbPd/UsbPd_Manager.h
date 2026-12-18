/**
 * @file    UsbPd_Manager.h
 * @brief   Dual-port USB PD management interface.
 */

#ifndef USBPD_MANAGER_H
#define USBPD_MANAGER_H

#include "Ifx_Types.h"
#include "UsbPd_Hpi.h"

#define USBPD_RUNTIME_FAIL_LIMIT   10u
#define USBPD_SPURIOUS_INT_LIMIT   100u

/* ---- Phase 2: interrupt-driven servicing cadence ---------------------- */
/* Idle: service the HPI every 50 ms. While a transaction is open (an event
 * just arrived, INT# is still asserted, or a plug/unplug burst is in
 * progress) drop to a 5 ms cadence so one 0xE0 round trip no longer eats a
 * whole 50 ms slot. A PD INTR#/APU edge on the ERU wakes CPU3 immediately. */
#define USBPD_IDLE_POLL_MS         50u
#define USBPD_BUSY_POLL_MS          5u
#define USBPD_BUSY_HOLD_TICKS       4u  /* stay fast this many services after activity */

/* How often the Run() loop retries init for a controller that is not yet
 * present (never came up at boot, or was disabled after runtime failures). */
#define USBPD_REINIT_INTERVAL_MS   2000u

/** Per-port connection state tracked by the manager. */
typedef enum
{
    USBPD_PORT_DETACHED     = 0,
    USBPD_PORT_ATTACHED,
    USBPD_PORT_CONTRACT,        /* PD contract negotiated */
} UsbPd_PortState_t;

/**
 * @brief Initialise USB PD manager.
 *        Brings up both CYPD6129 devices (DEVICE_MODE check, HPI software
 *        reset only if a device is in its bootloader) and runs HPI init.
 *        Call after I2cMaster_Init() and Port_Init().
 */
void UsbPdManager_Init(void);

/**
 * @brief Run one USB PD manager iteration. Call from main loop.
 *        Polls INT_L for each device; on assertion reads and dispatches events.
 */
void UsbPdManager_Run(void);

/**
 * @brief Attempt to (re-)initialise every CYPD controller that is not
 *        currently present. Safe to call at runtime; used by the periodic
 *        recovery path and the 'usbpd reinit' CLI command.
 * @return Number of controllers that are present after the attempt.
 */
uint8 UsbPdManager_Reinit(void);

/**
 * @brief Return the current connection state of a port (0 or 1).
 */
UsbPd_PortState_t UsbPdManager_GetPortState(uint8 portIdx);

/* ---- Port status word (UsbPdManager_GetPortStatusWord) ---------------- */
#define USBPD_STAT_STATE_MASK       0x03u        /* UsbPd_PortState_t       */
#define USBPD_STAT_DATA_DFP         (1u << 2)    /* 1 = DFP, 0 = UFP        */
#define USBPD_STAT_PWR_SOURCE       (1u << 3)    /* 1 = source, 0 = sink    */
#define USBPD_STAT_ALT_DP           (1u << 4)
#define USBPD_STAT_ALT_TBT3         (1u << 5)
#define USBPD_STAT_ALT_USB4         (1u << 6)
#define USBPD_STAT_DEV_PRESENT      (1u << 7)    /* CYPD alive and polled   */

/* ---- Fault flags: one bit per CYPD device index (bit n = device n) ------ */
#define USBPD_FAULT_DEV_ABSENT      (1u << 0)    /* bits 1:0 init/poll lost */
#define USBPD_FAULT_RUNTIME_FAIL    (1u << 2)    /* bits 3:2 HPI I2C errors */
#define USBPD_FAULT_SPURIOUS_INT    (1u << 4)    /* bits 5:4 INT_L spurious */

/**
 * @brief Packed per-port status: connection state, roles, alt modes and
 *        device presence.  Role/alt-mode bits are 0 while detached.
 */
uint32 UsbPdManager_GetPortStatusWord(uint8 portIdx);

/**
 * @brief Packed fault summary across both CYPD devices (see USBPD_FAULT_*).
 */
uint32 UsbPdManager_GetFaultFlags(void);

/* ====================================================================== */
/*  Phase 2: ERU interrupt path                                           */
/* ====================================================================== */

/**
 * @brief ERU ISR callback for the USB-C PD/APU signals (flag only).
 *        Registered with Eru_RegisterCallback(ERU_CB_PD_ALERT, ...).
 *        Runs in interrupt context — sets a flag and a timestamp, no I2C.
 */
void UsbPdManager_IntrNotify(void);

/**
 * @brief TRUE while an ERU edge is queued but not yet serviced.
 *        Used by the CPU3 loop to wake out of its wait early.
 */
boolean UsbPdManager_IntrPending(void);

/**
 * @brief TRUE while the fast (5 ms) service cadence is active.
 *        Used by the CPU3 loop to pick its wait period.
 */
boolean UsbPdManager_IsBusy(void);

/**
 * @brief TRUE while the APU is out of reset (P15.5 high), tracked from the
 *        ERU edges in Phase 2. The Phase 3 hand-off gates APU dispatch on it.
 */
boolean UsbPdManager_IsApuReady(void);

/**
 * @brief Last mirrored Crossbar-Ready of the APU target for @p devIdx
 *        (PHY_Crossbar_Status / USB_PD_Status[5]), or the forced value.
 *        No I2C; the hand-off reads the target fresh before every write.
 */
boolean UsbPdManager_IsApuCrossbarReady(uint8 devIdx);

/**
 * @brief Readiness gate as last observed for @p devIdx: P15.5 (out of
 *        reset) AND Crossbar-Ready.
 */
boolean UsbPdManager_IsApuReadyForWrite(uint8 devIdx);

/** @brief Force Crossbar-Ready to 0/1 (gate testing) or APU_CROSSBAR_AUTO. */
void UsbPdManager_SetCrossbarForce(uint8 value);

/**
 * @brief The system entered S0 (called by the CPU3 loop on the transition):
 *        the PD state is re-read and the desired APU state re-applied.
 */
void UsbPdManager_OnS0Entry(void);

/**
 * @brief The system left S0 (called by the CPU3 loop on the transition):
 *        both HPD pins go low and the APU mode is treated as unknown.
 */
void UsbPdManager_OnS0Exit(void);

/**
 * @brief CPU3 pass while not in S0: keeps the PD ports disabled (port policy)
 *        and completes an open port command. No hand-off processing.
 */
void UsbPdManager_RunOffS0(void);

/** @brief Re-apply the HPD gates from the live S0 / P15.5 / APU-mode state. */
void UsbPdManager_ResyncHpd(void);

/** Diagnostics snapshot for the 'usbpd int' CLI command. */
typedef struct
{
    uint32  edgeCount;      /* ERU edges seen on OGU3                    */
    uint32  lastLatencyUs;  /* last edge-to-service latency, microseconds */
    uint32  maxLatencyUs;   /* worst edge-to-service latency seen        */
    boolean flagPending;    /* an edge is queued but unserviced          */
    boolean busy;           /* fast (5 ms) cadence active                */
    boolean apuReady;       /* P15.5 high: APU out of reset              */
    boolean apuIntLevel;    /* P10.8 level: APU command-complete line    */
} UsbPd_IntrStats_t;

/** @brief Zero the edge count and latency statistics. */
void UsbPdManager_ResetIntrStats(void);

/** @brief Fill @p out with the current interrupt-path statistics. */
void UsbPdManager_GetIntrStats(UsbPd_IntrStats_t *out);

#endif /* USBPD_MANAGER_H */
