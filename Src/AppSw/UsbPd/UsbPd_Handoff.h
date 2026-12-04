/**
 * @file    UsbPd_Handoff.h
 * @brief   Phase 3: the 0xE0 PD-to-EC hand-off state machine, with the APU
 *          stubbed.
 *
 * WHAT THIS MODULE DOES
 * ---------------------
 * When the PD controller finishes building the 5-byte Type-1 APU payload it
 * raises the AMD embedded event 0xE0 (HPI_EVT_AMD_APU_REQUEST) and sets its
 * MUX-busy byte. In the agreed "EC in the middle" architecture the EC must:
 *
 *   1. read the 5-byte payload + busy from PORT_USER_REGS (0x1038 / 0x103D),
 *   2. forward the payload to the APU,
 *   3. clear busy (write 0 to 0x103D) once the APU completes or the EC has
 *      finished its recovery - busy clear means "EC ready for the next
 *      request", never "APU update succeeded".
 *
 * Phase 3 implements steps 1 and 3 for real, and step 2 against a STUB: a
 * fake APU that returns Complete or Timeout after a configurable delay. The
 * real APU I2C write (0x54 / 0x58, Type-1) is Phase 4 and replaces only the
 * dispatch call - the 0xE0 decode, request record and busy-clear are final.
 *
 * All of this runs on CPU3 (the sole I2C0 master); no I2C runs in interrupt
 * context. The 0xC0 event (the PD's own WAIT_EC timer expiring) drives the
 * same recovery path.
 */

#ifndef USBPD_HANDOFF_H
#define USBPD_HANDOFF_H

#include "Ifx_Types.h"

#define USBPD_HOF_PAYLOAD_LEN   5u

/** APU stub outcome (CLI-configurable). */
typedef enum
{
    USBPD_APU_STUB_COMPLETE = 0,    /* stub reports Command Complete */
    USBPD_APU_STUB_TIMEOUT  = 1,    /* stub reports a timeout        */
} UsbPd_ApuStubMode_t;

/** Per-port hand-off state (see the Phase 3 state diagram). */
typedef enum
{
    USBPD_HOF_IDLE = 0,     /* no request                                     */
    USBPD_HOF_PENDING,      /* 0xE0 read, busy=1, held until APU is ready     */
    USBPD_HOF_APU_BUSY,     /* dispatched to the APU (stub), awaiting result  */
    USBPD_HOF_RECOVERING,   /* timeout path: EC recovering before busy clear  */
    USBPD_HOF_DONE,         /* completed, busy cleared (transient)            */
} UsbPd_HofState_t;

/** Diagnostics snapshot for one port. */
typedef struct
{
    UsbPd_HofState_t state;
    uint8   payload[USBPD_HOF_PAYLOAD_LEN];
    uint8   busy;
    uint8   attempt;
    uint32  requests;       /* 0xE0 (and injected) seen            */
    uint32  completions;    /* stub Complete outcomes              */
    uint32  timeouts;       /* stub Timeout / 0xC0 outcomes        */
    uint32  elapsedMs;      /* time since the current request began */
} UsbPd_HofStatus_t;

/** @brief Reset all per-port records and the stub. */
void UsbPd_Handoff_Init(void);

/**
 * @brief 0xE0 from the PD on device @p devIdx: read the payload + busy and
 *        start a request. Reads PORT_USER_REGS over I2C0.
 */
void UsbPd_Handoff_OnRequest(uint8 devIdx);

/**
 * @brief 0xC0 from the PD on device @p devIdx: its WAIT_EC timer expired;
 *        the EC recovers and clears busy.
 */
void UsbPd_Handoff_OnTimeout(uint8 devIdx);

/**
 * @brief Advance the state machine and the APU-stub timers. Call once per
 *        USB-PD service pass (from UsbPdManager_Run()).
 */
void UsbPd_Handoff_Run(void);

/** @brief TRUE while any port has an active request (hold the fast cadence). */
boolean UsbPd_Handoff_IsActive(void);

/* ---- test / CLI ------------------------------------------------------- */

/**
 * @brief Inject a 0xE0 with a canned 5-byte payload, with no PD needed.
 *        Used by 'usbpd e0' and the self-test. Injected requests bypass the
 *        APU-ready gate and skip the real busy-clear I2C write.
 */
void UsbPd_Handoff_InjectRequest(uint8 devIdx, const uint8 *payload5);

/**
 * @brief Read-only diagnostic snapshot of one controller's hand-off context:
 *        the raw 5-byte payload + busy from 0x1038/0x103D (decoded against the
 *        AMD 40-bit Type-1 bitmap), plus TYPE_C/PD/ALT_MODE/VBUS for
 *        correlation and the current state-machine + stub settings. Does NOT
 *        start a request and writes nothing to the PD. Safe any time.
 */
void UsbPd_Handoff_Capture(uint8 devIdx);

/**
 * @brief Run the REAL PD payload through the state machine on demand.
 *
 * Captures the context (see UsbPd_Handoff_Capture), then reads the actual
 * payload + busy from 0x1038/0x103D. If busy == 1 it starts a real request
 * (APU stubbed, but the busy-clear I2C write to the PD is real, exactly as a
 * real 0xE0 would behave). If busy == 0 it reports "no pending request" and
 * dispatches nothing. Unlike UsbPd_Handoff_InjectRequest this uses the bytes
 * the PD actually placed in its registers, not a canned payload.
 */
void UsbPd_Handoff_RunLive(uint8 devIdx);

/**
 * @brief Re-read payload + Busy for one port and reconcile the EC view with
 *        the PD. Call after an event the EC may have missed or mis-read (I2C
 *        timeout / bus reinit / 0xC0 / APU reset / S-state exit). If Busy==1
 *        with no active request, the outstanding request is serviced.
 */
void UsbPd_Handoff_Reconcile(uint8 devIdx);

/**
 * @brief Startup reconcile (C6): for every port, clear a stale Busy left over
 *        from before this EC boot by servicing the outstanding request. Call
 *        once from the manager init after the PD devices are brought up.
 */
void UsbPd_Handoff_StartupReconcile(void);

/** @brief Configure the APU stub outcome and delay (ms). */
void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs);

/** @brief Read back the per-port status (NULL-safe). */
void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out);

/** @brief Current stub mode / delay, for the CLI. */
UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void);
uint32              UsbPd_Handoff_GetApuDelayMs(void);

#endif /* USBPD_HANDOFF_H */
