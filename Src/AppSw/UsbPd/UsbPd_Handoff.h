/**
 * @file    UsbPd_Handoff.h
 * @brief   The 0xE0 PD-to-EC hand-off: one request record per PD port, driving
 *          the APU crossbar over I2C and reporting back to the PD.
 *
 * WHAT THIS MODULE DOES
 * ---------------------
 * When the PD controller has built the 5-byte Type-1 APU payload it writes it
 * to PORT_USER_REGS (0x1038), sets Busy (0x103D = 1) and raises the AMD event
 * 0xE0. The EC is the only I2C master, so it:
 *
 *   1. reads payload + Busy (0x1038..0x103D),
 *   2. waits until the APU is out of reset (P15.5) and its crossbar is ready
 *      (Type-3 byte0 b6; Type-5 b7 only triggers the Type-3 read),
 *   3. writes the payload to the APU target (Type-1, Index set by the EC),
 *      inserting a Safe command first when the mode changes,
 *   4. waits for USBC_PD_INT and reads Type-5 then Type-3 for the command
 *      status, retrying a bounded number of times,
 *   5. clears Busy (0x103D = 0). Only the EC clears Busy, and Busy clear is
 *      the only completion signal: there is no result byte (0x103E/0x103F
 *      are not used). The result is kept by the EC for logs and NvLog.
 *
 * Other inputs: Type-C detach aborts a request after the current attempt and
 * drives the APU to Safe; a PD reset (0x80) abandons the request without
 * touching Busy; an APU that is off or not ready completes the request
 * (EC result APU_OFF) and the latest desired state is re-applied once the APU
 * is ready (S0 entry / P15.5 rising edge).
 *
 * All of this runs on CPU3 (the sole I2C0 master); no I2C runs in interrupt
 * context. A stub APU path is kept for bench tests without an APU.
 */

#ifndef USBPD_HANDOFF_H
#define USBPD_HANDOFF_H

#include "Ifx_Types.h"

#define USBPD_HOF_PAYLOAD_LEN   5u

/** Where real PD requests are sent. Injected test requests always use the stub. */
typedef enum
{
    USBPD_APU_PATH_REAL = 0,        /* Type-1 write to the APU target      */
    USBPD_APU_PATH_STUB = 1,        /* fake APU, outcome set by the CLI    */
} UsbPd_ApuPath_t;

/** APU stub outcome (CLI-configurable). */
typedef enum
{
    USBPD_APU_STUB_COMPLETE = 0,    /* stub reports Command Complete */
    USBPD_APU_STUB_TIMEOUT  = 1,    /* stub reports a timeout        */
} UsbPd_ApuStubMode_t;

/** Per-port hand-off state. */
typedef enum
{
    USBPD_HOF_IDLE = 0,     /* no request                                     */
    USBPD_HOF_PENDING,      /* request held until the APU is ready / free     */
    USBPD_HOF_APU_BUSY,     /* Type-1 written, waiting for the command status */
    USBPD_HOF_RECOVERING,   /* between a failed attempt and the retry         */
    USBPD_HOF_DONE,         /* completed, Busy cleared (transient)            */
    USBPD_HOF_TERMFAIL,     /* terminal failure: PORT_DISABLE open, Busy held */
} UsbPd_HofState_t;

/** Diagnostics snapshot for one port. */
typedef struct
{
    UsbPd_HofState_t state;
    uint8   payload[USBPD_HOF_PAYLOAD_LEN];
    uint8   busy;
    uint8   attempt;
    uint32  requests;       /* 0xE0 (and injected) seen            */
    uint32  completions;    /* finished with result OK             */
    uint32  timeouts;       /* finished with result TIMEOUT        */
    uint32  elapsedMs;      /* time since the current request began */
    uint8   lastResult;     /* EC result of the last finished request   */
    uint8   lastMode;       /* mode last completed on the APU, 0xFF unknown */
    boolean safeStep;       /* current command is the inserted Safe step */
    boolean pdOwned;        /* the PD waits on this request (Busy=1)      */
    boolean replayPending;  /* desired state to apply once the APU is ready */
    uint32  naks;
    uint32  rejects;
    uint32  apuOff;
    uint32  aborts;
    uint32  busyWrFails;    /* Busy-clear (0x103D) write to the PD rejected */
} UsbPd_HofStatus_t;

/** Timing parameters (build defaults, adjustable at run time). */
typedef struct
{
    uint8   attempts;           /* APU command attempts per request        */
    uint32  attemptTimeoutMs;   /* per-attempt wait for Command Complete   */
    uint32  watchdogMs;         /* whole-request bound while the PD waits  */
    uint32  readyWaitMs;        /* wait for Crossbar-Ready before APU_OFF  */
} UsbPd_HofCfg_t;

/** @brief Reset all per-port records, timing parameters and the stub. */
void UsbPd_Handoff_Init(void);

/**
 * @brief 0xE0 from the PD on device @p devIdx: read the payload + busy and
 *        start a request. Reads PORT_USER_REGS over I2C0.
 */
void UsbPd_Handoff_OnRequest(uint8 devIdx);

/**
 * @brief 0xC0 from the PD on device @p devIdx: its WAIT_EC timer expired.
 *        An active request keeps running; Busy ownership is re-checked when
 *        it finishes.
 */
void UsbPd_Handoff_OnTimeout(uint8 devIdx);

/** @brief Type-C detach on @p devIdx: abort after the current attempt, go Safe. */
void UsbPd_Handoff_OnDetach(uint8 devIdx);

/**
 * @brief PD controller reset (0x80) on @p devIdx, before its HPI re-init:
 *        abandon any request without writing result or Busy, drive Safe.
 */
void UsbPd_Handoff_OnPdReset(uint8 devIdx);

/** @brief APU out-of-reset (P15.5) edge. Rising: re-apply desired state. */
void UsbPd_Handoff_OnApuReady(boolean ready);

/** @brief System entered S0: re-read every port and re-apply desired state. */
void UsbPd_Handoff_OnS0Entry(void);

/** @brief Re-open/close each port's HPD crossbar gate from the last APU mode. */
void UsbPd_Handoff_ResyncHpd(void);

/**
 * @brief Advance the state machines. Call once per USB-PD service pass
 *        (from UsbPdManager_Run()).
 */
void UsbPd_Handoff_Run(void);

/** @brief TRUE while any port has an active request (hold the fast cadence). */
boolean UsbPd_Handoff_IsActive(void);

/* ---- test / CLI ------------------------------------------------------- */

/**
 * @brief Inject a 0xE0 with a canned 5-byte payload, with no PD needed.
 *        Used by 'usbpd e0' and the self-test. Injected requests always use
 *        the APU stub, bypass the readiness gate and skip all PD writes.
 */
void UsbPd_Handoff_InjectRequest(uint8 devIdx, const uint8 *payload5);

/**
 * @brief Apply a payload to the APU through the normal path (readiness gate,
 *        Safe-first, retries) without a PD request. No PD writes. Used to
 *        measure the APU configure time from the CLI.
 */
void UsbPd_Handoff_Apply(uint8 devIdx, const uint8 *payload5);

/**
 * @brief Read-only diagnostic snapshot of one controller's hand-off context:
 *        the raw 5-byte payload + Busy from 0x1038..0x103D (decoded
 *        against the Type-1 bitmap), TYPE_C/PD/ALT_MODE/VBUS for correlation,
 *        and the current state-machine settings. Writes nothing.
 */
void UsbPd_Handoff_Capture(uint8 devIdx);

/**
 * @brief Run the REAL PD payload through the state machine on demand: if
 *        Busy == 1 a normal request is started, otherwise nothing is done.
 */
void UsbPd_Handoff_RunLive(uint8 devIdx);

/**
 * @brief Re-read payload + Busy for one port and reconcile the EC view with
 *        the PD. Call after an event the EC may have missed or mis-read (I2C
 *        timeout / bus reinit / 0xC0 / PD re-init). If Busy==1 with no active
 *        request, the outstanding request is serviced.
 */
void UsbPd_Handoff_Reconcile(uint8 devIdx);

/**
 * @brief Startup: a Busy=1 found at EC boot is stale. The EC returns the APU
 *        to Safe (or reports APU_OFF if the APU is in reset), writes a
 *        non-zero result and clears Busy. Call once after the PD bring-up.
 */
void UsbPd_Handoff_StartupReconcile(void);

void            UsbPd_Handoff_SetApuPath(UsbPd_ApuPath_t path);
UsbPd_ApuPath_t UsbPd_Handoff_GetApuPath(void);

/** @brief Configure the APU stub outcome and delay (ms). */
void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs);

void UsbPd_Handoff_GetCfg(UsbPd_HofCfg_t *out);
void UsbPd_Handoff_SetCfg(const UsbPd_HofCfg_t *cfg);

/** @brief Measured APU configure time (Type-1 write to Command Complete). */
void UsbPd_Handoff_GetTiming(uint8 mode, uint32 *pLastMs, uint32 *pMaxMs,
                             uint32 *pCount);

/** @brief Read back the per-port status (NULL-safe). */
void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out);

const char *UsbPd_Handoff_ResultName(uint8 result);
const char *UsbPd_Handoff_StateName(UsbPd_HofState_t state);

/** @brief Current stub mode / delay, for the CLI. */
UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void);
uint32              UsbPd_Handoff_GetApuDelayMs(void);

#endif /* USBPD_HANDOFF_H */
