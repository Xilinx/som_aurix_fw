/**
 * @file    UsbPd_Handoff.c
 * @brief   0xE0 PD-to-EC hand-off state machine with the real APU I2C path.
 *
 * See UsbPd_Handoff.h for the design. Per port:
 *
 *   IDLE -> PENDING --(P15.5 + Crossbar-Ready, APU free)--> APU_BUSY
 *   APU_BUSY --(Type-3 status 01)--> next step (main write after Safe) or done
 *   APU_BUSY --(status 10 / attempt timeout / NAK)--> RECOVERING -> PENDING
 *   done: clear Busy (0x103D) -> IDLE (no result byte; EC-internal result)
 *
 * Only one APU command is in flight at a time across both ports, because
 * USBC_PD_INT is shared by the APU targets.
 */

#include "UsbPd_Handoff.h"
#include "UsbPd_ApuIf.h"
#include "UsbPd_Cfg.h"
#include "Cypd6129_Drv.h"
#include "UsbPd_HpiRegs.h"
#include "UsbPd_Manager.h"
#include "UsbPd_Hpd.h"
#include "UsbPd_PortCtl.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "NvLog.h"
#include <string.h>

#if (USBPD_FEATURE_ENABLE == 1u)

/* Attempts x per-attempt timeout must fit the 500 ms PD windows
 * (tAttentionToDPConfigure, tEnterUSB) together with the PD and EC overhead.
 * These defaults are placeholders until the APU configure time is measured
 * ('usbpd apustat'); all four can be changed at run time ('usbpd apucfg'). */
#ifndef USBPD_APU_ATTEMPTS
#define USBPD_APU_ATTEMPTS          2u
#endif
#ifndef USBPD_APU_ATTEMPT_MS
#define USBPD_APU_ATTEMPT_MS        200u
#endif
#ifndef USBPD_HOF_WATCHDOG_MS
#define USBPD_HOF_WATCHDOG_MS       450u
#endif
#ifndef USBPD_HOF_READY_WAIT_MS
#define USBPD_HOF_READY_WAIT_MS     100u
#endif
/* Type-5 poll while waiting for Command Complete, in case the shared
 * USBC_PD_INT edge was consumed by another source. */
#ifndef USBPD_APU_POLL_MS
#define USBPD_APU_POLL_MS           10u
#endif
/* Readiness poll for a deferred re-apply (no PD is waiting on it). */
#ifndef USBPD_APU_READY_POLL_MS
#define USBPD_APU_READY_POLL_MS     50u
#endif
#ifndef USBPD_APU_RETRY_GAP_MS
#define USBPD_APU_RETRY_GAP_MS      5u
#endif
/* Type-1 Index written for each PD port. The PD's byte 0 is replaced. */
#ifndef USBPD_APU_INDEX_P0
#define USBPD_APU_INDEX_P0          0x00u
#endif
#ifndef USBPD_APU_INDEX_P1
#define USBPD_APU_INDEX_P1          0x00u
#endif
#ifndef USBPD_APU_PATH_DEFAULT
#define USBPD_APU_PATH_DEFAULT      USBPD_APU_PATH_REAL
#endif
/* Guide 57239 5.1.3.5: USB 3.x <-> USB 3.x + DP via Safe must stay in Safe
 * for less than 84 ms or the USB 3.x link drops to USB 2.0. */
#define USBPD_SAFE_DWELL_LIMIT_MS   84u
/* Terminal failure (both attempts failed, PD waiting): the port is bounced
 * once. 1 = port disable first and Busy cleared when the disable completes;
 * 0 = Busy cleared first, then port disable. port enable follows once the
 * port's Crossbar Ready reads 1 (UsbPd_Manager port policy). */
#ifndef USBPD_TERMFAIL_DISABLE_FIRST
#define USBPD_TERMFAIL_DISABLE_FIRST 1
#endif
#define USBPD_APU_INT_SVC_MS        20u

#define HOF_NO_OWNER                0xFFu
#define HOF_STEP_LIMIT              8u

/* ================================================================== */
/*  State                                                             */
/* ================================================================== */

typedef struct
{
    UsbPd_HofState_t state;
    uint8   payload[USBPD_HOF_PAYLOAD_LEN];  /* desired state from the PD  */
    uint8   cmd[USBPD_HOF_PAYLOAD_LEN];      /* command on the APU now     */
    uint8   lastCmd[USBPD_HOF_PAYLOAD_LEN];  /* last command completed     */
    uint8   nextPayload[USBPD_HOF_PAYLOAD_LEN];
    uint8   nextBusy;
    boolean nextValid;      /* newer 0xE0 arrived while a command was in flight */
    uint8   busy;
    uint8   attempt;
    uint8   forcedResult;   /* reported even if the Safe step succeeds      */
    uint8   lastResult;
    uint8   lastMode;       /* APU_MODE_UNKNOWN until a command completes   */
    boolean testBypass;     /* injected: stub, no gate, no PD writes        */
    boolean pdOwned;        /* PD waits: clear Busy at the end             */
    boolean pdTimedOut;     /* 0xC0 seen: re-check Busy before clearing it  */
    boolean safeStep;       /* current command is the inserted Safe step    */
    boolean safeDone;       /* Safe step of this attempt already completed  */
    boolean safeOnly;       /* abort / stale / PD reset: go Safe and finish */
    boolean abortReq;       /* detach: stop after the current attempt       */
    boolean replayPending;  /* re-apply desired state once the APU is ready */
    boolean heldNoted;
    uint8   termFails;      /* consecutive terminal failures on this port    */
    boolean portBounced;    /* already bounced this episode: next fail = down */
    uint32  tStartMs;
    uint32  tDispatchMs;    /* first APU write of this request: watchdog base */
    uint32  tCmdMs;
    uint32  tSafeDoneMs;
    uint32  tPollMs;
    uint32  tRetryMs;
    uint32  tReplayPollMs;
    uint32  stubDueMs;
    uint32  requests;
    uint32  completions;
    uint32  timeouts;
    uint32  naks;
    uint32  rejects;
    uint32  apuOff;
    uint32  aborts;
    uint32  busyWrFails;    /* Busy-clear (0x103D) write to the PD rejected */
} UsbPd_HofPort_t;

static UsbPd_HofPort_t      s_hof[CYPD_DEVICE_COUNT];
static uint8                s_apuOwner   = HOF_NO_OWNER;
static UsbPd_ApuPath_t      s_path       = USBPD_APU_PATH_DEFAULT;
static UsbPd_ApuStubMode_t  s_apuMode    = USBPD_APU_STUB_COMPLETE;
static uint32               s_apuDelayMs = 20u;
static UsbPd_HofCfg_t       s_cfg;
static uint32               s_cfgLastMs[APU_MODE_MAX + 1u];
static uint32               s_cfgMaxMs[APU_MODE_MAX + 1u];
static uint32               s_cfgCount[APU_MODE_MAX + 1u];
static uint32               s_lastIntSvcMs;
/* After a watchdog expiry with a command on the APU, no new write until the
 * abandoned command's own timeout has passed (avoids a Lost Command). */
static boolean              s_apuQuiet;
static uint32               s_apuQuietUntilMs;

static const uint8 s_apuIndex[CYPD_DEVICE_COUNT] =
{
    USBPD_APU_INDEX_P0, USBPD_APU_INDEX_P1
};

static void prv_Step(uint8 devIdx);

/* ================================================================== */
/*  Helpers                                                           */
/* ================================================================== */

const char *UsbPd_Handoff_StateName(UsbPd_HofState_t s)
{
    switch (s)
    {
        case USBPD_HOF_IDLE:       return "IDLE";
        case USBPD_HOF_PENDING:    return "PENDING";
        case USBPD_HOF_APU_BUSY:   return "APU_BUSY";
        case USBPD_HOF_RECOVERING: return "RECOVERING";
        case USBPD_HOF_DONE:       return "DONE";
        case USBPD_HOF_TERMFAIL:   return "TERMFAIL";
        default:                   return "?";
    }
}

const char *UsbPd_Handoff_ResultName(uint8 r)
{
    switch (r)
    {
        case HPI_APU_RESULT_OK:      return "OK";
        case HPI_APU_RESULT_NAK:     return "NAK";
        case HPI_APU_RESULT_TIMEOUT: return "TIMEOUT";
        case HPI_APU_RESULT_REJECT:  return "REJECT";
        case HPI_APU_RESULT_APU_OFF: return "APU_OFF";
        case HPI_APU_RESULT_ABORTED: return "ABORTED";
        default:                     return "?";
    }
}

static const char *prv_ModeName(uint8 m)
{
    switch (m)
    {
        case APU_MODE_SAFE:      return "Safe";
        case APU_MODE_USB3:      return "USB3";
        case APU_MODE_DP4:       return "DP4";
        case APU_MODE_USB3_DP2:  return "USB3+DP2";
        case APU_MODE_USB4_TBT3: return "USB4/TBT3";
        case APU_MODE_UNKNOWN:   return "unknown";
        default:                 return "invalid";
    }
}

static const char *prv_Name(uint8 devIdx)
{
    return CYPD_DEVICES[devIdx].name;
}

static boolean prv_Expired(uint32 now, uint32 since, uint32 ms)
{
    return (boolean)((now - since) >= ms);
}

static boolean prv_UseStub(uint8 devIdx)
{
    return (boolean)(s_hof[devIdx].testBypass || (s_path == USBPD_APU_PATH_STUB));
}

static uint8 prv_DesiredMode(uint8 devIdx)
{
    return s_hof[devIdx].safeOnly ? APU_MODE_SAFE
                                  : (uint8)(s_hof[devIdx].payload[1] & APU_MODE_MASK);
}

static void prv_NvFault(uint8 devIdx, uint8 code)
{
    NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                   ((uint32)devIdx << 8u) | code);
}

static boolean prv_ReadUserRegs(uint8 devIdx, uint8 *buf6)
{
    Cypd_Status_t st = Cypd_HpiRead(devIdx, HPI_REG_PORT_USER_REGS, buf6,
                                    USBPD_HOF_PAYLOAD_LEN + 1u);
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s] USER_REGS 0x1038 read FAILED (err=%d)\r\n",
                     prv_Name(devIdx), (int)st);
        prv_NvFault(devIdx, 0x32u);
        return FALSE;
    }
    return TRUE;
}

/* Name of a Cypd_Status_t, so a failed HPI write says WHY (no I2C ack, no
 * response within the window, or an error response code from the PD). */
static const char *prv_CypdStName(Cypd_Status_t st)
{
    switch (st)
    {
        case CYPD_OK:           return "ok";
        case CYPD_ERR_I2C:      return "I2C error (NAK/timeout on the bus)";
        case CYPD_ERR_TIMEOUT:  return "no PD response within window";
        case CYPD_ERR_BOOT_MODE:return "boot-mode";
        case CYPD_ERR_BAD_IMAGE:return "bad image";
        case CYPD_ERR_RESPONSE: return "PD returned an error response";
        case CYPD_ERR_INVALID:  return "invalid argument";
        case CYPD_ERR_BUSY:     return "port command in progress";
        default:                return "unknown";
    }
}

/* Busy clear (0x103D = 0) is the only completion signal: the PD has no result
 * byte. The write status is the confirmation; a read-back is not, because the
 * PD may already have set Busy again for its next request. The result stays
 * EC-internal (log, counters, NvLog). */
static void prv_ReportToPd(uint8 devIdx, uint8 result)
{
    const char *name = prv_Name(devIdx);
    uint8 zero = 0u;
    Cypd_Status_t wst;

    if (s_hof[devIdx].testBypass)
    {
        Debug_Printf("[HOF %s] (injected) result %s, Busy clear skipped\r\n",
                     name, UsbPd_Handoff_ResultName(result));
        return;
    }
    if (!s_hof[devIdx].pdOwned)
    {
        Debug_Printf("[HOF %s] result %s: PD is not waiting (Busy not owned), "
                     "nothing to clear\r\n", name, UsbPd_Handoff_ResultName(result));
        return;
    }
    wst = Cypd_HpiWrite(devIdx, HPI_REG_APU_MUX_BUSY, &zero, 1u);
    if (wst != CYPD_OK)
    {
        s_hof[devIdx].busyWrFails++;
        Debug_Printf("[HOF %s] busy-clear write FAILED: %s, PD resp=0x%02X "
                     "(0xFF=none) (total %u)\r\n", name, prv_CypdStName(wst),
                     (unsigned)Cypd_GetLastWriteResponse(devIdx),
                     (unsigned)s_hof[devIdx].busyWrFails);
        prv_NvFault(devIdx, 0x30u);
    }
    else
    {
        Debug_Printf("[HOF %s] busy cleared (0x103D=0), EC result %s\r\n",
                     name, UsbPd_Handoff_ResultName(result));
    }
}

/* After a 0xC0 the PD may have dropped this request (older PD builds abort to
 * Safe and clear Busy themselves). Only report if Busy is still set for the
 * same payload; a different payload with Busy set is a new request. */
static void prv_ReportAfterPdTimeout(uint8 devIdx, uint8 result)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];

    if (!prv_ReadUserRegs(devIdx, buf))
    {
        return;
    }
    if (buf[USBPD_HOF_PAYLOAD_LEN] != 1u)
    {
        Debug_Printf("[HOF %s] after 0xC0: PD already cleared Busy - nothing to "
                     "report\r\n", prv_Name(devIdx));
        return;
    }
    if (memcmp(buf, s_hof[devIdx].payload, USBPD_HOF_PAYLOAD_LEN) == 0)
    {
        prv_ReportToPd(devIdx, result);
        return;
    }
    Debug_Printf("[HOF %s] after 0xC0: Busy=1 with a new payload - treating as a "
                 "new request\r\n", prv_Name(devIdx));
    memcpy(s_hof[devIdx].nextPayload, buf, USBPD_HOF_PAYLOAD_LEN);
    s_hof[devIdx].nextBusy  = 1u;
    s_hof[devIdx].nextValid = TRUE;
}

static void prv_ReleaseApu(uint8 devIdx)
{
    if (s_apuOwner == devIdx)
    {
        s_apuOwner = HOF_NO_OWNER;
    }
}

static void prv_StartRequest(uint8 devIdx, const uint8 *payload, uint8 busy,
                             boolean testBypass, boolean pdOwned,
                             boolean safeOnly, uint8 forcedResult,
                             const char *why);

/* Report the finished request to the PD (Busy clear), unless it lost Busy
 * ownership to a PD timeout or a newer request. */
static void prv_Report(uint8 devIdx, uint8 result)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];

    if (h->pdTimedOut && h->pdOwned && !h->testBypass)
    {
        prv_ReportAfterPdTimeout(devIdx, result);
    }
    else
    {
        prv_ReportToPd(devIdx, result);
    }
}

/* Return the record to IDLE and start a request queued meanwhile. */
static void prv_Close(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];

    Debug_Printf("[HOF %s] -> IDLE: result %s, APU mode %s, %u ms\r\n",
                 prv_Name(devIdx), UsbPd_Handoff_ResultName(h->lastResult),
                 prv_ModeName(h->lastMode),
                 (unsigned)(Stm_GetTimeMs() - h->tStartMs));

    h->state      = USBPD_HOF_IDLE;
    h->safeStep   = FALSE;
    h->safeOnly   = FALSE;
    h->abortReq   = FALSE;
    h->pdOwned    = FALSE;
    h->pdTimedOut = FALSE;
    h->testBypass = FALSE;
    h->forcedResult = HPI_APU_RESULT_OK;

    if (h->nextValid)
    {
        h->nextValid = FALSE;
        prv_StartRequest(devIdx, h->nextPayload, h->nextBusy, FALSE,
                         (boolean)(h->nextBusy == 1u), FALSE,
                         HPI_APU_RESULT_OK, "queued 0xE0");
    }
}

/* Terminal-failure port bounce: the APU state is unknown and HPD is gated
 * low until a mode is confirmed again. FALSE if port disable was not sent. */
static boolean prv_StartBounce(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];

    h->portBounced = TRUE;
    h->lastMode    = APU_MODE_UNKNOWN;
    UsbPd_Hpd_SetCrossbarDp(devIdx, FALSE);
    prv_NvFault(devIdx, 0x3Au);
    Debug_Printf("[HOF %s] terminal failure #%u: port bounce - port disable now, "
                 "port enable once Crossbar Ready\r\n", prv_Name(devIdx),
                 (unsigned)h->termFails);
    return UsbPd_PortCtl_Disable(devIdx, "terminal failure");
}

static void prv_Finish(uint8 devIdx, uint8 result)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    boolean bounce = FALSE;

    if ((h->forcedResult != HPI_APU_RESULT_OK) && (result == HPI_APU_RESULT_OK))
    {
        result = h->forcedResult;
    }
    prv_ReleaseApu(devIdx);

    switch (result)
    {
        case HPI_APU_RESULT_OK:      h->completions++; break;
        case HPI_APU_RESULT_NAK:     h->naks++;        prv_NvFault(devIdx, 0x35u); break;
        case HPI_APU_RESULT_TIMEOUT: h->timeouts++;    prv_NvFault(devIdx, 0x31u); break;
        case HPI_APU_RESULT_REJECT:  h->rejects++;     prv_NvFault(devIdx, 0x36u); break;
        case HPI_APU_RESULT_APU_OFF: h->apuOff++;      prv_NvFault(devIdx, 0x37u); break;
        case HPI_APU_RESULT_ABORTED: prv_NvFault(devIdx, 0x39u); break;
        default: break;
    }
    h->state      = USBPD_HOF_DONE;
    h->lastResult = result;

    /* A genuine APU failure (TIMEOUT/NAK after all attempts) while the PD
     * waits bounces the port once. A second one after the bounce leaves the
     * port as it is until a real unplug; a real mode that succeeds, or a
     * real unplug, ends the episode. */
    if ((result == HPI_APU_RESULT_TIMEOUT) || (result == HPI_APU_RESULT_NAK))
    {
        h->termFails++;
        if (h->portBounced)
        {
            Debug_Printf("[HOF %s] terminal failure #%u after a bounce: port DOWN, "
                         "physical replug required\r\n", prv_Name(devIdx),
                         (unsigned)h->termFails);
            prv_NvFault(devIdx, 0x3Bu);
        }
        else if (h->pdOwned && !h->testBypass)
        {
            bounce = TRUE;
        }
    }
    else if ((result == HPI_APU_RESULT_OK) &&
             (prv_DesiredMode(devIdx) != APU_MODE_SAFE))
    {
        h->termFails   = 0u;
        h->portBounced = FALSE;
    }

#if (USBPD_TERMFAIL_DISABLE_FIRST != 0)
    if (bounce && prv_StartBounce(devIdx))
    {
        h->state = USBPD_HOF_TERMFAIL;
        Debug_Printf("[HOF %s] Busy is cleared once port disable completes\r\n",
                     prv_Name(devIdx));
        return;
    }
    prv_Report(devIdx, result);
#else
    prv_Report(devIdx, result);
    if (bounce)
    {
        (void)prv_StartBounce(devIdx);
    }
#endif
    prv_Close(devIdx);
}

/* Turn the active request into "drive Safe, then finish". Used for detach
 * (result REJECT) and PD reset (no PD reporting). */
static void prv_ConvertToSafe(uint8 devIdx, uint8 forcedResult, const char *why)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];

    h->safeOnly     = TRUE;
    h->safeStep     = FALSE;
    h->safeDone     = FALSE;
    h->abortReq     = FALSE;
    h->attempt      = 1u;
    h->forcedResult = forcedResult;
    h->state        = USBPD_HOF_PENDING;
    h->aborts++;
    Debug_Printf("[HOF %s] %s: driving the APU to Safe before finishing\r\n",
                 prv_Name(devIdx), why);
    prv_NvFault(devIdx, 0x38u);
}

static void prv_RecordTiming(uint8 mode, uint32 ms)
{
    if (mode > APU_MODE_MAX)
    {
        return;
    }
    s_cfgLastMs[mode] = ms;
    if (ms > s_cfgMaxMs[mode])
    {
        s_cfgMaxMs[mode] = ms;
    }
    s_cfgCount[mode]++;
}

/* Last idle-service status logged per device, so an unchanging interrupt
 * state is reported once rather than at the idle-service cadence. */
static uint8   s_idleIntLast[CYPD_DEVICE_COUNT];
static boolean s_idleXbarLast[CYPD_DEVICE_COUNT];
static boolean s_idleLogValid[CYPD_DEVICE_COUNT];

/* Service USBC_PD_INT when no command is in flight, so stale sources are
 * cleared and the crossbar-ready state is mirrored on every change.
 *
 * The real-time crossbar status (b7) and the crossbar state-change notice
 * (b0) are housekeeping, not EC actions. With a port detached or not yet
 * configured the APU re-raises the state-change bit continuously, holding
 * USBC_PD_INT asserted, so this path keeps running at its cadence. We still
 * read every time (to catch a real command-complete / transfer-error /
 * mailbox source), but only log when the reported state actually changes -
 * never a flood of the identical line. */
static void prv_ServiceIdleInt(void)
{
    uint8 i;
    UsbPd_ApuStatus_t s;

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        boolean before = UsbPd_ApuIf_GetCrossbarMirror(i);
        boolean repeat;

        if (UsbPd_ApuIf_Service(i, s_apuIndex[i], &s) != I2C_OK)
        {
            continue;
        }

        repeat = s_idleLogValid[i] &&
                 (s.intStatus == s_idleIntLast[i]) &&
                 (s.crossbarReady == s_idleXbarLast[i]);

        if (((s.intStatus & ~APU_INT_CROSSBAR_STATUS) != 0u) && !repeat)
        {
            Debug_Printf("[APU 0x%02X] INT status 0x%02X crossbar=%u%s "
                         "[PHY=%u xferErr=%u cmdDone=%u xbarChg=%u mbox=%u]\r\n",
                         (unsigned)UsbPd_ApuIf_Addr(i), (unsigned)s.intStatus,
                         (unsigned)s.crossbarReady,
                         (before != s.crossbarReady) ? " (changed)" : "",
                         (unsigned)((s.intStatus & APU_INT_CROSSBAR_STATUS) != 0u),
                         (unsigned)((s.intStatus & APU_INT_XFER_ERROR)      != 0u),
                         (unsigned)((s.intStatus & APU_INT_CMD_COMPLETE)    != 0u),
                         (unsigned)((s.intStatus & APU_INT_CROSSBAR_CHANGE) != 0u),
                         (unsigned)((s.intStatus & APU_INT_MAILBOX)         != 0u));
        }

        s_idleIntLast[i]  = s.intStatus;
        s_idleXbarLast[i] = s.crossbarReady;
        s_idleLogValid[i] = TRUE;
    }
}

/* ================================================================== */
/*  Command planning and the APU write                                */
/* ================================================================== */

typedef enum { PLAN_WRITE, PLAN_SKIP, PLAN_INVALID } prv_Plan_t;

static prv_Plan_t prv_PlanCommand(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    uint8 desired = prv_DesiredMode(devIdx);

    if (!h->safeOnly &&
        (((h->payload[1] & APU_MODE_RSVD_BIT) != 0u) || (desired > APU_MODE_MAX)))
    {
        return PLAN_INVALID;
    }

    memcpy(h->cmd, h->payload, USBPD_HOF_PAYLOAD_LEN);
    h->cmd[0] = s_apuIndex[devIdx];

    /* Guide 5.1.3.7: any change between non-Safe modes goes through Safe.
     * An unknown APU state (boot, APU reset, failed command) counts as a
     * change. */
    h->safeStep = (boolean)(!h->safeDone &&
                            (desired != APU_MODE_SAFE) &&
                            (h->lastMode != APU_MODE_SAFE) &&
                            (h->lastMode != desired));
    if (h->safeStep || (desired == APU_MODE_SAFE))
    {
        h->cmd[1] = (uint8)(h->cmd[1] & (uint8)~(APU_MODE_MASK | APU_MODE_RSVD_BIT));
    }

    /* USB4 and TBT3 must be 0 unless Mode is USB4/TBT3, including in the
     * inserted Safe step. */
    if ((h->cmd[1] & APU_MODE_MASK) != APU_MODE_USB4_TBT3)
    {
        h->cmd[2] = (uint8)(h->cmd[2] & (uint8)~(APU_T1_B2_USB4 | APU_T1_B2_TBT3));
    }

    if (!h->safeStep && !prv_UseStub(devIdx) &&
        (h->lastMode != APU_MODE_UNKNOWN) &&
        (memcmp(h->cmd, h->lastCmd, USBPD_HOF_PAYLOAD_LEN) == 0))
    {
        return PLAN_SKIP;
    }
    return PLAN_WRITE;
}

static void prv_AttemptFailed(uint8 devIdx, uint8 result, const char *why);

/* Record the APU mode and open or close the HPD crossbar gate with it: HPD
 * may be high only while the crossbar is confirmed in a DP mode. */
static void prv_SetLastMode(uint8 devIdx, uint8 mode)
{
    s_hof[devIdx].lastMode = mode;
    UsbPd_Hpd_SetCrossbarDp(devIdx, (boolean)((mode == APU_MODE_DP4) ||
                                              (mode == APU_MODE_USB3_DP2)));
}

static void prv_Dispatch(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    const char *name = prv_Name(devIdx);
    uint32 now = Stm_GetTimeMs();
    prv_Plan_t plan;

    plan = prv_PlanCommand(devIdx);
    if (plan == PLAN_INVALID)
    {
        Debug_Printf("[HOF %s] invalid Mode in payload byte1=0x%02X - rejected, "
                     "APU not written\r\n", name, (unsigned)h->payload[1]);
        prv_Finish(devIdx, HPI_APU_RESULT_REJECT);
        return;
    }
    if (plan == PLAN_SKIP)
    {
        Debug_Printf("[HOF %s] APU already in this state (%s) - no write\r\n",
                     name, prv_ModeName(h->lastMode));
        prv_Finish(devIdx, HPI_APU_RESULT_OK);
        return;
    }

    if (h->payload[0] != h->cmd[0])
    {
        Debug_Printf("[HOF %s] PD Index 0x%02X replaced by EC Index 0x%02X\r\n",
                     name, (unsigned)h->payload[0], (unsigned)h->cmd[0]);
    }

    s_apuOwner = devIdx;
    h->tCmdMs  = now;
    h->tPollMs = now;
    if (h->tDispatchMs == 0u)
    {
        h->tDispatchMs = now;   /* watchdog counts the command phase only */
    }

    if (prv_UseStub(devIdx))
    {
        h->stubDueMs = now + s_apuDelayMs;
        h->state     = USBPD_HOF_APU_BUSY;
        Debug_Printf("[HOF %s] -> APU_BUSY (stub %s, %u ms): %s %s, attempt %u/%u\r\n",
                     name, (s_apuMode == USBPD_APU_STUB_COMPLETE) ? "complete" : "timeout",
                     (unsigned)s_apuDelayMs, h->safeStep ? "Safe step before" : "mode",
                     prv_ModeName(prv_DesiredMode(devIdx)),
                     (unsigned)h->attempt, (unsigned)s_cfg.attempts);
        return;
    }

    if (UsbPd_ApuIf_IntAsserted())
    {
        prv_ServiceIdleInt();
    }

    /* The crossbar is about to change: HPD goes low before the write and
     * rises again only after Command Complete in a DP mode. */
    UsbPd_Hpd_SetCrossbarDp(devIdx, FALSE);
    if (UsbPd_ApuIf_WriteType1(devIdx, h->cmd) != I2C_OK)
    {
        prv_AttemptFailed(devIdx, HPI_APU_RESULT_NAK, "Type-1 write NAK/error");
        return;
    }
    h->state = USBPD_HOF_APU_BUSY;
    Debug_Printf("[HOF %s] -> APU_BUSY: Type-1 -> 0x%02X %02X %02X %02X %02X %02X "
                 "(%s%s), attempt %u/%u\r\n", name,
                 (unsigned)UsbPd_ApuIf_Addr(devIdx),
                 h->cmd[0], h->cmd[1], h->cmd[2], h->cmd[3], h->cmd[4],
                 h->safeStep ? "Safe step before " : "",
                 prv_ModeName(prv_DesiredMode(devIdx)),
                 (unsigned)h->attempt, (unsigned)s_cfg.attempts);
}

static void prv_AttemptFailed(uint8 devIdx, uint8 result, const char *why)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    const char *name = prv_Name(devIdx);

    prv_ReleaseApu(devIdx);
    if (!prv_UseStub(devIdx))
    {
        /* The APU may have taken part of the command: its state is unknown,
         * so the next command goes through Safe first. */
        prv_SetLastMode(devIdx, APU_MODE_UNKNOWN);
    }
    Debug_Printf("[HOF %s] attempt %u/%u failed: %s (%s)\r\n", name,
                 (unsigned)h->attempt, (unsigned)s_cfg.attempts, why,
                 UsbPd_Handoff_ResultName(result));

    if (h->nextValid)
    {
        prv_Finish(devIdx, result);
        return;
    }
    h->safeDone = FALSE;
    if (h->abortReq && !h->safeOnly)
    {
        prv_ConvertToSafe(devIdx, HPI_APU_RESULT_ABORTED, "abort");
        return;
    }
    if (h->attempt < s_cfg.attempts)
    {
        h->attempt++;
        h->state    = USBPD_HOF_RECOVERING;
        h->tRetryMs = Stm_GetTimeMs();
        return;
    }
    prv_Finish(devIdx, result);
}

static void prv_CommandDone(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    const char *name = prv_Name(devIdx);
    uint32 now = Stm_GetTimeMs();
    uint8 mode = (uint8)(h->cmd[1] & APU_MODE_MASK);
    uint32 took = now - h->tCmdMs;

    prv_ReleaseApu(devIdx);
    if (!prv_UseStub(devIdx))
    {
        prv_SetLastMode(devIdx, mode);
        memcpy(h->lastCmd, h->cmd, USBPD_HOF_PAYLOAD_LEN);
        prv_RecordTiming(mode, took);
    }
    Debug_Printf("[HOF %s] APU Command Complete: %s in %u ms\r\n", name,
                 prv_ModeName(mode), (unsigned)took);

    if (h->nextValid)
    {
        prv_Finish(devIdx, HPI_APU_RESULT_OK);
        return;
    }
    if (h->safeStep)
    {
        h->safeStep    = FALSE;
        h->safeDone    = TRUE;
        h->tSafeDoneMs = now;
        if (h->abortReq && !h->safeOnly)
        {
            /* Already in Safe: the detach abort is satisfied. */
            h->aborts++;
            prv_Finish(devIdx, HPI_APU_RESULT_ABORTED);
            return;
        }
        h->state = USBPD_HOF_PENDING;
        return;
    }
    if ((h->tSafeDoneMs != 0u) && (mode != APU_MODE_SAFE))
    {
        uint32 dwell = now - h->tSafeDoneMs;
        Debug_Printf("[HOF %s] Safe dwell %u ms%s\r\n", name, (unsigned)dwell,
                     (dwell >= USBPD_SAFE_DWELL_LIMIT_MS) ? " - EXCEEDS 84 ms limit" : "");
        h->tSafeDoneMs = 0u;
    }
    if (h->abortReq && !h->safeOnly && (mode != APU_MODE_SAFE))
    {
        prv_ConvertToSafe(devIdx, HPI_APU_RESULT_ABORTED, "abort");
        return;
    }
    prv_Finish(devIdx, HPI_APU_RESULT_OK);
}

/* APU_BUSY: wait for USBC_PD_INT (or poll Type-5) and decode the status. */
static void prv_PollCommand(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    uint32 now = Stm_GetTimeMs();
    UsbPd_ApuStatus_t s;

    if (prv_UseStub(devIdx))
    {
        if ((sint32)(now - h->stubDueMs) >= 0)
        {
            if (s_apuMode == USBPD_APU_STUB_COMPLETE)
            {
                prv_CommandDone(devIdx);
            }
            else
            {
                prv_AttemptFailed(devIdx, HPI_APU_RESULT_TIMEOUT, "stub timeout");
            }
        }
        return;
    }

    if (UsbPd_ApuIf_IntAsserted() || prv_Expired(now, h->tPollMs, USBPD_APU_POLL_MS))
    {
        h->tPollMs = now;
        if (UsbPd_ApuIf_Service(devIdx, h->cmd[0], &s) == I2C_OK)
        {
            if (s.haveT3)
            {
                if (s.cmdStatus == APU_CMD_ST_COMPLETE)
                {
                    if (s.error)
                    {
                        Debug_Printf("[HOF %s] Type-3 Error flag with Complete "
                                     "(byte0=0x%02X)\r\n", prv_Name(devIdx),
                                     (unsigned)s.t3[0]);
                    }
                    prv_CommandDone(devIdx);
                    return;
                }
                if (s.cmdStatus == APU_CMD_ST_TIMEOUT)
                {
                    prv_AttemptFailed(devIdx, HPI_APU_RESULT_TIMEOUT,
                                      "APU reported Command Timeout");
                    return;
                }
                if (s.error)
                {
                    prv_AttemptFailed(devIdx, HPI_APU_RESULT_REJECT,
                                      "APU Error flag (sequence/Index/length)");
                    return;
                }
            }
        }
    }

    if (prv_Expired(now, h->tCmdMs, s_cfg.attemptTimeoutMs))
    {
        prv_AttemptFailed(devIdx, HPI_APU_RESULT_TIMEOUT, "no Command Complete");
    }
}

/* PENDING: readiness gate (P15.5 AND Crossbar-Ready) and APU arbitration. */
static boolean prv_TryDispatch(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    const char *name = prv_Name(devIdx);
    uint32 now = Stm_GetTimeMs();
    boolean apuOn;
    boolean xbar;

    if (h->abortReq && !h->safeOnly)
    {
        if (prv_DesiredMode(devIdx) == APU_MODE_SAFE)
        {
            h->abortReq = FALSE;    /* request is already a Safe request */
        }
        else
        {
            prv_ConvertToSafe(devIdx, HPI_APU_RESULT_ABORTED, "detach");
        }
    }

    if (h->testBypass)
    {
        apuOn = TRUE;
        xbar  = TRUE;
    }
    else
    {
        apuOn = UsbPdManager_IsApuReady();
        xbar  = FALSE;
        if (apuOn)
        {
            xbar = prv_UseStub(devIdx)
                   ? ((UsbPd_ApuIf_GetCrossbarForce() == APU_CROSSBAR_AUTO) ||
                      (UsbPd_ApuIf_GetCrossbarForce() != 0u))
                   : UsbPd_ApuIf_IsCrossbarReady(devIdx);
        }
    }

    if (!(apuOn && xbar))
    {
        boolean wantSafe = (boolean)(h->safeOnly ||
                                     (prv_DesiredMode(devIdx) == APU_MODE_SAFE));

        if (!h->heldNoted)
        {
            Debug_Printf("[HOF %s] APU not ready (P15.5=%u crossbar=%u)\r\n",
                         name, (unsigned)apuOn, (unsigned)xbar);
            h->heldNoted = TRUE;
        }

        /* A Safe request needs no APU write while the APU is off or the
         * crossbar is not ready - the APU default is Safe - so complete it at
         * once instead of holding Busy or treating it as a failure. The
         * not-ready wait never becomes an attempt failure or a port bounce. */
        if (wantSafe)
        {
            if (h->pdOwned)
            {
                Debug_Printf("[HOF %s] Safe while APU %s - completing at once, "
                             "no APU write\r\n", name,
                             apuOn ? "crossbar not ready" : "off (P15.5 low)");
                prv_Finish(devIdx, HPI_APU_RESULT_OK);
            }
            else
            {
                h->state         = USBPD_HOF_IDLE;
                h->safeOnly      = FALSE;
                h->abortReq      = FALSE;
                h->replayPending = FALSE;
            }
            return FALSE;
        }

        /* Any non-Safe request is held (Busy stays 1) and re-applied when the
         * APU is ready. No APU_OFF completion, so the PD cannot see a cleared
         * Busy and enable VBUS with the USB-C mux not yet routed. A
         * real disconnect still clears Busy at once via OnDetach. */
        if (!h->pdOwned)
        {
            /* Nobody waits on Busy: keep the desired state, apply on ready. */
            Debug_Printf("[HOF %s] deferred until the APU is ready\r\n", name);
            h->state         = USBPD_HOF_IDLE;
            h->safeOnly      = FALSE;
            h->abortReq      = FALSE;
            h->replayPending = TRUE;
        }
        /* pdOwned: stay PENDING, Busy held, re-checked next pass. */
        return FALSE;
    }

    if ((s_apuOwner != HOF_NO_OWNER) && (s_apuOwner != devIdx))
    {
        return FALSE;
    }
    if (s_apuQuiet)
    {
        if ((sint32)(now - s_apuQuietUntilMs) < 0)
        {
            return FALSE;
        }
        s_apuQuiet = FALSE;
    }
    prv_Dispatch(devIdx);
    return TRUE;
}

static void prv_Step(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    uint8 n;

    for (n = 0u; n < HOF_STEP_LIMIT; n++)
    {
        UsbPd_HofState_t before = h->state;
        uint32 now = Stm_GetTimeMs();

        if (((h->state == USBPD_HOF_APU_BUSY) || (h->state == USBPD_HOF_RECOVERING)) &&
            (h->tDispatchMs != 0u) &&
            h->pdOwned && !h->testBypass &&
            prv_Expired(now, h->tDispatchMs, s_cfg.watchdogMs))
        {
            Debug_Printf("[HOF %s] watchdog %u ms expired in %s\r\n", prv_Name(devIdx),
                         (unsigned)s_cfg.watchdogMs, UsbPd_Handoff_StateName(h->state));
            if ((h->state == USBPD_HOF_APU_BUSY) && !prv_UseStub(devIdx))
            {
                prv_SetLastMode(devIdx, APU_MODE_UNKNOWN);
                s_apuQuiet         = TRUE;
                s_apuQuietUntilMs  = h->tCmdMs + s_cfg.attemptTimeoutMs;
            }
            prv_Finish(devIdx, HPI_APU_RESULT_TIMEOUT);
            return;
        }

        switch (h->state)
        {
            case USBPD_HOF_PENDING:
                (void)prv_TryDispatch(devIdx);
                break;
            case USBPD_HOF_APU_BUSY:
                prv_PollCommand(devIdx);
                break;
            case USBPD_HOF_RECOVERING:
                if (prv_UseStub(devIdx) ||
                    prv_Expired(now, h->tRetryMs, USBPD_APU_RETRY_GAP_MS))
                {
                    h->state = USBPD_HOF_PENDING;
                }
                break;
            case USBPD_HOF_TERMFAIL:
                /* port disable answered (or gave up): now release Busy. */
                if (!UsbPd_PortCtl_IsBusy(devIdx))
                {
                    prv_Report(devIdx, h->lastResult);
                    prv_Close(devIdx);
                }
                return;
            default:
                return;
        }
        if (h->state == before)
        {
            return;     /* blocked: wait for the next pass */
        }
    }
}

static void prv_StartRequest(uint8 devIdx, const uint8 *payload, uint8 busy,
                             boolean testBypass, boolean pdOwned,
                             boolean safeOnly, uint8 forcedResult,
                             const char *why)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    const char *name = prv_Name(devIdx);

    if (((h->state == USBPD_HOF_APU_BUSY) && (s_apuOwner == devIdx)) ||
        (h->state == USBPD_HOF_TERMFAIL))
    {
        /* A command is on the APU (it must complete or time out before the
         * next write), or a terminal-failure port disable is open. The older
         * request stops reporting to the PD. */
        Debug_Printf("[HOF %s] new request while %s - queued, older "
                     "request no longer reports\r\n", name,
                     UsbPd_Handoff_StateName(h->state));
        memcpy(h->nextPayload, payload, USBPD_HOF_PAYLOAD_LEN);
        h->nextBusy  = busy;
        h->nextValid = TRUE;
        h->pdOwned   = FALSE;
        return;
    }
    if (h->state != USBPD_HOF_IDLE)
    {
        Debug_Printf("[HOF %s] new request while %s - replacing\r\n", name,
                     UsbPd_Handoff_StateName(h->state));
        prv_ReleaseApu(devIdx);
    }

    memcpy(h->payload, payload, USBPD_HOF_PAYLOAD_LEN);
    h->busy          = busy;
    h->attempt       = 1u;
    h->testBypass    = testBypass;
    h->pdOwned       = pdOwned;
    h->pdTimedOut    = FALSE;
    h->safeOnly      = safeOnly;
    h->safeStep      = FALSE;
    h->safeDone      = FALSE;
    h->abortReq      = FALSE;
    h->forcedResult  = forcedResult;
    h->replayPending = FALSE;
    h->heldNoted     = FALSE;
    h->tSafeDoneMs   = 0u;
    h->tStartMs      = Stm_GetTimeMs();
    h->tDispatchMs   = 0u;
    h->state         = USBPD_HOF_PENDING;
    h->requests++;

    Debug_Printf("[HOF %s] IDLE -> PENDING (%s%s) payload=%02X %02X %02X %02X %02X "
                 "busy=%u -> %s\r\n", name, why, testBypass ? ", injected" : "",
                 payload[0], payload[1], payload[2], payload[3], payload[4],
                 (unsigned)busy, prv_ModeName(prv_DesiredMode(devIdx)));

    if (!safeOnly)
    {
        uint8 mode  = (uint8)(payload[1] & APU_MODE_MASK);
        uint8 flags = (uint8)(payload[2] & (APU_T1_B2_USB4 | APU_T1_B2_TBT3));

        if ((mode != APU_MODE_USB4_TBT3) && (flags != 0u))
        {
            Debug_Printf("[HOF %s] ANOMALY: payload sets USB4/TBT3 with Mode=%s "
                         "- cleared for the APU\r\n", name, prv_ModeName(mode));
        }
        else if ((mode == APU_MODE_USB4_TBT3) &&
                 (flags != APU_T1_B2_USB4) && (flags != APU_T1_B2_TBT3))
        {
            Debug_Printf("[HOF %s] ANOMALY: Mode=USB4/TBT3 with USB4=%u TBT3=%u "
                         "- sent as received\r\n", name,
                         (unsigned)(flags & APU_T1_B2_USB4),
                         (unsigned)((flags & APU_T1_B2_TBT3) >> 1));
        }
    }

    prv_Step(devIdx);
}

/* Deferred re-apply: once the APU is ready, re-read the PD and apply its
 * latest desired state (Busy=1 is serviced as a normal request). */
static void prv_RunReplay(uint8 devIdx)
{
    UsbPd_HofPort_t *h = &s_hof[devIdx];
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];
    uint32 now = Stm_GetTimeMs();

    if (!h->replayPending || (h->state != USBPD_HOF_IDLE) ||
        !prv_Expired(now, h->tReplayPollMs, USBPD_APU_READY_POLL_MS))
    {
        return;
    }
    h->tReplayPollMs = now;
    if (!UsbPdManager_IsApuReady())
    {
        return;
    }
    if ((s_path == USBPD_APU_PATH_REAL) && !UsbPd_ApuIf_IsCrossbarReady(devIdx))
    {
        return;
    }
    h->replayPending = FALSE;
    if (!prv_ReadUserRegs(devIdx, buf))
    {
        return;     /* PD not reachable; its re-bring-up reconciles */
    }
    if (buf[USBPD_HOF_PAYLOAD_LEN] == 1u)
    {
        prv_StartRequest(devIdx, buf, 1u, FALSE, TRUE, FALSE,
                         HPI_APU_RESULT_OK, "APU ready, Busy=1");
    }
    else if (((buf[4] & 0x01u) != 0u) && ((buf[1] & APU_MODE_MASK) != APU_MODE_SAFE))
    {
        prv_StartRequest(devIdx, buf, 0u, FALSE, FALSE, FALSE,
                         HPI_APU_RESULT_OK, "APU ready, re-apply desired state");
    }
    else
    {
        Debug_Printf("[HOF %s] APU ready: no connection to re-apply\r\n",
                     prv_Name(devIdx));
    }
}

/* ================================================================== */
/*  Rich diagnostic capture (read-only)                               */
/* ================================================================== */

static void prv_DecodePayload(uint8 devIdx, const uint8 *p)
{
    const char *name = prv_Name(devIdx);
    uint64 w = (uint64)p[0]
             | ((uint64)p[1] << 8)
             | ((uint64)p[2] << 16)
             | ((uint64)p[3] << 24)
             | ((uint64)p[4] << 32);

    Debug_Printf("[HOF %s]   decode: Index=%u Mode=%u(%s) Orient=%s TypeC=%u "
                 "Role=%s\r\n",
                 name,
                 (unsigned)(w & 0xFFu),
                 (unsigned)((w >> 8) & 0xFu),
                 prv_ModeName((uint8)((w >> 8) & 0xFu)),
                 ((w >> 12) & 1u) ? "flipped" : "normal",
                 (unsigned)((w >> 32) & 1u),
                 ((w >> 15) & 1u) ? "UFP" : "DFP");
    Debug_Printf("[HOF %s]   decode: USB4=%u TBT3=%u DataReset=%u "
                 "RetimedActive=%u ActiveCable=%u CableVer=0x%02X\r\n",
                 name,
                 (unsigned)((w >> 16) & 1u),
                 (unsigned)((w >> 17) & 1u),
                 (unsigned)((w >> 14) & 1u),
                 (unsigned)((w >> 19) & 1u),
                 (unsigned)((w >> 23) & 1u),
                 (unsigned)((w >> 24) & 0xFFu));
}

void UsbPd_Handoff_Capture(uint8 devIdx)
{
    const char *name;
    uint8 ur[6];    /* [0..4] payload, [5] busy */
    uint8 tcs = 0u;
    uint8 pd[4] = { 0u, 0u, 0u, 0u };
    uint8 alt = 0u;
    uint8 vbus = 0u;
    Cypd_Status_t st;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    name = prv_Name(devIdx);

    Debug_Printf("[HOF %s] ---- live capture (read-only) ----\r\n", name);

    st = Cypd_HpiRead(devIdx, HPI_REG_PORT_USER_REGS, ur, sizeof(ur));
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s]   USER_REGS 0x1038 read FAILED (err=%d)\r\n",
                     name, (int)st);
    }
    else
    {
        Debug_Printf("[HOF %s]   USER_REGS 0x1038: payload=%02X %02X %02X %02X "
                     "%02X  busy(0x103D)=%u\r\n", name,
                     ur[0], ur[1], ur[2], ur[3], ur[4],
                     (unsigned)ur[5]);
        prv_DecodePayload(devIdx, ur);
    }

    (void)Cypd_HpiRead(devIdx, HPI_REG_TYPE_C_STATUS, &tcs, 1u);
    (void)Cypd_HpiRead(devIdx, HPI_REG_PD_STATUS, pd, 4u);
    (void)Cypd_HpiRead(devIdx, HPI_REG_ALT_MODE_STATUS, &alt, 1u);
    (void)Cypd_HpiRead(devIdx, HPI_REG_BUS_VOLTAGE, &vbus, 1u);

    {
        uint32 pd32 = (uint32)pd[0] | ((uint32)pd[1] << 8)
                    | ((uint32)pd[2] << 16) | ((uint32)pd[3] << 24);
        Debug_Printf("[HOF %s]   TYPE_C 0x100C=0x%02X attached=%u cc=%s type=%u\r\n",
                     name, (unsigned)tcs,
                     (unsigned)((tcs & HPI_TC_ATTACHED) ? 1u : 0u),
                     (tcs & HPI_TC_CC_POLARITY_CC2) ? "CC2" : "CC1",
                     (unsigned)((tcs >> 2) & 0x3u));
        Debug_Printf("[HOF %s]   PD_STATUS 0x1008=0x%08X DFP=%u source=%u\r\n",
                     name, (unsigned)pd32,
                     (unsigned)((pd32 & HPI_PD_DATA_ROLE_DFP) ? 1u : 0u),
                     (unsigned)((pd32 & HPI_PD_POWER_ROLE_SOURCE) ? 1u : 0u));
        Debug_Printf("[HOF %s]   ALT_MODE 0x102B=0x%02X  VBUS 0x100D=%u (x100 mV)\r\n",
                     name, (unsigned)alt, (unsigned)vbus);
    }

    Debug_Printf("[HOF %s]   state=%s APU-mode=%s P15.5=%s xbarMirror=%u path=%s\r\n",
                 name,
                 UsbPd_Handoff_StateName(s_hof[devIdx].state),
                 prv_ModeName(s_hof[devIdx].lastMode),
                 UsbPdManager_IsApuReady() ? "high" : "low",
                 (unsigned)UsbPd_ApuIf_GetCrossbarMirror(devIdx),
                 (s_path == USBPD_APU_PATH_REAL) ? "real" : "stub");
    Debug_Printf("[HOF %s]   counters: req=%u ok=%u timeout=%u nak=%u reject=%u "
                 "apuOff=%u abort=%u busyWrFail=%u\r\n", name,
                 (unsigned)s_hof[devIdx].requests,
                 (unsigned)s_hof[devIdx].completions,
                 (unsigned)s_hof[devIdx].timeouts,
                 (unsigned)s_hof[devIdx].naks,
                 (unsigned)s_hof[devIdx].rejects,
                 (unsigned)s_hof[devIdx].apuOff,
                 (unsigned)s_hof[devIdx].aborts,
                 (unsigned)s_hof[devIdx].busyWrFails);
    Debug_Printf("[HOF %s]   terminal-fail recovery: termFails=%u portBounced=%u "
                 "port=%s\r\n", name,
                 (unsigned)s_hof[devIdx].termFails,
                 (unsigned)s_hof[devIdx].portBounced,
                 UsbPd_PortCtl_StateName(UsbPd_PortCtl_GetState(devIdx)));
}

void UsbPd_Handoff_RunLive(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    UsbPd_Handoff_Capture(devIdx);
    if (!prv_ReadUserRegs(devIdx, buf))
    {
        return;
    }
    if (buf[USBPD_HOF_PAYLOAD_LEN] != 1u)
    {
        Debug_Printf("[HOF %s] live: busy=%u -> no pending request\r\n",
                     prv_Name(devIdx), (unsigned)buf[USBPD_HOF_PAYLOAD_LEN]);
        return;
    }
    prv_StartRequest(devIdx, buf, 1u, FALSE, TRUE, FALSE, HPI_APU_RESULT_OK,
                     "live");
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void UsbPd_Handoff_Init(void)
{
    uint8 i;

    memset(s_hof, 0, sizeof(s_hof));
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        s_hof[i].lastMode = APU_MODE_UNKNOWN;
    }
    s_apuOwner           = HOF_NO_OWNER;
    s_path               = USBPD_APU_PATH_DEFAULT;
    s_apuMode            = USBPD_APU_STUB_COMPLETE;
    s_apuDelayMs         = 20u;
    s_cfg.attempts         = USBPD_APU_ATTEMPTS;
    s_cfg.attemptTimeoutMs = USBPD_APU_ATTEMPT_MS;
    s_cfg.watchdogMs       = USBPD_HOF_WATCHDOG_MS;
    s_cfg.readyWaitMs      = USBPD_HOF_READY_WAIT_MS;
    memset(s_cfgLastMs, 0, sizeof(s_cfgLastMs));
    memset(s_cfgMaxMs, 0, sizeof(s_cfgMaxMs));
    memset(s_cfgCount, 0, sizeof(s_cfgCount));
    memset(s_idleIntLast, 0, sizeof(s_idleIntLast));
    memset(s_idleXbarLast, 0, sizeof(s_idleXbarLast));
    memset(s_idleLogValid, 0, sizeof(s_idleLogValid));
    Debug_Printf("[HOF] hand-off init: APU path=%s, %u x %u ms, watchdog %u ms, "
                 "ready-wait %u ms\r\n",
                 (s_path == USBPD_APU_PATH_REAL) ? "real" : "stub",
                 (unsigned)s_cfg.attempts, (unsigned)s_cfg.attemptTimeoutMs,
                 (unsigned)s_cfg.watchdogMs, (unsigned)s_cfg.readyWaitMs);
}

void UsbPd_Handoff_OnRequest(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    UsbPd_Handoff_Capture(devIdx);
    if (!prv_ReadUserRegs(devIdx, buf))
    {
        return;
    }

    /* Never drop a 0xE0 because Busy reads 0: the payload still carries the
     * desired state. Busy we did not see set is never written. */
    if (buf[USBPD_HOF_PAYLOAD_LEN] != 1u)
    {
        Debug_Printf("[HOF %s] 0xE0 with busy=0x%02X (PD did not set Busy) - "
                     "applying latest payload, not dropping\r\n",
                     prv_Name(devIdx), (unsigned)buf[USBPD_HOF_PAYLOAD_LEN]);
        prv_NvFault(devIdx, 0x33u);
    }
    prv_StartRequest(devIdx, buf, buf[USBPD_HOF_PAYLOAD_LEN], FALSE,
                     (boolean)(buf[USBPD_HOF_PAYLOAD_LEN] == 1u), FALSE,
                     HPI_APU_RESULT_OK, "0xE0");
}

void UsbPd_Handoff_OnTimeout(uint8 devIdx)
{
    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    UsbPd_Handoff_Capture(devIdx);

    if (s_hof[devIdx].state != USBPD_HOF_IDLE)
    {
        /* Retries live in the EC; the PD never resends. Keep going and check
         * Busy ownership when the request finishes. */
        s_hof[devIdx].pdTimedOut = TRUE;
        Debug_Printf("[HOF %s] 0xC0 during %s - EC continues, Busy re-checked "
                     "at finish\r\n", prv_Name(devIdx),
                     UsbPd_Handoff_StateName(s_hof[devIdx].state));
    }
    else
    {
        Debug_Printf("[HOF %s] 0xC0 with no active request - reconciling\r\n",
                     prv_Name(devIdx));
        UsbPd_Handoff_Reconcile(devIdx);
    }
}

void UsbPd_Handoff_OnDetach(uint8 devIdx)
{
    UsbPd_HofPort_t *h;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    h = &s_hof[devIdx];
    h->replayPending = FALSE;
    /* A real unplug clears the terminal-failure episode; the disconnect that
     * our own port disable causes does not. */
    if (UsbPd_PortCtl_GetState(devIdx) == USBPD_PORT_CTL_ENABLED)
    {
        h->termFails   = 0u;
        h->portBounced = FALSE;
    }
    s_idleLogValid[devIdx] = FALSE;   /* re-log idle INT state after a reconnect */
    if ((h->state == USBPD_HOF_IDLE) || (h->state == USBPD_HOF_TERMFAIL) ||
        h->safeOnly ||
        (prv_DesiredMode(devIdx) == APU_MODE_SAFE))
    {
        return;
    }
    h->abortReq = TRUE;
    Debug_Printf("[HOF %s] detach during %s - abort after the current attempt\r\n",
                 prv_Name(devIdx), UsbPd_Handoff_StateName(h->state));
    prv_Step(devIdx);
}

void UsbPd_Handoff_OnPdReset(uint8 devIdx)
{
    UsbPd_HofPort_t *h;
    static const uint8 safePayload[USBPD_HOF_PAYLOAD_LEN] = { 0u, 0u, 0u, 0u, 0u };

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    h = &s_hof[devIdx];
    h->replayPending = FALSE;
    h->nextValid     = FALSE;

    if (h->state == USBPD_HOF_TERMFAIL)
    {
        /* The PD forgot the request it was waiting on: nothing to report. */
        Debug_Printf("[HOF %s] PD reset during TERMFAIL - closed without Busy "
                     "clear\r\n", prv_Name(devIdx));
        h->pdOwned = FALSE;
        prv_Close(devIdx);
    }
    if (h->state != USBPD_HOF_IDLE)
    {
        /* The PD lost its own state: never clear Busy for the old
         * request. */
        h->pdOwned    = FALSE;
        h->pdTimedOut = FALSE;
        Debug_Printf("[HOF %s] PD reset during %s - request abandoned (no result, "
                     "Busy untouched)\r\n", prv_Name(devIdx),
                     UsbPd_Handoff_StateName(h->state));
        if (h->state == USBPD_HOF_APU_BUSY)
        {
            h->abortReq = TRUE;
            if (h->safeOnly || (prv_DesiredMode(devIdx) == APU_MODE_SAFE))
            {
                h->abortReq = FALSE;
            }
        }
        else
        {
            prv_ConvertToSafe(devIdx, HPI_APU_RESULT_OK, "PD reset");
            prv_Step(devIdx);
        }
        return;
    }
    if (h->lastMode != APU_MODE_SAFE)
    {
        prv_StartRequest(devIdx, safePayload, 0u, FALSE, FALSE, TRUE,
                         HPI_APU_RESULT_OK, "PD reset, APU to Safe");
    }
}

void UsbPd_Handoff_OnApuReady(boolean ready)
{
    uint8 i;

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        /* The crossbar may have been reset or kept its last state; treat it
         * as unknown so the next command goes through Safe. */
        prv_SetLastMode(i, APU_MODE_UNKNOWN);
        if (ready)
        {
            s_hof[i].replayPending = TRUE;
            s_hof[i].tReplayPollMs = Stm_GetTimeMs() - USBPD_APU_READY_POLL_MS;
        }
        else
        {
            /* APU is in reset: the crossbar is down. Drop the mirror so the
             * write gate stays closed until the APU re-announces
             * Crossbar-Ready via an interrupt (guide 57239 5.1.3.1). */
            UsbPd_ApuIf_ClearCrossbarMirror(i);
        }
    }
    Debug_Printf("[HOF] APU %s: APU mode unknown%s\r\n",
                 ready ? "out of reset" : "in reset",
                 ready ? ", desired state re-applied once Crossbar-Ready" : "");
}

void UsbPd_Handoff_OnS0Entry(void)
{
    Debug_Print("[HOF] S0 entry: re-reading PD state\r\n");
    UsbPd_Handoff_OnApuReady(TRUE);
}

void UsbPd_Handoff_ResyncHpd(void)
{
    uint8 i;

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        prv_SetLastMode(i, s_hof[i].lastMode);
    }
}

void UsbPd_Handoff_Reconcile(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    if (!prv_ReadUserRegs(devIdx, buf))
    {
        return;
    }
    if ((buf[USBPD_HOF_PAYLOAD_LEN] == 1u) && (s_hof[devIdx].state == USBPD_HOF_IDLE))
    {
        Debug_Printf("[HOF %s] reconcile: Busy=1 with no active request - "
                     "servicing it\r\n", prv_Name(devIdx));
        prv_StartRequest(devIdx, buf, 1u, FALSE, TRUE, FALSE,
                         HPI_APU_RESULT_OK, "reconcile");
    }
}

void UsbPd_Handoff_StartupReconcile(void)
{
    uint8 i;
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (!prv_ReadUserRegs(i, buf) || (buf[USBPD_HOF_PAYLOAD_LEN] != 1u))
        {
            continue;
        }
        Debug_Printf("[HOF %s] startup: stale Busy=1 from before this EC boot\r\n",
                     prv_Name(i));
        if (!UsbPdManager_IsApuReady())
        {
            /* APU in reset: nothing to return to Safe. Report and release. */
            memcpy(s_hof[i].payload, buf, USBPD_HOF_PAYLOAD_LEN);
            s_hof[i].busy    = 1u;
            s_hof[i].pdOwned = TRUE;
            s_hof[i].requests++;
            s_hof[i].tStartMs = Stm_GetTimeMs();
            prv_Finish(i, HPI_APU_RESULT_APU_OFF);
        }
        else
        {
            prv_StartRequest(i, buf, 1u, FALSE, TRUE, TRUE,
                             HPI_APU_RESULT_ABORTED, "stale Busy, APU to Safe");
        }
    }
}

void UsbPd_Handoff_Run(void)
{
    uint8 i;
    uint32 now = Stm_GetTimeMs();

    if ((s_apuOwner == HOF_NO_OWNER) && (s_path == USBPD_APU_PATH_REAL) &&
        UsbPdManager_IsApuReady() && UsbPd_ApuIf_IntAsserted() &&
        prv_Expired(now, s_lastIntSvcMs, USBPD_APU_INT_SVC_MS))
    {
        s_lastIntSvcMs = now;
        prv_ServiceIdleInt();
    }

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (s_hof[i].state != USBPD_HOF_IDLE)
        {
            prv_Step(i);
        }
        else
        {
            prv_RunReplay(i);
        }
    }
}

boolean UsbPd_Handoff_IsActive(void)
{
    uint8 i;
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (s_hof[i].state != USBPD_HOF_IDLE)
        {
            return TRUE;
        }
    }
    return FALSE;
}

void UsbPd_Handoff_InjectRequest(uint8 devIdx, const uint8 *payload5)
{
    if ((devIdx >= CYPD_DEVICE_COUNT) || (payload5 == NULL_PTR))
    {
        return;
    }
    prv_StartRequest(devIdx, payload5, 1u, TRUE, FALSE, FALSE,
                     HPI_APU_RESULT_OK, "inject");
}

void UsbPd_Handoff_Apply(uint8 devIdx, const uint8 *payload5)
{
    if ((devIdx >= CYPD_DEVICE_COUNT) || (payload5 == NULL_PTR))
    {
        return;
    }
    prv_StartRequest(devIdx, payload5, 0u, FALSE, FALSE, FALSE,
                     HPI_APU_RESULT_OK, "CLI apply");
}

void UsbPd_Handoff_SetApuPath(UsbPd_ApuPath_t path)
{
    s_path = path;
    Debug_Printf("[HOF] APU path: %s\r\n",
                 (path == USBPD_APU_PATH_REAL) ? "real (Type-1 to APU)" : "stub");
}

UsbPd_ApuPath_t UsbPd_Handoff_GetApuPath(void) { return s_path; }

void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs)
{
    s_apuMode    = mode;
    s_apuDelayMs = delayMs;
    Debug_Printf("[HOF] APU stub set: mode=%s delay=%u ms\r\n",
                 (mode == USBPD_APU_STUB_COMPLETE) ? "complete" : "timeout",
                 (unsigned)delayMs);
}

void UsbPd_Handoff_GetCfg(UsbPd_HofCfg_t *out)
{
    if (out != NULL_PTR)
    {
        *out = s_cfg;
    }
}

void UsbPd_Handoff_SetCfg(const UsbPd_HofCfg_t *cfg)
{
    if (cfg == NULL_PTR)
    {
        return;
    }
    s_cfg = *cfg;
    if (s_cfg.attempts == 0u)            { s_cfg.attempts = 1u; }
    if (s_cfg.attemptTimeoutMs == 0u)    { s_cfg.attemptTimeoutMs = 1u; }
    if (s_cfg.watchdogMs < 200u)         { s_cfg.watchdogMs = 200u; }
    Debug_Printf("[HOF] cfg: %u x %u ms, watchdog %u ms, ready-wait %u ms\r\n",
                 (unsigned)s_cfg.attempts, (unsigned)s_cfg.attemptTimeoutMs,
                 (unsigned)s_cfg.watchdogMs, (unsigned)s_cfg.readyWaitMs);
}

void UsbPd_Handoff_GetTiming(uint8 mode, uint32 *pLastMs, uint32 *pMaxMs,
                             uint32 *pCount)
{
    if (mode > APU_MODE_MAX)
    {
        return;
    }
    if (pLastMs != NULL_PTR) { *pLastMs = s_cfgLastMs[mode]; }
    if (pMaxMs  != NULL_PTR) { *pMaxMs  = s_cfgMaxMs[mode]; }
    if (pCount  != NULL_PTR) { *pCount  = s_cfgCount[mode]; }
}

void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out)
{
    const UsbPd_HofPort_t *h;

    if ((devIdx >= CYPD_DEVICE_COUNT) || (out == NULL_PTR))
    {
        return;
    }
    h = &s_hof[devIdx];
    out->state         = h->state;
    memcpy(out->payload, h->payload, USBPD_HOF_PAYLOAD_LEN);
    out->busy          = h->busy;
    out->attempt       = h->attempt;
    out->requests      = h->requests;
    out->completions   = h->completions;
    out->timeouts      = h->timeouts;
    out->elapsedMs     = (h->state == USBPD_HOF_IDLE)
                         ? 0u : (Stm_GetTimeMs() - h->tStartMs);
    out->lastResult    = h->lastResult;
    out->lastMode      = h->lastMode;
    out->safeStep      = h->safeStep;
    out->pdOwned       = h->pdOwned;
    out->replayPending = h->replayPending;
    out->naks          = h->naks;
    out->rejects       = h->rejects;
    out->apuOff        = h->apuOff;
    out->aborts        = h->aborts;
    out->busyWrFails = h->busyWrFails;
}

UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void)   { return s_apuMode; }
uint32              UsbPd_Handoff_GetApuDelayMs(void) { return s_apuDelayMs; }

#else /* USBPD_FEATURE_ENABLE == 0 */

void UsbPd_Handoff_Init(void) { }
void UsbPd_Handoff_OnRequest(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_OnTimeout(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_OnDetach(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_OnPdReset(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_OnApuReady(boolean ready) { (void)ready; }
void UsbPd_Handoff_OnS0Entry(void) { }
void UsbPd_Handoff_ResyncHpd(void) { }
void UsbPd_Handoff_Run(void) { }
boolean UsbPd_Handoff_IsActive(void) { return FALSE; }
void UsbPd_Handoff_InjectRequest(uint8 devIdx, const uint8 *payload5) { (void)devIdx; (void)payload5; }
void UsbPd_Handoff_Apply(uint8 devIdx, const uint8 *payload5) { (void)devIdx; (void)payload5; }
void UsbPd_Handoff_Capture(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_RunLive(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_Reconcile(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_StartupReconcile(void) { }
void UsbPd_Handoff_SetApuPath(UsbPd_ApuPath_t path) { (void)path; }
UsbPd_ApuPath_t UsbPd_Handoff_GetApuPath(void) { return USBPD_APU_PATH_STUB; }
void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs) { (void)mode; (void)delayMs; }
void UsbPd_Handoff_GetCfg(UsbPd_HofCfg_t *out) { (void)out; }
void UsbPd_Handoff_SetCfg(const UsbPd_HofCfg_t *cfg) { (void)cfg; }
void UsbPd_Handoff_GetTiming(uint8 mode, uint32 *pLastMs, uint32 *pMaxMs, uint32 *pCount)
{ (void)mode; (void)pLastMs; (void)pMaxMs; (void)pCount; }
void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out) { (void)devIdx; (void)out; }
const char *UsbPd_Handoff_ResultName(uint8 result) { (void)result; return "?"; }
const char *UsbPd_Handoff_StateName(UsbPd_HofState_t state) { (void)state; return "?"; }
UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void) { return USBPD_APU_STUB_COMPLETE; }
uint32 UsbPd_Handoff_GetApuDelayMs(void) { return 0u; }

#endif
