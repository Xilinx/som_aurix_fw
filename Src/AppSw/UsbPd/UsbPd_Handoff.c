/**
 * @file    UsbPd_Handoff.c
 * @brief   Phase 3: 0xE0 PD-to-EC hand-off state machine with the APU stubbed.
 *
 * See UsbPd_Handoff.h for the design. In one line: on 0xE0 we read the PD's
 * 5-byte payload + busy from 0x1038/0x103D, run a per-port state machine
 * (IDLE -> PENDING -> APU_BUSY -> DONE / RECOVERING -> IDLE), dispatch to a
 * stubbed APU, and clear busy (0x103D = 0) on completion or recovery.
 */

#include "UsbPd_Handoff.h"
#include "UsbPd_Cfg.h"
#include "Cypd6129_Drv.h"
#include "UsbPd_HpiRegs.h"
#include "UsbPd_Manager.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "NvLog.h"
#include <string.h>

#if (USBPD_FEATURE_ENABLE == 1u)

/* Safety bound: if a request never resolves (APU never ready, stub never
 * fires, PD never answers) force the timeout path after this long so a port
 * can never get stuck busy. */
#ifndef USBPD_HOF_MAX_MS
#define USBPD_HOF_MAX_MS        500u
#endif

/* ================================================================== */
/*  State                                                             */
/* ================================================================== */

typedef struct
{
    UsbPd_HofState_t state;
    uint8   payload[USBPD_HOF_PAYLOAD_LEN];
    uint8   busy;
    uint8   attempt;
    boolean testBypass;     /* injected request: bypass gate + skip busy I2C */
    boolean heldNoted;      /* "held, APU not ready" logged once             */
    uint32  tStartMs;       /* when the current request began                */
    uint32  stubDeadlineMs; /* when the APU stub result is due               */
    uint32  requests;
    uint32  completions;
    uint32  timeouts;
} UsbPd_HofPort_t;

static UsbPd_HofPort_t      s_hof[CYPD_DEVICE_COUNT];
static UsbPd_ApuStubMode_t  s_apuMode    = USBPD_APU_STUB_COMPLETE;
static uint32               s_apuDelayMs = 20u;   /* default stub latency */

/* ================================================================== */
/*  Helpers                                                           */
/* ================================================================== */

static const char *prv_StateName(UsbPd_HofState_t s)
{
    switch (s)
    {
        case USBPD_HOF_IDLE:       return "IDLE";
        case USBPD_HOF_PENDING:    return "PENDING";
        case USBPD_HOF_APU_BUSY:   return "APU_BUSY";
        case USBPD_HOF_RECOVERING: return "RECOVERING";
        case USBPD_HOF_DONE:       return "DONE";
        default:                   return "?";
    }
}

/* Clear the PD's MUX-busy byte (0x103D = 0). For injected/test requests
 * there is no real PD payload, so the I2C write is skipped. */
static void prv_ClearBusy(uint8 devIdx)
{
    const char *name = CYPD_DEVICES[devIdx].name;
    uint8 zero = 0u;
    Cypd_Status_t st;

    if (s_hof[devIdx].testBypass)
    {
        Debug_Printf("[HOF %s] (injected) busy-clear skipped (no PD)\r\n", name);
        return;
    }

    /* Anomaly path (C1): the request was serviced even though Busy read 0,
     * so the PD never set Busy for it. We must not write a Busy we do not
     * own - the payload was still applied, that is all that was needed. */
    if (s_hof[devIdx].busy == 0u)
    {
        Debug_Printf("[HOF %s] busy was 0 at request (anomaly) - payload applied, "
                     "0x103D left untouched\r\n", name);
        return;
    }

    st = Cypd_HpiWrite(devIdx, HPI_REG_APU_MUX_BUSY, &zero, 1u);
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s] busy-clear write FAILED (err=%d) - will retry\r\n",
                     name, (int)st);
        NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                       ((uint32)devIdx << 8u) | 0x30u);
    }
    else
    {
        Debug_Printf("[HOF %s] busy cleared (0x103D=0): EC ready for next request\r\n",
                     name);
    }
}

static void prv_Complete(uint8 devIdx)
{
    prv_ClearBusy(devIdx);
    s_hof[devIdx].completions++;
    s_hof[devIdx].state = USBPD_HOF_DONE;
    Debug_Printf("[HOF %s] APU_BUSY -> DONE (complete, %u ms)\r\n",
                 CYPD_DEVICES[devIdx].name,
                 (unsigned)(Stm_GetTimeMs() - s_hof[devIdx].tStartMs));
    s_hof[devIdx].state = USBPD_HOF_IDLE;
}

static void prv_Timeout(uint8 devIdx, const char *src)
{
    const char *name = CYPD_DEVICES[devIdx].name;

    s_hof[devIdx].state = USBPD_HOF_RECOVERING;
    s_hof[devIdx].timeouts++;
    Debug_Printf("[HOF %s] -> RECOVERING (%s timeout, %u ms)\r\n", name, src,
                 (unsigned)(Stm_GetTimeMs() - s_hof[devIdx].tStartMs));
    NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                   ((uint32)devIdx << 8u) | 0x31u);

    /* Phase 3 recovery is one-shot: there is no retry ladder or Safe-mode
     * payload yet (Phase 5). The EC finishes its recovery and clears busy so
     * the PD can proceed. Busy clear means "EC ready", not "APU updated". */
    prv_ClearBusy(devIdx);
    s_hof[devIdx].state = USBPD_HOF_IDLE;
    Debug_Printf("[HOF %s] RECOVERING -> IDLE\r\n", name);
}

/* Dispatch a PENDING request to the APU stub once readiness is met. */
static void prv_TryDispatch(uint8 devIdx)
{
    const char *name = CYPD_DEVICES[devIdx].name;
    boolean ready;

    if (s_hof[devIdx].state != USBPD_HOF_PENDING)
    {
        return;
    }

    /* Readiness gate (C8): a real request waits until the APU is out of reset
     * (P15.5 high) AND its crossbar reports ready (USB_PD_Status[5]).
     * Injected/test requests bypass the gate. */
    ready = s_hof[devIdx].testBypass || UsbPdManager_IsApuReadyForWrite();
    if (!ready)
    {
        if (!s_hof[devIdx].heldNoted)
        {
            Debug_Printf("[HOF %s] PENDING held: APU not ready (P15.5=%u crossbar=%u)\r\n",
                         name, (unsigned)UsbPdManager_IsApuReady(),
                         (unsigned)UsbPdManager_IsApuCrossbarReady());
            s_hof[devIdx].heldNoted = TRUE;
        }
        return;
    }

    s_hof[devIdx].stubDeadlineMs = Stm_GetTimeMs() + s_apuDelayMs;
    s_hof[devIdx].state = USBPD_HOF_APU_BUSY;
    Debug_Printf("[HOF %s] PENDING -> APU_BUSY: dispatch to APU stub "
                 "(mode=%s, delay=%u ms)\r\n", name,
                 (s_apuMode == USBPD_APU_STUB_COMPLETE) ? "complete" : "timeout",
                 (unsigned)s_apuDelayMs);
}

static void prv_StartRequest(uint8 devIdx, const uint8 *payload, uint8 busy,
                             boolean testBypass)
{
    const char *name = CYPD_DEVICES[devIdx].name;

    if (s_hof[devIdx].state != USBPD_HOF_IDLE)
    {
        Debug_Printf("[HOF %s] new request while %s - replacing\r\n", name,
                     prv_StateName(s_hof[devIdx].state));
    }

    memcpy(s_hof[devIdx].payload, payload, USBPD_HOF_PAYLOAD_LEN);
    s_hof[devIdx].busy       = busy;
    s_hof[devIdx].attempt    = 0u;
    s_hof[devIdx].testBypass = testBypass;
    s_hof[devIdx].heldNoted  = FALSE;
    s_hof[devIdx].tStartMs   = Stm_GetTimeMs();
    s_hof[devIdx].state      = USBPD_HOF_PENDING;
    s_hof[devIdx].requests++;

    Debug_Printf("[HOF %s] IDLE -> PENDING%s payload=%02X %02X %02X %02X %02X busy=%u\r\n",
                 name, testBypass ? " (injected)" : "",
                 payload[0], payload[1], payload[2], payload[3], payload[4],
                 (unsigned)busy);

    prv_TryDispatch(devIdx);
}

/* ================================================================== */
/*  Rich diagnostic capture (read-only)                               */
/* ================================================================== */

/*
 * Decode the 5-byte Type-1 payload the PD places at 0x1038. It uses the same
 * AMD 40-bit per-port bitmap documented in UsbPd_ApuProxy.h (the format the
 * EC forwards to the APU), so we can print named fields, not just hex.
 *
 * NOTE: the exact field map for the PD->EC direction is pending confirmation
 * with the PD firmware owner. The raw bytes are always printed first so the
 * decode below is a provisional convenience, not the source of truth.
 */
static void prv_DecodePayload(uint8 devIdx, const uint8 *p)
{
    const char *name = CYPD_DEVICES[devIdx].name;
    uint64 w = (uint64)p[0]
             | ((uint64)p[1] << 8)
             | ((uint64)p[2] << 16)
             | ((uint64)p[3] << 24)
             | ((uint64)p[4] << 32);

    Debug_Printf("[HOF %s]   decode: Index=%u Mode=0x%X Orient=%s TypeC=%u "
                 "Role=%s\r\n",
                 name,
                 (unsigned)(w & 0xFFu),           /* bits 7:0  Index        */
                 (unsigned)((w >> 8) & 0xFu),      /* bits 11:8 Mode         */
                 ((w >> 12) & 1u) ? "CC2" : "CC1", /* bit 12    Orientation  */
                 (unsigned)((w >> 32) & 1u),       /* bit 32    TypeC        */
                 ((w >> 15) & 1u) ? "source" : "sink"); /* bit 15 Port_Role  */
    Debug_Printf("[HOF %s]   decode: USB4=%u TBT3=%u DataReset=%u "
                 "RetimedActive=%u ActiveCable=%u CableVer=0x%02X\r\n",
                 name,
                 (unsigned)((w >> 16) & 1u),       /* bit 16    USB4         */
                 (unsigned)((w >> 17) & 1u),       /* bit 17    TBT3         */
                 (unsigned)((w >> 14) & 1u),       /* bit 14    Data_Reset   */
                 (unsigned)((w >> 19) & 1u),       /* bit 19    Retimed      */
                 (unsigned)((w >> 23) & 1u),       /* bit 23    Active_Cable */
                 (unsigned)((w >> 24) & 0xFFu));   /* bits 31:24 Cable_ver   */
}

void UsbPd_Handoff_Capture(uint8 devIdx)
{
    const char *name;
    uint8 ur[USBPD_HOF_PAYLOAD_LEN + 1u];   /* [0..4]=payload, [5]=busy */
    uint8 tcs = 0u;
    uint8 pd[4] = { 0u, 0u, 0u, 0u };
    uint8 alt = 0u;
    uint8 vbus = 0u;
    Cypd_Status_t st;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    name = CYPD_DEVICES[devIdx].name;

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
                     (unsigned)ur[USBPD_HOF_PAYLOAD_LEN]);
        prv_DecodePayload(devIdx, ur);
    }

    /* Correlated status registers (best-effort; ignore individual errors). */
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

    Debug_Printf("[HOF %s]   state=%s  APU-ready(P15.5)=%s  stub=%s/%u ms  "
                 "req=%u done=%u to=%u\r\n", name,
                 prv_StateName(s_hof[devIdx].state),
                 UsbPdManager_IsApuReady() ? "yes" : "no",
                 (s_apuMode == USBPD_APU_STUB_COMPLETE) ? "complete" : "timeout",
                 (unsigned)s_apuDelayMs,
                 (unsigned)s_hof[devIdx].requests,
                 (unsigned)s_hof[devIdx].completions,
                 (unsigned)s_hof[devIdx].timeouts);
}

void UsbPd_Handoff_RunLive(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];
    Cypd_Status_t st;
    const char *name;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    name = CYPD_DEVICES[devIdx].name;

    /* 1. Always dump the full context first. */
    UsbPd_Handoff_Capture(devIdx);

    /* 2. Re-read payload + busy and act on the REAL bytes. */
    st = Cypd_HpiRead(devIdx, HPI_REG_PORT_USER_REGS, buf, sizeof(buf));
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s] live: USER_REGS read FAILED (err=%d)\r\n",
                     name, (int)st);
        NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                       ((uint32)devIdx << 8u) | 0x32u);
        return;
    }

    if (buf[USBPD_HOF_PAYLOAD_LEN] != 1u)
    {
        Debug_Printf("[HOF %s] live: busy=%u -> no real pending request; "
                     "nothing dispatched (payload captured above)\r\n",
                     name, (unsigned)buf[USBPD_HOF_PAYLOAD_LEN]);
        return;
    }

    Debug_Printf("[HOF %s] live: busy=1 -> running the REAL payload through the "
                 "state machine (APU stubbed, real busy-clear)\r\n", name);
    prv_StartRequest(devIdx, buf, buf[USBPD_HOF_PAYLOAD_LEN], FALSE);
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void UsbPd_Handoff_Init(void)
{
    memset(s_hof, 0, sizeof(s_hof));
    s_apuMode    = USBPD_APU_STUB_COMPLETE;
    s_apuDelayMs = 20u;
    Debug_Print("[HOF] Phase 3 hand-off init (APU stubbed: complete, 20 ms)\r\n");
}

void UsbPd_Handoff_OnRequest(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];   /* [0..4] payload, [5] busy */
    Cypd_Status_t st;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }

    /* Dump the full raw + decoded context on every real 0xE0. */
    UsbPd_Handoff_Capture(devIdx);

    /* Read the 5-byte payload + busy from PORT_USER_REGS in one burst. */
    st = Cypd_HpiRead(devIdx, HPI_REG_PORT_USER_REGS, buf, sizeof(buf));
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s] 0xE0 but PORT_USER_REGS read FAILED (err=%d)\r\n",
                     CYPD_DEVICES[devIdx].name, (int)st);
        NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                       ((uint32)devIdx << 8u) | 0x32u);
        return;
    }

    /* C1: do NOT drop a 0xE0 just because Busy reads 0. The PORT_USER_REGS
     * read above already succeeded, so this is a genuine Busy=0 (an I2C error
     * would have returned above), i.e. the PD raised 0xE0 without setting Busy
     * - the v0.6 anomaly. The payload still carries the desired state, so we
     * apply the latest payload anyway and flag it. prv_ClearBusy() will leave
     * 0x103D untouched because busy==0 (we never clear a Busy we do not own). */
    if (buf[USBPD_HOF_PAYLOAD_LEN] != 1u)
    {
        Debug_Printf("[HOF %s] 0xE0 with busy=0x%02X (PD did not set Busy) - ANOMALY: "
                     "applying latest payload anyway, not dropping (C1)\r\n",
                     CYPD_DEVICES[devIdx].name,
                     (unsigned)buf[USBPD_HOF_PAYLOAD_LEN]);
        NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                       ((uint32)devIdx << 8u) | 0x33u);
    }

    prv_StartRequest(devIdx, buf, buf[USBPD_HOF_PAYLOAD_LEN], FALSE);
}

void UsbPd_Handoff_OnTimeout(uint8 devIdx)
{
    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }

    /* Dump the full raw + decoded context on every real 0xC0. */
    UsbPd_Handoff_Capture(devIdx);

    if ((s_hof[devIdx].state == USBPD_HOF_PENDING) ||
        (s_hof[devIdx].state == USBPD_HOF_APU_BUSY))
    {
        prv_Timeout(devIdx, "PD 0xC0");
    }
    else
    {
        Debug_Printf("[HOF %s] 0xC0 with no active request (state %s) - noted\r\n",
                     CYPD_DEVICES[devIdx].name, prv_StateName(s_hof[devIdx].state));
    }
}

void UsbPd_Handoff_Reconcile(uint8 devIdx)
{
    uint8 buf[USBPD_HOF_PAYLOAD_LEN + 1u];   /* [0..4] payload, [5] busy */
    Cypd_Status_t st;
    const char *name;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    name = CYPD_DEVICES[devIdx].name;

    /* Re-read payload + Busy and reconcile the EC view with the PD. Call after
     * events the EC may have missed or mis-read: an I2C timeout / bus reinit,
     * a 0xC0, an APU reset, or an S-state exit (the APU crossbar keeps its last
     * state across an SoC reset, so the EC cannot rely on events alone). */
    st = Cypd_HpiRead(devIdx, HPI_REG_PORT_USER_REGS, buf, sizeof(buf));
    if (st != CYPD_OK)
    {
        Debug_Printf("[HOF %s] reconcile: USER_REGS read FAILED (err=%d)\r\n",
                     name, (int)st);
        return;
    }

    if ((buf[USBPD_HOF_PAYLOAD_LEN] == 1u) && (s_hof[devIdx].state == USBPD_HOF_IDLE))
    {
        Debug_Printf("[HOF %s] reconcile: Busy=1 with no active request - "
                     "servicing outstanding request\r\n", name);
        prv_StartRequest(devIdx, buf, buf[USBPD_HOF_PAYLOAD_LEN], FALSE);
    }
}

void UsbPd_Handoff_StartupReconcile(void)
{
    uint8 i;
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        Debug_Printf("[HOF %s] startup reconcile (C6): checking for stale Busy\r\n",
                     CYPD_DEVICES[i].name);
        UsbPd_Handoff_Reconcile(i);
    }
}

void UsbPd_Handoff_Run(void)
{
    uint8 i;
    uint32 now = Stm_GetTimeMs();

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        switch (s_hof[i].state)
        {
            case USBPD_HOF_PENDING:
                prv_TryDispatch(i);
                /* Never held forever. */
                if ((s_hof[i].state == USBPD_HOF_PENDING) &&
                    ((now - s_hof[i].tStartMs) > USBPD_HOF_MAX_MS))
                {
                    prv_Timeout(i, "dispatch");
                }
                break;

            case USBPD_HOF_APU_BUSY:
                if ((sint32)(now - s_hof[i].stubDeadlineMs) >= 0)
                {
                    if (s_apuMode == USBPD_APU_STUB_COMPLETE)
                    {
                        prv_Complete(i);
                    }
                    else
                    {
                        prv_Timeout(i, "APU stub");
                    }
                }
                else if ((now - s_hof[i].tStartMs) > USBPD_HOF_MAX_MS)
                {
                    prv_Timeout(i, "watchdog");
                }
                break;

            default:
                break;  /* IDLE / RECOVERING / DONE settle synchronously */
        }
    }
}

boolean UsbPd_Handoff_IsActive(void)
{
    uint8 i;
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if ((s_hof[i].state == USBPD_HOF_PENDING) ||
            (s_hof[i].state == USBPD_HOF_APU_BUSY) ||
            (s_hof[i].state == USBPD_HOF_RECOVERING))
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
    prv_StartRequest(devIdx, payload5, 1u, TRUE);
}

void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs)
{
    s_apuMode    = mode;
    s_apuDelayMs = delayMs;
    Debug_Printf("[HOF] APU stub set: mode=%s delay=%u ms\r\n",
                 (mode == USBPD_APU_STUB_COMPLETE) ? "complete" : "timeout",
                 (unsigned)delayMs);
}

void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out)
{
    if ((devIdx >= CYPD_DEVICE_COUNT) || (out == NULL_PTR))
    {
        return;
    }
    out->state       = s_hof[devIdx].state;
    memcpy(out->payload, s_hof[devIdx].payload, USBPD_HOF_PAYLOAD_LEN);
    out->busy        = s_hof[devIdx].busy;
    out->attempt     = s_hof[devIdx].attempt;
    out->requests    = s_hof[devIdx].requests;
    out->completions = s_hof[devIdx].completions;
    out->timeouts    = s_hof[devIdx].timeouts;
    out->elapsedMs   = (s_hof[devIdx].state == USBPD_HOF_IDLE)
                       ? 0u : (Stm_GetTimeMs() - s_hof[devIdx].tStartMs);
}

UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void)   { return s_apuMode; }
uint32              UsbPd_Handoff_GetApuDelayMs(void) { return s_apuDelayMs; }

#else /* USBPD_FEATURE_ENABLE == 0 */

void UsbPd_Handoff_Init(void) { }
void UsbPd_Handoff_OnRequest(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_OnTimeout(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_Run(void) { }
boolean UsbPd_Handoff_IsActive(void) { return FALSE; }
void UsbPd_Handoff_InjectRequest(uint8 devIdx, const uint8 *payload5) { (void)devIdx; (void)payload5; }
void UsbPd_Handoff_Capture(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_RunLive(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_Reconcile(uint8 devIdx) { (void)devIdx; }
void UsbPd_Handoff_StartupReconcile(void) { }
void UsbPd_Handoff_SetApuStub(UsbPd_ApuStubMode_t mode, uint32 delayMs) { (void)mode; (void)delayMs; }
void UsbPd_Handoff_GetStatus(uint8 devIdx, UsbPd_HofStatus_t *out) { (void)devIdx; (void)out; }
UsbPd_ApuStubMode_t UsbPd_Handoff_GetApuMode(void) { return USBPD_APU_STUB_COMPLETE; }
uint32 UsbPd_Handoff_GetApuDelayMs(void) { return 0u; }

#endif
