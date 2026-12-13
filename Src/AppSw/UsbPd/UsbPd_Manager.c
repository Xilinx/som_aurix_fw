/**
 * @file    UsbPd_Manager.c
 * @brief   USB PD manager — dual-port event dispatch with APU proxy + HPD
 *
 * v0.2 expansion:
 *   - Reads full HPI register set (TYPE_C_STATUS, PD_STATUS, etc.)
 *   - Packs into AMD APU register format via UsbPd_ApuProxy
 *   - Dispatches HPD events to UsbPd_Hpd for GPIO pulse generation
 *   - Logs all events to NvLog
 */

#include "UsbPd_Manager.h"
#include "Cypd6129_Drv.h"
#include "UsbPd_Cfg.h"
#include "UsbPd_Hpi.h"
#include "UsbPd_ApuProxy.h"
#include "UsbPd_Hpd.h"
#include "UsbPd_Handoff.h"
#include "UsbPd_ApuIf.h"
#include "UsbPd_PortCtl.h"
#include "I2c_Slave.h"
#include "NvLog.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "Eru_FaultIsr.h"
#include "AppPin.h"
#include "Platform_PinCfg.h"
#include "IfxPort.h"
#include <string.h>


#if (USBPD_FEATURE_ENABLE == 1u)

/* Port policy: PD ports are disabled outside S0 and enabled at S0 entry one
 * controller at a time, each only once P15.5 is high and that port's Crossbar
 * Ready reads 1. A port that cannot be enabled never holds up the other.
 * 0 = the PD firmware owns its port enable (only the terminal-failure bounce
 * disables and re-enables a port). */
#ifndef USBPD_PORT_POLICY_ENABLE
#define USBPD_PORT_POLICY_ENABLE    1u
#endif
/* Crossbar Ready poll interval for a port waiting to be enabled. */
#define USBPD_PORT_XBAR_POLL_MS     100u

/* ================================================================== */
/*  State                                                             */
/* ================================================================== */

static UsbPd_PortState_t  s_portState[CYPD_DEVICE_COUNT];
static UsbPd_HpiState_t  s_hpiState[CYPD_DEVICE_COUNT];  /* v0.2: full HPI state */
static boolean            s_devPresent[CYPD_DEVICE_COUNT];
static uint8              s_devRuntimeFails[CYPD_DEVICE_COUNT];
static uint16             s_devSpuriousCount[CYPD_DEVICE_COUNT];

/* ---- Phase 2: ERU interrupt path ------------------------------------- */
/* s_intrFlag / s_intrStampUs / s_intrCount are written in ISR context by
 * UsbPdManager_IntrNotify() and read (and cleared) on CPU3 in Run(). CPU3 is
 * the only consumer, so no lock is needed beyond 'volatile'. */
static volatile boolean   s_intrFlag    = FALSE;
static volatile uint32    s_intrCount   = 0u;
static volatile uint64    s_intrStampUs = 0u;
static uint32             s_lastLatencyUs = 0u;
static uint32             s_maxLatencyUs  = 0u;
static uint8              s_busyHold    = 0u;      /* fast-cadence countdown */
static boolean            s_inS0        = FALSE;   /* between OnS0Entry/Exit */
static boolean            s_apuReady    = FALSE;   /* P15.5 high: APU out of reset */
static boolean            s_apuReadyPrev = FALSE;
static boolean            s_apuIntPrev   = FALSE;  /* P10.8 last level */
static uint32             s_xbarPollMs[CYPD_DEVICE_COUNT];

/* ================================================================== */
/*  Private helpers                                                   */
/* ================================================================== */

/**
 * Read full HPI state and update the APU proxy for this port.
 * Called after every event and periodically for state refresh.
 */
static void prv_RefreshHpiState(uint8 devIdx)
{
    const UsbPd_SysCfg_t *sysCfg = UsbPd_Cfg_GetSysCfg();
    uint8 i2cAddr;
    uint16 portBase;

    if (sysCfg->topology == USBPD_TOPO_DUAL_SINGLE_PORT)
    {
        /* Each CYPD6129 has one port at base 0x1000 */
        i2cAddr  = CYPD_DEVICES[devIdx].i2cAddr;
        portBase = 0x1000u;
    }
    else
    {
        /* CYPD6229: single controller, port base varies */
        i2cAddr  = CYPD_DEVICES[0].i2cAddr;
        portBase = (devIdx == 0u) ? 0x1000u : 0x2000u;
    }

    UsbPd_HpiState_t hpiState;
    if (UsbPd_Hpi_ReadPortState(i2cAddr, portBase, &hpiState) == 0u)
    {
        s_hpiState[devIdx] = hpiState;

        /* Pack into AMD APU register format */
        UsbPd_ApuProxy_Pack(devIdx, &hpiState, NULL_PTR);
    }
}

/* ------------------------------------------------------------------ */
/*  Phase 2: ERU interrupt path                                        */
/* ------------------------------------------------------------------ */

void UsbPdManager_IntrNotify(void)
{
    /* ISR context — flag only, no I2C. Timestamp first so the latency
     * measured on CPU3 counts from this edge. */
    s_intrStampUs = Stm_GetTimeMicros();
    s_intrCount++;
    s_intrFlag = TRUE;
}

static boolean prv_PinHigh(const AppPin_t *p)
{
    return (boolean)IfxPort_getPinState(AppPin_GetPort(p->portIdx), p->pinIdx);
}

/* Read-and-clear the ERU flag and record the edge-to-service latency.
 * CPU3 is the sole consumer; a new edge arriving after the clear simply
 * re-sets the flag and is serviced on the next pass. */
static boolean prv_ConsumeIntr(void)
{
    uint64 stamp;
    uint32 lat;

    if (!s_intrFlag)
    {
        return FALSE;
    }
    stamp = s_intrStampUs;
    s_intrFlag = FALSE;

    lat = (uint32)(Stm_GetTimeMicros() - stamp);
    s_lastLatencyUs = lat;
    if (lat > s_maxLatencyUs)
    {
        s_maxLatencyUs = lat;
    }
    return TRUE;
}

/* Track the two APU-side signals that share OGU3. P15.5 edges drive the
 * hand-off (APU mode unknown, re-apply on ready); P10.8 is consumed by the
 * hand-off itself while a command is on the APU. */
static void prv_UpdateApuSignals(void)
{
    boolean rst    = prv_PinHigh(&PIN_APU_RESET_IN_L);  /* high = out of reset */
    boolean apuInt = prv_PinHigh(&PIN_USBC_PD_INT);     /* high = APU source pending */

    s_apuReady = rst;
    if (rst != s_apuReadyPrev)
    {
        Debug_Printf("[USBPD] APU %s (P15.5 %s)\r\n", rst ? "ready" : "in reset",
                     rst ? "high" : "low");
        UsbPd_Hpd_SetSocOn((boolean)(s_inS0 && rst));
        UsbPd_Handoff_OnApuReady(rst);
    }
    s_apuReadyPrev = rst;

    if (apuInt && !s_apuIntPrev)
    {
        Debug_Print("[USBPD] APU USBC_PD_INT edge (P10.8)\r\n");
    }
    s_apuIntPrev = apuInt;
}

/* Most events we can read in one service call before the loop re-checks. */
#define USBPD_MAX_EVENTS_PER_SVC    8u

/**
 * Act on a single decoded HPI message (one RESPONSE / PD_RESPONSE entry).
 * In Phase 1 we recognise and log every message code so attach / detach /
 * contract and the AMD embedded events are visible in the log. The full
 * state-machine reactions to the AMD events (0xE0-0xE3, 0xC0) are built in
 * Phases 3, 5 and 6; here they are decoded and traced only.
 */
static void prv_HandleMessage(uint8 devIdx, const Cypd_Event_t *ev)
{
    const char *name = CYPD_DEVICES[devIdx].name;

    /* Command responses (Success/error) are consumed inside the driver,
     * except those of the asynchronous port commands. */
    if (!ev->isEvent)
    {
        if (UsbPd_PortCtl_OnResponse(devIdx, ev->port, ev->code))
        {
            return;
        }
        Debug_Printf("[USBPD %s] response code 0x%02X (%s)\r\n",
                     name, ev->code, Cypd_EventName(ev->code));
        return;
    }

    switch (ev->code)
    {
        case HPI_EVT_RESET_COMPLETE:
            /* The controller rebooted on its own: its HPI setup and its view
             * of any hand-off are gone. Abandon the request (no result, Busy
             * untouched), drop HPD, re-init, then re-read the PD. */
            Debug_Printf("[USBPD %s] RESET_COMPLETE - controller rebooted, "
                         "re-running HPI init\r\n", name);
            UsbPd_PortCtl_OnPdReset(devIdx);
            UsbPd_Handoff_OnPdReset(devIdx);
            UsbPd_Hpd_ProcessEvent(devIdx, HPD_EVENT_LOW);
            (void)Cypd_HpiInit(devIdx);
            {
                uint16 mode = 0u;
                if (Cypd_ReadDeviceMode(devIdx, &mode) == CYPD_OK)
                {
                    Debug_Printf("[USBPD %s] after reset: DEVICE_MODE=0x%04X (%s)\r\n",
                                 name, (unsigned)mode,
                                 Cypd_ImageName(Cypd_DecodeImage(mode)));
                }
            }
            UsbPd_Handoff_Reconcile(devIdx);
            break;

        case HPI_EVT_QUEUE_OVERFLOW:
            /* An event was dropped. A full status re-sync belongs to Phase 5;
             * for now we flag it so lost events are never silent. */
            Debug_Printf("[USBPD %s] WARNING: event queue overflow - an event "
                         "was dropped\r\n", name);
            NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD,
                           NVLOG_SEV_WARNING, ((uint32)devIdx << 8u) | 0x03u);
            break;

        case HPI_EVT_TYPEC_CONNECT:
            s_portState[devIdx] = USBPD_PORT_ATTACHED;
            Debug_Printf("[USBPD %s] Type-C CONNECT\r\n", name);
            {
                uint32 nvData[4] = { devIdx, USBPD_PORT_ATTACHED, 0u, 0u };
                NvLog_Write(NVLOG_EVT_USBPD_ATTACH, NVLOG_SRC_USBPD,
                            NVLOG_SEV_INFO, nvData);
            }
            break;

        case HPI_EVT_TYPEC_DISCONNECT:
            s_portState[devIdx] = USBPD_PORT_DETACHED;
            Debug_Printf("[USBPD %s] Type-C DISCONNECT\r\n", name);
            UsbPd_Hpd_ProcessEvent(devIdx, HPD_EVENT_LOW);  /* drop HPD */
            UsbPd_Handoff_OnDetach(devIdx);
            {
                uint32 nvData[4] = { devIdx, USBPD_PORT_DETACHED, 0u, 0u };
                NvLog_Write(NVLOG_EVT_USBPD_DETACH, NVLOG_SRC_USBPD,
                            NVLOG_SEV_INFO, nvData);
            }
            break;

        case HPI_EVT_PD_CONTRACT:
            s_portState[devIdx] = USBPD_PORT_CONTRACT;
            {
                Cypd_PortStatus_t status;
                if (Cypd_ReadPortStatus(devIdx, &status) == CYPD_OK)
                {
                    uint32 vbus_mV = (uint32)status.vbusVoltage_100mV * 100u;
                    Debug_Printf("[USBPD %s] PD CONTRACT: VBUS=%u mV, CC%u, "
                                 "%s, %s\r\n", name, (unsigned)vbus_mV,
                                 status.cc2Polarity ? 2u : 1u,
                                 status.isDfp ? "DFP" : "UFP",
                                 status.isSource ? "source" : "sink");

                    uint32 nvData[4] = { devIdx, vbus_mV,
                                         (uint32)status.cc2Polarity,
                                         (uint32)status.isDfp };
                    NvLog_Write(NVLOG_EVT_USBPD_CONTRACT, NVLOG_SRC_USBPD,
                                NVLOG_SEV_INFO, nvData);
                }
            }
            break;

        case HPI_EVT_OVER_CURRENT:
            Debug_Printf("[USBPD %s] WARNING: VBUS Over-Current!\r\n", name);
            NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD,
                           NVLOG_SEV_ERROR, ((uint32)devIdx << 8u) | 0x02u);
            break;

        case HPI_EVT_OVER_VOLTAGE:
            Debug_Printf("[USBPD %s] WARNING: VBUS Over-Voltage!\r\n", name);
            NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD,
                           NVLOG_SEV_ERROR, ((uint32)devIdx << 8u) | 0x01u);
            break;

        case HPI_EVT_DP_MODE_ENTERED:
        case HPI_EVT_DP_STATUS_UPDATE:
            Debug_Printf("[USBPD %s] DP event %s (0x%02X)\r\n",
                         name, Cypd_EventName(ev->code), ev->code);
            break;

        /* Log only; the EC takes no action on either. */
        case HPI_EVT_SOURCE_DISABLED:
            Debug_Printf("[USBPD %s] 0x9D SOURCE_DISABLED - no PD contract "
                         "established\r\n", name);
            break;

        case HPI_EVT_ALT_MODE:
            Debug_Printf("[USBPD %s] 0xB0 alt-mode event (dataLen=%u)\r\n",
                         name, (unsigned)ev->dataLen);
            break;

        /* AMD embedded event 0xE0: APU alt-mode request. Phase 3 drives the
         * PD-to-EC hand-off state machine (payload read + APU stub + busy). */
        case HPI_EVT_AMD_APU_REQUEST:
            Debug_Printf("[USBPD %s] AMD 0xE0 APU request (event dataLen=%u)\r\n",
                         name, (unsigned)ev->dataLen);
            UsbPd_Handoff_OnRequest(devIdx);
            break;

        /* AMD embedded event 0xC0: the PD's WAIT_EC timer expired. The EC
         * keeps any request running and re-checks Busy when it finishes. */
        case HPI_EVT_AMD_APU_TIMEOUT:
            Debug_Printf("[USBPD %s] AMD 0xC0 APU-wait timeout (event dataLen=%u)\r\n",
                         name, (unsigned)ev->dataLen);
            UsbPd_Handoff_OnTimeout(devIdx);
            break;

        /* AMD virtual-HPD events: one event per interrupt, applied in order
         * (no coalescing). UsbPd_Hpd gates the pin on the crossbar and S0. */
        case HPI_EVT_AMD_HPD_LOW_HIGH:
        case HPI_EVT_AMD_HPD_HIGH_LOW:
        case HPI_EVT_AMD_HPD_IRQ:
            Debug_Printf("[USBPD %s] AMD HPD event %s (0x%02X)\r\n",
                         name, Cypd_EventName(ev->code), ev->code);
            UsbPd_Hpd_ProcessEvent(devIdx,
                (ev->code == HPI_EVT_AMD_HPD_LOW_HIGH) ? HPD_EVENT_HIGH :
                (ev->code == HPI_EVT_AMD_HPD_HIGH_LOW) ? HPD_EVENT_LOW :
                                                         HPD_EVENT_IRQ);
            break;

        default:
            Debug_Printf("[USBPD %s] unhandled event 0x%02X\r\n",
                         name, ev->code);
            break;
    }

    /* Refresh the cached HPI/APU state after any event. */
    prv_RefreshHpiState(devIdx);
}

/**
 * Drain and dispatch every pending HPI message for one controller.
 * @param pServiced Output: number of messages handled (0 = spurious INT).
 * @return CYPD_OK if the service completed, or an I2C error.
 */
static Cypd_Status_t prv_ServiceDevice(uint8 devIdx, uint8 *pServiced)
{
    Cypd_Event_t evts[USBPD_MAX_EVENTS_PER_SVC];
    uint8 count = 0u;
    uint8 i;
    Cypd_Status_t st;

    *pServiced = 0u;
    st = Cypd_ServiceInterrupts(devIdx, evts, USBPD_MAX_EVENTS_PER_SVC, &count);
    if (st != CYPD_OK)
    {
        return st;
    }
    for (i = 0u; i < count; i++)
    {
        prv_HandleMessage(devIdx, &evts[i]);
    }
    *pServiced = count;
    return CYPD_OK;
}

/**
 * Re-derive the manager's port state from the controller's live TYPE_C_STATUS
 * after a (re)bring-up. Fixes a port that stays DETACHED in the manager while
 * a device is physically attached (its CONNECT event was consumed before an EC
 * reset, or lost while the controller was disabled), and the reverse case.
 */
static void prv_ResyncPortState(uint8 devIdx)
{
    Cypd_PortStatus_t status;
    const char *name = CYPD_DEVICES[devIdx].name;

    if (Cypd_ReadPortStatus(devIdx, &status) != CYPD_OK)
    {
        Debug_Printf("[USBPD %s] resync: port status read FAILED - state left "
                     "as %s\r\n", name,
                     (s_portState[devIdx] == USBPD_PORT_DETACHED) ? "DETACHED"
                                                                  : "attached");
        return;
    }

    if (status.attached)
    {
        if (s_portState[devIdx] == USBPD_PORT_DETACHED)
        {
            s_portState[devIdx] = USBPD_PORT_ATTACHED;
            Debug_Printf("[USBPD %s] resync: device already attached "
                         "(TYPE_C_STATUS) - state DETACHED -> ATTACHED "
                         "(its CONNECT event predates this bring-up)\r\n", name);
            {
                uint32 nvData[4] = { devIdx, USBPD_PORT_ATTACHED, 1u, 0u };
                NvLog_Write(NVLOG_EVT_USBPD_ATTACH, NVLOG_SRC_USBPD,
                            NVLOG_SEV_INFO, nvData);
            }
        }
    }
    else if (s_portState[devIdx] != USBPD_PORT_DETACHED)
    {
        s_portState[devIdx] = USBPD_PORT_DETACHED;
        Debug_Printf("[USBPD %s] resync: device no longer attached "
                     "(TYPE_C_STATUS) - state -> DETACHED (its DISCONNECT "
                     "event was missed)\r\n", name);
        UsbPd_Hpd_ProcessEvent(devIdx, HPD_EVENT_LOW);
        UsbPd_Handoff_OnDetach(devIdx);
        {
            uint32 nvData[4] = { devIdx, USBPD_PORT_DETACHED, 1u, 0u };
            NvLog_Write(NVLOG_EVT_USBPD_DETACH, NVLOG_SRC_USBPD,
                        NVLOG_SEV_INFO, nvData);
        }
    }
}

/**
 * Attempt to bring one controller up (DEVICE_MODE check, HPI software reset
 * only if it is in the bootloader; no GPIO reset), and on success mark it
 * present and prime its HPI/APU state. Clears the per-device fault counters so
 * a device recovered at runtime starts from a clean slate.
 * @return TRUE if the controller is present after the attempt.
 */
static boolean prv_BringUpDevice(uint8 devIdx)
{
    Cypd_Status_t st;

    UsbPd_PortCtl_OnPdReset(devIdx);    /* the bring-up may reset the PD */
    st = Cypd_HardReset(devIdx);
    if (st != CYPD_OK)
    {
        s_devPresent[devIdx] = FALSE;
        Debug_Printf("[USBPD %s] INIT FAILED (err=%d) - not polled now, "
                     "will retry automatically\r\n",
                     CYPD_DEVICES[devIdx].name, (int)st);
        return FALSE;
    }

    /* Run the HPIv2 bring-up handshake (drain Reset-Complete, program
     * EVENT_MASK, send EC-Init-Complete). Treat a failure here as a failed
     * bring-up so the periodic recovery path retries the whole sequence. */
    st = Cypd_HpiInit(devIdx);
    if (st != CYPD_OK)
    {
        s_devPresent[devIdx] = FALSE;
        Debug_Printf("[USBPD %s] HPI INIT FAILED (err=%d) - not polled now, "
                     "will retry automatically\r\n",
                     CYPD_DEVICES[devIdx].name, (int)st);
        return FALSE;
    }

    s_devPresent[devIdx]       = TRUE;
    s_devRuntimeFails[devIdx]  = 0u;
    s_devSpuriousCount[devIdx] = 0u;
    Debug_Printf("[USBPD %s] Init OK\r\n", CYPD_DEVICES[devIdx].name);

    /* Initial HPI state read */
    prv_RefreshHpiState(devIdx);

    /* The port state is otherwise driven only by Type-C CONNECT/DISCONNECT
     * events. Any event that fired while this controller was not being
     * serviced (EC reset, failed bring-up, runtime disable) is gone, so
     * re-derive the attach state from TYPE_C_STATUS now. */
    prv_ResyncPortState(devIdx);
    return TRUE;
}

/* Crossbar Ready for a port waiting to be enabled: a fresh Type-3 read at
 * most every USBPD_PORT_XBAR_POLL_MS. While a hand-off is open its own Type-3
 * reads keep the mirror current, and a read from here could consume its
 * Command Complete source, so the mirror is used instead. */
static boolean prv_XbarReadyForEnable(uint8 devIdx)
{
    if (UsbPd_Handoff_IsActive())
    {
        return UsbPd_ApuIf_GetCrossbarMirror(devIdx);
    }
    if (!Stm_IsElapsedMs(&s_xbarPollMs[devIdx], USBPD_PORT_XBAR_POLL_MS))
    {
        return FALSE;
    }
    return UsbPd_ApuIf_IsCrossbarReady(devIdx);
}

/* One port command at a time across both controllers. */
static void prv_PortPolicyRun(void)
{
    uint8 i;

    if (UsbPd_PortCtl_AnyBusy())
    {
        return;
    }

#if (USBPD_PORT_POLICY_ENABLE != 0u)
    if (!s_inS0)
    {
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            if (s_devPresent[i] &&
                (UsbPd_PortCtl_GetState(i) != USBPD_PORT_CTL_DISABLED) &&
                UsbPd_PortCtl_Disable(i, "not in S0"))
            {
                return;
            }
        }
        return;
    }
#else
    if (!s_inS0)
    {
        return;
    }
#endif

    if (!s_apuReady)
    {
        return;
    }
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (!s_devPresent[i] ||
            (UsbPd_PortCtl_GetState(i) == USBPD_PORT_CTL_ENABLED) ||
            !prv_XbarReadyForEnable(i))
        {
            continue;
        }
        if (UsbPd_PortCtl_Enable(i, "S0, APU ready, Crossbar Ready"))
        {
            return;
        }
    }
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void UsbPdManager_Init(void)
{
    UsbPd_CfgInit();

    /* v0.2: init HPD and APU proxy */
    UsbPd_Hpd_Init();
    UsbPd_ApuProxy_Init();

    /* Phase 2: receive the PD INTR#/APU edges from the ERU (flag only).
     * The ERU channels and OGU3 are configured by Eru_FaultIsr_Init() and
     * the SCUERU3 vector is enabled on CPU3 by Eru_PdAlertIsr_Attach(). */
    Eru_RegisterCallback(ERU_CB_PD_ALERT, UsbPdManager_IntrNotify);

    /* Phase 3: the 0xE0 PD-to-EC hand-off state machine (APU stubbed). */
    UsbPd_Handoff_Init();

    UsbPd_PortCtl_Init((USBPD_PORT_POLICY_ENABLE != 0u) ? USBPD_PORT_CTL_UNKNOWN
                                                        : USBPD_PORT_CTL_ENABLED);
    memset(s_xbarPollMs, 0, sizeof(s_xbarPollMs));

    uint8 i;

    /* Sample P15.5 / P10.8 once so the startup reconcile knows whether the
     * APU is out of reset. */
    prv_UpdateApuSignals();

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        s_portState[i]        = USBPD_PORT_DETACHED;
        s_devPresent[i]       = FALSE;
        s_devRuntimeFails[i]  = 0u;
        s_devSpuriousCount[i] = 0u;

        memset(&s_hpiState[i], 0, sizeof(UsbPd_HpiState_t));

        (void)prv_BringUpDevice(i);
    }

    /* A Busy=1 found at EC startup predates this EC boot and is stale: the
     * EC returns the APU to Safe (or reports APU_OFF), writes a non-zero
     * result and clears Busy. */
    UsbPd_Handoff_StartupReconcile();
}

uint8 UsbPdManager_Reinit(void)
{
    uint8 i;
    uint8 present = 0u;

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (!s_devPresent[i])
        {
            (void)prv_BringUpDevice(i);
        }
        if (s_devPresent[i])
        {
            present++;
        }
    }
    return present;
}

void UsbPdManager_Run(void)
{
    static uint32 s_lastPoll = 0u;
    static uint32 s_lastRefresh = 0u;
    static uint32 s_lastReinit = 0u;
    uint8 i;
    boolean intr;
    boolean activity = FALSE;
    uint32  pollIv;
    boolean due;

    /* Phase 2: consume the ERU edge (if any) and update the APU-side
     * signals before deciding whether to service the HPI this pass. */
    intr = prv_ConsumeIntr();
    prv_UpdateApuSignals();

    /* Recovery: periodically retry any controller that is not present, so a
     * device that comes up late or a transient I2C error no longer disables
     * USB PD until the next AURIX reset. */
    if (Stm_IsElapsedMs(&s_lastReinit, USBPD_REINIT_INTERVAL_MS))
    {
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            if (!s_devPresent[i] && prv_BringUpDevice(i))
            {
                UsbPd_Handoff_Reconcile(i);
            }
        }
    }

    /* Adaptive service gate: service immediately on an ERU edge, otherwise at
     * the fast 5 ms cadence while busy or the idle 50 ms cadence when quiet.
     * Stm_IsElapsedMs() resets its timestamp when it reports elapsed. */
    pollIv = (s_busyHold > 0u) ? USBPD_BUSY_POLL_MS : USBPD_IDLE_POLL_MS;
    due = Stm_IsElapsedMs(&s_lastPoll, pollIv);
    if (!intr && !due)
    {
        UsbPd_Hpd_Run();
        return;
    }

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (!s_devPresent[i])
        {
            continue;
        }

        if (Cypd_IsIntAsserted(i))
        {
            uint8 serviced = 0u;

            /* Drain and dispatch every queued HPI message. */
            if (prv_ServiceDevice(i, &serviced) != CYPD_OK)
            {
                s_devRuntimeFails[i]++;
                if (s_devRuntimeFails[i] >= USBPD_RUNTIME_FAIL_LIMIT)
                {
                    s_devPresent[i] = FALSE;
                    Debug_Printf("[USBPD %s] I2C failed %u times - disabling\r\n",
                                 CYPD_DEVICES[i].name,
                                 (unsigned)s_devRuntimeFails[i]);
                    Cypd_RecoverBus(i);
                }
                continue;
            }

            s_devRuntimeFails[i] = 0u;

            /* INT_L asserted but nothing in the queue: count as spurious and
             * disable the port if it stays stuck low. */
            if (serviced == 0u)
            {
                s_devSpuriousCount[i]++;
                if (s_devSpuriousCount[i] >= USBPD_SPURIOUS_INT_LIMIT)
                {
                    s_devPresent[i] = FALSE;
                    Debug_Printf("[USBPD %s] INT_L stuck low (%u spurious) "
                                 "- disabling\r\n",
                                 CYPD_DEVICES[i].name,
                                 (unsigned)s_devSpuriousCount[i]);
                }
                continue;
            }

            s_devSpuriousCount[i] = 0u;
            activity = TRUE;    /* an event was handled: keep the fast cadence */
        }
        else
        {
            s_devSpuriousCount[i] = 0u;
        }
    }

    /* Phase 3: advance the hand-off state machine + APU-stub timers. */
    UsbPd_Handoff_Run();

    UsbPd_PortCtl_Run();
    prv_PortPolicyRun();

    /* Hold the fast (5 ms) cadence for a few services after any activity, so
     * a plug/unplug burst is drained promptly, then decay to the 50 ms idle
     * cadence. A still-asserted edge flag, or an open hand-off request, also
     * keeps us busy (a hand-off cannot run at the 50 ms idle rate). */
    if (activity || s_intrFlag || UsbPd_Handoff_IsActive() || UsbPd_Hpd_IsBusy() ||
        UsbPd_PortCtl_AnyBusy())
    {
        s_busyHold = USBPD_BUSY_HOLD_TICKS;
    }
    else if (s_busyHold > 0u)
    {
        s_busyHold--;
    }

    /* v0.2: periodic HPI state refresh (even without events, for APU proxy) */
    if (Stm_IsElapsedMs(&s_lastRefresh, 1000u))
    {
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            if (s_devPresent[i])
            {
                prv_RefreshHpiState(i);
            }
        }
    }

    /* v0.2: HPD pulse timing */
    UsbPd_Hpd_Run();
}

void UsbPdManager_RunOffS0(void)
{
    uint8 i;

    (void)prv_ConsumeIntr();
    if (UsbPd_PortCtl_AnyBusy())
    {
        /* Only the open port command's response is wanted here; other PD
         * events are read as well and handled as usual. */
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            uint8 serviced = 0u;
            if (s_devPresent[i] && Cypd_IsIntAsserted(i))
            {
                (void)prv_ServiceDevice(i, &serviced);
            }
        }
        UsbPd_PortCtl_Run();
    }
    prv_PortPolicyRun();
    s_busyHold = UsbPd_PortCtl_AnyBusy() ? USBPD_BUSY_HOLD_TICKS : 0u;
}

UsbPd_PortState_t UsbPdManager_GetPortState(uint8 portIdx)
{
    if (portIdx >= CYPD_DEVICE_COUNT)
    {
        return USBPD_PORT_DETACHED;
    }
    return s_portState[portIdx];
}

uint32 UsbPdManager_GetPortStatusWord(uint8 portIdx)
{
    uint32 w;

    if (portIdx >= CYPD_DEVICE_COUNT)
    {
        return 0u;
    }

    w = (uint32)s_portState[portIdx] & USBPD_STAT_STATE_MASK;
    if (s_devPresent[portIdx])
    {
        w |= USBPD_STAT_DEV_PRESENT;
    }
    /* Per HPI spec Table 74, the current data/power role fields are valid
     * only while a PD contract exists (PD_STATUS b10). Gate the role bits on
     * the contract, not just on the Type-C connection. Alt modes stay gated on
     * the connection. */
    if (s_hpiState[portIdx].contractValid)
    {
        if ((s_hpiState[portIdx].pdStatus & HPI_PD_DATA_ROLE) != 0u)
            w |= USBPD_STAT_DATA_DFP;
        if ((s_hpiState[portIdx].pdStatus & HPI_PD_PORT_ROLE) != 0u)
            w |= USBPD_STAT_PWR_SOURCE;
    }
    if (s_hpiState[portIdx].connected)
    {
        if ((s_hpiState[portIdx].altModeStatus & HPI_ALT_DP_ACTIVE) != 0u)
            w |= USBPD_STAT_ALT_DP;
        if ((s_hpiState[portIdx].altModeStatus & HPI_ALT_TBT3_ACTIVE) != 0u)
            w |= USBPD_STAT_ALT_TBT3;
        if ((s_hpiState[portIdx].altModeStatus & HPI_ALT_USB4_ACTIVE) != 0u)
            w |= USBPD_STAT_ALT_USB4;
    }
    return w;
}

uint32 UsbPdManager_GetFaultFlags(void)
{
    uint32 f = 0u;
    uint8  i;

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (!s_devPresent[i])           { f |= (USBPD_FAULT_DEV_ABSENT   << i); }
        if (s_devRuntimeFails[i] != 0u) { f |= (USBPD_FAULT_RUNTIME_FAIL << i); }
        if (s_devSpuriousCount[i] != 0u){ f |= (USBPD_FAULT_SPURIOUS_INT<< i); }
    }
    return f;
}

boolean UsbPdManager_IntrPending(void)
{
    return s_intrFlag;
}

boolean UsbPdManager_IsBusy(void)
{
    return (boolean)(s_busyHold > 0u);
}

boolean UsbPdManager_IsApuReady(void)
{
    return s_apuReady;
}

boolean UsbPdManager_IsApuCrossbarReady(uint8 devIdx)
{
    return UsbPd_ApuIf_GetCrossbarMirror(devIdx);
}

boolean UsbPdManager_IsApuReadyForWrite(uint8 devIdx)
{
    return (boolean)(s_apuReady && UsbPd_ApuIf_GetCrossbarMirror(devIdx));
}

void UsbPdManager_SetCrossbarForce(uint8 value)
{
    UsbPd_ApuIf_SetCrossbarForce(value);
    if (UsbPd_ApuIf_GetCrossbarForce() == APU_CROSSBAR_AUTO)
    {
        Debug_Print("[USBPD] crossbar-ready: auto (read from the APU)\r\n");
    }
    else
    {
        Debug_Printf("[USBPD] crossbar-ready forced to %u\r\n",
                     (unsigned)UsbPd_ApuIf_GetCrossbarForce());
    }
}

void UsbPdManager_OnS0Entry(void)
{
    s_inS0 = TRUE;
    UsbPd_Hpd_SetSocOn(prv_PinHigh(&PIN_APU_RESET_IN_L));
    UsbPd_Handoff_OnS0Entry();
}

void UsbPdManager_OnS0Exit(void)
{
    s_inS0 = FALSE;
    Debug_Print("[USBPD] S0 exit: HPD low, APU mode unknown\r\n");
    UsbPd_Hpd_SetSocOn(FALSE);
    UsbPd_Handoff_OnApuReady(FALSE);
}

void UsbPdManager_ResyncHpd(void)
{
    UsbPd_Hpd_SetSocOn((boolean)(s_inS0 && prv_PinHigh(&PIN_APU_RESET_IN_L)));
    UsbPd_Handoff_ResyncHpd();
}

void UsbPdManager_ResetIntrStats(void)
{
    s_intrCount     = 0u;
    s_lastLatencyUs = 0u;
    s_maxLatencyUs  = 0u;
}

void UsbPdManager_GetIntrStats(UsbPd_IntrStats_t *out)
{
    if (out == NULL_PTR)
    {
        return;
    }
    out->edgeCount     = s_intrCount;
    out->lastLatencyUs = s_lastLatencyUs;
    out->maxLatencyUs  = s_maxLatencyUs;
    out->flagPending   = s_intrFlag;
    out->busy          = (boolean)(s_busyHold > 0u);
    out->apuReady      = s_apuReady;
    out->apuIntLevel   = s_apuIntPrev;
}

#else /* USBPD_FEATURE_ENABLE == 0 */

void UsbPdManager_Init(void)
{
    Debug_Print("[USBPD] Feature disabled at build time\r\n");
}

void UsbPdManager_Run(void) { }
void UsbPdManager_RunOffS0(void) { }

UsbPd_PortState_t UsbPdManager_GetPortState(uint8 portIdx)
{
    (void)portIdx;
    return USBPD_PORT_DETACHED;
}

uint32 UsbPdManager_GetPortStatusWord(uint8 portIdx) { (void)portIdx; return 0u; }

uint32 UsbPdManager_GetFaultFlags(void) { return 0u; }

void    UsbPdManager_IntrNotify(void) { }
boolean UsbPdManager_IntrPending(void) { return FALSE; }
boolean UsbPdManager_IsBusy(void) { return FALSE; }
boolean UsbPdManager_IsApuReady(void) { return FALSE; }
boolean UsbPdManager_IsApuCrossbarReady(uint8 devIdx) { (void)devIdx; return FALSE; }
boolean UsbPdManager_IsApuReadyForWrite(uint8 devIdx) { (void)devIdx; return FALSE; }
void    UsbPdManager_SetCrossbarForce(uint8 value) { (void)value; }
void    UsbPdManager_OnS0Entry(void) { }
void    UsbPdManager_OnS0Exit(void) { }
void    UsbPdManager_ResyncHpd(void) { }
void    UsbPdManager_ResetIntrStats(void) { }
void    UsbPdManager_GetIntrStats(UsbPd_IntrStats_t *out)
{
    if (out != NULL_PTR) { memset(out, 0, sizeof(*out)); }
}

#endif