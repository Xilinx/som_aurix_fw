/**
 * @file    UsbPd_Hpd.c
 * @brief   Virtual HPD GPIO driver for DisplayPort Alt Mode (gated, Phase 6)
 */

#include "UsbPd_Hpd.h"
#include "Platform_PinCfg.h"
#include "AppPin.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "NvLog.h"
#include "IfxPort.h"
#include <string.h>

/* VESA IRQ_HPD is a 0.5-1 ms low pulse. A low longer than 2 ms is an
 * unplug. The pulse is timed here, not by the 5/50 ms CPU3 loop. */
#define HPD_IRQ_PULSE_US    1000u

/* Minimum high time between two IRQ pulses, so the APU sees each one. */
#ifndef HPD_IRQ_GAP_MS
#define HPD_IRQ_GAP_MS      2u
#endif

/* IRQ pulses held while one is being delivered. */
#ifndef HPD_IRQ_QUEUE_MAX
#define HPD_IRQ_QUEUE_MAX   8u
#endif

/* ================================================================== */
/*  State — two ports                                                 */
/* ================================================================== */

typedef struct
{
    UsbPd_HpdStatus_t st;
    uint32            desiredSinceMs;   /* when pdLevel last went high */
    uint32            lastPulseMs;      /* end of the last IRQ pulse   */
    boolean           raiseWaiting;     /* pdLevel high, a gate closed */
} UsbPd_HpdPort_t;

static UsbPd_HpdPort_t s_hpd[2];

/* ================================================================== */
/*  Private helpers                                                   */
/* ================================================================== */

static void prv_SetHpdPin(uint8 portIdx, boolean high)
{
    const AppPin_t *pin;

    if (portIdx == 0u)
        pin = &PIN_DP2_HPD;
    else
        pin = &PIN_DP3_HPD;

    if (high)
        IfxPort_setPinHigh(AppPin_GetPort(pin->portIdx), pin->pinIdx);
    else
        IfxPort_setPinLow(AppPin_GetPort(pin->portIdx), pin->pinIdx);
}

static const char *prv_Why(const UsbPd_HpdPort_t *h)
{
    if (!h->st.pdLevel)    return "PD HPD low";
    if (!h->st.socOn)      return "SoC off / APU in reset";
    if (!h->st.crossbarDp) return "crossbar not confirmed in DP";
    return "-";
}

/* Bring the pin in line with the desired level and the gates. */
static void prv_Apply(uint8 portIdx)
{
    UsbPd_HpdPort_t *h = &s_hpd[portIdx];
    boolean allow = (boolean)(h->st.pdLevel && h->st.socOn && h->st.crossbarDp);
    uint32 now = Stm_GetTimeMs();

    if (allow && !h->st.pinLevel)
    {
        prv_SetHpdPin(portIdx, TRUE);
        h->st.pinLevel = TRUE;
        h->st.raises++;
        h->st.lastRaiseDelayMs = now - h->desiredSinceMs;
        h->lastPulseMs = now;
        if (h->raiseWaiting)
        {
            h->st.deferredRaises++;
        }
        h->raiseWaiting = FALSE;
        Debug_Printf("[HPD] Port %u: HIGH (DP ready, %u ms after PD request)\r\n",
                     (unsigned)portIdx, (unsigned)h->st.lastRaiseDelayMs);
        NvLog_WriteU32(NVLOG_EVT_USBPD_HPD, NVLOG_SRC_USBPD, NVLOG_SEV_INFO,
                       ((uint32)portIdx << 8u) | (uint32)HPD_EVENT_HIGH);
    }
    else if (!allow && h->st.pinLevel)
    {
        prv_SetHpdPin(portIdx, FALSE);
        h->st.pinLevel = FALSE;
        h->st.lowers++;
        if (h->st.irqQueued != 0u)
        {
            h->st.irqAbsorbed += h->st.irqQueued;
            h->st.irqQueued = 0u;
        }
        h->raiseWaiting = h->st.pdLevel;
        Debug_Printf("[HPD] Port %u: LOW (%s)\r\n", (unsigned)portIdx, prv_Why(h));
        NvLog_WriteU32(NVLOG_EVT_USBPD_HPD, NVLOG_SRC_USBPD, NVLOG_SEV_INFO,
                       ((uint32)portIdx << 8u) | (uint32)HPD_EVENT_LOW);
    }
    else if (!allow && h->st.pdLevel && !h->raiseWaiting)
    {
        h->raiseWaiting = TRUE;
        Debug_Printf("[HPD] Port %u: raise deferred (%s)\r\n", (unsigned)portIdx,
                     prv_Why(h));
    }
}

/* One IRQ_HPD: 1 ms low, then high again. Blocking on purpose: the CPU3
 * loop is far too slow to time a 1 ms pulse. */
static boolean prv_TrySendIrq(uint8 portIdx)
{
    UsbPd_HpdPort_t *h = &s_hpd[portIdx];
    uint32 now = Stm_GetTimeMs();

    if ((h->st.irqQueued == 0u) || !h->st.pinLevel ||
        ((now - h->lastPulseMs) < HPD_IRQ_GAP_MS))
    {
        return FALSE;
    }
    prv_SetHpdPin(portIdx, FALSE);
    Stm_DelayUs(HPD_IRQ_PULSE_US);
    prv_SetHpdPin(portIdx, TRUE);
    h->lastPulseMs = Stm_GetTimeMs();
    h->st.irqQueued--;
    h->st.irqSent++;
    Debug_Printf("[HPD] Port %u: IRQ pulse (%u queued)\r\n", (unsigned)portIdx,
                 (unsigned)h->st.irqQueued);
    return TRUE;
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void UsbPd_Hpd_Init(void)
{
    uint8 i;

    memset(s_hpd, 0, sizeof(s_hpd));
    for (i = 0u; i < 2u; i++)
    {
        prv_SetHpdPin(i, FALSE);
    }
    Debug_Print("[HPD] Init: DP2_HPD=L, DP3_HPD=L (gated: DP crossbar + S0)\r\n");
}

void UsbPd_Hpd_ProcessEvent(uint8 portIdx, UsbPd_HpdEvent_t event)
{
    UsbPd_HpdPort_t *h;

    if (portIdx > 1u) return;
    h = &s_hpd[portIdx];

    h->st.lastEvent   = event;
    h->st.lastEventMs = Stm_GetTimeMs();

    switch (event)
    {
        case HPD_EVENT_HIGH:
            if (!h->st.pdLevel)
            {
                h->st.pdLevel = TRUE;
                h->desiredSinceMs = h->st.lastEventMs;
            }
            prv_Apply(portIdx);
            break;

        case HPD_EVENT_IRQ:
            /* VESA IRQ_HPD is only meaningful while HPD is high. An IRQ that
             * arrives while the pin is low is ignored (Wes, agreed design):
             * it does not set the desired level, so it can never raise HPD. */
            if (!h->st.pinLevel)
            {
                h->st.irqAbsorbed++;
                Debug_Printf("[HPD] Port %u: IRQ while HPD low - ignored\r\n",
                             (unsigned)portIdx);
            }
            else if (h->st.irqQueued >= HPD_IRQ_QUEUE_MAX)
            {
                h->st.irqDropped++;
                Debug_Printf("[HPD] Port %u: IRQ queue full - dropped\r\n",
                             (unsigned)portIdx);
            }
            else
            {
                h->st.irqQueued++;
            }
            (void)prv_TrySendIrq(portIdx);
            break;

        case HPD_EVENT_LOW:
            h->st.pdLevel = FALSE;
            h->raiseWaiting = FALSE;
            prv_Apply(portIdx);
            if (h->st.irqQueued != 0u)
            {
                h->st.irqAbsorbed += h->st.irqQueued;
                h->st.irqQueued = 0u;
            }
            break;

        default:
            break;
    }
}

void UsbPd_Hpd_SetCrossbarDp(uint8 portIdx, boolean dpConfirmed)
{
    if (portIdx > 1u) return;
    if (s_hpd[portIdx].st.crossbarDp == dpConfirmed) return;
    s_hpd[portIdx].st.crossbarDp = dpConfirmed;
    prv_Apply(portIdx);
}

void UsbPd_Hpd_SetSocOn(boolean on)
{
    uint8 i;
    for (i = 0u; i < 2u; i++)
    {
        if (s_hpd[i].st.socOn != on)
        {
            s_hpd[i].st.socOn = on;
            prv_Apply(i);
        }
    }
}

void UsbPd_Hpd_Run(void)
{
    uint8 i;
    for (i = 0u; i < 2u; i++)
    {
        (void)prv_TrySendIrq(i);
    }
}

boolean UsbPd_Hpd_IsBusy(void)
{
    return (boolean)((s_hpd[0].st.irqQueued != 0u) || (s_hpd[1].st.irqQueued != 0u));
}

void UsbPd_Hpd_DeassertAll(void)
{
    uint8 i;
    for (i = 0u; i < 2u; i++)
    {
        s_hpd[i].st.pdLevel = FALSE;
        s_hpd[i].raiseWaiting = FALSE;
        prv_Apply(i);
        s_hpd[i].st.irqQueued = 0u;
        prv_SetHpdPin(i, FALSE);
    }
}

boolean UsbPd_Hpd_GetLevel(uint8 portIdx)
{
    if (portIdx > 1u) return FALSE;
    return s_hpd[portIdx].st.pinLevel;
}

void UsbPd_Hpd_GetStatus(uint8 portIdx, UsbPd_HpdStatus_t *out)
{
    if ((portIdx > 1u) || (out == NULL_PTR)) return;
    *out = s_hpd[portIdx].st;
}
