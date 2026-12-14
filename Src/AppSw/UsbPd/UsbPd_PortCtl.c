/**
 * @file    UsbPd_PortCtl.c
 * @brief   Asynchronous PD port disable / enable (see UsbPd_PortCtl.h).
 */

#include "UsbPd_PortCtl.h"
#include "Cypd6129_Drv.h"
#include "UsbPd_Cfg.h"
#include "UsbPd_HpiRegs.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "NvLog.h"
#include <string.h>

#if (USBPD_FEATURE_ENABLE == 1u)

/* port disable can take ~1 s with VBUS present (HPI spec 4.2.3.15). */
#ifndef USBPD_PORTCTL_RESP_MS
#define USBPD_PORTCTL_RESP_MS       1500u
#endif
/* After a failed command, no new command to that controller for this long,
 * so an unreachable PD is not hammered from every CPU3 pass. */
#ifndef USBPD_PORTCTL_RETRY_MS
#define USBPD_PORTCTL_RETRY_MS      2000u
#endif

typedef struct
{
    UsbPd_PortCtlStatus_t st;
    uint32  tSentMs;
    uint32  tFailMs;
    boolean failed;         /* retry back-off running since tFailMs */
} UsbPd_PortCtl_t;

static UsbPd_PortCtl_t s_pc[CYPD_DEVICE_COUNT];
static UsbPd_PortCtlState_t s_initial = USBPD_PORT_CTL_UNKNOWN;

const char *UsbPd_PortCtl_StateName(UsbPd_PortCtlState_t s)
{
    switch (s)
    {
        case USBPD_PORT_CTL_UNKNOWN:   return "unknown";
        case USBPD_PORT_CTL_ENABLED:   return "enabled";
        case USBPD_PORT_CTL_DISABLING: return "disabling";
        case USBPD_PORT_CTL_DISABLED:  return "disabled";
        case USBPD_PORT_CTL_ENABLING:  return "enabling";
        default:                       return "?";
    }
}

static boolean prv_Busy(const UsbPd_PortCtl_t *p)
{
    return (boolean)((p->st.state == USBPD_PORT_CTL_DISABLING) ||
                     (p->st.state == USBPD_PORT_CTL_ENABLING));
}

static void prv_Fail(uint8 devIdx, uint8 nvCode)
{
    UsbPd_PortCtl_t *p = &s_pc[devIdx];

    p->st.failures++;
    p->st.state = USBPD_PORT_CTL_UNKNOWN;
    p->failed   = TRUE;
    p->tFailMs  = Stm_GetTimeMs();
    NvLog_WriteU32(NVLOG_EVT_USBPD_FAULT, NVLOG_SRC_USBPD, NVLOG_SEV_WARNING,
                   ((uint32)devIdx << 8u) | nvCode);
}

static boolean prv_Send(uint8 devIdx, uint16 reg, uint8 val,
                        UsbPd_PortCtlState_t pending, const char *cmd,
                        const char *why)
{
    UsbPd_PortCtl_t *p;
    Cypd_Status_t st;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return FALSE;
    }
    p = &s_pc[devIdx];
    if (prv_Busy(p))
    {
        return FALSE;
    }
    if (p->failed && ((Stm_GetTimeMs() - p->tFailMs) < USBPD_PORTCTL_RETRY_MS))
    {
        return FALSE;
    }
    p->failed = FALSE;

    st = Cypd_HpiWriteAsync(devIdx, reg, &val, 1u);
    if (st != CYPD_OK)
    {
        Debug_Printf("[PORT %s] %s write FAILED (err=%d) - %s\r\n",
                     CYPD_DEVICES[devIdx].name, cmd, (int)st, why);
        prv_Fail(devIdx, 0x3Cu);
        return FALSE;
    }
    p->st.state = pending;
    p->st.commands++;
    p->tSentMs  = Stm_GetTimeMs();
    Debug_Printf("[PORT %s] %s sent - %s\r\n", CYPD_DEVICES[devIdx].name, cmd, why);
    return TRUE;
}

void UsbPd_PortCtl_Init(UsbPd_PortCtlState_t initial)
{
    uint8 i;

    memset(s_pc, 0, sizeof(s_pc));
    s_initial = initial;
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        s_pc[i].st.state = initial;
    }
}

/* Not PD_CONTROL Port Disable (0x11): on CCG6SF it puts the controller in
 * Deep Sleep, and only a device reset brings Type-C back; PDPORT_ENABLE
 * cannot undo it and this board has no PD reset line. */
boolean UsbPd_PortCtl_Disable(uint8 devIdx, const char *why)
{
    return prv_Send(devIdx, HPI_REG_PDPORT_ENABLE, HPI_PDPORT_DISABLE_ALL,
                    USBPD_PORT_CTL_DISABLING, "PDPORT_ENABLE (0x002C=0x00)", why);
}

boolean UsbPd_PortCtl_Enable(uint8 devIdx, const char *why)
{
    return prv_Send(devIdx, HPI_REG_PDPORT_ENABLE, HPI_PDPORT_ENABLE_PORT0,
                    USBPD_PORT_CTL_ENABLING, "PDPORT_ENABLE (0x002C=0x01)", why);
}

boolean UsbPd_PortCtl_OnResponse(uint8 devIdx, uint8 queue, uint8 code)
{
    UsbPd_PortCtl_t *p;
    boolean disabling;
    uint32 took;

    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return FALSE;
    }
    p = &s_pc[devIdx];
    if (!prv_Busy(p))
    {
        return FALSE;
    }
    /* PDPORT_ENABLE is a device register: its response is on the device
     * queue for both directions. */
    disabling = (boolean)(p->st.state == USBPD_PORT_CTL_DISABLING);
    if (queue != CYPD_PORT_DEVICE)
    {
        return FALSE;
    }

    took = Stm_GetTimeMs() - p->tSentMs;
    p->st.lastMs = took;
    if (took > p->st.maxMs)
    {
        p->st.maxMs = took;
    }
    if (code == HPI_RESP_SUCCESS)
    {
        p->st.state = disabling ? USBPD_PORT_CTL_DISABLED : USBPD_PORT_CTL_ENABLED;
        Debug_Printf("[PORT %s] port %s (%u ms)\r\n", CYPD_DEVICES[devIdx].name,
                     disabling ? "disabled" : "enabled", (unsigned)took);
    }
    else
    {
        Debug_Printf("[PORT %s] %s refused: response 0x%02X (%s) after %u ms\r\n",
                     CYPD_DEVICES[devIdx].name,
                     disabling ? "port disable" : "port enable",
                     (unsigned)code, Cypd_EventName(code), (unsigned)took);
        prv_Fail(devIdx, 0x3Cu);
    }
    return TRUE;
}

void UsbPd_PortCtl_OnPdReset(uint8 devIdx)
{
    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return;
    }
    if (prv_Busy(&s_pc[devIdx]))
    {
        Debug_Printf("[PORT %s] PD reset with a %s open - command dropped\r\n",
                     CYPD_DEVICES[devIdx].name,
                     UsbPd_PortCtl_StateName(s_pc[devIdx].st.state));
    }
    Cypd_HpiAsyncAbandon(devIdx);
    s_pc[devIdx].st.state = s_initial;
    s_pc[devIdx].failed   = FALSE;
}

void UsbPd_PortCtl_Run(void)
{
    uint8 i;
    uint32 now = Stm_GetTimeMs();

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        UsbPd_PortCtl_t *p = &s_pc[i];
        if (prv_Busy(p) && ((now - p->tSentMs) >= USBPD_PORTCTL_RESP_MS))
        {
            Debug_Printf("[PORT %s] %s: no response in %u ms - state unknown "
                         "(no device reset sent)\r\n", CYPD_DEVICES[i].name,
                         (p->st.state == USBPD_PORT_CTL_DISABLING)
                             ? "port disable" : "port enable",
                         (unsigned)USBPD_PORTCTL_RESP_MS);
            Cypd_HpiAsyncAbandon(i);
            prv_Fail(i, 0x3Du);
        }
    }
}

boolean UsbPd_PortCtl_IsBusy(uint8 devIdx)
{
    return (boolean)((devIdx < CYPD_DEVICE_COUNT) && prv_Busy(&s_pc[devIdx]));
}

boolean UsbPd_PortCtl_AnyBusy(void)
{
    uint8 i;
    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (prv_Busy(&s_pc[i]))
        {
            return TRUE;
        }
    }
    return FALSE;
}

UsbPd_PortCtlState_t UsbPd_PortCtl_GetState(uint8 devIdx)
{
    return (devIdx < CYPD_DEVICE_COUNT) ? s_pc[devIdx].st.state
                                        : USBPD_PORT_CTL_UNKNOWN;
}

void UsbPd_PortCtl_GetStatus(uint8 devIdx, UsbPd_PortCtlStatus_t *out)
{
    if ((devIdx < CYPD_DEVICE_COUNT) && (out != NULL_PTR))
    {
        *out = s_pc[devIdx].st;
    }
}

#else /* USBPD_FEATURE_ENABLE == 0 */

void UsbPd_PortCtl_Init(UsbPd_PortCtlState_t initial) { (void)initial; }
boolean UsbPd_PortCtl_Disable(uint8 devIdx, const char *why) { (void)devIdx; (void)why; return FALSE; }
boolean UsbPd_PortCtl_Enable(uint8 devIdx, const char *why) { (void)devIdx; (void)why; return FALSE; }
boolean UsbPd_PortCtl_OnResponse(uint8 devIdx, uint8 queue, uint8 code) { (void)devIdx; (void)queue; (void)code; return FALSE; }
void UsbPd_PortCtl_OnPdReset(uint8 devIdx) { (void)devIdx; }
void UsbPd_PortCtl_Run(void) { }
boolean UsbPd_PortCtl_IsBusy(uint8 devIdx) { (void)devIdx; return FALSE; }
boolean UsbPd_PortCtl_AnyBusy(void) { return FALSE; }
UsbPd_PortCtlState_t UsbPd_PortCtl_GetState(uint8 devIdx) { (void)devIdx; return USBPD_PORT_CTL_UNKNOWN; }
const char *UsbPd_PortCtl_StateName(UsbPd_PortCtlState_t s) { (void)s; return "?"; }
void UsbPd_PortCtl_GetStatus(uint8 devIdx, UsbPd_PortCtlStatus_t *out) { (void)devIdx; (void)out; }

#endif /* USBPD_FEATURE_ENABLE */
