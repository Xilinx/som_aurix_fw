/**
 * @file    UsbPd_ApuIf.c
 * @brief   EC access to the APU USB-PD I2C targets (see UsbPd_ApuIf.h).
 */

#include "UsbPd_ApuIf.h"
#include "UsbPd_Cfg.h"
#include "Platform_PinCfg.h"
#include "AppPin.h"
#include "IfxPort.h"
#include "Uart_Debug.h"
#include <string.h>

#if (USBPD_FEATURE_ENABLE == 1u)

/* The APU USB-PD targets share I2C0 with the CYPD controllers. */
#define APU_I2C_BUS     0u

static UsbPd_ApuIfStats_t s_st[CYPD_DEVICE_COUNT];
static uint8              s_crossbarForce = APU_CROSSBAR_AUTO;

uint8 UsbPd_ApuIf_Addr(uint8 devIdx)
{
    const UsbPd_SysCfg_t *cfg = UsbPd_Cfg_GetSysCfg();
    return (devIdx == 0u) ? cfg->apuSlvAddr0 : cfg->apuSlvAddr1;
}

I2c_Status_t UsbPd_ApuIf_WriteType1(uint8 devIdx, const uint8 *payload5)
{
    I2c_Status_t st;

    if ((devIdx >= CYPD_DEVICE_COUNT) || (payload5 == NULL_PTR))
    {
        return I2C_ERR_BUS_BUSY;
    }
    st = I2cMaster_Write(UsbPd_ApuIf_Addr(devIdx), payload5, APU_TYPE1_LEN);
    s_st[devIdx].writes++;
    if (st != I2C_OK)
    {
        s_st[devIdx].writeErrors++;
    }
    return st;
}

static I2c_Status_t prv_Read(uint8 devIdx, uint8 cmd, uint8 *p, uint16 len)
{
    I2c_Status_t st = I2cMaster_ReadCmd8_Bus(APU_I2C_BUS,
                                             UsbPd_ApuIf_Addr(devIdx),
                                             cmd, p, len);
    s_st[devIdx].reads++;
    if (st != I2C_OK)
    {
        s_st[devIdx].readErrors++;
    }
    return st;
}

I2c_Status_t UsbPd_ApuIf_ReadIntStatus(uint8 devIdx, uint8 *pStatus)
{
    I2c_Status_t st;

    if ((devIdx >= CYPD_DEVICE_COUNT) || (pStatus == NULL_PTR))
    {
        return I2C_ERR_BUS_BUSY;
    }
    st = prv_Read(devIdx, APU_CMD_TYPE5, pStatus, 1u);
    if (st == I2C_OK)
    {
        s_st[devIdx].lastIntStatus = *pStatus;
    }
    return st;
}

I2c_Status_t UsbPd_ApuIf_ReadPortStatus(uint8 devIdx, uint8 *p3)
{
    I2c_Status_t st;

    if ((devIdx >= CYPD_DEVICE_COUNT) || (p3 == NULL_PTR))
    {
        return I2C_ERR_BUS_BUSY;
    }
    st = prv_Read(devIdx, APU_CMD_TYPE3, p3, APU_TYPE3_LEN);
    if (st == I2C_OK)
    {
        memcpy(s_st[devIdx].lastT3, p3, APU_TYPE3_LEN);
        /* The crossbar mirror is NOT updated here. Per guide 57239 5.1.3.1 it
         * may only move from an interrupt-driven read (prv_UpdateMirror),
         * so an out-of-protocol or transient Type-3 read never moves the
         * write gate. */
        if ((p3[0] & APU_T3_ERROR) != 0u)
        {
            s_st[devIdx].errorFlags++;
        }
    }
    return st;
}

uint8 UsbPd_ApuIf_CmdStatus(const uint8 *t3, uint8 index)
{
    uint8 b = (index == 1u) ? t3[2] : t3[1];
    return (uint8)((b >> 6) & 0x03u);
}

/* Update the Crossbar-Ready mirror from an interrupt-driven Type-3 read, and
 * only while the command status for the serviced Index is not "in progress"
 * (guide 57239 5.1.3.1 / 5.1.3.9). This is the one and only place the write
 * gate is allowed to change in AUTO mode. */
static void prv_UpdateMirror(uint8 devIdx, uint8 index, const uint8 *t3)
{
    if (UsbPd_ApuIf_CmdStatus(t3, index) != APU_CMD_ST_IN_PROGRESS)
    {
        s_st[devIdx].crossbarMirror =
            (boolean)((t3[0] & APU_T3_CROSSBAR_READY) != 0u);
    }
}

I2c_Status_t UsbPd_ApuIf_Service(uint8 devIdx, uint8 index,
                                 UsbPd_ApuStatus_t *out)
{
    I2c_Status_t st;
    uint8 st5 = 0u;

    if ((devIdx >= CYPD_DEVICE_COUNT) || (out == NULL_PTR))
    {
        return I2C_ERR_BUS_BUSY;
    }
    memset(out, 0, sizeof(*out));
    out->cmdStatus = APU_CMD_ST_IN_PROGRESS;

    st = UsbPd_ApuIf_ReadIntStatus(devIdx, &st5);
    if (st != I2C_OK)
    {
        return st;
    }
    out->intStatus     = st5;
    out->crossbarReady = s_st[devIdx].crossbarMirror;

    /* Read Type-3 only for a pending port-status source: b0 crossbar change,
     * b1 command complete, b2 transfer error. Type-5 b7 (PHY_Crossbar_Status)
     * is a real-time level, not an interrupt source, so it must never trigger
     * a read (guide 57239 5.1.2 / 5.1.3.1). */
    if ((st5 & APU_INT_PORT_STATUS_MASK) != 0u)
    {
        st = UsbPd_ApuIf_ReadPortStatus(devIdx, out->t3);
        if (st != I2C_OK)
        {
            return st;
        }
        out->haveT3        = TRUE;
        out->cmdStatus     = UsbPd_ApuIf_CmdStatus(out->t3, index);
        out->error         = (boolean)((out->t3[0] & APU_T3_ERROR) != 0u);
        prv_UpdateMirror(devIdx, index, out->t3);
        out->crossbarReady = s_st[devIdx].crossbarMirror;
    }

    /* The mailbox is not used by this design, but its interrupt only drops
     * after a Type-4 read, so read and log it to keep USBC_PD_INT usable. */
    if ((st5 & APU_INT_MAILBOX) != 0u)
    {
        uint8 mb[APU_TYPE4_LEN];
        if (prv_Read(devIdx, APU_CMD_TYPE4, mb, APU_TYPE4_LEN) == I2C_OK)
        {
            s_st[devIdx].mailboxReads++;
            Debug_Printf("[APU 0x%02X] mailbox %02X %02X %02X %02X (ignored)\r\n",
                         (unsigned)UsbPd_ApuIf_Addr(devIdx),
                         mb[0], mb[1], mb[2], mb[3]);
        }
    }
    return I2C_OK;
}

boolean UsbPd_ApuIf_IntAsserted(void)
{
    return (boolean)IfxPort_getPinState(AppPin_GetPort(PIN_USBC_PD_INT.portIdx),
                                        PIN_USBC_PD_INT.pinIdx);
}

boolean UsbPd_ApuIf_IsCrossbarReady(uint8 devIdx)
{
    UsbPd_ApuStatus_t s;

    if (s_crossbarForce != APU_CROSSBAR_AUTO)
    {
        return (boolean)(s_crossbarForce != 0u);
    }
    if (devIdx >= CYPD_DEVICE_COUNT)
    {
        return FALSE;
    }
    /* No unconditional Type-3 read. Service() reads Type-5 (allowed at any
     * time, guide Table 18) and reads Type-3 only if a port-status source is
     * pending, refreshing the mirror from that read. The gate is the mirror
     * (Type-3 b6), so out-of-protocol reads can no longer close it. */
    (void)UsbPd_ApuIf_Service(devIdx, 0u, &s);
    return s_st[devIdx].crossbarMirror;
}

void UsbPd_ApuIf_ClearCrossbarMirror(uint8 devIdx)
{
    if (devIdx < CYPD_DEVICE_COUNT)
    {
        s_st[devIdx].crossbarMirror = FALSE;
    }
}

boolean UsbPd_ApuIf_GetCrossbarMirror(uint8 devIdx)
{
    if (s_crossbarForce != APU_CROSSBAR_AUTO)
    {
        return (boolean)(s_crossbarForce != 0u);
    }
    return (devIdx < CYPD_DEVICE_COUNT) ? s_st[devIdx].crossbarMirror : FALSE;
}

void UsbPd_ApuIf_SetCrossbarForce(uint8 value)
{
    s_crossbarForce = (value == APU_CROSSBAR_AUTO) ? APU_CROSSBAR_AUTO
                                                   : (uint8)(value != 0u);
}

uint8 UsbPd_ApuIf_GetCrossbarForce(void)
{
    return s_crossbarForce;
}

void UsbPd_ApuIf_GetStats(uint8 devIdx, UsbPd_ApuIfStats_t *out)
{
    if ((devIdx < CYPD_DEVICE_COUNT) && (out != NULL_PTR))
    {
        *out = s_st[devIdx];
    }
}

#else /* USBPD_FEATURE_ENABLE == 0 */

uint8 UsbPd_ApuIf_Addr(uint8 devIdx) { (void)devIdx; return 0u; }
I2c_Status_t UsbPd_ApuIf_WriteType1(uint8 devIdx, const uint8 *payload5)
{ (void)devIdx; (void)payload5; return I2C_ERR_BUS_BUSY; }
I2c_Status_t UsbPd_ApuIf_ReadIntStatus(uint8 devIdx, uint8 *pStatus)
{ (void)devIdx; (void)pStatus; return I2C_ERR_BUS_BUSY; }
I2c_Status_t UsbPd_ApuIf_ReadPortStatus(uint8 devIdx, uint8 *p3)
{ (void)devIdx; (void)p3; return I2C_ERR_BUS_BUSY; }
I2c_Status_t UsbPd_ApuIf_Service(uint8 devIdx, uint8 index, UsbPd_ApuStatus_t *out)
{ (void)devIdx; (void)index; (void)out; return I2C_ERR_BUS_BUSY; }
uint8 UsbPd_ApuIf_CmdStatus(const uint8 *t3, uint8 index) { (void)t3; (void)index; return 0u; }
boolean UsbPd_ApuIf_IntAsserted(void) { return FALSE; }
boolean UsbPd_ApuIf_IsCrossbarReady(uint8 devIdx) { (void)devIdx; return FALSE; }
void UsbPd_ApuIf_ClearCrossbarMirror(uint8 devIdx) { (void)devIdx; }
boolean UsbPd_ApuIf_GetCrossbarMirror(uint8 devIdx) { (void)devIdx; return FALSE; }
void  UsbPd_ApuIf_SetCrossbarForce(uint8 value) { (void)value; }
uint8 UsbPd_ApuIf_GetCrossbarForce(void) { return APU_CROSSBAR_AUTO; }
void UsbPd_ApuIf_GetStats(uint8 devIdx, UsbPd_ApuIfStats_t *out) { (void)devIdx; (void)out; }

#endif
