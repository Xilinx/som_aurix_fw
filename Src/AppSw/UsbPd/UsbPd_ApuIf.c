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
        s_st[devIdx].lastIntStatus  = *pStatus;
        s_st[devIdx].crossbarMirror =
            (boolean)((*pStatus & APU_INT_CROSSBAR_STATUS) != 0u);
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
        s_st[devIdx].crossbarMirror =
            (boolean)((p3[0] & APU_T3_CROSSBAR_READY) != 0u);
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
    out->crossbarReady = (boolean)((st5 & APU_INT_CROSSBAR_STATUS) != 0u);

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
        out->crossbarReady = (boolean)((out->t3[0] & APU_T3_CROSSBAR_READY) != 0u);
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
    uint8 st5 = 0u;

    if (s_crossbarForce != APU_CROSSBAR_AUTO)
    {
        return (boolean)(s_crossbarForce != 0u);
    }
    if (UsbPd_ApuIf_ReadIntStatus(devIdx, &st5) != I2C_OK)
    {
        return FALSE;
    }
    return (boolean)((st5 & APU_INT_CROSSBAR_STATUS) != 0u);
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
boolean UsbPd_ApuIf_GetCrossbarMirror(uint8 devIdx) { (void)devIdx; return FALSE; }
void  UsbPd_ApuIf_SetCrossbarForce(uint8 value) { (void)value; }
uint8 UsbPd_ApuIf_GetCrossbarForce(void) { return APU_CROSSBAR_AUTO; }
void UsbPd_ApuIf_GetStats(uint8 devIdx, UsbPd_ApuIfStats_t *out) { (void)devIdx; (void)out; }

#endif
