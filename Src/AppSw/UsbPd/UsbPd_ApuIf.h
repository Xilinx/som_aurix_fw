/**
 * @file    UsbPd_ApuIf.h
 * @brief   EC (I2C controller) access to the APU USB-PD I2C targets.
 *
 * The AURIX is the only master on I2C0. Each APU USB-C port has its own
 * USB-PD I2C target (0x54 = USBC0 for PD0, 0x58 = USBC1 for PD1). This layer
 * implements the USB4-capable port transactions of the AMD USB Power Delivery
 * I2C Target Programming Guide (57239 Rev 1.00, Chapter 5):
 *
 *   Type-1 write : 5 bytes [Index, Port Control, Phase-1 info x3]
 *   Type-5 read  : cmd A2h -> 1 byte  interrupt status
 *                  b7 PHY_Crossbar_Status (real time, readable any time)
 *                  b3 MailBox_Int, b2 I2C_Transfer_Error_int,
 *                  b1 Command_Complete_Int, b0 PHY_Crossbar_State_Changes_Int
 *   Type-3 read  : cmd 80h -> 3 bytes, clears the port/status interrupt
 *                  byte0 b7:1 USB_PD_Status (b6 = Crossbar Ready), b0 Error
 *                  byte1 b7:6 Port0 status, b5:0 Port0 control echo
 *                  byte2 b7:6 Port1 status, b5:0 Port1 control echo
 *                  status 00 in progress, 01 complete, 10 timeout
 *   Type-4 read  : cmd A0h -> 4 bytes, clears the mailbox interrupt
 *
 * USBC_PD_INT (P10.8) is active high, shared by all targets, and stays high
 * until the read matching each pending source has been made.
 */

#ifndef USBPD_APUIF_H
#define USBPD_APUIF_H

#include "Ifx_Types.h"
#include "I2c_Master.h"

#define APU_TYPE1_LEN               5u
#define APU_TYPE3_LEN               3u
#define APU_TYPE4_LEN               4u

#define APU_CMD_TYPE3               0x80u
#define APU_CMD_TYPE4               0xA0u
#define APU_CMD_TYPE5               0xA2u

#define APU_INT_CROSSBAR_STATUS     (1u << 7)
#define APU_INT_MAILBOX             (1u << 3)
#define APU_INT_XFER_ERROR          (1u << 2)
#define APU_INT_CMD_COMPLETE        (1u << 1)
#define APU_INT_CROSSBAR_CHANGE     (1u << 0)
#define APU_INT_PORT_STATUS_MASK    0x07u   /* sources cleared by Type-3 */

#define APU_T3_CROSSBAR_READY       (1u << 6)   /* byte0 b6 (0x40), per AMD */
#define APU_T3_ERROR                (1u << 0)   /* byte0 */

#define APU_CMD_ST_IN_PROGRESS      0u
#define APU_CMD_ST_COMPLETE         1u
#define APU_CMD_ST_TIMEOUT          2u
#define APU_CMD_ST_RESERVED         3u

/* Type-1 byte1: Mode b2:0 (b3 must be 0), Orientation b4, Data_Reset b6,
 * Port_Role b7. */
#define APU_MODE_MASK               0x07u
#define APU_MODE_RSVD_BIT           0x08u
#define APU_MODE_SAFE               0u
#define APU_MODE_USB3               1u
#define APU_MODE_DP4                2u
#define APU_MODE_USB3_DP2           3u
#define APU_MODE_USB4_TBT3          4u
#define APU_MODE_MAX                APU_MODE_USB4_TBT3
#define APU_MODE_UNKNOWN            0xFFu

/* Type-1 byte2: USB4 b0 (bit 16), TBT3 b1 (bit 17). Both must be 0 unless
 * Mode is USB4/TBT3 (Guide 57239 Table 13). */
#define APU_T1_B2_USB4              0x01u
#define APU_T1_B2_TBT3              0x02u

#define APU_CROSSBAR_AUTO           0xFFu

/** Decoded result of one interrupt service on a target. */
typedef struct
{
    uint8   intStatus;              /* Type-5 byte                         */
    boolean haveT3;                 /* a Type-3 read was made              */
    uint8   t3[APU_TYPE3_LEN];
    uint8   cmdStatus;              /* for the requested Index (00..11)    */
    boolean error;                  /* Type-3 byte0 b0                     */
    boolean crossbarReady;          /* Type-3 byte0 b6 (the write gate)    */
} UsbPd_ApuStatus_t;

/** Per-target diagnostic counters. */
typedef struct
{
    uint32  writes;
    uint32  writeErrors;
    uint32  reads;
    uint32  readErrors;
    uint32  mailboxReads;
    uint32  errorFlags;
    uint8   lastIntStatus;
    uint8   lastT3[APU_TYPE3_LEN];
    boolean crossbarMirror;
} UsbPd_ApuIfStats_t;

/** @brief 7-bit APU target address for PD device @p devIdx (from USB-PD cfg). */
uint8 UsbPd_ApuIf_Addr(uint8 devIdx);

/** @brief Type-1 write of exactly 5 bytes to the target for @p devIdx. */
I2c_Status_t UsbPd_ApuIf_WriteType1(uint8 devIdx, const uint8 *payload5);

/** @brief Type-5 read (interrupt status). Never touches the crossbar mirror;
 *         Type-5 b7 is a real-time level, not an interrupt source. */
I2c_Status_t UsbPd_ApuIf_ReadIntStatus(uint8 devIdx, uint8 *pStatus);

/** @brief Type-3 read (USB PD and port status). Does NOT move the crossbar
 *         mirror: only an interrupt-driven read inside Service() may. */
I2c_Status_t UsbPd_ApuIf_ReadPortStatus(uint8 devIdx, uint8 *p3);

/**
 * @brief Service the target for @p devIdx: always a Type-5 read, then a Type-3
 *        read only if a port/status source (b0/b1/b2) is set, and a Type-4
 *        read if the mailbox source is set, so USBC_PD_INT can de-assert.
 *        The crossbar mirror is refreshed from the Type-3 read, and only when
 *        the command status for @p index is not "in progress" (guide 57239
 *        5.1.2 / 5.1.3.1).
 * @param index  Type-1 Index whose command status is decoded into @p out.
 */
I2c_Status_t UsbPd_ApuIf_Service(uint8 devIdx, uint8 index,
                                 UsbPd_ApuStatus_t *out);

/** @brief Command status field (00..11) for @p index from a Type-3 payload. */
uint8 UsbPd_ApuIf_CmdStatus(const uint8 *t3, uint8 index);

/** @brief USBC_PD_INT (P10.8) level: TRUE = an APU target has a pending source. */
boolean UsbPd_ApuIf_IntAsserted(void);

/**
 * @brief Crossbar-Ready for @p devIdx as used by the write gate: the forced
 *        value if one is set, else the mirror (Type-3 b6). In AUTO mode this
 *        services the target first (Type-5, plus Type-3 only on a pending
 *        source) so the mirror is current, but it never does an
 *        unconditional Type-3 read.
 */
boolean UsbPd_ApuIf_IsCrossbarReady(uint8 devIdx);

/** @brief Clear the Crossbar-Ready mirror for @p devIdx (no I2C). Call on APU
 *         reset so the gate stays closed until the APU re-announces readiness
 *         via an interrupt. */
void UsbPd_ApuIf_ClearCrossbarMirror(uint8 devIdx);

/** @brief Last mirrored Crossbar-Ready for @p devIdx (no I2C). */
boolean UsbPd_ApuIf_GetCrossbarMirror(uint8 devIdx);

/** @brief Force Crossbar-Ready to 0/1 for testing, or APU_CROSSBAR_AUTO. */
void  UsbPd_ApuIf_SetCrossbarForce(uint8 value);
uint8 UsbPd_ApuIf_GetCrossbarForce(void);

void UsbPd_ApuIf_GetStats(uint8 devIdx, UsbPd_ApuIfStats_t *out);

#endif /* USBPD_APUIF_H */
