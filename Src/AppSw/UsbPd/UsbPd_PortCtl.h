/**
 * @file    UsbPd_PortCtl.h
 * @brief   Asynchronous PD port disable / enable (one command per controller).
 *
 * Port off / on is PDPORT_ENABLE (0x002C) = 0x00 / 0x01. Turning a port off
 * can take about 1 s while VBUS is present (HPI spec 4.2.3.15), far longer
 * than the 20 ms response wait of Cypd_HpiWrite. This module sends the
 * write without waiting, completes the command when the PD's response arrives
 * through the normal interrupt service, and gives up after
 * USBPD_PORTCTL_RESP_MS. It never resets the PD while a command is open.
 *
 * Users: the S0 port policy in UsbPd_Manager and the terminal-failure port
 * bounce in UsbPd_Handoff. Runs on CPU3 only.
 */

#ifndef USBPD_PORTCTL_H
#define USBPD_PORTCTL_H

#include "Ifx_Types.h"

typedef enum
{
    USBPD_PORT_CTL_UNKNOWN = 0,     /* not commanded, or last command failed */
    USBPD_PORT_CTL_ENABLED,
    USBPD_PORT_CTL_DISABLING,       /* port disable sent, awaiting response  */
    USBPD_PORT_CTL_DISABLED,
    USBPD_PORT_CTL_ENABLING,        /* PDPORT_ENABLE sent, awaiting response */
} UsbPd_PortCtlState_t;

typedef struct
{
    UsbPd_PortCtlState_t state;
    uint32  commands;       /* port disable / enable sent                 */
    uint32  failures;       /* error response, I2C failure or no response  */
    uint32  lastMs;         /* send-to-response time of the last command   */
    uint32  maxMs;
} UsbPd_PortCtlStatus_t;

/** @brief Set every controller to @p initial (ENABLED when the PD firmware
 *         enables its port by itself and no port policy is built in). */
void UsbPd_PortCtl_Init(UsbPd_PortCtlState_t initial);

/** @brief Send port disable. FALSE if a command is open, the retry back-off
 *         after a failure is running, or the write failed. */
boolean UsbPd_PortCtl_Disable(uint8 devIdx, const char *why);

/** @brief Send PDPORT_ENABLE (port 0 mask). Same rules as Disable. */
boolean UsbPd_PortCtl_Enable(uint8 devIdx, const char *why);

/**
 * @brief Offer a PD command response (isEvent = FALSE) read by the interrupt
 *        service. @p queue is the Cypd_Event_t port field (0 = port queue,
 *        CYPD_PORT_DEVICE = device queue).
 * @return TRUE if it completed the open command (consumed).
 */
boolean UsbPd_PortCtl_OnResponse(uint8 devIdx, uint8 queue, uint8 code);

/** @brief The controller rebooted: drop any open command, state back to the
 *         Init value. */
void UsbPd_PortCtl_OnPdReset(uint8 devIdx);

/** @brief Response timeouts. Call from every CPU3 pass that services the PD. */
void UsbPd_PortCtl_Run(void);

boolean UsbPd_PortCtl_IsBusy(uint8 devIdx);
boolean UsbPd_PortCtl_AnyBusy(void);
UsbPd_PortCtlState_t UsbPd_PortCtl_GetState(uint8 devIdx);
const char *UsbPd_PortCtl_StateName(UsbPd_PortCtlState_t s);
void UsbPd_PortCtl_GetStatus(uint8 devIdx, UsbPd_PortCtlStatus_t *out);

#endif /* USBPD_PORTCTL_H */
