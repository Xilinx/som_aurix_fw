/**
 * @file    UsbPd_Hpd.h
 * @brief   Virtual HPD for DisplayPort Alt Mode (Phase 6: gated HPD)
 *
 * The DP sink reports HPD to the PD controller over CC (Attention VDM). The
 * PD passes it to the EC as the AMD events 0xE1 (Low -> High), 0xE2
 * (High -> Low) and 0xE3 (High + IRQ). The EC drives the APU's HPD input:
 * DP2_HPD (P13.0) for port 0 and DP3_HPD (P13.3) for port 1.
 *
 * The PD's events set the DESIRED level. The pin follows it only when all
 * gates are open:
 *   - crossbar gate : the last APU command on this port completed in a DP
 *                     mode (DP 4-lane or USB3 + DP 2-lane) and no newer
 *                     command has been written since (Guide 57239 5.1.3.6.1);
 *   - SoC gate      : the system is in S0 and the APU is out of reset (P15.5).
 * Raising is deferred until the gates open; the desired level is kept.
 * Lowering is never deferred: 0xE2, detach, PD reset, any new APU write, an
 * APU reset or S0 exit drive the pin low at once.
 *
 * Each 0xE3 is one IRQ_HPD (1 ms low pulse), delivered one at a time while
 * the pin is high (no coalescing). An IRQ that arrives while the pin is low
 * is absorbed: the next rising edge makes the APU re-read the sink anyway.
 */

#ifndef USBPD_HPD_H
#define USBPD_HPD_H

#include "Ifx_Types.h"

/* ================================================================== */
/*  HPD event types                                                   */
/* ================================================================== */

typedef enum
{
    HPD_EVENT_NONE      = 0u,
    HPD_EVENT_HIGH      = 1u,   /* 0xE1: sink HPD went high                  */
    HPD_EVENT_LOW       = 2u,   /* 0xE2 / detach / PD reset: HPD low         */
    HPD_EVENT_IRQ       = 3u,   /* 0xE3: HPD high + one IRQ_HPD pulse        */
} UsbPd_HpdEvent_t;

/* ================================================================== */
/*  Per-port status (diagnostics)                                     */
/* ================================================================== */

typedef struct
{
    boolean           pdLevel;          /**< desired level from the PD events    */
    boolean           pinLevel;         /**< level driven on the HPD pin now     */
    boolean           crossbarDp;       /**< crossbar gate open                  */
    boolean           socOn;            /**< SoC gate open (S0, P15.5 high)      */
    uint8             irqQueued;        /**< IRQ pulses waiting to be sent       */
    UsbPd_HpdEvent_t  lastEvent;        /**< most recent PD event                */
    uint32            lastEventMs;      /**< time of the most recent PD event    */
    uint32            raises;           /**< pin low -> high transitions         */
    uint32            lowers;           /**< pin high -> low transitions         */
    uint32            irqSent;          /**< IRQ pulses delivered                */
    uint32            irqAbsorbed;      /**< IRQs received while the pin was low */
    uint32            irqDropped;       /**< IRQs lost to a full queue           */
    uint32            deferredRaises;   /**< raises that had to wait for a gate  */
    uint32            lastRaiseDelayMs; /**< desired-high to pin-high, last time */
} UsbPd_HpdStatus_t;

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

/** @brief Drive both HPD pins low, clear the desired levels, close the gates. */
void UsbPd_Hpd_Init(void);

/** @brief Apply one HPD event from the PD (or LOW from detach / PD reset). */
void UsbPd_Hpd_ProcessEvent(uint8 portIdx, UsbPd_HpdEvent_t event);

/**
 * @brief Crossbar gate. TRUE once the APU confirmed a DP mode for this port
 *        (Command Complete); FALSE before any new APU write and whenever the
 *        APU mode becomes unknown.
 */
void UsbPd_Hpd_SetCrossbarDp(uint8 portIdx, boolean dpConfirmed);

/** @brief SoC gate for both ports: TRUE in S0 with the APU out of reset. */
void UsbPd_Hpd_SetSocOn(boolean on);

/** @brief Periodic service: delivers queued IRQ pulses (one per call). */
void UsbPd_Hpd_Run(void);

/** @brief TRUE while an IRQ pulse is waiting (keep the fast CPU3 cadence). */
boolean UsbPd_Hpd_IsBusy(void);

/** @brief Force both pins low and clear the desired levels (shutdown). */
void UsbPd_Hpd_DeassertAll(void);

/** @brief Level currently driven on the HPD pin. */
boolean UsbPd_Hpd_GetLevel(uint8 portIdx);

/** @brief Diagnostics snapshot (NULL-safe). */
void UsbPd_Hpd_GetStatus(uint8 portIdx, UsbPd_HpdStatus_t *out);

#endif /* USBPD_HPD_H */
