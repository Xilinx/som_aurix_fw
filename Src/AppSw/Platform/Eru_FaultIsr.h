/**
 * @file    Eru_FaultIsr.h
 * @brief   ERU-based edge-triggered fault interrupts for safety-critical pins.
 *
 * Configures the SCU ERU to generate interrupts on:
 *   ERUIN2  P10.2  CARRIER_HOT    — falling edge (active low)
 *   ERUIN3  P10.3  THERMTRIP#     — falling edge (active low)
 *   ERUIN7  P20.9  WD_STROBE#     — rising edge  (host heartbeat)
 *
 * Each ISR invokes a registered callback.  PowerManager and SysMonitor
 * register their handlers during init via Eru_RegisterCallback().
 *
 * iLLD headers: IfxScuEru.h, IfxSrc.h
 */

#ifndef ERU_FAULTISR_H
#define ERU_FAULTISR_H

#include "Ifx_Types.h"

/* ISR priority assignments — keep unique across the project.
 * Update Ifx_IntPrioDef.h if the project uses a centralised table. */
#define ERU_PRIO_THERMTRIP      20u
#define ERU_PRIO_CARRIER_HOT    21u
#define ERU_PRIO_WD_STROBE      22u
#define ERU_PRIO_PD_ALERT       23u

/* Callback identifiers */
typedef enum
{
    ERU_CB_THERMTRIP    = 0u,
    ERU_CB_CARRIER_HOT  = 1u,
    ERU_CB_WD_STROBE    = 2u,
    ERU_CB_PD_ALERT     = 3u,   /* USB-C PD INTR# / APU signals (CPU3) */
    ERU_CB_COUNT        = 4u
} Eru_CallbackId_t;

/* Callback function type — called from ISR context, keep short. */
typedef void (*Eru_Callback_t)(void);

/**
 * @brief  Initialise the ERU channels and enable interrupts.
 *
 * Must be called after Port_Init() so pins are already configured
 * as inputs.  Does NOT register callbacks — call Eru_RegisterCallback()
 * before enabling interrupts if you need a handler from the first edge.
 */
void Eru_FaultIsr_Init(void);

/**
 * @brief Install the THERMTRIP vector on the calling core.
 *        Call from CPU1 before Eru_FaultIsr_Init() enables the SRC.
 */
void Eru_ThermtripIsr_Attach(void);

/**
 * @brief Install the USB-C PD/APU ERU vector on CPU3 and enable its SRC.
 *        Call from CPU3 after Eru_FaultIsr_Init() has configured the
 *        channels. The SRC is enabled here (not in Eru_FaultIsr_Init) so an
 *        early edge cannot trap before CPU3 has a handler.
 */
void Eru_PdAlertIsr_Attach(void);

/**
 * @brief  Register a callback for a specific ERU event.
 * @param  id   Which event (THERMTRIP, CARRIER_HOT, WD_STROBE)
 * @param  cb   Function pointer, or NULL_PTR to clear
 */
void Eru_RegisterCallback(Eru_CallbackId_t id, Eru_Callback_t cb);

#endif /* ERU_FAULTISR_H */