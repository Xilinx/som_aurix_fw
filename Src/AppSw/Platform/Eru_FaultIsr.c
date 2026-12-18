/**
 * @file    Eru_FaultIsr.c
 * @brief   ERU edge-triggered fault interrupt configuration and ISR handlers.
 *
 * ERU channel mapping (from GP_AURIX_Subsystem_PinDefn.xlsx):
 *   Input Ch 2  P10.2  CARRIER_HOT   -> OGU0  -> SRC_SCUERU0  (falling edge)
 *   Input Ch 3  P10.3  THERMTRIP#    -> OGU1  -> SRC_SCUERU1  (falling edge)
 *   Input Ch 7  P20.9  WD_STROBE#    -> OGU2  -> SRC_SCUERU2  (rising edge)
 *
 * iLLD: IfxScuEru.h (Scu/Std), IfxSrc.h (Src/Std)
 *
 * NOTE: If IfxScuEru_ExternalInputSelection values don't match your iLLD,
 *       grep IfxScuEru_PinMap.h or IfxScuEru.h for the P10.2/P10.3/P20.9
 *       input selection enum values.
 */

#include "Eru_FaultIsr.h"
#include "IfxScuEru.h"
#include "IfxSrc.h"
#include "IfxCpu_Irq.h"
#include "Uart_Debug.h"

/* ---- Callback table ----------------------------------------------------- */

static Eru_Callback_t s_callbacks[ERU_CB_COUNT] = {
    NULL_PTR,   /* ERU_CB_THERMTRIP */
    NULL_PTR,   /* ERU_CB_CARRIER_HOT */
    NULL_PTR,   /* ERU_CB_WD_STROBE */
    NULL_PTR    /* ERU_CB_PD_ALERT */
};

/* ---- ISR Handlers -------------------------------------------------------
 * IFX_INTERRUPT(name, coreId, priority)
 * THERMTRIP runs on CPU1 (PowerManager). CARRIER_HOT and WD_STROBE
 * run on CPU0 (host watchdog). Keep handlers short.
 * --------------------------------------------------------------------- */

IFX_INTERRUPT(eruCarrierHotISR, 0, ERU_PRIO_CARRIER_HOT)
{
    if (s_callbacks[ERU_CB_CARRIER_HOT] != NULL_PTR)
    {
        s_callbacks[ERU_CB_CARRIER_HOT]();
    }
}

IFX_INTERRUPT(eruThermtripISR, 1, ERU_PRIO_THERMTRIP)
{
    if (s_callbacks[ERU_CB_THERMTRIP] != NULL_PTR)
    {
        s_callbacks[ERU_CB_THERMTRIP]();
    }
}

IFX_INTERRUPT(eruWdStrobeISR, 0, ERU_PRIO_WD_STROBE)
{
    if (s_callbacks[ERU_CB_WD_STROBE] != NULL_PTR)
    {
        s_callbacks[ERU_CB_WD_STROBE]();
    }
}

/* USB-C PD INTR# / APU signals. Runs on CPU3 (the USB-PD core and sole
 * I2C0 master). The callback only sets a flag; CPU3 does all the I2C. */
IFX_INTERRUPT(eruPdAlertISR, 3, ERU_PRIO_PD_ALERT)
{
    if (s_callbacks[ERU_CB_PD_ALERT] != NULL_PTR)
    {
        s_callbacks[ERU_CB_PD_ALERT]();
    }
}

/* ---- Public API --------------------------------------------------------- */

void Eru_RegisterCallback(Eru_CallbackId_t id, Eru_Callback_t cb)
{
    if (id < ERU_CB_COUNT)
    {
        s_callbacks[id] = cb;
    }
}

void Eru_ThermtripIsr_Attach(void)
{
    IfxCpu_Irq_installInterruptHandler(&eruThermtripISR, ERU_PRIO_THERMTRIP);
}

void Eru_PdAlertIsr_Attach(void)
{
    /* Install the vector on the calling core (CPU3), then enable the SRC.
     * Eru_FaultIsr_Init() already configured the channels and OGU3 but left
     * SCUERU3 disabled, so no edge can trap before this handler exists. */
    IfxCpu_Irq_installInterruptHandler(&eruPdAlertISR, ERU_PRIO_PD_ALERT);
    IfxSrc_enable(&MODULE_SRC.SCU.SCUERU[3]);
}

void Eru_FaultIsr_Init(void)
{
    volatile Ifx_SRC_SRCR *src;

    Debug_Print("[ERU] Init: configuring fault interrupts...\r\n");

    /* ==================================================================
     * CARRIER_HOT — ERU Input Channel 2, P10.2, falling edge -> OGU0
     * ================================================================== */

    /* Select which physical pin drives input channel 2.
     * ExternalInputSelection_0 is typically the default for the primary
     * pin.  If P10.2 isn't selection 0 for channel 2 on TC387, check:
     *   grep "InputChannel_2" $(ILLD_ROOT)/Scu/Std/IfxScuEru.h
     * or use IfxScuEru_initReqPin() with the pin map object. */
    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_2,
                                  IfxScuEru_ExternalInputSelection_0);

    IfxScuEru_enableFallingEdgeDetection(IfxScuEru_InputChannel_2);
    IfxScuEru_disableRisingEdgeDetection(IfxScuEru_InputChannel_2);
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_2);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_2,
                             IfxScuEru_OutputChannel_0);
    IfxScuEru_setInterruptGatingPattern(IfxScuEru_OutputChannel_0,
                                        IfxScuEru_InterruptGatingPattern_alwaysActive);

    /* Enable SRN for OGU0 */
    src = &MODULE_SRC.SCU.SCUERU[0];
    IfxSrc_init(src, IfxSrc_Tos_cpu0, ERU_PRIO_CARRIER_HOT);
    IfxSrc_enable(src);

    /* Install ISR */
    IfxCpu_Irq_installInterruptHandler(&eruCarrierHotISR, ERU_PRIO_CARRIER_HOT);

    Debug_Print("[ERU] CARRIER_HOT (P10.2): falling edge -> OGU0\r\n");

    /* ==================================================================
     * THERMTRIP# — ERU Input Channel 3, P10.3, falling edge -> OGU1
     * ================================================================== */

    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_3,
                                  IfxScuEru_ExternalInputSelection_0);

//  IfxScuEru_enableFallingEdgeDetection(IfxScuEru_InputChannel_3);
//  IfxScuEru_disableRisingEdgeDetection(IfxScuEru_InputChannel_3);
    IfxScuEru_disableFallingEdgeDetection(IfxScuEru_InputChannel_3);    //;THERMTRIL
    IfxScuEru_enableRisingEdgeDetection(IfxScuEru_InputChannel_3);      //;THERMTRIL
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_3);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_3,
                             IfxScuEru_OutputChannel_1);
    IfxScuEru_setInterruptGatingPattern(IfxScuEru_OutputChannel_1,
                                        IfxScuEru_InterruptGatingPattern_alwaysActive);

    src = &MODULE_SRC.SCU.SCUERU[1];
    IfxSrc_init(src, IfxSrc_Tos_cpu1, ERU_PRIO_THERMTRIP);
    IfxSrc_enable(src);
    /* Handler is installed by Eru_ThermtripIsr_Attach() on CPU1. */

//  Debug_Print("[ERU] THERMTRIP# (P10.3): falling edge -> OGU1\r\n");
    Debug_Print("[ERU] THERMTRIP# (P10.3): Rising edge -> OGU1\r\n");

    /* ==================================================================
     * WD_STROBE# — ERU Input Channel 7, P20.9, rising edge -> OGU2
     *
     * Rising edge: the host asserts a strobe pulse to prevent the
     * watchdog from timing out.  The ISR resets the WDT counter.
     * ================================================================== */

    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_7,
                                  IfxScuEru_ExternalInputSelection_0);

    IfxScuEru_disableFallingEdgeDetection(IfxScuEru_InputChannel_7);
    IfxScuEru_enableRisingEdgeDetection(IfxScuEru_InputChannel_7);
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_7);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_7,
                             IfxScuEru_OutputChannel_2);
    IfxScuEru_setInterruptGatingPattern(IfxScuEru_OutputChannel_2,
                                        IfxScuEru_InterruptGatingPattern_alwaysActive);

    src = &MODULE_SRC.SCU.SCUERU[2];
    IfxSrc_init(src, IfxSrc_Tos_cpu0, ERU_PRIO_WD_STROBE);
    IfxSrc_enable(src);

    IfxCpu_Irq_installInterruptHandler(&eruWdStrobeISR, ERU_PRIO_WD_STROBE);

    Debug_Print("[ERU] WD_STROBE# (P20.9): rising edge -> OGU2\r\n");

    /* ==================================================================
     * USB-C PD / APU signals -> OGU3 -> SCUERU3 -> CPU3
     *
     *   ERU ch0  REQ0C  P10.7  PD ALERT#        falling edge (wired-OR, active low)
     *   ERU ch1  REQ1C  P10.8  APU USBC_PD_INT  rising edge  (active high)
     *   ERU ch4  REQ4D  P15.5  APU_RESET_IN_L   both edges   (APU-ready tracking)
     *
     * These pins are on input C/C/D of their channels, not input A (A is
     * P15.4 / P14.3 / P33.7), so the selection comes from the pin map.
     *
     * Only one OGU is spare: OGU0/1/2 serve CARRIER_HOT, THERMTRIP# and
     * WD_STROBE#. The three low-rate USB-C inputs are therefore OR-combined
     * onto OGU3, and the CPU3 USB-PD task reads the pin levels to tell them
     * apart. The ISR only sets a flag; all I2C stays on CPU3.
     *
     * SCUERU3 is initialised here for CPU3 but left disabled; CPU3 enables it
     * from Eru_PdAlertIsr_Attach() once its handler is installed.
     * ================================================================== */
    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_0,
                                  (IfxScuEru_ExternalInputSelection)IfxScu_REQ0C_P10_7_IN.select);
    IfxScuEru_enableFallingEdgeDetection(IfxScuEru_InputChannel_0);
    IfxScuEru_disableRisingEdgeDetection(IfxScuEru_InputChannel_0);
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_0);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_0,
                             IfxScuEru_OutputChannel_3);

    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_1,
                                  (IfxScuEru_ExternalInputSelection)IfxScu_REQ1C_P10_8_IN.select);
    IfxScuEru_enableRisingEdgeDetection(IfxScuEru_InputChannel_1);
    IfxScuEru_disableFallingEdgeDetection(IfxScuEru_InputChannel_1);
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_1);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_1,
                             IfxScuEru_OutputChannel_3);

    IfxScuEru_selectExternalInput(IfxScuEru_InputChannel_4,
                                  (IfxScuEru_ExternalInputSelection)IfxScu_REQ4D_P15_5_IN.select);
    IfxScuEru_enableRisingEdgeDetection(IfxScuEru_InputChannel_4);
    IfxScuEru_enableFallingEdgeDetection(IfxScuEru_InputChannel_4);
    IfxScuEru_enableTriggerPulse(IfxScuEru_InputChannel_4);
    IfxScuEru_connectTrigger(IfxScuEru_InputChannel_4,
                             IfxScuEru_OutputChannel_3);

    IfxScuEru_setInterruptGatingPattern(IfxScuEru_OutputChannel_3,
                                        IfxScuEru_InterruptGatingPattern_alwaysActive);

    src = &MODULE_SRC.SCU.SCUERU[3];
    IfxSrc_init(src, IfxSrc_Tos_cpu3, ERU_PRIO_PD_ALERT);
    /* SRC enabled later by Eru_PdAlertIsr_Attach() on CPU3. */

    Debug_Print("[ERU] USB-C PD/APU (P10.7/P10.8/P15.5) -> OGU3 -> CPU3\r\n");

    Debug_Print("[ERU] Init complete.\r\n");
}