/**
 * @file    Cpu3_Main.c
 * @brief   CPU3 — USB-PD core
 *
 * Owns: UsbPd_Hpd, UsbPd_ApuProxy, UsbPd_Manager. CPU3 is the sole
 * I2C0 master to the carrier CYPD controllers. The I2C0 sideband slave
 * at 0x54 is not armed at boot, because 0x54 is the APU's own USB-PD
 * target address. It stays available as an on-demand emulator via the
 * 'i2cslave' CLI command.
 * Reads: g_ipcShared.pmc.pmState (published by CPU1) to gate HPI polling.
 * Does not touch I2C1 (APML, CPU1, master only).
 *
 * Loop is 50 ms. USB-PD is not a 5 ms safety task.
 */

#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxScuWdt.h"
#include "Ipc.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "PowerManager.h"
#include "UsbPd_Manager.h"
#include "UsbPd_Hpd.h"
#include "UsbPd_ApuProxy.h"
#include "UsbPd_Cfg.h"
#include "I2c_Slave.h"
#include "Eru_FaultIsr.h"

/* Phase 2: adaptive loop cadence. Idle at 50 ms, drop to 5 ms while a
 * transaction is open, and wake within one 1 ms tick when the ERU flags a
 * PD INTR#/APU edge. */
#ifndef USBPD_IDLE_PERIOD_MS
#define USBPD_IDLE_PERIOD_MS    50u
#endif
#ifndef USBPD_BUSY_PERIOD_MS
#define USBPD_BUSY_PERIOD_MS     5u
#endif
#ifndef USBPD_WAKE_TICK_MS
#define USBPD_WAKE_TICK_MS       1u
#endif

void core3_main(void)
{
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    IfxCpu_enableInterrupts();

    Ipc_WaitReleasedBarrier();

#if !defined(TARGET_EVAL_BOARD) && (USBPD_FEATURE_ENABLE == 1u)
    Debug_Print("[CPU3] Init: UsbPd...\r\n");
    UsbPd_Hpd_Init();
    UsbPd_ApuProxy_Init();
    /* Do NOT arm the I2C0 slave at 0x54. The AURIX is the only I2C master
     * on this bus; 0x54/0x58/0x5C are the APU's own USB-PD I2C target
     * addresses (APU Programming Guide, Table 2). A slave ACKing 0x54 on
     * the shared bus would collide with the APU. The 0x54 emulator remains
     * available on demand via the 'i2cslave' CLI command. */
    UsbPdManager_Init();
    /* Phase 2: install the PD INTR#/APU ERU vector on CPU3 and enable its
     * service request. Done after the manager registered its callback so the
     * first edge has a handler. */
    Eru_PdAlertIsr_Attach();
    Debug_Print("[CPU3] Init: UsbPd OK (ERU interrupt armed)\r\n");
#else
    Debug_Print("[CPU3] UsbPd skipped\r\n");
#endif

    Debug_Print("[CPU3] Ready\r\n");
    g_ipcShared.cpu3Ready = TRUE;
    __dsync();

#if !defined(TARGET_EVAL_BOARD) && (USBPD_FEATURE_ENABLE == 1u)
    boolean wasOn = FALSE;
#endif

    for (;;)
    {
#if !defined(TARGET_EVAL_BOARD) && (USBPD_FEATURE_ENABLE == 1u)
        UsbPd_Hpd_Run();
        /* ON is CPU1's sequencer state, published into LMU before APML.
         * Do not call PowerManager_GetState() — that static lives with CPU1. */
        if (g_ipcShared.pmc.pmState == (uint32)PM_STATE_ON)
        {
            if (!wasOn)
            {
                UsbPdManager_OnS0Entry();
            }
            UsbPdManager_Run();
            wasOn = TRUE;
        }
        else
        {
            if (wasOn)
            {
                UsbPdManager_OnS0Exit();
            }
            UsbPdManager_RunOffS0();
            wasOn = FALSE;
        }

        /* Adaptive wait: 50 ms when idle, 5 ms while a transaction is open,
         * but break out at once (within one 1 ms tick) when the ERU has
         * flagged a PD INTR#/APU edge, so servicing latency is sub-loop. */
        {
            uint32 period = UsbPdManager_IsBusy() ? USBPD_BUSY_PERIOD_MS
                                                  : USBPD_IDLE_PERIOD_MS;
            uint32 waited = 0u;
            while (waited < period)
            {
                if (UsbPdManager_IntrPending())
                {
                    break;
                }
                Stm_DelayMs(USBPD_WAKE_TICK_MS);
                waited += USBPD_WAKE_TICK_MS;
            }
        }
#else
        Stm_DelayMs(USBPD_IDLE_PERIOD_MS);
#endif
    }
}
