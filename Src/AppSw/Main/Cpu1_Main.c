/**
 * @file    Cpu1_Main.c
 * @brief   CPU1 — Power Management Controller core
 *
 * Owns: PowerManager, SysMonitor, I2C1 APML, THERMTRIP callback.
 * USB-PD (I2C0 master + 0x54 sideband slave) lives on CPU3.
 * Host watchdog runs on CPU0. I2C1 is APML, master only.
 * Reads: g_ipcShared.cmd (commands from CPU0)
 *        g_ipcShared.fusa (voltage faults and TLF safe state from CPU0)
 * Writes: g_ipcShared.pmc (PM state, temp, PROCHOT)
 */

#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxScuWdt.h"
#include "Ipc.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "PowerManager.h"
#include "Eru_FaultIsr.h"
#include "Platform_Cfg.h"
#include "SysMonitor.h"

/* ================================================================== */
/*  IPC command processing                                            */
/* ================================================================== */

static uint32 s_lastAckedSeq = 0u;
static uint32 s_lastActedFaultSeq = 0u;
static uint32 s_lastPmicSsSeq = 0u;

static void prv_ProcessCommands(void)
{
    uint32 seq = g_ipcShared.cmd.seqNum;
    if (seq == s_lastAckedSeq)
        return;

    Ipc_Command_t cmd = g_ipcShared.cmd.command;

    switch (cmd)
    {
        case IPC_CMD_POWER_ON:      PowerManager_RequestPowerOn();    break;
        case IPC_CMD_POWER_OFF:     PowerManager_RequestPowerOff();   break;
        case IPC_CMD_FORCED_OFF:    PowerManager_RequestForcedOff();  break;
        case IPC_CMD_WARM_RESET:    PowerManager_RequestWarmReset();  break;
        case IPC_CMD_COLD_RESET:    PowerManager_RequestColdReset();  break;
        case IPC_CMD_CLEAR_FAULT:   PowerManager_ClearFault();        break;
        case IPC_CMD_UART_TO_SOC:   PowerManager_LatchUartToSoc();    break;
        default:                                                      break;
    }

    s_lastAckedSeq = seq;
    g_ipcShared.cmd.ackNum = seq;
    __dsync();
}

static void prv_PublishStatus(void)
{
    Ipc_UpdatePmcStatus(
        (uint32)PowerManager_GetState(),
        (uint32)PowerManager_GetResetCause(),
        (uint32)PowerManager_GetRetryCount(),
        0,
        0u
    );
#if !defined(TARGET_EVAL_BOARD)
    g_ipcShared.pmc.prochotActive = (uint32)SysMonitor_IsThrottling();
#endif
}

static void prv_CheckFusaFaults(void)
{
    uint32 seq = g_ipcShared.fusa.faultSeq;
    if (seq == s_lastActedFaultSeq)
        return;
    s_lastActedFaultSeq = seq;

    switch ((Ipc_FaultCode_t)g_ipcShared.fusa.faultCode)
    {
        case IPC_FAULT_UV:
        case IPC_FAULT_OV:
            if ((PowerManager_GetState() == PM_STATE_ON) &&
                !PowerManager_TransitionPending())          /* SLP_S3/S5 or APU_RESET_L active */
            {
                PowerManager_RequestFaultOff(PM_RESET_CAUSE_VOLTAGE);
            }
            break;
        default:
            break;
    }
}

/* TLF safe state has its own flag in g_ipcShared.fusa: the level gates
 * every power-on, the edge forces the platform off in any state. */
static void prv_CheckPmicSafeState(void)
{
    uint32 seq = g_ipcShared.fusa.pmicSsSeq;

    PowerManager_SetPmicSafeState(g_ipcShared.fusa.tlfSsPin != 0u);

    if (seq == s_lastPmicSsSeq)
        return;
    s_lastPmicSsSeq = seq;
    PowerManager_OnPmicSafeState();
}

/* ================================================================== */
/*  CPU1 entry point                                                  */
/* ================================================================== */

void core1_main(void)
{
    *(volatile uint32 *)0xB0050000u = 0xC1C1C1C1u;
    IfxCpu_enableInterrupts();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());

    Ipc_WaitReleasedBarrier();

    /* ---- CPU1 init ---- */
    Debug_Print("[CPU1] Init: PowerManager...\r\n");
    PowerManager_Init();
    Eru_RegisterCallback(ERU_CB_THERMTRIP, PowerManager_OnThermtripIsr);
    Eru_ThermtripIsr_Attach();

#if !defined(TARGET_EVAL_BOARD)
    SysMonitor_Init();
    SysMonitor_RegisterShutdownCb(PowerManager_OnThermtripIsr);
    Debug_Print("[CPU1] Init: SysMonitor OK\r\n");
#endif

    s_lastAckedSeq = g_ipcShared.cmd.seqNum;
    Debug_Print("[CPU1] Ready\r\n");
    g_ipcShared.cpu1Ready = TRUE;
    __dsync();
    /* ---- CPU1 main loop ---- */
    for (;;)
    {
        uint32 loopStartMs = Stm_GetTimeMs();

        prv_ProcessCommands();
        prv_CheckPmicSafeState();
        PowerManager_Run();
        /* Publish PM state before APML.  If SysMonitor ever blocks again,
         * CLI `status` still shows the sequencer's real state (7), not a
         * stale IPC 6.  A second publish at the end refreshes temp/PROCHOT. */
        prv_PublishStatus();
        prv_CheckFusaFaults();

#if !defined(TARGET_EVAL_BOARD)
        /* Always run SysMonitor so leave-S0 resets the APML dwell.
         * APML itself is gated on PM_STATE_ON + dwell + TransitionPending. */
        SysMonitor_Run();
#endif

        prv_PublishStatus();

        {
            uint32 elapsed = Stm_GetTimeMs() - loopStartMs;
            if (elapsed < MAIN_LOOP_PERIOD_MS)
                Stm_DelayMs(MAIN_LOOP_PERIOD_MS - elapsed);
        }
    }
}