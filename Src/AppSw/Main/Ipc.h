/**
 * @file    Ipc.h
 * @brief   Inter-core communication infrastructure for TC387
 *
 * Multicore partitioning:
 *   CPU0 → Startup, FuSa (VoltMon, TLF35585, FusaSpi), host watchdog.
 *          TLF watchdog owner stays 0. QSPI2 IRQ stays on this core.
 *   CPU1 → PMC: PowerManager, SysMonitor, I2C1 APML. THERMTRIP ISR.
 *   CPU2 → Steady-state ASCLIN0, Debug CLI, NvLog, FwUpdate, PFlash.
 *   CPU3 → USB-PD on I2C0, sideband slave at 0x54.
 *
 * Shared data lives in LMU SRAM (0xB0000000, accessible from all cores
 * via the SRI crossbar).  Each field has a single writer (producer)
 * and one or more readers (consumers) — no locking needed for
 * naturally-aligned 32-bit writes (TriCore guarantees atomic word
 * writes to LMU).
 *
 * Commands use a sequence-number handshake:
 *   1. CPU0 writes command + increments seqNum
 *   2. CPU0 fires IR interrupt to CPU1
 *   3. CPU1 ISR reads command, processes it, writes ackNum = seqNum
 *
 * Peripheral ownership (each peripheral assigned to exactly one core):
 *   CPU0: ASCLIN4 (transfer UART), EVADC, QSPI2 (TLF35585), QSPI3,
 *         boot-time DFlash/PFlash. Steady-state PFlash is CPU2.
 *   CPU1: I2C1 (APML), THERMTRIP ERU
 *   CPU2: ASCLIN0 after handoff, PFlash updates
 *   CPU3: I2C0 (USB-PD master and 0x54 slave)
 */

#ifndef IPC_H
#define IPC_H

#include "Ifx_Types.h"
#include "IfxCpu.h"


/* ================================================================== */
/*  Core indices                                                      */
/* ================================================================== */

#define IPC_CORE_ORCHESTRATOR   0u      /* CPU0 */
#define IPC_CORE_PMC            1u      /* CPU1 */
#define IPC_CORE_FUSA           2u      /* CPU2 */

/* ================================================================== */
/*  IR interrupt priorities (inter-core signaling)                    */
/* ================================================================== */

#define IPC_IR_PRIO_CPU0_TO_CPU1    60u
#define IPC_IR_PRIO_CPU0_TO_CPU2    61u
#define IPC_IR_PRIO_CPU1_TO_CPU0    62u
#define IPC_IR_PRIO_CPU1_TO_CPU2    63u
#define IPC_IR_PRIO_CPU2_TO_CPU0    64u
#define IPC_IR_PRIO_CPU2_TO_CPU1    65u

#define CORE_SYNC_MASK        0xFu      /* CPU0..3 all participate     */
#define CORE_SYNC_TIMEOUT_MS  30000u    /* > worst-case CPU0 Phase 0-2 */

/* Two-phase release for g_cpuSyncEvent.  The event lives in .ipc_shared
 * (NOLOAD LMU) so a system reset does NOT clear a leftover 0xF.  CPU1/2/3
 * must observe IDLE (CPU0 claimed this boot) then GO (CPU0 finished
 * Ipc_Init) before emitting, or they pass the barrier during Phase 0 and
 * Ipc_Init wipes their ready flags — the fwswap first-boot hang. */
#define CORE_SYNC_IDLE        0x11111111u
#define CORE_SYNC_GO          0x22222222u

#define DBGRING_SIZE  4096u

/* ================================================================== */
/*  Command codes (CPU0 → CPU1)                                       */
/* ================================================================== */

typedef enum
{
    IPC_CMD_NONE            = 0u,
    IPC_CMD_POWER_ON        = 1u,
    IPC_CMD_POWER_OFF       = 2u,
    IPC_CMD_FORCED_OFF      = 3u,
    IPC_CMD_WARM_RESET      = 4u,
    IPC_CMD_COLD_RESET      = 5u,
    IPC_CMD_CLEAR_FAULT     = 6u,
    IPC_CMD_CONFIG_UPDATE   = 7u,
    IPC_CMD_UART_TO_SOC     = 8u,       /* CLI "swap uart": latch the UART mux to the SoC */
} Ipc_Command_t;

/* ================================================================== */
/*  Fault codes (CPU2 → CPU1, CPU2 → CPU0)                           */
/* ================================================================== */

typedef enum
{
    IPC_FAULT_NONE          = 0u,
    IPC_FAULT_UV            = 1u,       /* Undervoltage */
    IPC_FAULT_OV            = 2u,       /* Overvoltage */
    IPC_FAULT_PMIC          = 3u,       /* TLF PMIC fault */
    IPC_FAULT_PMIC_WDT      = 4u,       /* TLF WDT miss */
} Ipc_FaultCode_t;

/* ================================================================== */
/*  Shared mailbox: CPU0 → CPU1 (commands)                            */
/*  Writer: CPU0 only.  Reader: CPU1 only.                            */
/* ================================================================== */

typedef struct
{
    volatile uint32         seqNum;     /**< Incremented by CPU0 on each command */
    volatile uint32         ackNum;     /**< Set to seqNum by CPU1 when processed */
    volatile Ipc_Command_t  command;    /**< Current command */
    volatile uint32         param;      /**< Command-specific parameter */
} Ipc_CmdMailbox_t;

/* ================================================================== */
/*  Shared mailbox: CPU1 → CPU0 (VoltMon scan-stop handshake)         */
/*  Writer (reqSeq): CPU1 only.  Writer (ackSeq): CPU0 only.          */
/*                                                                    */
/*  CPU1 bumps reqSeq before tearing down rail groups; CPU0's         */
/*  VoltMon_Scan() sets ackSeq = reqSeq the first iteration it        */
/*  observes scanning is gated off.  Since VoltMon_Scan() runs to     */
/*  completion synchronously, that ack guarantees no conversion is    */
/*  left in flight and no further scan will occur until re-enabled.   */
/* ================================================================== */

typedef struct
{
    volatile uint32 reqSeq;     /**< Incremented by CPU1 to request a stop */
    volatile uint32 ackSeq;     /**< Set to reqSeq by CPU0 once stopped */
} Ipc_VoltMonCtrl_t;

/* ================================================================== */
/*  Shared mailbox: CPU1 → all (PM status)                            */
/*  Writer: CPU1 only.  Readers: CPU0, CPU2.                          */
/* ================================================================== */

typedef struct
{
    volatile uint32 pmState;            /**< PM_State_t */
    volatile uint32 resetCause;         /**< PM_ResetCause_t */
    volatile uint32 retryCount;         /**< Fault retry counter */
    volatile sint32 apuTempC;           /**< APU die temperature (°C) */
    volatile uint32 prochotActive;      /**< PROCHOT status */
    volatile uint32 usbpdPort0State;    /**< USB PD port 0 state */
    volatile uint32 usbpdPort1State;    /**< USB PD port 1 state */
    volatile uint32 uptimeS;            /**< Seconds since boot */
    volatile uint32 updateCounter;      /**< Incremented on each update */
} Ipc_PmcStatus_t;

/* ================================================================== */
/*  Shared mailbox: CPU2 → all (FuSa status)                         */
/*  Writer: CPU2 only.  Readers: CPU0, CPU1.                          */
/* ================================================================== */

typedef struct
{
    volatile uint16 channelMv[24];      /**< VoltMon channel values */
    volatile uint32 uvFaultFlags;       /**< UV fault bitmask */
    volatile uint32 ovFaultFlags;       /**< OV fault bitmask */
    volatile uint32 tlfDevstat;         /**< TLF DEVSTAT register */
    volatile uint32 tlfSyssf;           /**< TLF system status flags */
    volatile uint32 tlfWdstat;          /**< TLF watchdog status */
    volatile uint32 tlfState;           /**< TLF state (INIT/NORMAL) */
    volatile uint32 tlfWdtSvc;          /**< WDT service count */
    volatile uint32 tlfWdtMiss;         /**< WDT miss count */
    volatile uint32 tlfErrPin;          /**< ERR pin state */
    volatile uint32 tlfSsPin;           /**< Safe-state pin state */
    volatile uint32 fusaStatus;         /**< 2-bit FUSA_STATUS field */
    volatile uint32 faultSeq;          /* bumped per new fault event     */
    volatile uint32 faultCode;         /* Ipc_FaultCode_t of latest      */
    volatile uint32 faultChannel;
    volatile uint32 faultMv;
    volatile uint32 faultActive;            /**< Measured mV at fault */
    volatile uint32 updateCounter;      /**< Incremented on each update */
    volatile uint32 tlfEvtSeq;        /* CPU2 increments per event   */
    volatile uint32 tlfEvtData[4];    /* syssf, monsf1, monsf2, devstat */
    volatile uint32 tlfRegsSeq;        /* CPU2 bumps after each snapshot   */
    volatile uint8  tlfRegs[12];       /* DEVSTAT,SYSSF,SPISF,MONSF0..2,
                                      INITERR,WDCFG0,WWDCFG0,WWDCFG1,
                                      WWDSTAT,pad                      */
    volatile uint32 warnSeq;
    volatile uint32 warnChannel;
    volatile uint32 warnMv;
    volatile uint8  tlfWwdStat;      /* TLF WWDSTAT register, refreshed by CPU2 */
    volatile uint8  tlfSysSf;        /* TLF SYSSF (bit1 = WWD failure)          */
    volatile uint32 tlfLastServiceMs;
    volatile uint32 tlfMaxGapMs;     /* worst interval between services         */
    /* TLF safe state.  Kept apart from the faultSeq/faultCode slot so a
     * UV/OV fault posted before CPU1 polls cannot overwrite it. */
    volatile uint32 pmicSsSeq;       /* bumped per safe-state edge              */
    volatile uint32 tlfBootInitErr;  /* INITERR at boot, before it was cleared  */
    volatile uint32 tlfBootSysFail;  /* SYSFAIL at boot, before it was cleared  */
    volatile uint32 tlfBootNormalOk; /* 1 if the TLF reached NORMAL at boot     */
} Ipc_FusaStatus_t;


typedef struct
{
    volatile sint16 apuTempC;     /**< last SB-TSI reading, SYSMON_TEMP_INVALID if none */
    volatile uint16 flags;        /**< bit0 = throttling (PROCHOT active), spare otherwise */
    volatile uint32 apuTempMs;    /**< Stm_GetTimeMs() of last reading */
} Ipc_SysmonStatus_t;

/* ================================================================== */
/*  Top-level shared memory block (placed in LMU via linker)          */
/* ================================================================== */
typedef struct
{
    Ipc_CmdMailbox_t   cmd;
    Ipc_PmcStatus_t    pmc;
    Ipc_FusaStatus_t   fusa;
    Ipc_SysmonStatus_t sysmon;         /**< CPU1 → all: SysMonitor status */
    Ipc_VoltMonCtrl_t  voltMon;        /**< CPU1 <-> CPU2: scan-stop handshake */
    volatile uint32    cpu1Ready;
    volatile uint32    cpu2Ready;
    volatile uint32    cpu3Ready;       /**< CPU3 USB-PD init done */
    volatile uint32    sysmonPause;
    volatile uint32    uartOwner;       /**< 0 CPU0, 1 CPU2 requested, 2 CPU0 stopped, 3 CPU2 */
    volatile uint32    nvlogOwner;      /**< NvLog drain + DFlash0 owner, same 0-3 states as uartOwner */
    volatile uint32    faultInjectSs;   /**< CPU2 CLI -> CPU0: force SS asserted (FAULT_INJECT_ENABLE) */
} Ipc_SharedMem_t;

typedef struct {
    volatile uint32 head;            /* writer-owned */
    volatile uint32 tail;            /* CPU0-owned   */
    volatile char   buf[DBGRING_SIZE];
} Ipc_DbgRing_t;


/* ================================================================== */
/*  LMU placement                                                     */
/*                                                                    */
/*  The linker script must place this at a fixed LMU address.         */
/*  Example linker section:                                           */
/*    .ipc_shared (NOLOAD) : { *(.ipc_shared) } > LMU_SRAM           */
/* ================================================================== */

extern volatile Ipc_SharedMem_t g_ipcShared __attribute__((section(".ipc_shared")));
extern volatile uint32 g_wdtOwner;
extern volatile Ipc_DbgRing_t g_dbgRing0;   /* CPU0 writes after UART handoff */
extern volatile Ipc_DbgRing_t g_dbgRing1;   /* CPU1 writes */
extern volatile Ipc_DbgRing_t g_dbgRing2;   /* CPU2 writes until it owns ASCLIN0 */
extern volatile Ipc_DbgRing_t g_dbgRing3;   /* CPU3 writes */
extern volatile uint32 g_bootTrace;       /* written by this boot */
extern volatile uint32 g_prevBootTrace;
extern IfxCpu_syncEvent g_cpuSyncEvent;   /* 4 core bits; NOLOAD, must be reset */
extern volatile uint32  g_coreRelease;    /* CORE_SYNC_IDLE then CORE_SYNC_GO  */

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

/**
 * @brief  Initialise IPC shared memory and IR interrupts.
 *
 * Called by CPU0 during startup, before releasing CPU1/CPU2.
 * Zeros all shared memory and installs IR interrupt handlers.
 */
void Ipc_Init(void);

/**
 * @brief  CPU0: claim this boot and clear a leftover barrier word.
 *
 * Must be the first thing core0_main() does, before other cores can
 * sample CORE_SYNC_GO from a previous boot.  Returns the previous
 * g_cpuSyncEvent value for a boot log.
 */
uint32 Ipc_ResetCoreBarrier(void);

/**
 * @brief  CPU0: publish GO, emit, wait up to 100 ms for all four bits.
 *
 * Call after Ipc_Init() so cpu*Ready flags start at 0.
 */
void Ipc_ReleaseAndWaitBarrier(void);

/**
 * @brief  CPU1/2/3: wait IDLE, then GO, then join g_cpuSyncEvent.
 */
void Ipc_WaitReleasedBarrier(void);

/**
 * @brief  Send a command from CPU0 to CPU1.
 *
 * Writes the command to the mailbox, increments seqNum,
 * and fires an IR interrupt to CPU1.
 *
 * @param  cmd    Command code.
 * @param  param  Command-specific parameter.
 */
void Ipc_SendCommand(Ipc_Command_t cmd, uint32 param);


boolean Ipc_SendCommandWait(Ipc_Command_t cmd, uint32 param, uint32 timeoutMs);


/**
 * @brief  Check if the last command was acknowledged by CPU1.
 *
 * @return TRUE if ackNum == seqNum.
 */
boolean Ipc_IsCommandAcked(void);

/**
 * @brief  Signal a fault from CPU2 to CPU1 (and CPU0).
 *
 * Writes fault info to the FuSa status block and fires
 * IR interrupts to CPU1 and CPU0.
 *
 * @param  fault    Fault code.
 * @param  channel  Faulting channel index.
 * @param  mv       Measured millivolts.
 */
void Ipc_SignalFault(Ipc_FaultCode_t fault, uint32 channel, uint32 mv);

/**
 * @brief  Update PMC status from CPU1.
 *
 * Called periodically by CPU1's main loop to publish
 * current state to the shared memory block.
 */
void Ipc_UpdatePmcStatus(uint32 pmState, uint32 resetCause,
                         uint32 retryCount, sint32 apuTempC,
                         uint32 prochotActive);

/**
 * @brief  Update FuSa voltage data from CPU0.
 *
 * Called after each VoltMon_Scan() on CPU0 to publish
 * channel values to the shared memory block.
 *
 * @param  pChannelMv  Array of 24 uint16 millivolt values.
 * @param  uvFlags     Undervoltage fault bitmask.
 * @param  ovFlags     Overvoltage fault bitmask.
 */
void Ipc_UpdateVoltages(const uint16 *pChannelMv, uint32 uvFlags,
                        uint32 ovFlags);

/**
 * @brief  Update TLF PMIC status from CPU0.
 */
void Ipc_UpdateTlfStatus(uint32 devstat, uint32 syssf, uint32 wdstat,
                         uint32 state, uint32 wdtSvc, uint32 wdtMiss,
                         uint32 errPin, uint32 ssPin);

void Ipc_ClearFaultActive(void);

void Ipc_SignalWarning(uint32 channel, uint32 mv);

/**
 * @brief  CPU1: request CPU0 stop VoltMon scanning and block (bounded)
 *         until CPU0 acknowledges no scan is in flight or left running.
 *
 * @param  timeoutMs  Max time to wait for the acknowledgment.
 * @return TRUE if acknowledged within timeoutMs, FALSE on timeout
 *         (caller must not treat FALSE as a reason to block indefinitely).
 */
boolean Ipc_RequestVoltMonStopWait(uint32 timeoutMs);

/**
 * @brief  CPU0: acknowledge the current VoltMon scan-stop request.
 *         Called from VoltMon_Scan() whenever scanning is gated off.
 */
void Ipc_AckVoltMonStop(void);

#endif /* IPC_H */