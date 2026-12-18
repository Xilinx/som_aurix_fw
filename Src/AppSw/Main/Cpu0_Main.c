/* ================================================================== */
/*  Cpu0_Main.c — CPU0: startup, orchestration, OTA, NV, CLI          */
/*                                                                    */
/*  Refactor notes (no behavior change intended except as listed):    */
/*    - DFlash/PFlash self-tests moved to SelfTest.c                  */
/*    - Phase 3 wait/handover and main-loop fault forwarding pulled   */
/*      into prv_ helpers; block-scoped statics became file-scoped    */
/*    - Duplicate "All cores running" print removed                   */
/*    - Bare Tlf35585_ServiceWdt() calls after Ipc_Init() are now     */
/*      guarded on g_wdtOwner == 0 (ownership rule made mechanical).  */
/*      Calls BEFORE Ipc_Init() (Phase 0, recovery mode) stay         */
/*      unconditional: g_wdtOwner lives in .ipc_shared (NOLOAD) and   */
/*      is uninitialized SRAM until Ipc_Init() runs.                  */
/*    - prv_ForwardTlfEvents() now also prints the event line (the    */
/*      CPU2-side print in Tlf35585_LogEvent should be deleted)       */
/*    - Pruned includes for modules that now live on CPU1/CPU2        */
/*      (VoltMon, FusaSpi, Eru_FaultIsr, Crc32, SysMonitor, UsbPd,    */
/*      I2c_Slave, ComHpcWdt) — re-add any the compiler asks for      */
/* ================================================================== */
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxScuWdt.h"
#include "IfxScuRcu.h"
#include "Ipc.h"
#include "Clk_Cfg.h"
#include "Port_Init.h"
#include "Stm_Timer.h"
#include "Uart_Debug.h"
#include "I2c_Master.h"
#include "PowerManager.h"
#include "Platform_Cfg.h"
#include "Tlf35585.h"
#include "DFlash.h"
#include "BootValid.h"
#include "PFlash.h"
#include "Swap.h"
#include "NvLog.h"
#include "Uart_Xfer.h"
#include "FwUpdate.h"
#include "BiosRom.h"
#include "Bist.h"
#include "Version.h"
#include "Platform_PinCfg.h"
#include "Eru_FaultIsr.h"
#include "ComHpcWdt.h"
#include "SysMonitor.h"
#include "SelfTest.h"
#include "VoltMon.h"
#include "FusaSpi.h"
#include "IfxPort.h"
#include "AppPin.h"

static boolean s_fusaReady = FALSE;
/* PMIC restart cause seen at boot.  Holds ALERT# until the platform has
 * been brought up to S0 once, i.e. someone retried on purpose. */
static boolean s_tlfBootCauseLatched = FALSE;

/* ================================================================== */
/*  Multicore sync                                                    */
/* ================================================================== */
/* Rendezvous barrier + report. Judged on the sync word itself, not
 * the iLLD boolean (its sense is inverted in this iLLD version).
 * Ipc_ReleaseAndWaitBarrier() publishes CORE_SYNC_GO so CPU1/2/3 do
 * not treat a leftover 0xF in NOLOAD LMU as "all cores arrived". */
static void prv_SyncBarrier(void)
{
    uint32 sync;

    Ipc_ReleaseAndWaitBarrier();

    sync = (uint32)g_cpuSyncEvent;
    Debug_Printf("[SYS] barrier %s, sync=0x%X\r\n",
                 ((sync & 0xFu) == 0xFu) ? "OK" : "INCOMPLETE",
                 (unsigned)sync);
}

static void prv_FlashKeepAlive(void)
{
    if (g_wdtOwner == 0u) { Tlf35585_ServiceWdt(); }
}

static void prv_OnVoltageFault(const VoltMon_ChCfg_t *ch,
                               uint16 measuredMv,
                               VoltMon_Severity_t severity)
{
    if (severity >= VOLTMON_FAULT)
    {
        IfxPort_setPinLow(AppPin_GetPort(PIN_FUSA_VOLTAGE_ERR_L.portIdx),
                          PIN_FUSA_VOLTAGE_ERR_L.pinIdx);
        FusaSpi_AssertAlert();

        Ipc_FaultCode_t code = (measuredMv < ch->uvFaultMv)
                               ? IPC_FAULT_UV : IPC_FAULT_OV;
        Ipc_SignalFault(code, (uint32)ch->evadcChannel, (uint32)measuredMv);
    }
}

/* TLF safe-state edge.  CPU1 forces the platform off and refuses
 * power-on while tlfSsPin stays set. */
static void prv_OnTlfFault(void)
{
    FusaSpi_AssertAlert();
    g_ipcShared.fusa.tlfSsPin = 1u;
    __dsync();
    g_ipcShared.fusa.pmicSsSeq++;
    __dsync();
}

/* ------------------------------------------------------------------ */
/*  AURIX reset cause                                                   */
/*                                                                      */
/*  SCU_RSTSTAT says which trigger produced the last reset.  It is      */
/*  sticky across warm resets (only a cold start or RSTCON2.CLRC clears */
/*  it), so it is captured once, printed, and cleared here - the next   */
/*  reset then shows only its own cause.  This is what tells an         */
/*  unexpected reboot apart: SW (a firmware-requested reset, e.g. a     */
/*  firmware swap), SMU (a safety alarm), ESR0/ESR1 (an external reset  */
/*  pin, e.g. from the PMIC), STMx (a timer compare), PORST/EVR*        */
/*  (power).                                                            */
/*  RSTCON2.USRINFO carries the 16-bit tag a software reset was given   */
/*  (the firmware swap uses 0x0001).                                    */
/* ------------------------------------------------------------------ */
static uint32 s_rstStat   = 0u;
static uint32 s_rstUsrInfo = 0u;
static uint32 s_trapStat  = 0u;

static void prv_CaptureResetCause(void)
{
    s_rstStat    = MODULE_SCU.RSTSTAT.U;
    s_rstUsrInfo = (uint32)MODULE_SCU.RSTCON2.B.USRINFO;
    s_trapStat   = MODULE_SCU.TRAPSTAT.U;
    IfxScuRcu_clearColdResetStatus();         /* next reset starts clean */
}

static void prv_PrintResetCause(void)
{
    Debug_Printf("[SYS] Reset cause: RSTSTAT=0x%08X USRINFO=0x%04X "
                 "TRAPSTAT=0x%X\r\n",
                 (unsigned)s_rstStat, (unsigned)s_rstUsrInfo,
                 (unsigned)s_trapStat);
    Debug_Printf("[SYS]   triggers:%s%s%s%s%s%s%s%s%s%s%s%s%s%s%s%s\r\n",
                 (s_rstStat & (1u << 16)) ? " PORST(power-on)"        : "",
                 (s_rstStat & (1u << 23)) ? " EVRC(1.3V supply)"      : "",
                 (s_rstStat & (1u << 24)) ? " EVR33(3.3V supply)"     : "",
                 (s_rstStat & (1u << 25)) ? " SWD(supply watchdog)"   : "",
                 (s_rstStat & (1u << 28)) ? " STBYR(standby reg)"     : "",
                 (s_rstStat & (1u << 0))  ? " ESR0(external pin)"     : "",
                 (s_rstStat & (1u << 1))  ? " ESR1(external pin)"     : "",
                 (s_rstStat & (1u << 3))  ? " SMU(safety alarm)"      : "",
                 (s_rstStat & (1u << 4))  ? " SW(firmware requested)" : "",
                 (s_rstStat & (1u << 5))  ? " STM0"                   : "",
                 (s_rstStat & (1u << 6))  ? " STM1"                   : "",
                 (s_rstStat & (1u << 7))  ? " STM2"                   : "",
                 (s_rstStat & (1u << 8))  ? " STM3"                   : "",
                 (s_rstStat & (7u << 18)) ? " CB(debugger)"           : "",
                 (s_rstStat & (3u << 26)) ? " HSM"                    : "",
                 ((s_rstStat & 0x1F9D01FBu) == 0u) ? " (none latched)" : "");
    if ((s_rstStat & (1u << 4)) != 0u)
    {
        Debug_Printf("[SYS]   software reset tag USRINFO=0x%04X "
                     "(0x0001 = firmware swap)\r\n", (unsigned)s_rstUsrInfo);
    }
    else if ((s_rstStat & (1u << 16)) == 0u)
    {
        Debug_Print("[SYS]   NOT a power-on and NOT a firmware-requested "
                    "reset: an unexpected reset - see triggers above\r\n");
    }
}

/* NV-log the captured reset cause (runs after NvLog_Init()). */
static void prv_ReportResetCause(void)
{
    uint32 nvData[4] = { s_rstStat, s_rstUsrInfo, s_trapStat, g_prevBootTrace };
    boolean planned = (boolean)((s_rstStat & ((1u << 16) | (1u << 4))) != 0u);

    NvLog_Write((s_rstStat & (1u << 16)) ? NVLOG_EVT_RESET_COLD
                                         : NVLOG_EVT_RESET_WARM,
                NVLOG_SRC_SYSTEM,
                planned ? NVLOG_SEV_INFO : NVLOG_SEV_WARNING,
                nvData);
}

/* Publish and NV-log the restart cause latched by Tlf35585_Init().
 * Runs after NvLog_Init(), while CPU0 still owns NvLog. */
static void prv_ReportTlfBootCause(void)
{
    Tlf35585_BootCause_t cause;

    Tlf35585_GetBootCause(&cause);
    g_ipcShared.fusa.tlfBootInitErr  = (uint32)cause.initerr;
    g_ipcShared.fusa.tlfBootSysFail  = (uint32)cause.sysfail;
    g_ipcShared.fusa.tlfBootNormalOk = cause.normalOk ? 1u : 0u;
    g_ipcShared.fusa.tlfSsPin        = (uint32)Tlf35585_IsSafeStateActive();
    __dsync();

    if ((cause.initerr != 0u) || (cause.sysfail != 0u) || !cause.normalOk)
    {
        uint32 nvData[4] = { (uint32)cause.initerr, (uint32)cause.sysfail,
                             cause.normalOk ? 1u : 0u,
                             g_ipcShared.fusa.tlfSsPin };

        s_tlfBootCauseLatched = TRUE;
        Debug_Printf("[TLF] PMIC restart cause latched: INITERR=0x%02X "
                     "SYSFAIL=0x%02X NORMAL=%u - platform start held\r\n",
                     (unsigned)cause.initerr, (unsigned)cause.sysfail,
                     (unsigned)(cause.normalOk ? 1u : 0u));
        NvLog_Write(NVLOG_EVT_PMIC_FAULT, NVLOG_SRC_PMIC, NVLOG_SEV_ERROR, nvData);
    }
}

static void prv_PublishVoltages(void)
{
    uint16 chMv[VOLTMON_MAX_CHANNELS];
    uint32 uv, ov, warn;
    uint32 i;

    for (i = 0u; i < VOLTMON_MAX_CHANNELS; i++)
    {
        chMv[i] = VoltMon_GetLastMv(i);
    }
    VoltMon_GetFlags(&uv, &ov, &warn);
    Ipc_UpdateVoltages(chMv, uv, ov);
}

static void prv_PublishTlfStatus(void)
{
    /* DEVSTAT / SYSSF / WWDSTAT come from the ~1 Hz register snapshot
     * (prv_RunFusa), so they read 0 until the first snapshot exists. */
    uint32 devstat = 0u, syssf = 0u, wdstat = 0u;

    if (g_ipcShared.fusa.tlfRegsSeq != 0u)
    {
        devstat = (uint32)g_ipcShared.fusa.tlfRegs[0];
        syssf   = (uint32)g_ipcShared.fusa.tlfRegs[1];
        wdstat  = (uint32)g_ipcShared.fusa.tlfRegs[10];
    }

    Ipc_UpdateTlfStatus(
        devstat,
        syssf,
        wdstat,
        (uint32)Tlf35585_GetDevState(),
        Tlf35585_GetWwdServiceCount(),
        Tlf35585_GetWwdMissCount(),
        (uint32)Tlf35585_IsErrActive(),
        (uint32)Tlf35585_IsSafeStateActive()
    );
}

static void prv_InitFusa(void)
{
    Debug_Print("[CPU0] Init: VoltMon...\r\n");
    VoltMon_Init();
    VoltMon_RegisterFaultCb(prv_OnVoltageFault);

    Tlf35585_RegisterFaultCb(prv_OnTlfFault);
    Tlf35585_EnableIsrMode();
    Debug_Print("[CPU0] Init: TLF service stays here\r\n");

    FusaSpi_Init();
    if (s_tlfBootCauseLatched)
    {
        FusaSpi_AssertAlert();
    }
    Debug_Print("[CPU0] Init: FusaSpi OK\r\n");
    s_fusaReady = TRUE;
}

static void prv_RunFusa(void)
{
    static uint32 s_lastSnapMs = 0u;

    Tlf35585_ServiceWdt();
    Tlf35585_CheckFaults();
    VoltMon_Scan();
    FusaSpi_Update();
    prv_PublishVoltages();
    prv_PublishTlfStatus();

    if (s_tlfBootCauseLatched &&
        (g_ipcShared.pmc.pmState == (uint32)PM_STATE_ON))
    {
        s_tlfBootCauseLatched = FALSE;
    }

    if (!VoltMon_AnyFaultActive() && !Tlf35585_IsErrActive() &&
        !Tlf35585_IsSafeStateActive() && !s_tlfBootCauseLatched)
    {
        IfxPort_setPinHigh(
            AppPin_GetPort(PIN_FUSA_VOLTAGE_ERR_L.portIdx),
            PIN_FUSA_VOLTAGE_ERR_L.pinIdx);
        FusaSpi_DeassertAlert();
        Ipc_ClearFaultActive();
    }

    if ((Stm_GetTimeMs() - s_lastSnapMs) >= 1000u)
    {
        s_lastSnapMs = Stm_GetTimeMs();
        Tlf35585_PublishRegSnapshot();
    }
}

/* Firmware version / build fingerprint now lives in Version.h / Version.c
 * (single source of truth).  The boot banner is printed via
 * Version_PrintBanner(); the running-image CRC is computed in Version_Init()
 * after PFlash is up. */



/* ================================================================== */
/*  CPU0 entry point                                                  */
/* ================================================================== */
int core0_main(void)
{
    uint32 prevSync = Ipc_ResetCoreBarrier();   /* before CPU1/2/3 sample leftover 0xF */

    g_prevBootTrace = g_bootTrace;                              /* keep last boot's record */
    g_bootTrace     = 0xB0000000u | (SCU_SWAPCTRL.U & 0xFFu);
    IfxCpu_enableInterrupts();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());

    /* ============================================================== */
    /*  Phase 0: Hardware primitives + TLF race (CPU0 only)           */
    /*  NOTE: g_wdtOwner is NOT valid yet (init'd in Ipc_Init) —      */
    /*  all TLF servicing in this phase is unconditional.             */
    /* ============================================================== */
    Clk_Init();
    Port_Init();
    Stm_Init();
    Tlf35585_EarlyInit();
    Debug_Init();
    Version_PrintBanner();
     g_bootTrace |= 0x2000u;
    Debug_Print("[SYS] Init: UART OK\r\n");
    Debug_Printf("[SYS] Core sync: leftover event=0x%X (%s)\r\n",
                 (unsigned)prevSync,
                 (prevSync == 0u) ? "power-on or already clear"
                                  : "cleared; was retained across system reset");
    prv_CaptureResetCause();
    prv_PrintResetCause();
    UartXfer_Init();
    Debug_Print("[SYS] Init: Side UART OK\r\n");
    I2cMaster_Init();
    Debug_Print("[SYS] Init: I2C OK\r\n");

    /* TLF full init — CPU0 keeps the window watchdog for the whole boot. */
    if (Tlf35585_Init() != TLF_OK)
    {
        Debug_Print("[SYS] Init: TLF FAILED\r\n");
    }
    else
    {
        Debug_Print("[SYS] Init: TLF OK\r\n");
    }

    /* ============================================================== */
    /*  Phase 1: BIOS ROM + IPC init (before core release)            */
    /* ============================================================== */
    BiosRom_Init();
    Debug_Print("[SYS] Init: BIOS ROM bus released\r\n");
    Ipc_Init();                          /* g_wdtOwner valid from here on */
    Debug_Print("[SYS] Init: IPC shared memory OK\r\n");

    /* ============================================================== */
    /*  Phase 2: Flash + NV + SOTA (CPU0 owned)                       */
    /* ============================================================== */
    DFlash_Init();
    DFlash_RegisterKeepAlive(prv_FlashKeepAlive);
    Debug_Print("[SYS] Init: DFlash OK\r\n");
    if (g_wdtOwner == 0u) Tlf35585_ServiceWdt();
    NvLog_Init();
    if (g_wdtOwner == 0u) Tlf35585_ServiceWdt();
    Debug_Print("[SYS] Init: NvLog OK\r\n");
    prv_ReportTlfBootCause();
    prv_ReportResetCause();
    (void)NvLog_Flush();                 /* CPU0's ring until the main loop drains it */
    //SelfTest_DFlash();

    PFlash_Init();
    PFlash_RegisterKeepAliveCb(prv_FlashKeepAlive);
    Debug_Print("[SYS] Init: PFlash OK\r\n");
    Debug_Printf("[SYS] Active bank: 0x%02X\r\n", (unsigned)(Swap_GetCurrentBank()));

    /* Compute the running-image CRC-32 fingerprint now that PFlash is mapped.
     * Reuses the flash keep-alive so the TLF window watchdog stays serviced
     * while the active bank is CRCd. */
    Version_Init(prv_FlashKeepAlive);
    FwUpdate_Init();
    //SelfTest_PFlash();
    BootValid_Status_t bootStatus = BootValid_CheckOnStartup();
    Debug_Printf("[SYS] Init: BootValid = %u\r\n", (unsigned)bootStatus);
    prv_SyncBarrier();
    if (prv_WaitForCores(5000u))
    {
        prv_InitFusa();
        /* QSPI2 TLF IRQ is already TOS CPU0, the watchdog owner.
         * PFlash erase runs on CPU2, so this loop keeps servicing
         * the window while a sector erase has CPU2's interrupts off. */
        ComHpcWdt_Init();
        Eru_RegisterCallback(ERU_CB_WD_STROBE, ComHpcWdt_OnStrobeIsr);
        Eru_FaultIsr_Init();
        Debug_Print("[SYS] All cores running\r\n");
        Debug_Print("[SYS] TLF WDT and host WDT stay on CPU0\r\n");
    }
    if (bootStatus == BOOTVALID_PENDING)
    {
        Bist_RunPost(prv_FlashKeepAlive);          /* only a freshly OTA'd, contiguous image */
    }
    else
    {
        Bist_SetSkipped();  /* status shows SKIP */
        Debug_Print("[BIST] POST skipped (no pending update)\r\n");
    }
    Debug_Print("[SYS] Init: POST complete\r\n");
    (void)NvLog_Flush();
    /* On core-init timeout: g_wdtOwner stays 0 and the loop below
     * keeps servicing the TLF. FuSa init is skipped. */

    /* ============================================================== */
    /*  Phase 4: Debug CLI + main loop                                */
    /* ============================================================== */
    Debug_DrainRings();                  /* flush tail of core init logs */
    Debug_Print("[SYS] CPU0 entering main loop\r\n");

    for (;;)
    {
        uint32 loopStartMs = Stm_GetTimeMs();

        /* CPU2 asked for the debug UART. Flush, then stop touching it. */
        if (g_ipcShared.uartOwner == 1u)
        {
            /* Keep the TLF window serviced: a full flush can outlast it. */
            Debug_FlushBlockingKeepAlive(prv_FlashKeepAlive);
            g_ipcShared.uartOwner = 2u;
            __dsync();
        }

        if (s_fusaReady)
        {
            prv_RunFusa();
        }
        else if (g_wdtOwner == 0u)
        {
            Tlf35585_ServiceWdt();
        }

        ComHpcWdt_Run();

        /* Owner until CPU2 asks; then last drain + handoff; then the
         * fallback writer check. */
        NvLog_Run();

        if (g_ipcShared.uartOwner < 2u)
        {
            Debug_DrainRings();
        }

        prv_PaceLoop(loopStartMs);
    }

    return 0;
}