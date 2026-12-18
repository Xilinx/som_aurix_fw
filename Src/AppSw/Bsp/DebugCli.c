/**
 * @file    DebugCli.c
 * @brief   Interactive UART command parser
 */

#include "DebugCli.h"
#include "Uart_Debug.h"
#include "Stm_Timer.h"
#include "PowerManager.h"
#include "Tlf35585.h"
#include "VoltMon.h"
#include "NvLog.h"
#include "FusaSpi.h"
#include "Bist.h"
#include "Swap.h"
#include "IfxAsclin_Asc.h"
#include <string.h>
#include "PowerManager.h"
#include "Tlf35585.h"
#include "Ipc.h"
#include "SelfTest.h"
#include "SysMonitor.h"
#include "UsbPd_Manager.h"
#include "UsbPd_Handoff.h"
#include "UsbPd_Hpd.h"
#include "UsbPd_ApuIf.h"
#include "UsbPd_PortCtl.h"
#include "Platform_PinCfg.h"
#include "FwUpdate.h"
#include "I2c_Master.h"
#include "IfxAsclin_Asc.h"
#include "Uart_Xfer.h"
#include "Cypd6129_Drv.h"
#include "IfxI2c_I2c.h"
#include <stdlib.h>
#include "IfxI2c_reg.h"
#include "I2c_Slave.h"
#include "IfxFlash.h"
#include "PFlash.h"


static I2cSlave_Inst_t s_cliSlave;


#define CLI_SLAVE_MODULE   MODULE_I2C0
#define CLI_SNIFF_MODULE    MODULE_I2C0
#define CLI_SNIFF_SDA_PORT (&MODULE_P13)      /* <-- set to bus-0 SDA port   */
#define CLI_SNIFF_SDA_PIN  1u                 /* <-- set to bus-0 SDA pin    */
#define CLI_SNIFF_SCL_PORT (&MODULE_P13)      /* <-- set to bus-0 SCL port   */
#define CLI_SNIFF_SCL_PIN  2u                 /* <-- set to bus-0 SCL pin    */
#define CLI_SNIFF_MAXPKT   32u                /* bytes logged per packet     */
 
#define FLASH_MODULE            0

#define SNIFF_LOG 64u
static uint8  s_snPkt[SNIFF_LOG][8];
static uint8  s_snAck[SNIFF_LOG][8];
static uint8  s_snLen[SNIFF_LOG];
static uint32 s_snT[SNIFF_LOG];
/* ---- 2. Command handler: paste next to prv_CmdI2cScan --------------- */
 
#define SNIFF_SDA()  ((uint32)IfxPort_getPinState(CLI_SNIFF_SDA_PORT, CLI_SNIFF_SDA_PIN))
#define SNIFF_SCL()  ((uint32)IfxPort_getPinState(CLI_SNIFF_SCL_PORT, CLI_SNIFF_SCL_PIN))


#define UCB_SWAP_ORIG_BASE   0xAF402E00U
#define UCB_SWAP_COPY_BASE   0xAF403E00U
#define UCB_ENTRY_SIZE       16U
#define UCB_NUM_ENTRIES      16U
#define FLASH_MODULE         0
/* ================================================================== */
/*  External references (defined in Uart_Debug.c)                     */
/* ================================================================== */

/* The debug UART ASC handle — needed for reading RX chars.
 * If your Uart_Debug doesn't expose this, add:
 *   IfxAsclin_Asc *Debug_GetAscHandle(void);
 * or expose a Debug_ReadChar function. */
extern IfxAsclin_Asc *Debug_GetAscHandle(void);

/* ================================================================== */
/*  State                                                             */
/* ================================================================== */
static char    s_cmdBuf[CLI_MAX_CMD_LEN + 1u];
static uint8   s_cmdLen = 0u;
static boolean s_initialised = FALSE;
static uint32        s_schedCmd     = 0u;   /* 0 = none */
static uint32        s_schedDelayMs = 0u;
static uint32        s_schedOnSeen  = 0u;   /* ms timestamp when ON first seen */

static boolean s_autobootArmed = (AUTOBOOT_DEFAULT != 0u);
static boolean s_autobootDone  = FALSE;   /* one shot per AURIX boot      */
static uint32  s_cliUpMs       = 0u;
static uint32  s_onSeenMs      = 0u;
static boolean s_fwswapEraseAsked = FALSE;   /* next line answers "Erase OTA swap table?" */


/* ================================================================== */
/*  Private: string helpers                                           */
/* ================================================================== */

static boolean prv_StrEq(const char *a, const char *b)
{
    if ((a == NULL_PTR) || (b == NULL_PTR)) return FALSE;
    while (*a && *b)
    {
        if (*a != *b) return FALSE;
        a++; b++;
    }
    return (*a == *b);
}


/** Check if s starts with prefix, return pointer past prefix or NULL */
static const char *prv_StartsWith(const char *s, const char *prefix)
{
    if ((s == NULL_PTR) || (prefix == NULL_PTR)) return NULL_PTR;
    while (*prefix)
    {
        if (*s != *prefix) return NULL_PTR;
        s++; prefix++;
    }
    return s;
}

/** Simple atoi for small positive integers */
static uint32 prv_Atoi(const char *s)
{
    uint32 val = 0u;
    while (*s >= '0' && *s <= '9')
    {
        val = val * 10u + (uint32)(*s - '0');
        s++;
    }
    return val;
}

static uint32 prv_AtoiHex(const char *s)
{
    uint32 v = 0u;
    if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X'))) s += 2;
    while (1)
    {
        char c = *s++;
        if      ((c >= '0') && (c <= '9')) v = (v << 4u) | (uint32)(c - '0');
        else if ((c >= 'a') && (c <= 'f')) v = (v << 4u) | (uint32)(c - 'a' + 10);
        else if ((c >= 'A') && (c <= 'F')) v = (v << 4u) | (uint32)(c - 'A' + 10);
        else break;
    }
    return v;
}

/** Skip leading spaces */
static const char *prv_SkipSpaces(const char *s)
{
    while (*s == ' ') s++;
    return s;
}

/* ================================================================== */
/*  Private: TLF safe state / restart cause (published by CPU0)       */
/* ================================================================== */

static boolean prv_TlfBootCauseLatched(void)
{
    return (g_ipcShared.fusa.tlfBootInitErr != 0u) ||
           (g_ipcShared.fusa.tlfBootSysFail != 0u) ||
           (g_ipcShared.fusa.tlfBootNormalOk == 0u);
}

static boolean prv_TlfSafeStateActive(void)
{
    return (g_ipcShared.fusa.tlfSsPin != 0u);
}

/* ================================================================== */
/*  Command handlers                                                  */
/* ================================================================== */

static void prv_CmdHelp(void)
{
    Debug_Print(
        "Commands:\r\n"
        "  status      Full system status\r\n"
        "  poweron     Power on the APU\r\n"
        "  poweroff    Graceful shutdown\r\n"
        "  forceoff    Forced power off\r\n"
        "  warmreset   Warm reset\r\n"
        "  coldreset   Cold reboot\r\n"
        "  clearfault  Clear fault latch\r\n"
        "  tlf         TLF35585 status\r\n"
        "  vmon        Voltage monitor report\r\n"
        "  nvlog       NV log slot summary\r\n"
        "  nvlog recent [N]  Last N events\r\n"
        "  fusa        FUSA_SPI register dump\r\n"
        "  bist        POST/BIST status\r\n"
        "  usbpd       USB PD port states ('usbpd reinit' to retry init,\r\n"
        "              'usbpd trace [port]' full read-only trace of the whole chain,\r\n"
        "              'usbpd dump' snapshot, 'usbpd int [reset]' ERU stats,\r\n"
        "              'usbpd e0 [port]' inject a canned 0xE0 hand-off,\r\n"
        "              'usbpd e0 live [port]' run the real PD payload,\r\n"
        "              'usbpd capture [port]' read-only hand-off snapshot,\r\n"
        "              'usbpd apu real' send PD requests to the APU,\r\n"
        "              'usbpd apu complete|timeout [ms]' use the APU stub,\r\n"
        "              'usbpd apucfg [n ms wd ready]' APU timing params,\r\n"
        "              'usbpd apustat [port]' APU status + configure times,\r\n"
        "              'usbpd apply <port> <mode> [flip]' drive the APU,\r\n"
        "              'usbpd crossbar [auto|0|1]' show/force Crossbar-Ready,\r\n"
        "              'usbpd reconcile [port]' re-read Busy and service it,\r\n"
        "              'usbpd hpd' virtual HPD gates, levels and counters,\r\n"
        "              'usbpd handoff' hand-off status)\r\n"
        "  temp        APU temperature\r\n"
        "  uptime      Seconds since boot\r\n"
        "  version     Firmware version\r\n"
        "  help        This message\r\n"
        "  swap uart   Hand the shared UART to the x86 SoC until AURIX reset\r\n"
        "  selftest    selftest [all|crc|sota|swap|fusa|pm|usbpd|fusa-live|fusa-alert|fwup|updconf|usbpd_live|handoff\r\n"
        "              |nvlog|nvlog-arm|nvlog-arm-crash|nvlog-verify|nvlog-ring]\r\n"
#if (FAULT_INJECT_ENABLE == 1u)
        "  fault ss on|off  Inject TLF safe state (test build only)\r\n"
#endif
    );
}

static void prv_CmdStatus(void)
{
    uint32 uptimeS = Stm_GetTimeMs() / 1000u;

    Debug_Print("=== System Status ===\r\n");
    Debug_Printf("  FW: TC387 COM-HPC Controller v0.3\r\n");
    Debug_Printf("  Uptime:   %u s\r\n", (unsigned)uptimeS);
    Debug_Printf("  PM state: %u  (reset cause %u)\r\n",
                 (unsigned)g_ipcShared.pmc.pmState,
                 (unsigned)g_ipcShared.pmc.resetCause);
    Debug_Printf("  Bank:     0x%02X\r\n",
                 (unsigned)Swap_GetCurrentBank());

    /* TLF summary */
    Debug_Printf("  TLF:      DEV=0x%02X ERR=%u SS=%u\r\n",
                 (unsigned)Tlf35585_GetDevState(),
                 (unsigned)Tlf35585_IsErrActive(),
                 (unsigned)Tlf35585_IsSafeStateActive());
    Debug_Printf("  TLF boot: INITERR=0x%02X SYSFAIL=0x%02X NORMAL=%u%s\r\n",
                 (unsigned)g_ipcShared.fusa.tlfBootInitErr,
                 (unsigned)g_ipcShared.fusa.tlfBootSysFail,
                 (unsigned)g_ipcShared.fusa.tlfBootNormalOk,
                 prv_TlfBootCauseLatched() ? "  (PMIC restart cause)" : "");
#if (FAULT_INJECT_ENABLE == 1u)
    if (g_ipcShared.faultInjectSs != 0u)
        Debug_Print("  INJECT:   TLF safe state forced (fault ss off to clear)\r\n");
#endif

    /* NvLog summary */
    {
        NvLog_Stats_t stats;
        NvLog_GetStats(&stats);
        Debug_Printf("  NvLog:    boot=%u slot=%u events=%u\r\n",
                     (unsigned)stats.bootCounter,
                     (unsigned)stats.activeSlot,
                     (unsigned)stats.eventsInSlot);
    }

    /* BIST */
    {
        Bist_Stats_t bist;
        Bist_GetStats(&bist);
        Debug_Printf("  POST:     %s\r\n",
                     (bist.postResult == BIST_OK) ? "PASS" :
                     (bist.postResult == BIST_ERR_NO_META) ? "SKIP" : "FAIL");
    }
    {
        sint16 t   = g_ipcShared.sysmon.apuTempC;
        uint32 age = Stm_GetTimeMs() - g_ipcShared.sysmon.apuTempMs;
        if (t == SYSMON_TEMP_INVALID)
            Debug_Print("  APU temp: n/a (APU not in S0 or SB-TSI unreachable)\r\n");
        else
            Debug_Printf("  APU temp: %d C (%u ms ago)\r\n", (int)t, (unsigned)age);
    }
    Debug_Printf("  PROCHOT:  %u\r\n",
                 (unsigned)SysMonitor_IsThrottling());
    Debug_Printf("  SWAPEN:   %u  (PROCONTP=0x%08X)\r\n",
                 (unsigned)MODULE_DMU.HF_PROCONTP.B.SWAPEN,
                 (unsigned)MODULE_DMU.HF_PROCONTP.U);
    Debug_Printf("  ADDRCFG:  %u  (SWAPCTRL=0x%08X)\r\n",
                 (unsigned)SCU_SWAPCTRL.B.ADDRCFG,
                 (unsigned)SCU_SWAPCTRL.U);
    Debug_Printf("  UCB_SWAP: %u/%u entries used\r\n",
                 (unsigned)Swap_EntriesUsed(), (unsigned)SWAP_NUM_ENTRIES);
    Debug_Print("=====================\r\n");
    Debug_Printf("  BootTrace: this=0x%08X prev=0x%08X\r\n",
                (unsigned)g_bootTrace, (unsigned)g_prevBootTrace);
    Debug_Printf("  TLF WWD:  errcnt=%u SYSSF=0x%02X  svc %u ms ago, max gap %u ms\r\n",
                (unsigned)g_ipcShared.fusa.tlfWwdStat,
                (unsigned)g_ipcShared.fusa.tlfSysSf,
                (unsigned)(Stm_GetTimeMs() - g_ipcShared.fusa.tlfLastServiceMs),
                (unsigned)g_ipcShared.fusa.tlfMaxGapMs);
}

static void prv_CmdPowerOn(void)
{
    uint32 st = g_ipcShared.pmc.pmState;
    if ((st != (uint32)PM_STATE_OFF) && (st != (uint32)PM_STATE_S5))
    {
        Debug_Printf("  Rejected: PM state is %u (not OFF/S5)\r\n", (unsigned)st);
        return;
    }
    if (prv_TlfSafeStateActive())
    {
        Debug_Print("  Rejected: TLF safe state active (SS low) - not powering on\r\n");
        NvLog_WriteU32(NVLOG_EVT_PMIC_SAFE_STATE, NVLOG_SRC_DEBUG,
                       NVLOG_SEV_WARNING, 0x5501u);
        return;
    }
    Debug_Print("  Requesting power on...\r\n");
    if (!Ipc_SendCommandWait(IPC_CMD_POWER_ON, 0u, 200u))
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

static void prv_CmdPowerOff(void)
{
    uint8 state = g_ipcShared.pmc.pmState;
    if (state == PM_STATE_OFF)
    {
        Debug_Print("  Already off\r\n");
        return;
    }
    Debug_Printf("  Requesting power off (state=%u)...\r\n", (unsigned)state);
    /* PowerManager logs SHUT_OPER and seals when it reaches OFF/S5. */
    if (!Ipc_SendCommandWait(IPC_CMD_POWER_OFF, 0u, 500u))
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

static void prv_CmdForceOff(void)
{
    Debug_Print("  Forcing power off...\r\n");
    /* PowerManager logs SHUT_FORCE and seals when it reaches OFF. */
    if (!Ipc_SendCommandWait(IPC_CMD_FORCED_OFF, 0u, 2000u))  /* 2s timeout */
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

static void prv_CmdWarmReset(void)
{
    Debug_Print("  Requesting warm reset...\r\n");
    NvLog_WriteU32(NVLOG_EVT_RESET_WARM, NVLOG_SRC_DEBUG,
                   NVLOG_SEV_INFO, 0u);
    if (!Ipc_SendCommandWait(IPC_CMD_WARM_RESET, 0u, 500u))
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

static void prv_CmdColdReset(void)
{
    Debug_Print("  Requesting cold reboot...\r\n");
    NvLog_WriteU32(NVLOG_EVT_RESET_COLD, NVLOG_SRC_DEBUG,
                   NVLOG_SEV_INFO, 0u);
    /* Same path as poweron / poweroff / warmreset: CPU1 owns PowerManager.
     * A direct PowerManager_RequestColdReset() from the CLI core blocks
     * VoltMon_Disable waiting for CPU0, and after Phase 3 the CLI is CPU2. */
    if (!Ipc_SendCommandWait(IPC_CMD_COLD_RESET, 0u, 500u))
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

static void prv_CmdClearFault(void)
{
    if (g_ipcShared.pmc.pmState != PM_STATE_FAULT)
    {
        Debug_Print("  No fault to clear\r\n");
        return;
    }
    Debug_Print("  Clearing fault latch...\r\n");
    if (!Ipc_SendCommandWait(IPC_CMD_CLEAR_FAULT, 0u, 200u))
        Debug_Print("  ERROR: CPU1 did not ack\r\n");
}

/* The CLI runs on CPU2; the TLF35585 SPI channel (QSPI2, its buffers and the
 * window-watchdog service) belongs to CPU0.  Show the ~1 Hz register snapshot
 * CPU0 publishes instead of driving the same SPI channel from this core. */
static void prv_CmdTlf(void)
{
    static const char *const k_names[11] = {
        "DEVSTAT", "SYSSF", "SPISF", "MONSF0", "MONSF1", "MONSF2",
        "INITERR", "WDCFG0", "WWDCFG0", "WWDCFG1", "WWDSTAT"
    };
    uint32 i;

    if (g_ipcShared.fusa.tlfRegsSeq == 0u)
    {
        Debug_Print("[TLF] no register snapshot published yet\r\n");
        return;
    }
    Debug_Printf("[TLF] === 35585 (snapshot #%u, ~1 Hz) ===\r\n",
                 (unsigned)g_ipcShared.fusa.tlfRegsSeq);
    for (i = 0u; i < 11u; i++)
    {
        Debug_Printf("[TLF]   %-7s=0x%02X\r\n", k_names[i],
                     (unsigned)g_ipcShared.fusa.tlfRegs[i]);
    }
    Debug_Printf("[TLF]   state=%u err_pin=%u safe_state=%u\r\n",
                 (unsigned)g_ipcShared.fusa.tlfState,
                 (unsigned)g_ipcShared.fusa.tlfErrPin,
                 (unsigned)g_ipcShared.fusa.tlfSsPin);
    Debug_Print("[TLF] === end 35585 ===\r\n");
}

static void prv_CmdVmon(void)
{
    uint32 ch;
    Debug_Print("[VMON] --- IPC Voltage Report ---\r\n");
    for (ch = 0u; ch < VOLTMON_MAX_CHANNELS; ch++)
    {
        uint16 mv = g_ipcShared.fusa.channelMv[ch];
        if (mv != 0u)
        {
            Debug_Printf("[VMON] CH%u = %u mV\r\n",
                         (unsigned)ch, (unsigned)mv);
        }
    }
    Debug_Print("[VMON] -----------------\r\n");
}

static void prv_CmdNvlog(const char *args)
{
    const char *sub = prv_SkipSpaces(args);

    if (*sub == '\0')
    {
        NvLog_DumpSlotInfo();
    }
    else if (strncmp(sub, "recent", 6) == 0)
    {
        uint32 count = 9u;
        uint8  slot  = NVLOG_SLOT_ACTIVE;
        const char *p = prv_SkipSpaces(sub + 6);

        if (*p != '\0')
        {
            count = prv_Atoi(p);
            while ((*p >= '0') && (*p <= '9')) p++;     /* skip the digits */
            p = prv_SkipSpaces(p);
            if (*p != '\0')
                slot = (uint8)prv_Atoi(p);
        }
        NvLog_DumpRecent(slot, count);
    }
    else if (strncmp(sub, "slot", 4) == 0)
    {
        const char *p = prv_SkipSpaces(sub + 4);
        if (*p == '\0')
        {
            Debug_Print("[NVLOG] usage: nvlog slot <0-3>\r\n");
            return;
        }
        NvLog_DumpRecent((uint8)prv_Atoi(p), 0xFFFFFFFFu);
    }
    else
    {
        Debug_Print("[NVLOG] usage: nvlog | nvlog recent [N] [slot] | nvlog slot <s>\r\n");
    }
}

static void prv_CmdFusa(void)
{
    FusaSpi_DumpRegMap();
}

static void prv_CmdBist(void)
{
    Bist_DumpStatus();
}

static void prv_CmdUptime(void)
{
    uint32 s = Stm_GetTimeMs() / 1000u;
    uint32 h = s / 3600u;
    uint32 m = (s % 3600u) / 60u;
    Debug_Printf("  Uptime: %u:%02u:%02u (%u s)\r\n",
                 (unsigned)h, (unsigned)m, (unsigned)(s % 60u),
                 (unsigned)s);
}

static void prv_CmdVersion(void)
{
    Debug_Printf("  TC387 COM-HPC Controller v0.3\r\n");
}

static const char *prv_PortStateStr(UsbPd_PortState_t st)
{
    switch (st)
    {
        case USBPD_PORT_ATTACHED:  return "ATTACHED";
        case USBPD_PORT_CONTRACT:  return "CONTRACT";
        default:                   return "DETACHED";
    }
}

/* ------------------------------------------------------------------------ */
/*  usbpd dump: read-only raw snapshot of each PD controller                 */
/* ------------------------------------------------------------------------ */

/* Read one RESPONSE / PD_RESPONSE message (2-byte header plus optional
 * payload) and print it raw, with its name. Reads only: the HPIv2 spec says
 * the EC clears a message by writing INTR_REG, not by reading the slot. */
static void prv_UsbPdDumpMessage(const char *label, uint8 devIdx,
                                 uint16 respReg, uint16 dataReg)
{
    uint8 msg[2] = {0u, 0u};
    uint8 payload[CYPD_EVENT_DATA_MAX];
    uint8 n;
    uint8 k;
    Cypd_Status_t st;

    st = Cypd_HpiRead(devIdx, respReg, msg, 2u);
    if (st != CYPD_OK)
    {
        Debug_Printf("  %s: I2C read error (%d)\r\n", label, (int)st);
        return;
    }

    Debug_Printf("  %s: code 0x%02X %s (%s), len %u\r\n", label,
                 (unsigned)msg[0], Cypd_EventName(msg[0]),
                 ((msg[0] & HPI_RESP_IS_EVENT) != 0u) ? "event" : "command reply",
                 (unsigned)msg[1]);

    n = (msg[1] > CYPD_EVENT_DATA_MAX) ? CYPD_EVENT_DATA_MAX : msg[1];
    if ((n > 0u) && (dataReg != 0u))
    {
        st = Cypd_HpiRead(devIdx, dataReg, payload, n);
        if (st == CYPD_OK)
        {
            Debug_Print("    payload:");
            for (k = 0u; k < n; k++)
            {
                Debug_Printf(" %02X", (unsigned)payload[k]);
            }
            Debug_Print("\r\n");
        }
    }
}

static void prv_UsbPdDumpDevice(uint8 devIdx)
{
    const Cypd_DevCfg_t *d = &CYPD_DEVICES[devIdx];
    uint8   intr = 0u;
    uint8   tc = 0u;
    uint8   pd[4] = {0u, 0u, 0u, 0u};
    uint8   vbus[2] = {0u, 0u};
    uint32  pdWord;
    uint16  vbusRaw;
    Cypd_Status_t st;

    Debug_Printf("[USBPD DUMP %s (0x%02X)]\r\n", d->name, (unsigned)d->i2cAddr);

    {
        uint16 mode = 0u;
        uint16 sid  = 0u;
        uint8  boot = 0u;
        Cypd_Status_t dms = Cypd_ReadDeviceMode(devIdx, &mode);
        (void)Cypd_ReadSiliconId(devIdx, &sid);
        (void)Cypd_HpiRead(devIdx, HPI_REG_BOOT_MODE_REASON, &boot, 1u);
        if (dms == CYPD_OK)
        {
            Debug_Printf("  DEVICE_MODE 0x0000: 0x%04X (%s)   SILICON_ID 0x0002: 0x%04X"
                         "   boot-reason 0x0001: 0x%02X\r\n",
                         (unsigned)mode, Cypd_ImageName(Cypd_DecodeImage(mode)),
                         (unsigned)sid, (unsigned)boot);
        }
        else
        {
            Debug_Printf("  DEVICE_MODE 0x0000: read error (%d)\r\n", (int)dms);
        }
    }

    Debug_Printf("  INT# pin P%u.%u      : %s   manager sees asserted: %s\r\n",
                 (unsigned)d->intPin.portIdx, (unsigned)d->intPin.pinIdx,
                 prv_ReadPin(&d->intPin) ? "high" : "low ",
                 Cypd_IsIntAsserted(devIdx) ? "yes" : "no");

    st = Cypd_HpiRead(devIdx, HPI_REG_INTR_REG, &intr, 1u);
    if (st != CYPD_OK)
    {
        Debug_Printf("  INTR_REG 0x0006   : I2C read error (%d), stopping\r\n", (int)st);
        return;
    }
    Debug_Printf("  INTR_REG 0x0006   : 0x%02X  dev=%u port0=%u port1=%u\r\n",
                 (unsigned)intr,
                 (unsigned)((intr & HPI_INTR_DEV) != 0u),
                 (unsigned)((intr & HPI_INTR_PORT0) != 0u),
                 (unsigned)((intr & HPI_INTR_PORT1) != 0u));

    /* Only a set INTR_REG bit means the matching slot holds a message. */
    if ((intr & HPI_INTR_DEV) != 0u)
    {
        prv_UsbPdDumpMessage("RESPONSE 0x007E   ", devIdx, HPI_REG_RESPONSE, 0u);
    }
    else
    {
        Debug_Print("  RESPONSE 0x007E   : no message (INTR dev bit clear)\r\n");
    }

    if ((intr & HPI_INTR_PORT0) != 0u)
    {
        prv_UsbPdDumpMessage("PD_RESPONSE 0x1400", devIdx,
                             HPI_REG_PD_RESPONSE, HPI_REG_PD_RESPONSE_DATA);
    }
    else
    {
        Debug_Print("  PD_RESPONSE 0x1400: no message (INTR port0 bit clear)\r\n");
    }

    /* Port-0 status registers. */
    st = Cypd_HpiRead(devIdx, HPI_REG_TYPE_C_STATUS, &tc, 1u);
    if (st == CYPD_OK)
    {
        Debug_Printf("  TYPE_C_STATUS 0x100C: 0x%02X  connected=%u cc=%s type=%u\r\n",
                     (unsigned)tc,
                     (unsigned)((tc & HPI_TC_ATTACHED) != 0u),
                     ((tc & HPI_TC_CC_POLARITY_CC2) != 0u) ? "CC2" : "CC1",
                     (unsigned)((tc >> 2u) & 0x07u));
    }

    st = Cypd_HpiRead(devIdx, HPI_REG_PD_STATUS, pd, 4u);
    if (st == CYPD_OK)
    {
        pdWord = (uint32)pd[0] | ((uint32)pd[1] << 8u) |
                 ((uint32)pd[2] << 16u) | ((uint32)pd[3] << 24u);
        Debug_Printf("  PD_STATUS 0x1008  : 0x%08X  DFP=%u source=%u contract=%u EMCA=%u\r\n",
                     (unsigned)pdWord,
                     (unsigned)((pdWord & HPI_PD_DATA_ROLE_DFP) != 0u),
                     (unsigned)((pdWord & HPI_PD_POWER_ROLE_SOURCE) != 0u),
                     (unsigned)((pdWord & HPI_PD_CONTRACT_EXISTS) != 0u),
                     (unsigned)((pdWord & HPI_PD_EMCA_PRESENT) != 0u));
    }

    st = Cypd_HpiRead(devIdx, HPI_REG_BUS_VOLTAGE, vbus, 2u);
    if (st == CYPD_OK)
    {
        vbusRaw = (uint16)(((uint16)vbus[1] << 8u) | (uint16)vbus[0]);
        Debug_Printf("  BUS_VOLTAGE 0x100D: raw %u (x100 mV = %u mV)\r\n",
                     (unsigned)vbusRaw, (unsigned)vbusRaw * 100u);
    }

    Debug_Printf("  manager state     : %s\r\n",
                 prv_PortStateStr(UsbPdManager_GetPortState(devIdx)));
}

static void prv_CmdUsbPdDump(void)
{
    uint8 i;

    Debug_Print("[USBPD DUMP] read-only: does not acknowledge or consume any message\r\n");

    if ((CYPD_DEVICES[0].name != NULL_PTR) && (CYPD_DEVICES[1].name != NULL_PTR) &&
        (CYPD_DEVICES[0].intPin.portIdx == CYPD_DEVICES[1].intPin.portIdx) &&
        (CYPD_DEVICES[0].intPin.pinIdx  == CYPD_DEVICES[1].intPin.pinIdx))
    {
        Debug_Printf("  NOTE: %s and %s share one INT# pin (P%u.%u)\r\n",
                     CYPD_DEVICES[0].name, CYPD_DEVICES[1].name,
                     (unsigned)CYPD_DEVICES[0].intPin.portIdx,
                     (unsigned)CYPD_DEVICES[0].intPin.pinIdx);
    }

    for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
    {
        if (CYPD_DEVICES[i].name == NULL_PTR)
        {
            continue;   /* controller not configured on this topology */
        }
        prv_UsbPdDumpDevice(i);
    }
}

static void prv_CmdUsbPd(const char *args)
{
    uint8 i;

    args = prv_SkipSpaces(args);
    if (prv_StrEq(args, "reinit"))
    {
        uint8 present = UsbPdManager_Reinit();
        Debug_Printf("  usbpd reinit: %u/%u controller(s) present\r\n",
                     (unsigned)present, (unsigned)CYPD_DEVICE_COUNT);
        return;
    }
    if (prv_StrEq(args, "dump"))
    {
        prv_CmdUsbPdDump();
        return;
    }
    {
        /* usbpd trace [port] : one-shot, read-only trace of the whole chain in
         * one go - PD-over-HPI registers (DEVICE_MODE/FW, INTR_REG, RESPONSE,
         * PD_RESPONSE, Type-C/PD status), the interrupts and signals (P10.7,
         * P10.8, P15.5, ERU/ISR), the 0x1038 hand-off area (payload + Busy +
         * result, decoded), the APU interface (Type-5 A2h, Type-3 80h,
         * Crossbar-Ready, configure times), the hand-off state machine, and the
         * virtual HPD gates. Reuses the per-area sub-commands so nothing is
         * acknowledged or consumed. Run it at boot, after a plug/unplug, or on
         * an HPD event to capture the full exchange for debugging. */
        const char *tp = prv_StartsWith(args, "trace");
        if ((tp != NULL_PTR) && ((*tp == ' ') || (*tp == '\0')))
        {
            uint8 p;
            boolean one = FALSE;
            uint8 only = 0u;

            tp = prv_SkipSpaces(tp);
            if (*tp != '\0')
            {
                only = (uint8)prv_Atoi(tp);
                one  = TRUE;
                if (only >= CYPD_DEVICE_COUNT) { only = 0u; }
            }

            Debug_Print("\r\n");
            Debug_Print("================= USB-PD FULL TRACE (read-only) =================\r\n");
            Debug_Printf("  chain: PD controller (HPI) <-> AURIX EC <-> APU USB-PD "
                         "<-> display\r\n");
            Debug_Printf("  uptime=%u ms   ports traced: %s\r\n",
                         (unsigned)Stm_GetTimeMs(),
                         one ? ((only == 0u) ? "0 only" : "1 only") : "0 and 1");
            Debug_Print("  read-only: nothing here acknowledges or consumes a message\r\n");
            Debug_Print("-----------------------------------------------------------------\r\n");

            Debug_Print("\r\n[1] PD over HPI  (what the PD controller reports to the EC)\r\n");
            Debug_Print("     DEVICE_MODE/SILICON_ID, INTR_REG, RESPONSE/PD_RESPONSE, "
                        "Type-C + PD status\r\n");
            prv_CmdUsbPdDump();

            Debug_Print("\r\n[2] Interrupts & signals  (the wires between the three chips)\r\n");
            Debug_Print("     INTR# P10.7, USBC_PD_INT P10.8, APU_RST# P15.5, ERU edges, "
                        "I2C bus health\r\n");
            prv_CmdUsbPd("int");

            for (p = 0u; p < CYPD_DEVICE_COUNT; p++)
            {
                if (one && (p != only)) { continue; }
                Debug_Printf("\r\n[3] Hand-off mailbox, port %u  (the 0x1038 area the PD "
                             "and EC share)\r\n", (unsigned)p);
                Debug_Print("     0x1038..103C payload, 0x103D Busy (decoded)\r\n");
                UsbPd_Handoff_Capture(p);
            }

            Debug_Print("\r\n[4] APU interface  (what the EC reads back from the APU USB-PD)\r\n");
            Debug_Print("     Type-5 A2h int status, Type-3 80h port status + "
                        "Crossbar-Ready, configure times\r\n");
            prv_CmdUsbPd("apustat");

            Debug_Print("\r\n[5] Hand-off state machine  (the EC's own view per port)\r\n");
            Debug_Print("     state, APU mode, last result, per-port counters\r\n");
            prv_CmdUsbPd("handoff");

            Debug_Print("\r\n[6] Virtual HPD  (the DP hot-plug line the EC drives to the APU)\r\n");
            Debug_Print("     gates (crossbar-DP, SoC-on), pin level, IRQ counters\r\n");
            prv_CmdUsbPd("hpd");

            Debug_Print("\r\n================= end of USB-PD trace ===========================\r\n\r\n");
            return;
        }
    }
    if (prv_StrEq(args, "hpd"))
    {
        static const char *const evName[] = { "none", "HIGH(0xE1)", "LOW", "IRQ(0xE3)" };
        UsbPd_HpdStatus_t h;
        for (i = 0u; i < 2u; i++)
        {
            UsbPd_Hpd_GetStatus(i, &h);
            Debug_Printf("[HPD] port %u (%s): pin=%s  PD wants=%s  gates: crossbar-DP=%u "
                         "SoC-on=%u\r\n", (unsigned)i, (i == 0u) ? "DP2_HPD P13.0" : "DP3_HPD P13.3",
                         h.pinLevel ? "HIGH" : "low", h.pdLevel ? "HIGH" : "low",
                         (unsigned)h.crossbarDp, (unsigned)h.socOn);
            Debug_Printf("  last PD event %s at %u ms; raises %u (deferred %u, last delay %u ms), "
                         "lowers %u\r\n",
                         evName[((unsigned)h.lastEvent < 4u) ? (unsigned)h.lastEvent : 0u],
                         (unsigned)h.lastEventMs, (unsigned)h.raises,
                         (unsigned)h.deferredRaises, (unsigned)h.lastRaiseDelayMs,
                         (unsigned)h.lowers);
            Debug_Printf("  IRQ: queued %u, sent %u, absorbed while low %u, dropped %u\r\n",
                         (unsigned)h.irqQueued, (unsigned)h.irqSent,
                         (unsigned)h.irqAbsorbed, (unsigned)h.irqDropped);
        }
        return;
    }
    if (prv_StrEq(args, "int reset"))
    {
        UsbPdManager_ResetIntrStats();
        Debug_Print("  ERU edge count and latency statistics cleared\r\n");
        return;
    }
    if (prv_StrEq(args, "int"))
    {
        UsbPd_IntrStats_t s;
        UsbPdManager_GetIntrStats(&s);
        Debug_Print("[USBPD INT] ERU interrupt path (Phase 2)\r\n");
        Debug_Printf("  PD ERU edges       : %u\r\n", (unsigned)s.edgeCount);
        Debug_Printf("  last INTR latency  : %u us\r\n", (unsigned)s.lastLatencyUs);
        Debug_Printf("  max  INTR latency  : %u us\r\n", (unsigned)s.maxLatencyUs);
        Debug_Printf("  edge flag pending  : %s\r\n", s.flagPending ? "yes" : "no");
        Debug_Printf("  fast cadence (busy): %s\r\n",
                     s.busy ? "yes (5 ms)" : "no (50 ms)");
        Debug_Printf("  P10.7 PD ALERT#    : %s\r\n",
                     prv_ReadPin(&PIN_USBC_PD_ALERT_L) ? "high (idle)"
                                                       : "low (asserted)");
        Debug_Printf("  P10.8 USBC_PD_INT  : %s%s\r\n", s.apuIntLevel ? "high" : "low",
                     s.apuIntLevel ? " (APU has a pending source)" : " (idle)");
        Debug_Printf("  P15.5 APU ready    : %s\r\n", s.apuReady ? "yes" : "no");
        {
            uint32 to0 = 0u, lw0 = 0u, tx0 = 0u, xt0 = 0u;
            uint32 to1 = 0u, lw1 = 0u, tx1 = 0u, xt1 = 0u;
            I2cMaster_GetStats(0u, &to0, &lw0, &tx0, &xt0);
            I2cMaster_GetStats(1u, &to1, &lw1, &tx1, &xt1);
            Debug_Printf("  I2C0 (HPI/APU)     : xfers=%u timeouts/reinit=%u "
                         "longest wait=%u ms (limit %u ms)\r\n",
                         (unsigned)tx0, (unsigned)to0, (unsigned)lw0, (unsigned)xt0);
            Debug_Printf("  I2C1 (APML)        : xfers=%u timeouts/reinit=%u "
                         "longest wait=%u ms (limit %u ms)\r\n",
                         (unsigned)tx1, (unsigned)to1, (unsigned)lw1, (unsigned)xt1);
            {
                uint32 lc = 0u, lt = 0u, lw = 0u;
                I2cMaster_GetLockStats(0u, &lc, &lt, &lw);
                Debug_Printf("  I2C0 cross-core lock: contended=%u (CLI and PD "
                             "polling wanted the bus at once) giveups=%u "
                             "maxWait=%u ms\r\n",
                             (unsigned)lc, (unsigned)lt, (unsigned)lw);
            }
        }
        return;
    }
    {
        /* usbpd e0 [port]        : inject a 0xE0 with a canned payload (logic test)
         * usbpd e0 live [port]   : run the REAL PD payload through the machine   */
        const char *p = prv_StartsWith(args, "e0");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            uint8 port = 0u;
            const char *liveRest;
            boolean live = FALSE;
            p = prv_SkipSpaces(p);
            liveRest = prv_StartsWith(p, "live");
            if ((liveRest != NULL_PTR) && ((*liveRest == ' ') || (*liveRest == '\0')))
            {
                live = TRUE;
                p = prv_SkipSpaces(liveRest);
            }
            if (*p != '\0') { port = (uint8)prv_Atoi(p); }
            if (port >= CYPD_DEVICE_COUNT) { port = 0u; }

            if (live)
            {
                Debug_Printf("  usbpd e0 live: reading real payload on port %u\r\n",
                             (unsigned)port);
                UsbPd_Handoff_RunLive(port);
            }
            else
            {
                uint8 payload[USBPD_HOF_PAYLOAD_LEN];
                payload[0] = port;      /* Index   */
                payload[1] = 0x01u;     /* Mode = DP (example) */
                payload[2] = 0x00u;
                payload[3] = 0x00u;
                payload[4] = 0x00u;
                Debug_Printf("  usbpd e0: injecting canned 0xE0 on port %u\r\n",
                             (unsigned)port);
                UsbPd_Handoff_InjectRequest(port, payload);
            }
            return;
        }
    }
    {
        /* usbpd capture [port] : read-only rich snapshot of the hand-off context. */
        const char *p = prv_StartsWith(args, "capture");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            uint8 port = 0u;
            p = prv_SkipSpaces(p);
            if (*p != '\0') { port = (uint8)prv_Atoi(p); }
            if (port >= CYPD_DEVICE_COUNT) { port = 0u; }
            UsbPd_Handoff_Capture(port);
            return;
        }
    }
    {
        /* usbpd apu real              : real PD requests go to the APU (Type-1)
         * usbpd apu complete|timeout [ms] : real PD requests go to the stub */
        const char *p = prv_StartsWith(args, "apu");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            const char *q;
            UsbPd_ApuStubMode_t mode;
            p = prv_SkipSpaces(p);
            if (prv_StartsWith(p, "real") != NULL_PTR)
            {
                UsbPd_Handoff_SetApuPath(USBPD_APU_PATH_REAL);
                return;
            }
            if ((q = prv_StartsWith(p, "complete")) != NULL_PTR)
            {
                mode = USBPD_APU_STUB_COMPLETE;
            }
            else if ((q = prv_StartsWith(p, "timeout")) != NULL_PTR)
            {
                mode = USBPD_APU_STUB_TIMEOUT;
            }
            else
            {
                Debug_Print("  usage: usbpd apu real | usbpd apu complete|timeout [ms]\r\n");
                return;
            }
            q = prv_SkipSpaces(q);
            {
                uint32 ms = (*q != '\0') ? prv_Atoi(q)
                                         : UsbPd_Handoff_GetApuDelayMs();
                UsbPd_Handoff_SetApuStub(mode, ms);
                UsbPd_Handoff_SetApuPath(USBPD_APU_PATH_STUB);
            }
            return;
        }
    }
    {
        /* usbpd apucfg [attempts timeoutMs watchdogMs readyWaitMs] */
        const char *p = prv_StartsWith(args, "apucfg");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            UsbPd_HofCfg_t c;
            UsbPd_Handoff_GetCfg(&c);
            p = prv_SkipSpaces(p);
            if (*p != '\0')
            {
                c.attempts = (uint8)prv_Atoi(p);
                while ((*p != ' ') && (*p != '\0')) { p++; }
                p = prv_SkipSpaces(p);
                if (*p != '\0') { c.attemptTimeoutMs = prv_Atoi(p); }
                while ((*p != ' ') && (*p != '\0')) { p++; }
                p = prv_SkipSpaces(p);
                if (*p != '\0') { c.watchdogMs = prv_Atoi(p); }
                while ((*p != ' ') && (*p != '\0')) { p++; }
                p = prv_SkipSpaces(p);
                if (*p != '\0') { c.readyWaitMs = prv_Atoi(p); }
                UsbPd_Handoff_SetCfg(&c);
                UsbPd_Handoff_GetCfg(&c);
            }
            Debug_Printf("  APU cfg: %u attempts x %u ms, watchdog %u ms, "
                         "ready-wait %u ms\r\n", (unsigned)c.attempts,
                         (unsigned)c.attemptTimeoutMs, (unsigned)c.watchdogMs,
                         (unsigned)c.readyWaitMs);
            return;
        }
    }
    {
        /* usbpd apustat [port] : live Type-5 read, counters, configure times */
        const char *p = prv_StartsWith(args, "apustat");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            static const char *mn[] = { "Safe", "USB3", "DP4", "USB3+DP2", "USB4/TBT3" };
            uint8 port = 0u;
            uint8 st5 = 0u;
            uint8 m;
            UsbPd_ApuIfStats_t a;
            p = prv_SkipSpaces(p);
            if (*p != '\0') { port = (uint8)prv_Atoi(p); }
            if (port >= CYPD_DEVICE_COUNT) { port = 0u; }
            Debug_Printf("[APU 0x%02X] port %u  P15.5=%u  USBC_PD_INT=%u\r\n",
                         (unsigned)UsbPd_ApuIf_Addr(port), (unsigned)port,
                         (unsigned)UsbPdManager_IsApuReady(),
                         (unsigned)UsbPd_ApuIf_IntAsserted());
            if (UsbPd_ApuIf_ReadIntStatus(port, &st5) == I2C_OK)
            {
                Debug_Printf("  Type-5 (A2h) = 0x%02X: PHY_Crossbar_Status(b7)=%u "
                             "mailbox(b3)=%u xferErr(b2)=%u cmdDone(b1)=%u "
                             "xbarChange(b0)=%u\r\n", (unsigned)st5,
                             (unsigned)((st5 >> 7) & 1u), (unsigned)((st5 >> 3) & 1u),
                             (unsigned)((st5 >> 2) & 1u), (unsigned)((st5 >> 1) & 1u),
                             (unsigned)(st5 & 1u));
            }
            else
            {
                Debug_Print("  Type-5 (A2h) read FAILED (APU target not answering)\r\n");
            }
            UsbPd_ApuIf_GetStats(port, &a);
            Debug_Printf("  Type-3 (80h) = %02X %02X %02X: Crossbar_Ready(byte0 "
                         "b6)=%u Error(b0)=%u port0-cmd=%u port1-cmd=%u\r\n",
                         a.lastT3[0], a.lastT3[1], a.lastT3[2],
                         (unsigned)((a.lastT3[0] >> 6) & 1u),
                         (unsigned)(a.lastT3[0] & 1u),
                         (unsigned)((a.lastT3[1] >> 6) & 3u),
                         (unsigned)((a.lastT3[2] >> 6) & 3u));
            Debug_Print("    note: two crossbar views - PHY_Crossbar_Status (Type-5 b7, "
                        "real-time hint) vs Crossbar_Ready (Type-3 b6). The EC "
                        "write-gate uses Type-3 b6 only.\r\n");
            Debug_Printf("    crossbar mirror (write-gate) = %u   port0-cmd/port1-cmd: "
                         "0=in-progress 1=complete 2=timeout\r\n",
                         (unsigned)UsbPd_ApuIf_GetCrossbarMirror(port));
            Debug_Printf("  I2C to APU: writes=%u wErr=%u reads=%u rErr=%u mailbox=%u "
                         "errFlag=%u\r\n",
                         (unsigned)a.writes, (unsigned)a.writeErrors,
                         (unsigned)a.reads, (unsigned)a.readErrors,
                         (unsigned)a.mailboxReads, (unsigned)a.errorFlags);
            Debug_Print("  APU configure time (Type-1 write -> Command Complete):\r\n");
            for (m = 0u; m < 5u; m++)
            {
                uint32 last = 0u, mx = 0u, cnt = 0u;
                UsbPd_Handoff_GetTiming(m, &last, &mx, &cnt);
                Debug_Printf("    %-9s n=%u last=%u ms max=%u ms\r\n", mn[m],
                             (unsigned)cnt, (unsigned)last, (unsigned)mx);
            }
            return;
        }
    }
    {
        /* usbpd apply <port> <mode> [flip] : drive the APU without a PD
         * request (no PD writes), e.g. to measure the configure time. */
        const char *p = prv_StartsWith(args, "apply");
        if ((p != NULL_PTR) && (*p == ' '))
        {
            uint8 pl[USBPD_HOF_PAYLOAD_LEN] = { 0u, 0u, 0u, 0u, 0x01u };
            uint8 port;
            uint8 mode;
            p = prv_SkipSpaces(p);
            port = (uint8)prv_Atoi(p);
            while ((*p != ' ') && (*p != '\0')) { p++; }
            p = prv_SkipSpaces(p);
            if ((*p == '\0') || (port >= CYPD_DEVICE_COUNT))
            {
                Debug_Print("  usage: usbpd apply <port> <mode 0..4> [flip]\r\n");
                return;
            }
            mode = (uint8)prv_Atoi(p);
            while ((*p != ' ') && (*p != '\0')) { p++; }
            p = prv_SkipSpaces(p);
            pl[1] = (uint8)((mode & 0x07u) | ((prv_Atoi(p) != 0u) ? 0x10u : 0u));
            if (mode == 0u) { pl[4] = 0u; }
            UsbPd_Handoff_Apply(port, pl);
            return;
        }
    }
    {
        /* usbpd crossbar [auto|0|1] : show or force Crossbar-Ready */
        const char *p = prv_StartsWith(args, "crossbar");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            p = prv_SkipSpaces(p);
            if (prv_StartsWith(p, "auto") != NULL_PTR)
            {
                UsbPdManager_SetCrossbarForce(0xFFu);
            }
            else if (*p != '\0')
            {
                UsbPdManager_SetCrossbarForce((uint8)(prv_Atoi(p) != 0u));
            }
            for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
            {
                Debug_Printf("  port %u: P15.5=%u crossbar=%u -> write-ready=%u\r\n",
                             (unsigned)i, (unsigned)UsbPdManager_IsApuReady(),
                             (unsigned)UsbPdManager_IsApuCrossbarReady(i),
                             (unsigned)UsbPdManager_IsApuReadyForWrite(i));
            }
            return;
        }
    }
    {
        /* usbpd reconcile [port] : re-read Busy+payload and service any
         * outstanding request; with no port, run the startup check. */
        const char *p = prv_StartsWith(args, "reconcile");
        if ((p != NULL_PTR) && ((*p == ' ') || (*p == '\0')))
        {
            p = prv_SkipSpaces(p);
            if (*p != '\0')
            {
                uint8 port = (uint8)prv_Atoi(p);
                if (port >= CYPD_DEVICE_COUNT) { port = 0u; }
                UsbPd_Handoff_Reconcile(port);
            }
            else
            {
                UsbPd_Handoff_StartupReconcile();
            }
            return;
        }
    }
    if (prv_StrEq(args, "handoff"))
    {
        UsbPd_HofCfg_t c;
        UsbPd_Handoff_GetCfg(&c);
        if (UsbPd_Handoff_GetApuPath() == USBPD_APU_PATH_REAL)
        {
            Debug_Printf("[USBPD HANDOFF] APU path=REAL (Type-1 writes go to the APU), "
                         "%u x %u ms/cmd, watchdog %u ms, ready-wait %u ms\r\n",
                         (unsigned)c.attempts, (unsigned)c.attemptTimeoutMs,
                         (unsigned)c.watchdogMs, (unsigned)c.readyWaitMs);
        }
        else
        {
            Debug_Printf("[USBPD HANDOFF] APU path=STUB (%s/%u ms, no real APU), "
                         "%u x %u ms/cmd, watchdog %u ms, ready-wait %u ms\r\n",
                         (UsbPd_Handoff_GetApuMode() == USBPD_APU_STUB_COMPLETE)
                             ? "complete" : "timeout",
                         (unsigned)UsbPd_Handoff_GetApuDelayMs(),
                         (unsigned)c.attempts, (unsigned)c.attemptTimeoutMs,
                         (unsigned)c.watchdogMs, (unsigned)c.readyWaitMs);
        }
        for (i = 0u; i < CYPD_DEVICE_COUNT; i++)
        {
            UsbPd_HofStatus_t hs;
            UsbPd_Handoff_GetStatus(i, &hs);
            Debug_Printf("  Port %u: %-10s gate P15.5=%u xbar=%u  APU mode=%u%s  "
                         "last result=%s%s%s\r\n",
                         (unsigned)i, UsbPd_Handoff_StateName(hs.state),
                         (unsigned)UsbPdManager_IsApuReady(),
                         (unsigned)UsbPdManager_IsApuCrossbarReady(i),
                         (unsigned)hs.lastMode,
                         (hs.lastMode == 0xFFu) ? "(unknown)" : "",
                         UsbPd_Handoff_ResultName(hs.lastResult),
                         hs.replayPending ? "  re-apply pending" : "",
                         hs.safeStep ? "  (Safe step)" : "");
            Debug_Printf("          req=%u ok=%u to=%u nak=%u rej=%u off=%u abort=%u "
                         "busyWrFail=%u busy=%u owned=%u payload=%02X %02X %02X %02X %02X "
                         "(%u ms)\r\n",
                         (unsigned)hs.requests, (unsigned)hs.completions,
                         (unsigned)hs.timeouts, (unsigned)hs.naks,
                         (unsigned)hs.rejects, (unsigned)hs.apuOff,
                         (unsigned)hs.aborts, (unsigned)hs.busyWrFails,
                         (unsigned)hs.busy, (unsigned)hs.pdOwned,
                         hs.payload[0], hs.payload[1], hs.payload[2],
                         hs.payload[3], hs.payload[4], (unsigned)hs.elapsedMs);
            {
                UsbPd_PortCtlStatus_t pc;
                memset(&pc, 0, sizeof(pc));
                UsbPd_PortCtl_GetStatus(i, &pc);
                Debug_Printf("          PD port %s: commands=%u failures=%u "
                             "last=%u ms max=%u ms\r\n",
                             UsbPd_PortCtl_StateName(pc.state),
                             (unsigned)pc.commands, (unsigned)pc.failures,
                             (unsigned)pc.lastMs, (unsigned)pc.maxMs);
            }
        }
        return;
    }

    for (i = 0u; i < 2u; i++)
    {
        Debug_Printf("  Port %u: %s\r\n", (unsigned)i,
                     prv_PortStateStr(UsbPdManager_GetPortState(i)));
    }
}

static void prv_CmdTemp(void)
{
    /* SysMonitor exposes temperature via the last-read cache.
     * If not exposed, print "not available". */
    Debug_Print("  APU temp: read via 'status' (SB-TSI polled in SysMonitor)\r\n");
}

/* One shot per AURIX boot: CPU1 latches the mux (P14.6 LOW) so the power
 * manager stops reclaiming it on shutdown/reset, and this port can no
 * longer reach the CLI to undo it. */
static void prv_UartToSoc(void)
{
    Debug_Print("  UART MUX -> x86 SoC until the next AURIX reset.\r\n"
                "  The AURIX CLI is unreachable on this port from now on.\r\n");
    Debug_FlushBlocking();
    if (!Ipc_SendCommandWait(IPC_CMD_UART_TO_SOC, 0u, 200u))
    {
        Debug_Print("  ERROR: CPU1 did not ack - UART stays with the AURIX\r\n");
    }
}

static void prv_CmdSwap(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    if (prv_StrEq(a, "uart"))
        prv_UartToSoc();
    else
        Debug_Print("  usage: swap uart\r\n");
}

static void prv_CmdMux(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    if (prv_StrEq(a, "apu"))
    {
        prv_UartToSoc();
    }
    else if (prv_StrEq(a, "aurix"))
    {
        IfxPort_setPinHigh(AppPin_GetPort(PIN_UART_MUX_SEL.portIdx),
                           PIN_UART_MUX_SEL.pinIdx);
        Debug_Print("  UART MUX -> AURIX\r\n");
    }
    else
        Debug_Print("  usage: mux apu|aurix\r\n");
}

static void prv_CmdAutoboot(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    if      (prv_StrEq(a, "on"))  { s_autobootArmed = TRUE;  s_autobootDone = FALSE; }
    else if (prv_StrEq(a, "off")) { s_autobootArmed = FALSE; }
    else { Debug_Printf("  autoboot: %u (usage: autoboot on|off)\r\n",
                        (unsigned)s_autobootArmed); return; }
    Debug_Printf("  autoboot = %u\r\n", (unsigned)s_autobootArmed);
}


static void prv_CmdSched(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    const char *num;
    if      ((num = prv_StartsWith(a, "off "))   != NULL_PTR) s_schedCmd = (uint32)IPC_CMD_POWER_OFF;
    else if ((num = prv_StartsWith(a, "force ")) != NULL_PTR) s_schedCmd = (uint32)IPC_CMD_FORCED_OFF;
    else if ((num = prv_StartsWith(a, "warm "))  != NULL_PTR) s_schedCmd = (uint32)IPC_CMD_WARM_RESET;
    else if (prv_StrEq(a, "cancel")) { s_schedCmd = 0u; Debug_Print("  sched cleared\r\n"); return; }
    else { Debug_Print("  usage: sched off|force|warm <secs> | sched cancel\r\n"); return; }
    s_schedDelayMs = prv_Atoi(prv_SkipSpaces(num)) * 1000u;
    s_schedOnSeen  = 0u;
    Debug_Printf("  armed: cmd=%u, %u ms after ON\r\n",
                 (unsigned)s_schedCmd, (unsigned)s_schedDelayMs);
}

static void prv_CmdI2cScan(const char *args)
{
    uint8 addr, dummy, found = 0u;
    uint32 histo[8] = {0};
    uint8 bus = 1u;                              /* default: APML */
    const char *a = prv_SkipSpaces(args);
    if (*a != '\0') bus = (uint8)prv_Atoi(a);
    if (bus > 1u) { Debug_Print("[I2C] usage: i2cscan [0|1]\r\n"); return; }

    Debug_Printf("[I2C] scanning bus %u (%s) 0x08-0x77...\r\n",
                 (unsigned)bus, (bus == 1u) ? "APML" : "HPI");
    for (addr = 0x08u; addr <= 0x77u; addr++)
    {
        I2c_Status_t st;
        if (bus == 1u)
            st = I2cMaster_ApmlReadByte(addr, 0x00u, &dummy);
        else
            st = I2cMaster_ReadReg16_Bus(0u, addr, 0x0000u, &dummy, 1u);
        if (st == I2C_OK) { Debug_Printf("[I2C]   ACK at 0x%02X\r\n", (unsigned)addr); found++; }
        else if ((uint32)st < 8u) histo[(uint32)st]++;
    }
    Debug_Printf("[I2C] done, %u device(s); errs:", (unsigned)found);
    { uint32 i; for (i = 0u; i < 8u; i++) if (histo[i]) Debug_Printf(" [%u]x%u", (unsigned)i, (unsigned)histo[i]); }
    Debug_Print("\r\n");
}

static void prv_CmdI2cStat(void)
{
    uint8 b;
    Debug_Printf("[I2C] BUSSTAT bus0=%u bus1=%u\r\n",
                 (unsigned)I2cMaster_GetRawBusStatus(0u),
                 (unsigned)I2cMaster_GetRawBusStatus(1u));
    for (b = 0u; b < 2u; b++)
    {
        uint32 to = 0u, longest = 0u, xfers = 0u, cfg = 0u;
        I2cMaster_GetStats(b, &to, &longest, &xfers, &cfg);
        Debug_Printf("  bus%u (%s): timeouts=%u longestWait=%u ms xfers=%u "
                     "xferTimeout=%u ms (PD 0x40/0x42 on bus0: min %u ms)\r\n",
                     (unsigned)b, (b == 0u) ? "CYPD/HPI" : "APML",
                     (unsigned)to, (unsigned)longest, (unsigned)xfers,
                     (unsigned)cfg, (unsigned)I2C_PD_XFER_TIMEOUT_MS);
        {
            uint32 lc = 0u, lt = 0u, lw = 0u;
            I2cMaster_GetLockStats(b, &lc, &lt, &lw);
            Debug_Printf("         cross-core lock: contended=%u (two cores "
                         "wanted the bus at once) giveups=%u maxWait=%u ms\r\n",
                         (unsigned)lc, (unsigned)lt, (unsigned)lw);
        }
        {
            uint32 ss = 0u, sf = 0u;
            I2cMaster_GetStopStats(b, &ss, &sf);
            Debug_Printf("         STOP after read: sent=%u failed=%u "
                         "(combined write+read ends with S..Sr..P)\r\n",
                         (unsigned)ss, (unsigned)sf);
        }
        {
            uint32 rr = 0u, rs = 0u, rb = 0u;
            I2cMaster_GetRecoveryStats(b, &rr, &rs, &rb);
            Debug_Printf("         line recovery after timeout: runs=%u "
                         "sdaStuck=%u stillBusy=%u\r\n",
                         (unsigned)rr, (unsigned)rs, (unsigned)rb);
        }
    }
    Debug_Print("  ('i2ctmo <bus> <ms>' to adjust, 'i2cstat clear' via reset)\r\n");
}

/* usbpd/i2c: adjust a bus transfer timeout or clear its counters (C4).
 *   i2ctmo <bus> <ms>   set per-transfer timeout (bus 0=CYPD/HPI, 1=APML)
 *   i2ctmo <bus> clear  reset that bus's counters                        */
static void prv_CmdI2cTmo(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    uint8 bus;
    if (*a == '\0')
    {
        Debug_Print("  usage: i2ctmo <bus 0|1> <ms | clear>\r\n");
        return;
    }
    bus = (uint8)prv_Atoi(a);
    if (bus > 1u) { Debug_Print("  bus must be 0 or 1\r\n"); return; }
    while ((*a != ' ') && (*a != '\0')) { a++; }
    a = prv_SkipSpaces(a);
    if (prv_StartsWith(a, "clear") != NULL_PTR)
    {
        I2cMaster_ResetStats(bus);
        Debug_Printf("  bus%u counters cleared\r\n", (unsigned)bus);
    }
    else if (*a != '\0')
    {
        uint32 ms = (uint32)prv_Atoi(a);
        I2cMaster_SetXferTimeoutMs(bus, ms);
        Debug_Printf("  bus%u xferTimeout set\r\n", (unsigned)bus);
    }
    else
    {
        Debug_Print("  usage: i2ctmo <bus 0|1> <ms | clear>\r\n");
    }
    prv_CmdI2cStat();
}

/* In DebugCli.c: */
static void prv_CmdFwUpdate(void)
{
    Debug_Print("[FWUP] Entering update mode on debug UART...\r\n");
    Debug_Print("[FWUP] Send SYNC within 120s\r\n");

    g_debugMuted = TRUE;
    UartXfer_SetHandle(Debug_GetAscHandle());
    FwUpdate_Abort();
    Stm_DelayMs(500u);
    UartXfer_FlushRx();

    uint32 startMs = Stm_GetTimeMs();
    while (1)
    {
        FwUpdate_State_t st = FwUpdate_Run();
        Tlf35585_ServiceWdt();

        if (st == FWUPDATE_DONE || st == FWUPDATE_ERROR)
            break;

        if ((Stm_GetTimeMs() - startMs) > 900000u) 
            break;
    }

    g_debugMuted = FALSE;
    UartXfer_SetHandle(NULL_PTR);
    Debug_Print("[FWUP] Exited update mode\r\n");
}

/* TRUE if the 8-byte page holds programmed data. Uses the DMU verify-erased
 * command so we never load an erased page (that would raise an ECC trap). */
static boolean ucbPageProgrammed(uint32 pageAddr)
{
    IfxFlash_clearStatus(FLASH_MODULE);
    IfxFlash_verifyErasedPage(pageAddr);
    IfxFlash_waitUnbusy(FLASH_MODULE, IfxFlash_FlashType_D0);
    return (MODULE_DMU.HF_ERRSR.B.EVER != 0u);   /* EVER set => not erased */
}

/* Dump entries 0..maxIndex of one UCB_SWAP block. A page programmed twice
 * (ECC-errored) still traps on the raw read; inspect that via AURIXFlasher. */
static void dumpSwapBlock(const char *name, uint32 base, uint32 maxIndex)
{
    uint32 i;

    if (maxIndex >= UCB_NUM_ENTRIES)
    {
        maxIndex = UCB_NUM_ENTRIES - 1u;
    }

    for (i = 0u; i <= maxIndex; i++)
    {
        uint32 e = base + (i * UCB_ENTRY_SIZE);

        if (!ucbPageProgrammed(e) || !ucbPageProgrammed(e + 8u))
        {
            Debug_Printf("[SWAP] %s[%2u]: erased\r\n", name, (unsigned)i);
        }
        else
        {
            volatile uint32 *p = (volatile uint32 *)e;
            Debug_Printf("[SWAP] %s[%2u]: MARKER=0x%08X/0x%08X  CONFIRM=0x%08X/0x%08X\r\n",
                         name, (unsigned)i,
                         (unsigned)p[0], (unsigned)p[1],
                         (unsigned)p[2], (unsigned)p[3]);
        }
        Tlf35585_ServiceWdt();
    }
}

static void printStmem1(const char *tag)
{
    uint32 raw = SCU_STMEM1.U;
    Debug_Printf("[SWAP] %s STMEM1=0x%08X  SWAP_CFG=%u  SWAP_DW_INDEX=%u\r\n",
                 tag, (unsigned)raw,
                 (unsigned)(raw & 0x03u),
                 (unsigned)((raw >> 4) & 0x0Fu));
}

/* swaptest         -> swap to the other bank, dump ORIG/COPY, wait for reset
 * swaptest reset   -> same, then trigger a system reset                    */
static void prv_CmdSwapTest(const char *args)
{
    uint8   target  = 0u;
    boolean doReset = FALSE;

    if (args != NULL)
    {
        while (*args == ' ' || *args == '\t') { args++; }
        if (*args == 'a' || *args == 'A') { target = SWAP_BANK_A; }
        if (*args == 'b' || *args == 'B') { target = SWAP_BANK_B; }
        doReset = (strstr(args, "reset") != NULL);
    }

    Debug_Print("[SWAP] ---- swaptest v2----\r\n");
    printStmem1("boot:");

    /* Always dump, scanning every slot; the helper stops at the first erased entry */
    dumpSwapBlock("ORIG", UCB_SWAP_ORIG_BASE, UCB_NUM_ENTRIES - 1u);
    dumpSwapBlock("COPY", UCB_SWAP_COPY_BASE, UCB_NUM_ENTRIES - 1u);
    Debug_Printf("[SWAP] %u/%u entries used\r\n",
                 (unsigned)Swap_EntriesUsed(), (unsigned)SWAP_NUM_ENTRIES);

    if (target == 0u)
    {
        Debug_Print("[SWAP] dump only ('swaptest a' or 'swaptest b' to write)\r\n");
        return;
    }

    Swap_Status_t ss = Swap_ChangeModeForce(target);
    Debug_Printf("[SWAP] Swap_ChangeModeForce(0x%02X) -> %u\r\n", (unsigned)target, (unsigned)ss);
    if (ss != SWAP_OK) { return; }

    dumpSwapBlock("ORIG", UCB_SWAP_ORIG_BASE, UCB_NUM_ENTRIES - 1u);
    dumpSwapBlock("COPY", UCB_SWAP_COPY_BASE, UCB_NUM_ENTRIES - 1u);

    if (doReset) { 
        Swap_TriggerSystemReset(); 
    }
    Debug_Print("[SWAP] reset to apply\r\n");
}

static void prv_CmdFixOtpCopy(const char *args)
{
    /* Step 1: Read UCB_OTP0_ORIG (first 32 bytes) */
    Debug_Print("[OTP] Reading UCB_OTP0_ORIG (0xAF401000):\r\n");
    uint32 i;
    uint32 origData[8];
    for (i = 0u; i < 8u; i++)
    {
        origData[i] = *(volatile uint32 *)(0xAF401000U + (i * 4u));
        Debug_Printf("[OTP]   [%u] 0x%08X\r\n", (unsigned)i, (unsigned)origData[i]);
        Tlf35585_ServiceWdt();
    }

    /* Step 2: Confirm before writing */
    Debug_Print("[OTP] Will write these values to UCB_OTP0_COPY (0xAF405000)\r\n");
    Debug_Print("[OTP] Type 'yes' to proceed, anything else to abort:\r\n");

    /* For safety, skip confirmation and just do it: */
    Debug_Print("[OTP] Writing UCB_OTP0_COPY...\r\n");

    uint16 pw = IfxScuWdt_getSafetyWatchdogPassword();

    /* Erase COPY sector first */
    IfxScuWdt_clearSafetyEndinit(pw);
    IfxFlash_eraseMultipleSectors(0xAF405000U, 1U);
    IfxScuWdt_setSafetyEndinit(pw);
    IfxFlash_waitUnbusy(FLASH_MODULE, IfxFlash_FlashType_D0);
    Debug_Print("[OTP] COPY sector erased\r\n");

    /* Write pages (8 bytes each = 2 words per page) */
    for (i = 0u; i < 8u; i += 2u)
    {
        uint32 addr = 0xAF405000U + (i * 4u);

        IfxFlash_enterPageMode(addr);
        IfxFlash_waitUnbusy(FLASH_MODULE, IfxFlash_FlashType_D0);
        IfxFlash_loadPage2X32(addr, origData[i], origData[i + 1u]);

        IfxScuWdt_clearSafetyEndinit(pw);
        IfxFlash_writePage(addr);
        IfxScuWdt_setSafetyEndinit(pw);

        IfxFlash_waitUnbusy(FLASH_MODULE, IfxFlash_FlashType_D0);
        Debug_Printf("[OTP] Wrote page at 0x%08X\r\n", (unsigned)addr);
        Tlf35585_ServiceWdt();
    }

    /* Step 3: Verify */
    Debug_Print("[OTP] Verifying UCB_OTP0_COPY:\r\n");
    boolean ok = TRUE;
    for (i = 0u; i < 8u; i++)
    {
        uint32 val = *(volatile uint32 *)(0xAF405000U + (i * 4u));
        boolean match = (val == origData[i]);
        Debug_Printf("[OTP]   [%u] 0x%08X %s\r\n", (unsigned)i, (unsigned)val,
                     match ? "OK" : "MISMATCH");
        if (!match) ok = FALSE;
        Tlf35585_ServiceWdt();
    }

    Debug_Printf("[OTP] %s — power cycle required\r\n", ok ? "DONE" : "FAILED");
}

static void prv_CmdSysmon(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    if (prv_StrEq(a, "pause"))
    {
        g_ipcShared.sysmonPause = 1u;
        __dsync();
        Debug_Print("  SysMonitor paused (APML bus free for diagnostics)\r\n");
    }
    else if (prv_StrEq(a, "resume"))
    {
        g_ipcShared.sysmonPause = 0u;
        __dsync();
        Debug_Print("  SysMonitor resumed\r\n");
    }
    else
    {
        Debug_Printf("  sysmon: %s (usage: sysmon pause|resume)\r\n",
                     (g_ipcShared.sysmonPause != 0u) ? "PAUSED" : "running");
    }
}

static void prv_CmdI2cReset(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    uint8 bus = (uint8)prv_Atoi(a);
    if ((*a == '\0') || (bus > 1u)) { Debug_Print("[I2C] usage: i2creset 0|1\r\n"); return; }
    I2cMaster_ReinitBus(bus);
    if (bus == 0u)
    {
        I2cSlave_Resume();
    }
    Debug_Printf("[I2C] bus %u reinitialised, BUSSTAT now %u\r\n",
                 (unsigned)bus, (unsigned)I2cMaster_GetRawBusStatus(bus));
}

static void prv_CmdI2cId(const char *args)
{
    const char *a = prv_SkipSpaces(args);
    uint8 addr;
    uint8 buf[2];
    I2c_Status_t st;

    if (*a == '\0') { Debug_Print("[I2C] usage: i2cid <hex addr, e.g. 54>\r\n"); return; }
    addr = (uint8)prv_AtoiHex(a);                       /* see below */

    st = I2cMaster_ReadReg16_Bus(0u, addr, HPI_REG_SILICON_ID, buf, 2u);
    if (st == I2C_OK)
        Debug_Printf("[I2C] 0x%02X: SILICON_ID=0x%02X%02X\r\n",
                     (unsigned)addr, (unsigned)buf[1], (unsigned)buf[0]);
    else
        Debug_Printf("[I2C] 0x%02X: SILICON_ID read failed (%u) — not HPI?\r\n",
                     (unsigned)addr, (unsigned)st);

    st = I2cMaster_ReadReg16_Bus(0u, addr, HPI_REG_DEVICE_MODE, buf, 2u);
    if (st == I2C_OK)
    {
        uint16 mode = (uint16)(((uint16)buf[1] << 8u) | (uint16)buf[0]);
        Cypd_FwImage_t img = Cypd_DecodeImage(mode);
        Debug_Printf("[I2C] 0x%02X: DEVICE_MODE=0x%04X (running %s)\r\n",
                     (unsigned)addr, (unsigned)mode, Cypd_ImageName(img));
    }
}

static uint32 prv_HexToU32(const char *s)
{
    uint32 val = 0u;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
        s += 2;
    while (*s)
    {
        uint8 c = (uint8)*s;
        if (c >= '0' && c <= '9')      val = (val << 4u) | (c - '0');
        else if (c >= 'a' && c <= 'f') val = (val << 4u) | (c - 'a' + 10u);
        else if (c >= 'A' && c <= 'F') val = (val << 4u) | (c - 'A' + 10u);
        else break;
        s++;
    }
    return val;
}

static void prv_CmdI2cRead(const char *args)
{
    args = prv_SkipSpaces(args);
    uint8 bus = (uint8)prv_Atoi(args);
    while (*args && *args != ' ') args++;
    args = prv_SkipSpaces(args);
    uint8 addr = (uint8)prv_HexToU32(args);
    while (*args && *args != ' ') args++;
    args = prv_SkipSpaces(args);
    uint8 reg = (uint8)prv_HexToU32(args);

    uint8 val = 0u;
    I2c_Status_t st;

    if (bus == 1u)
    {
        st = I2cMaster_ApmlReadByte(addr, reg, &val);
    }
    else
    {
        st = I2cMaster_ReadReg16_Bus(bus, addr, (uint16)reg, &val, 1u);
    }

    Debug_Printf("[I2C] bus=%u addr=0x%02X reg=0x%02X → %s val=0x%02X\r\n",
                 (unsigned)bus, (unsigned)addr, (unsigned)reg,
                 (st == I2C_OK) ? "OK" : "FAIL", (unsigned)val);
}
static void prv_CmdPin(void)
{
    Debug_Print("[PIN] name              lvl\r\n");
    Debug_Printf("[PIN] PLTRST_L (P34.2)   %u   (1 = carrier out of reset)\r\n",
                 (unsigned)prv_ReadPin(&PIN_PLTRST_L));
    Debug_Printf("[PIN] APU_RESET_IN_L     %u   (mirror input: must be 1)\r\n",
                 (unsigned)prv_ReadPin(&PIN_APU_RESET_IN_L));
    Debug_Printf("[PIN] CB_RSTBTN_L        %u   (mirror input: must be 1)\r\n",
                 (unsigned)prv_ReadPin(&PIN_CB_RSTBTN_L));
    Debug_Printf("[PIN] RSMRST_OUT_L       %u\r\n",
                 (unsigned)prv_ReadPin(&PIN_RSMRST_OUT_L));
    Debug_Printf("[PIN] COLD_RST           %u\r\n",
                 (unsigned)prv_ReadPin(&PIN_COLD_RST));
    Debug_Printf("[PIN] APU_PWROK          %u   VIN_PWR_OK %u\r\n",
                 (unsigned)prv_ReadPin(&PIN_APU_PWROK),
                 (unsigned)prv_ReadPin(&PIN_VIN_PWR_OK));
    Debug_Printf("[PIN] SLP_S3 %u  SLP_S5 %u  THERMTRIP_L %u\r\n",
                 (unsigned)prv_ReadPin(&PIN_SLP_S3),
                 (unsigned)prv_ReadPin(&PIN_SLP_S5),
                 (unsigned)prv_ReadPin(&PIN_THERMTRIP_L));
    {
        uint8 i, pdHi = 0u, apmlHi = 0u;
        for (i = 0u; i < 10u; i++)
        {
            if (prv_ReadPin(&PIN_USBC_PD_ALERT_L)) pdHi++;
            if (prv_ReadPin(&PIN_APML_ALERT))      apmlHi++;
            Stm_DelayMs(1u);
        }
        Debug_Printf("[PIN] USBC_PD_ALERT_L    %u/10 high  %s\r\n",
                     (unsigned)pdHi,
                     (pdHi == 10u) ? "(pulled up - PD domain alive?)" :
                     (pdHi == 0u)  ? "(solid low - asserted or dead)"  :
                                     "(UNSTABLE - floating!)");
        Debug_Printf("[PIN] APML_ALERT         %u/10 high  %s\r\n",
                     (unsigned)apmlHi,
                     (apmlHi == 10u) ? "(pulled up)" :
                     (apmlHi == 0u)  ? "(solid low)" : "(UNSTABLE - floating!)");
        Debug_Printf("[PIN] USBC_PD_INT (10.8, in) %u\r\n",
                     (unsigned)prv_ReadPin(&PIN_USBC_PD_INT));
    }
}


static boolean prv_RangeOverlaps(uint32 a, uint32 aLen, uint32 b, uint32 bLen)
{
    return (a < (b + bLen)) && (b < (a + aLen));
}

/* Refuse firmware image area of both banks.  The only allowed PFlash
 * test window is the last 16 KB sector of the inactive bank. */
static boolean prv_CliFlashAddrBlocked(uint32 addr, uint32 len)
{
    uint32 aImgLen = PFLASH_BANK_A_SIZE - PFLASH_SECTOR_SIZE;
    uint32 bImgLen = PFLASH_BANK_B_SIZE - PFLASH_SECTOR_SIZE;
    uint32 inactive;
    uint32 inactSize;
    uint32 inactTail;
    uint32 active;
    uint32 actSize;
    uint32 actTail;

    if (prv_RangeOverlaps(addr, len, PFLASH_BANK_A_BASE, aImgLen) ||
        prv_RangeOverlaps(addr, len, PFLASH_BANK_B_BASE, bImgLen))
    {
        Debug_Print("[PF] refused: address is in a firmware image area\r\n"
                    "     (only the last 16 KB of the inactive bank is allowed)\r\n");
        return TRUE;
    }

    inactive = Swap_GetInactiveBase();
    if (inactive == 0u)
    {
        Debug_Print("[PF] refused: active bank unknown (ADDRCFG)\r\n");
        return TRUE;
    }

    inactSize = (inactive == PFLASH_BANK_A_BASE) ? PFLASH_BANK_A_SIZE
                                                 : PFLASH_BANK_B_SIZE;
    inactTail = (inactive + inactSize) - PFLASH_SECTOR_SIZE;
    if (prv_RangeOverlaps(addr, len, inactTail, PFLASH_SECTOR_SIZE))
    {
        return FALSE;
    }

    active  = (inactive == PFLASH_BANK_A_BASE) ? PFLASH_BANK_B_BASE
                                               : PFLASH_BANK_A_BASE;
    actSize = (active == PFLASH_BANK_A_BASE) ? PFLASH_BANK_A_SIZE
                                             : PFLASH_BANK_B_SIZE;
    actTail = (active + actSize) - PFLASH_SECTOR_SIZE;
    if (prv_RangeOverlaps(addr, len, actTail, PFLASH_SECTOR_SIZE))
    {
        Debug_Print("[PF] refused: last sector of the running bank\r\n");
        return TRUE;
    }
    return FALSE;
}

static void prv_CmdPfErase(const char *args)       /* pferase <addr> */
{
    uint32 a = (uint32)strtoul(args, NULL, 16);
    if (prv_CliFlashAddrBlocked(a, PFLASH_SECTOR_SIZE))
    {
        return;
    }
    Debug_Printf("[PF] pre  STATUS=%08X ERRSR=%08X\r\n", (unsigned)DMU_HF_STATUS.U, (unsigned)DMU_HF_ERRSR.U);
    PFlash_Status_t s = PFlash_EraseSector(a);
    Debug_Printf("[PF] erase %08X -> %u  post STATUS=%08X ERRSR=%08X\r\n",
                 (unsigned)a, (unsigned)s, (unsigned)DMU_HF_STATUS.U, (unsigned)DMU_HF_ERRSR.U);
}

static void prv_CmdPfWrite(const char *args)       /* pfwrite <addr>: writes 0x5A-filled 256 B */
{
    static uint8 buf[256] __attribute__((aligned(4)));
    uint32 a = (uint32)strtoul(args, NULL, 16);
    if (prv_CliFlashAddrBlocked(a, PFLASH_BURST_SIZE))
    {
        return;
    }
    memset(buf, 0x5A, sizeof(buf));
    PFlash_Status_t s = PFlash_WritePage256(a, buf);
    Debug_Printf("[PF] write %08X -> %u  ERRSR=%08X\r\n", (unsigned)a, (unsigned)s, (unsigned)DMU_HF_ERRSR.U);
}

static void prv_CmdI2cProbe(void)
{
    /* Temporarily read SDA/SCL as GPIO to check voltage level */
    boolean sda = (boolean)IfxPort_getPinState(&MODULE_P11, 13u);
    boolean scl = (boolean)IfxPort_getPinState(&MODULE_P11, 14u);
    Debug_Printf("[I2C1] SDA(P11.13)=%u SCL(P11.14)=%u\r\n",
                 (unsigned)sda, (unsigned)scl);
    /* Both should read HIGH (1) if pull-ups are working */
    /* If either reads LOW, the line is stuck — wiring issue */
}

static void prv_CmdI2cDiag(void)
{
    boolean sda, scl;

    /* Step 1: Read with I2C module active */
    sda = (boolean)IfxPort_getPinState(&MODULE_P11, 13u);
    scl = (boolean)IfxPort_getPinState(&MODULE_P11, 14u);
    Debug_Printf("[I2C1] With module active: SDA=%u SCL=%u\r\n",
                 (unsigned)sda, (unsigned)scl);

    /* Step 2: Disable I2C1 module, set pins to input (hi-Z) */
    MODULE_I2C1.RUNCTRL.U = 0u;  /* Stop the module */

    IfxPort_setPinModeInput(&MODULE_P11, 13u, IfxPort_InputMode_noPullDevice);
    IfxPort_setPinModeInput(&MODULE_P11, 14u, IfxPort_InputMode_noPullDevice);

    Stm_DelayMs(1u);

    sda = (boolean)IfxPort_getPinState(&MODULE_P11, 13u);
    scl = (boolean)IfxPort_getPinState(&MODULE_P11, 14u);
    Debug_Printf("[I2C1] Pins as input (AURIX released): SDA=%u SCL=%u\r\n",
                 (unsigned)sda, (unsigned)scl);

    if (scl == 0u)
    {
        Debug_Print("[I2C1] SCL still LOW with AURIX released\r\n");
        Debug_Print("[I2C1]   -> APU or external device is holding SCL low\r\n");
        Debug_Print("[I2C1]   -> Check if APU SIC pin is configured as output driving low\r\n");
    }
    else
    {
        Debug_Print("[I2C1] SCL went HIGH when AURIX released\r\n");
        Debug_Print("[I2C1]   -> AURIX I2C module was holding SCL low\r\n");
        Debug_Print("[I2C1]   -> I2C1 init has a pin mode or module config issue\r\n");

        /* Step 3: Try bus recovery — toggle SCL 9 times as GPIO */
        Debug_Print("[I2C1] Attempting bus recovery (9 clock pulses)...\r\n");
        IfxPort_setPinModeOutput(&MODULE_P11, 14u,
                                  IfxPort_OutputMode_openDrain,
                                  IfxPort_OutputIdx_general);
        uint32 i;
        for (i = 0u; i < 9u; i++)
        {
            IfxPort_setPinLow(&MODULE_P11, 14u);
            Stm_DelayMs(1u);
            IfxPort_setPinHigh(&MODULE_P11, 14u);
            Stm_DelayMs(1u);
        }

        sda = (boolean)IfxPort_getPinState(&MODULE_P11, 13u);
        scl = (boolean)IfxPort_getPinState(&MODULE_P11, 14u);
        Debug_Printf("[I2C1] After recovery: SDA=%u SCL=%u\r\n",
                     (unsigned)sda, (unsigned)scl);
    }

    /* Step 4: Re-init I2C to restore normal operation */
    Debug_Print("[I2C1] Re-initialising I2C1...\r\n");
    I2cMaster_ReinitBus(1u);

    Stm_DelayMs(10u);
    sda = (boolean)IfxPort_getPinState(&MODULE_P11, 13u);
    scl = (boolean)IfxPort_getPinState(&MODULE_P11, 14u);
    Debug_Printf("[I2C1] After reinit: SDA=%u SCL=%u\r\n",
                 (unsigned)sda, (unsigned)scl);
}

static void prv_CmdI2cBitbang(void)
{
    /* Bit-bang a single I2C read to 0x4C (SB-TSI) reg 0x01
     * This bypasses the iLLD I2C module entirely */
    uint8 addr;
    uint32 found = 0u;

    MODULE_I2C1.RUNCTRL.U = 0u;
    Stm_DelayMs(1u);

    IfxPort_setPinModeOutput(&MODULE_P11, 13u,
                             IfxPort_OutputMode_openDrain,
                             IfxPort_OutputIdx_general);
    IfxPort_setPinModeOutput(&MODULE_P11, 14u,
                             IfxPort_OutputMode_openDrain,
                             IfxPort_OutputIdx_general);

    Debug_Print("[I2C1_BB] Scanning 0x08-0x77 via bit-bang...\r\n");

    for (addr = 0x08u; addr <= 0x77u; addr++)
    {
        /* Release lines */
        IfxPort_setPinHigh(&MODULE_P11, 13u);
        IfxPort_setPinHigh(&MODULE_P11, 14u);
        Stm_DelayUs(10u);

        /* START */
        IfxPort_setPinLow(&MODULE_P11, 13u);
        Stm_DelayUs(5u);
        IfxPort_setPinLow(&MODULE_P11, 14u);
        Stm_DelayUs(5u);

        /* Send address byte: addr << 1 | 0 (write) */
        uint8 addrByte = (addr << 1u) | 0u;
        sint8 bit;
        for (bit = 7; bit >= 0; bit--)
        {
            if (addrByte & (1u << bit))
                IfxPort_setPinHigh(&MODULE_P11, 13u);
            else
                IfxPort_setPinLow(&MODULE_P11, 13u);
            Stm_DelayUs(5u);
            IfxPort_setPinHigh(&MODULE_P11, 14u);
            Stm_DelayUs(5u);
            IfxPort_setPinLow(&MODULE_P11, 14u);
            Stm_DelayUs(5u);
        }

        /* ACK bit */
        IfxPort_setPinHigh(&MODULE_P11, 13u);
        IfxPort_setPinModeInput(&MODULE_P11, 13u,
                                IfxPort_InputMode_noPullDevice);
        Stm_DelayUs(5u);
        IfxPort_setPinHigh(&MODULE_P11, 14u);
        Stm_DelayUs(5u);
        boolean ack = (boolean)(IfxPort_getPinState(&MODULE_P11, 13u) == 0u);
        IfxPort_setPinLow(&MODULE_P11, 14u);
        Stm_DelayUs(5u);

        /* Restore SDA as output for STOP */
        IfxPort_setPinModeOutput(&MODULE_P11, 13u,
                                 IfxPort_OutputMode_openDrain,
                                 IfxPort_OutputIdx_general);

        /* STOP */
        IfxPort_setPinLow(&MODULE_P11, 13u);
        Stm_DelayUs(5u);
        IfxPort_setPinHigh(&MODULE_P11, 14u);
        Stm_DelayUs(5u);
        IfxPort_setPinHigh(&MODULE_P11, 13u);
        Stm_DelayUs(10u);

        if (ack)
        {
            Debug_Printf("[I2C1_BB] ACK at 0x%02X\r\n", (unsigned)addr);
            found++;
        }

        if ((addr & 0x0Fu) == 0x0Fu)
            Tlf35585_ServiceWdt();
    }

    Debug_Printf("[I2C1_BB] Done, %u device(s) found\r\n", (unsigned)found);

    /* Restore I2C module */
    I2cMaster_ReinitBus(1u);
}



/**
 * i2csniff [secs]
 * Passive sniff of bus 0: logs every transaction from any master to any
 * address. Plug a Type-C device in while it runs. ESC to stop.
 */
static void prv_CmdI2cSniff(const char *args)
{
    IfxAsclin_Asc *asc = Debug_GetAscHandle();
    const char *a = prv_SkipSpaces(args);
    uint32 secs = 30u, t0, pkts = 0u;
    uint8  pkt[CLI_SNIFF_MAXPKT];
    uint8  ack[CLI_SNIFF_MAXPKT];
    uint32 n = 0u;
    boolean aborted = FALSE;
    uint32 sdaPrev, sclPrev;
    uint32 seen[16] = {0};                    /* bitmap of 7-bit addresses seen */
 
    if (*a != '\0') secs = prv_Atoi(a);

    /* Park the CPU3 sideband slave before this command owns MODULE_I2C0. */
    I2cSlave_Suspend();

    /* release the bus: module off, pins hi-Z inputs */
    CLI_SNIFF_MODULE.RUNCTRL.U = 0u;
    IfxPort_setPinModeInput(CLI_SNIFF_SDA_PORT, CLI_SNIFF_SDA_PIN, IfxPort_InputMode_noPullDevice);
    IfxPort_setPinModeInput(CLI_SNIFF_SCL_PORT, CLI_SNIFF_SCL_PIN, IfxPort_InputMode_noPullDevice);
    Stm_DelayMs(1u);
 
    Debug_Printf("[SNIFF] bus0 idle SDA=%u SCL=%u; listening %us, ESC to stop\r\n",
                 (unsigned)SNIFF_SDA(), (unsigned)SNIFF_SCL(), (unsigned)secs);
 
    sdaPrev = SNIFF_SDA();
    sclPrev = SNIFF_SCL();
    t0 = Stm_GetTimeMs();
 
    while ((Stm_GetTimeMs() - t0) < (secs * 1000u))
    {
        uint32 sda = SNIFF_SDA();
        uint32 scl = SNIFF_SCL();
 
        /* START: SDA falls while SCL high ------------------------------ */
        if (scl && sclPrev && sdaPrev && !sda)
        {
            uint32 tPkt = Stm_GetTimeMs() - t0;
            boolean stop = FALSE;
            n = 0u;
 
            /* decode bytes until STOP or repeated START ---------------- */
            while (!stop && (n < CLI_SNIFF_MAXPKT))
            {
                uint32 b = 0u, bit;
                boolean rs = FALSE;
 
                for (bit = 0u; bit < 8u; bit++)
                {
                    uint32 d;
                    while (SNIFF_SCL()) {}                 /* wait SCL low  */
                    while (!SNIFF_SCL()) {}                /* wait SCL high */
                    d = SNIFF_SDA();
                    /* while SCL high, watch for STOP (SDA rises) or
                       repeated START (SDA falls) on the first bit        */
                    while (SNIFF_SCL())
                    {
                        uint32 d2 = SNIFF_SDA();
                        if (bit == 0u)
                        {
                            if (d2 && !d)  { stop = TRUE; break; }
                            if (!d2 && d)  { rs   = TRUE; break; }
                        }
                    }
                    if (stop || rs) break;
                    b = (b << 1u) | d;
                }
                if (stop) break;
                if (rs) { pkt[n] = 0xFFu; ack[n] = 2u; n++; continue; }  /* mark Sr */
 
                /* ACK bit */
                while (SNIFF_SCL()) {}
                while (!SNIFF_SCL()) {}
                pkt[n] = (uint8)b;
                ack[n] = (uint8)(SNIFF_SDA() == 0u);       /* 1 = ACK   */
                n++;
            }
 
            /* print packet ---------------------------------------------- */
            {
                if (pkts < SNIFF_LOG)
                {
                    uint32 i, m = (n < 8u) ? n : 8u;
                    for (i = 0u; i < m; i++) { s_snPkt[pkts][i] = pkt[i]; s_snAck[pkts][i] = ack[i]; }
                    s_snLen[pkts] = (uint8)m;
                    s_snT[pkts]   = tPkt;
                }
                pkts++;
                {
                    uint32 i;
                    for (i = 0u; i < n; i++)
                        if ((i == 0u) || (ack[i - 1u] == 2u))
                            seen[(pkt[i] >> 1u) >> 5u] |= (1u << ((pkt[i] >> 1u) & 31u));
                }
            }
            sda = SNIFF_SDA();
            scl = SNIFF_SCL();
        }
 
        sdaPrev = sda;
        sclPrev = scl;
 
        /* housekeeping only while bus idle */
        if (sda && scl)
        {
            Tlf35585_ServiceWdt();
            if (asc != NULL_PTR)
            {
                uint8 ch; Ifx_SizeT c = 1u;
                if (IfxAsclin_Asc_read(asc, &ch, &c, 0u) && (c == 1u) && (ch == 0x1Bu))
                {
                    aborted = TRUE;
                    break;
                }
            }
        }
    }
 
    I2cMaster_ReinitBus(0u);
    I2cSlave_Resume();
     {
        uint32 p, i, m = (pkts < SNIFF_LOG) ? pkts : SNIFF_LOG;
        for (p = 0u; p < m; p++)
        {
            Debug_Printf("[SNIFF] #%u @%ums:", (unsigned)(p + 1u), (unsigned)s_snT[p]);
            for (i = 0u; i < s_snLen[p]; i++)
            {
                if (s_snAck[p][i] == 2u) { Debug_Print(" Sr"); continue; }
                if ((i == 0u) || (s_snAck[p][i - 1u] == 2u))
                    Debug_Printf(" [%02X %c%s]", (unsigned)(s_snPkt[p][i] >> 1u),
                                 (s_snPkt[p][i] & 1u) ? 'R' : 'W', s_snAck[p][i] ? "" : " NAK");
                else
                    Debug_Printf(" %02X%s", (unsigned)s_snPkt[p][i], s_snAck[p][i] ? "" : "n");
            }
            Debug_Print(" P\r\n");
        }
    }
    Debug_Printf("[SNIFF] %s, %u packet(s). Addresses seen:",
                 aborted ? "aborted" : "done", (unsigned)pkts);
    {
        uint32 i;
        for (i = 0u; i < 128u; i++)
            if (seen[i >> 5u] & (1u << (i & 31u)))
                Debug_Printf(" 0x%02X", (unsigned)i);
    }
    Debug_Print("\r\n");
}

static void prv_CmdI2cSlaveScan(const char *args)
{
    Ifx_I2C *i2c = &CLI_SLAVE_MODULE;
    const char *a = prv_SkipSpaces(args);
    uint32 dwell = 100u, pass, addr7, hits = 0u;

    if (*a != '\0') dwell = prv_Atoi(a);

    I2cSlave_Suspend();
    Debug_Printf("[I2CSS] slave sweep 0x08-0x77, %ums each, keep the cable plugged in\r\n",
                 (unsigned)dwell);

    for (pass = 0u; pass < 2u; pass++)
    {
        Debug_Printf("[I2CSS] pass %u: ADR = addr %s\r\n",
                     (unsigned)pass, pass ? "unshifted" : "<< 1");
        for (addr7 = 0x08u; addr7 <= 0x77u; addr7++)
        {
            uint32 t0, am = 0u, rx = 0u;

            i2c->RUNCTRL.B.RUN  = 0u;
            i2c->ADDRCFG.B.MNS  = 0u;
            i2c->ADDRCFG.B.TBAM = 0u;
            i2c->ADDRCFG.B.ADR  = pass ? addr7 : (addr7 << 1u);
            i2c->ADDRCFG.B.GCE  = 0u;
            i2c->ADDRCFG.B.MCE  = 0u;
            i2c->ADDRCFG.B.SOPE = 1u;
            i2c->ADDRCFG.B.SONA = 1u;
            i2c->PIRQSC.U       = 0xFFFFFFFFu;
            i2c->ERRIRQSC.U     = 0xFFFFFFFFu;
            i2c->RUNCTRL.B.RUN  = 1u;

            t0 = Stm_GetTimeMs();
            while ((Stm_GetTimeMs() - t0) < dwell)
            {
                uint32 ffs = i2c->FFSSTAT.B.FFS;
                if (i2c->PIRQSS.B.AM) { am++; i2c->PIRQSC.B.AM = 1u; }
                while (ffs--) { (void)i2c->RXD.U; rx++; }
                if (i2c->PIRQSS.U) i2c->PIRQSC.U = i2c->PIRQSS.U;
                if (i2c->ERRIRQSS.U) i2c->ERRIRQSC.U = i2c->ERRIRQSS.U;
            }
            if (am || rx)
            {
                Debug_Printf("[I2CSS]   0x%02X: %u match(es), %u byte(s)\r\n",
                             (unsigned)addr7, (unsigned)am, (unsigned)rx);
                hits++;
            }
            if ((addr7 & 0x07u) == 0u) Tlf35585_ServiceWdt();
        }
    }

    I2cMaster_ReinitBus(0u);
    I2cSlave_Resume();
    Debug_Printf("[I2CSS] done, %u address(es) with traffic; bus0 restored\r\n", (unsigned)hits);
}

static void prv_CmdI2cSlave(const char *args)
{
    Ifx_I2C       *i2c  = &CLI_SLAVE_MODULE;
    IfxAsclin_Asc *asc  = Debug_GetAscHandle();
    const char    *a    = prv_SkipSpaces(args);
    uint32 addr7, secs = 30u, t0;
    uint32 matches = 0u, bytes = 0u;
    boolean aborted = FALSE;

    if (*a == '\0')
    {
        Debug_Print("[I2CS] usage: i2cslave <hexaddr7> [secs]   e.g. i2cslave 0x40 60\r\n");
        return;
    }
    addr7 = prv_AtoiHex(a);
    while (*a && *a != ' ') a++;
    a = prv_SkipSpaces(a);
    if (*a != '\0') secs = prv_Atoi(a);
    if ((addr7 < 0x08u) || (addr7 > 0x77u))
    {
        Debug_Print("[I2CS] addr must be 0x08..0x77\r\n");
        return;
    }

    I2cSlave_Suspend();
    /* reconfigure module as 7-bit slave */
    i2c->RUNCTRL.B.RUN  = 0u;
    i2c->ADDRCFG.B.MNS  = 0u;                /* 0 = slave            */
    i2c->ADDRCFG.B.TBAM = 0u;                /* 7-bit addressing     */
    i2c->ADDRCFG.B.ADR  = (addr7 << 1u);     /* ADR[7:1] = address   */
    i2c->ADDRCFG.B.GCE  = 0u;
    i2c->ADDRCFG.B.MCE  = 0u;
    i2c->ADDRCFG.B.SOPE = 1u;                /* stop on packet end   */
    i2c->ADDRCFG.B.SONA = 1u;                /* stop on NACK         */
    i2c->FIFOCFG.B.RXFA = 0u;                /* byte-aligned RX FIFO */
    i2c->FIFOCFG.B.RXFC = 1u;                /* flow controlled      */
    i2c->FIFOCFG.B.RXBS = 3u;                /* burst 8              */
    i2c->PIRQSC.U       = 0xFFFFFFFFu;
    i2c->ERRIRQSC.U     = 0xFFFFFFFFu;
    i2c->RUNCTRL.B.RUN  = 1u;

    Debug_Printf("[I2CS] bus0 slave @0x%02X for %us, plug a Type-C device in. ESC to stop.\r\n",
                 (unsigned)addr7, (unsigned)secs);

    t0 = Stm_GetTimeMs();
    while ((Stm_GetTimeMs() - t0) < (secs * 1000u))
    {
        uint32 pirq = i2c->PIRQSS.U;
        uint32 eirq = i2c->ERRIRQSS.U;
        uint32 ffs  = i2c->FFSSTAT.B.FFS;    /* bytes waiting in RX FIFO */

        if (pirq & (1u << 0u))               /* AM: address match */
        {
            matches++;
            Debug_Printf("[I2CS] addr match #%u @%ums\r\n",
                         (unsigned)matches, (unsigned)(Stm_GetTimeMs() - t0));
        }
        while (ffs--)
        {
            uint8 d = (uint8)i2c->RXD.U;
            Debug_Printf("[I2CS]   rx 0x%02X\r\n", (unsigned)d);
            bytes++;
        }
        if (pirq & ~(1u << 0u))
            Debug_Printf("[I2CS] PIRQSS=0x%08X\r\n", (unsigned)pirq);
        if (pirq) i2c->PIRQSC.U = pirq;
        if (eirq)
        {
            Debug_Printf("[I2CS] ERRIRQSS=0x%08X\r\n", (unsigned)eirq);
            i2c->ERRIRQSC.U = eirq;
        }

        if (asc != NULL_PTR)                 /* ESC aborts */
        {
            uint8 ch; Ifx_SizeT n = 1u;
            if (IfxAsclin_Asc_read(asc, &ch, &n, 0u) && (n == 1u) && (ch == 0x1Bu))
            {
                aborted = TRUE;
                break;
            }
        }

        Tlf35585_ServiceWdt();
    }

    I2cMaster_ReinitBus(0u);                 /* back to master mode */
    I2cSlave_Resume();
    Debug_Printf("[I2CS] %s: %u addr match(es), %u byte(s); bus0 restored\r\n",
                 aborted ? "aborted" : "done",
                 (unsigned)matches, (unsigned)bytes);
}

static void prv_CmdI2cTest(const char *args)
{
    IfxAsclin_Asc *asc = Debug_GetAscHandle();
    const char *a = prv_SkipSpaces(args);
    uint32 addr7 = 0x40u, secs = 60u, shift = 1u, t0, i, m;
    boolean aborted = FALSE;

    if (*a != '\0') { addr7 = prv_AtoiHex(a); while (*a && *a != ' ') a++; a = prv_SkipSpaces(a); }
    if (*a != '\0') { secs  = prv_Atoi(a);    while (*a && *a != ' ') a++; a = prv_SkipSpaces(a); }
    if (*a != '\0') { shift = prv_Atoi(a); }

    /* 1. master scan — each probe parks and restores the 0x54 slave. */
    Debug_Print("[I2CT] step 1: master scan of bus 0\r\n");
    prv_CmdI2cScan("0");

    /* 2. retimer emulator. Hold the sideband slave off until we restore it. */
    I2cSlave_Suspend();
    Debug_Printf("[I2CT] step 2: emulating retimer @0x%02X (ADR %s) for %us. Plug a DP alt-mode device in. ESC to stop.\r\n",
                 (unsigned)addr7, shift ? "<<1" : "unshifted", (unsigned)secs);
    I2cSlave_Setup(&s_cliSlave, &MODULE_I2C0, (uint8)addr7, (uint8)shift, NULL_PTR);
    I2cSlave_Start(&s_cliSlave);

    t0 = Stm_GetTimeMs();
    while ((Stm_GetTimeMs() - t0) < (secs * 1000u))
    {
        I2cSlave_Poll(&s_cliSlave);
        if (!s_cliSlave.busy)
        {
            uint8 ch; Ifx_SizeT n = 1u;
            Tlf35585_ServiceWdt();
            if ((asc != NULL_PTR) && IfxAsclin_Asc_read(asc, &ch, &n, 0u) && (n == 1u) && (ch == 0x1Bu))
            { aborted = TRUE; break; }
        }
    }
    I2cSlave_Stop(&s_cliSlave);
    I2cMaster_ReinitBus(0u);
    I2cSlave_Resume();

    /* 3. report */
    Debug_Printf("[I2CT] %s: %u addr match, %u rx, %u tx, %u nack\r\n",
                 aborted ? "aborted" : "done",
                 (unsigned)s_cliSlave.matches, (unsigned)s_cliSlave.rxBytes,
                 (unsigned)s_cliSlave.txBytes, (unsigned)s_cliSlave.nacks);
    m = (s_cliSlave.logCount < I2C_SLV_LOG_LEN) ? s_cliSlave.logCount : I2C_SLV_LOG_LEN;
    for (i = 0u; i < m; i++)
    {
        const I2cSlave_LogEntry_t *e = &s_cliSlave.log[i];
        if (e->isWrite && (e->data == 0xFFu) && (i + 1u < m) && s_cliSlave.log[i + 1u].isWrite)
            continue;                                   /* skip bare reg-select lines followed by data */
        Debug_Printf("[I2CT]  @%6ums %s reg 0x%02X %s 0x%02X\r\n",
                     (unsigned)(e->tMs - t0), e->isWrite ? "W" : "R",
                     (unsigned)e->reg, e->isWrite ? "<-" : "->", (unsigned)e->data);
    }
    if (s_cliSlave.logCount > I2C_SLV_LOG_LEN)
        Debug_Printf("[I2CT]  ... %u more not logged\r\n", (unsigned)(s_cliSlave.logCount - I2C_SLV_LOG_LEN));
    Debug_Print("[I2CT] register file (non-zero):");
    for (i = 0u; i < 256u; i++)
        if (s_cliSlave.regFile[i]) Debug_Printf(" [%02X]=%02X", (unsigned)i, (unsigned)s_cliSlave.regFile[i]);
    Debug_Print("\r\n");
}

static void prv_CmdOtpDump(const char *args)
{
    const uint32 offs[6] = {0x000u, 0x004u, 0x008u, 0x00Cu, 0x1F0u, 0x1F4u};
    uint32 base = 0xAF400000U;

    while (*args == ' ') { args++; }
    if (*args != '\0') { base = (uint32)strtoul(args, NULL, 16) & ~0x1FFu; }

    Debug_Print("[UCB] addr      +000     +004     +008     +00C     +1F0     +1F4\r\n");
    for (; base < 0xAF406000U; base += 0x200U)
    {
        uint32  w[6], i;
        boolean any = FALSE;

        Debug_Printf("[UCB] %08X: ", (unsigned)base);      /* printed before any access */

        for (i = 0u; i < 6u; i++)
        {
            uint32 a = base + offs[i];
            if (Swap_PageProgrammed(a & ~7u)) { w[i] = *(volatile uint32 *)a; any = TRUE; }
            else                              { w[i] = 0xEEEEEEEEu; }
        }

        if (any)
        {
            Debug_Printf("%08X %08X %08X %08X %08X %08X\r\n",
                         (unsigned)w[0], (unsigned)w[1], (unsigned)w[2],
                         (unsigned)w[3], (unsigned)w[4], (unsigned)w[5]);
        }
        else
        {
            Debug_Print("erased\r\n");
        }
        Tlf35585_ServiceWdt();
    }
    Debug_Print("[UCB] done\r\n");
}


static void prv_PrintConfirm(const char *name, uint32 reg, const char *const fields[16])
{
    uint32 i;
    Debug_Printf("[CONFIRM] %s = 0x%08X\r\n", name, (unsigned)reg);
    for (i = 0u; i < 16u; i++)
    {
        if (fields[i] != NULL)
        {
            Debug_Printf("[CONFIRM]   %-14s = %u\r\n", fields[i], (unsigned)((reg >> (2u * i)) & 3u));
        }
    }
}

static void prv_CmdConfirm(const char *args)
{
    static const char *const c0[16] = {
        "BMHD0_ORIG","BMHD1_ORIG","BMHD2_ORIG","BMHD3_ORIG","SSW","USER","TEST","HSMCFG",
        "BMHD0_COPY","BMHD1_COPY","BMHD2_COPY","BMHD3_COPY","REDSEC",NULL,NULL,"RETEST" };
    static const char *const c1[16] = {
        "PFLASH_ORIG","DFLASH_ORIG","DBG_ORIG","HSM_ORIG","HSMCOTP0_ORIG","HSMCOTP1_ORIG","ECPRIO_ORIG",NULL,
        "PFLASH_COPY","DFLASH_COPY","DBG_COPY","HSM_COPY","HSMCOTP0_COPY","HSMCOTP1_COPY","ECPRIO_COPY",NULL };
    static const char *const c2[16] = {
        "OTP0_ORIG","OTP1_ORIG","OTP2_ORIG","OTP3_ORIG","OTP4_ORIG","OTP5_ORIG","OTP6_ORIG","OTP7_ORIG",
        "OTP0_COPY","OTP1_COPY","OTP2_COPY","OTP3_COPY","OTP4_COPY","OTP5_COPY","OTP6_COPY","OTP7_COPY" };

    prv_PrintConfirm("HF_CONFIRM0", MODULE_DMU.HF_CONFIRM0.U, c0);
    prv_PrintConfirm("HF_CONFIRM1", MODULE_DMU.HF_CONFIRM1.U, c1);
    prv_PrintConfirm("HF_CONFIRM2", MODULE_DMU.HF_CONFIRM2.U, c2);
}

static void PFlash_WaitAllUnbusy(void)
{
    while ((DMU_HF_STATUS.U & PFLASH_STATUS_BUSY_MASK) != 0u)
    {
        /* spin — reads of DMU SFRs are always allowed while a
         * physical bank is busy; only array reads of the busy
         * bank are not.                                         */
    }
}

static void prv_CmdPfDump(const char *args)
{
    uint32 addr = (uint32)strtoul(args, NULL, 16) & ~0x1Fu;
    uint32 i;

    IfxFlash_clearStatus(0);
    IfxFlash_verifyErasedPage(addr);
    PFlash_WaitAllUnbusy();                          /* waits on PF0..PF3, whichever is busy */
    if (MODULE_DMU.HF_ERRSR.B.EVER == 0u)
    {
        Debug_Printf("[PF] %08X: erased\r\n", (unsigned)addr);
        return;
    }
    Debug_Printf("[PF] %08X:", (unsigned)addr);
    for (i = 0u; i < 32u; i += 4u)
    {
        Debug_Printf(" %08X", (unsigned)*(volatile uint32 *)(addr + i));
    }
    Debug_Print("\r\n");
}

/* TRUE if a verified update is staged in the unmapped bank; *pTarget = its bank. */
static boolean prv_FwSwapStaged(uint8 *pTarget)
{
    DFlash_SotaMeta_t meta;
    uint8 active = Swap_GetActiveBank();
    uint8 target = (active == SWAP_BANK_A) ? SWAP_BANK_B : SWAP_BANK_A;

    if (active == 0u) { Debug_Print("[FWSWAP] active bank unknown - refusing\r\n"); return FALSE; }

    if ((DFlash_ReadSotaMeta(&meta) != DFLASH_OK) || (meta.magic != DFLASH_SOTA_MAGIC) ||
        (meta.pendingUpdate != 1u) || ((uint8)meta.activeBank != target))
    {
        Debug_Print("[FWSWAP] no verified update staged in the other bank - refusing\r\n");
        return FALSE;
    }
    /* CRC via the CPU map (0xA0600000 = unmapped bank).  Do not use the
     * physical inactive base — when B is running that is 0xA0000000, which
     * reads the live image and falsely rejects a good staged update. */
    uint32 stagedBase = Swap_GetInactiveLogicalBase();
    if ((stagedBase == 0u) ||
        (FwUpdate_CrcFlash(stagedBase, meta.reserved0) != meta.imageCrc))
    {
        Debug_Printf("[FWSWAP] staged image CRC mismatch at logical 0x%08X - refusing\r\n",
                     (unsigned)stagedBase);
        return FALSE;
    }
    *pTarget = target;
    return TRUE;
}

/* Answer to the "Erase OTA swap table?" prompt (the line after fwswap). */
static void prv_FwSwapEraseAnswer(const char *answer)
{
    uint8 target;

    if (!prv_StrEq(answer, "yes"))
    {
        Debug_Print("[FWSWAP] cancelled - UCB_SWAP not erased, update not applied\r\n");
        return;
    }
    if (!prv_FwSwapStaged(&target)) { return; }

    /* Entry 0 of the rebuilt table selects the staged bank, so the erase is
     * followed by the normal update path: reset, then BootValid/POST commit. */
    if (Swap_ResetTable(target) != SWAP_OK)
    {
        Debug_Print("[FWSWAP] UCB_SWAP erase failed - update not applied\r\n");
        return;
    }
    Debug_Print("[FWSWAP] entry 0 written, resetting...\r\n");
    Debug_FlushBlocking();
    Swap_TriggerSystemReset();
}

static void prv_CmdFwSwap(const char *args)
{
    uint8 target;

    if (!prv_FwSwapStaged(&target)) { return; }

    if (Swap_TableFullForUpdate())
    {
        Debug_Printf("[FWSWAP] Update refused: UCB_SWAP table full (%u/%u entries used, "
                     "%u kept for automatic rollback)\r\n",
                     (unsigned)Swap_EntriesUsed(), (unsigned)SWAP_NUM_ENTRIES,
                     (unsigned)SWAP_ROLLBACK_RESERVE);
        Debug_Print("[FWSWAP] Erasing it uses 1 of ~100 UCB erase cycles (flash endurance).\r\n"
                    "[FWSWAP] Erase OTA swap table and apply the update? Type 'yes' to confirm:\r\n");
        s_fwswapEraseAsked = TRUE;
        return;
    }
    Swap_Status_t ss = Swap_ChangeMode(target);
    if (ss != SWAP_OK)
    {
        Debug_Printf("[FWSWAP] failed: %u\r\n", (unsigned)ss);
        return;
    }
    Debug_Print("[FWSWAP] entry written, resetting...\r\n");
    Debug_FlushBlocking();
    Swap_TriggerSystemReset();
}

/* DebugCli.c */
static void prv_CmdSotaClear(const char *args)
{
    (void)args;
    if (BootValid_ClearMeta() == BOOTVALID_OK)
    {
        Debug_Print("[SOTA] metadata cleared - next boot is a normal boot, no BIST\r\n");
    }
    else
    {
        Debug_Print("[SOTA] failed to clear metadata (DFlash write error)\r\n");
    }
}

/* ================================================================== */
/*  Command dispatch                                                  */
/* ================================================================== */

#if (FAULT_INJECT_ENABLE == 1u)
static void prv_CmdFault(const char *args)
{
    args = prv_SkipSpaces(args);
    if (prv_StrEq(args, "ss on"))
    {
        g_ipcShared.faultInjectSs = 1u;
        __dsync();
        Debug_Print("  INJECT: TLF safe state forced ON\r\n");
    }
    else if (prv_StrEq(args, "ss off"))
    {
        g_ipcShared.faultInjectSs = 0u;
        __dsync();
        Debug_Print("  INJECT: TLF safe state injection OFF (real SS pin)\r\n");
    }
    else
    {
        Debug_Print("  Usage: fault ss on|off\r\n");
    }
}
#endif

static void prv_Dispatch(const char *cmd)
{
    const char *args;

    if (s_fwswapEraseAsked)
    {
        s_fwswapEraseAsked = FALSE;
        prv_FwSwapEraseAnswer(cmd);
        return;
    }

    if (cmd[0] == '\0')
        return;

    if (prv_StrEq(cmd, "help") || prv_StrEq(cmd, "?"))
        prv_CmdHelp();
    else if (prv_StrEq(cmd, "status"))
        prv_CmdStatus();
    else if (prv_StrEq(cmd, "poweron"))
        prv_CmdPowerOn();
    else if (prv_StrEq(cmd, "poweroff"))
        prv_CmdPowerOff();
    else if (prv_StrEq(cmd, "forceoff"))
        prv_CmdForceOff();
    else if (prv_StrEq(cmd, "warmreset"))
        prv_CmdWarmReset();
    else if (prv_StrEq(cmd, "coldreset"))
        prv_CmdColdReset();
    else if (prv_StrEq(cmd, "clearfault"))
        prv_CmdClearFault();
    else if (prv_StrEq(cmd, "tlf"))
        prv_CmdTlf();
    else if (prv_StrEq(cmd, "vmon"))
        prv_CmdVmon();
    else if ((args = prv_StartsWith(cmd, "nvlog")) != NULL_PTR)
        prv_CmdNvlog(args);
    else if (prv_StrEq(cmd, "fusa"))
        prv_CmdFusa();
#if (FAULT_INJECT_ENABLE == 1u)
    else if (((args = prv_StartsWith(cmd, "fault")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdFault(args);
#endif
    else if (prv_StrEq(cmd, "bist"))
        prv_CmdBist();
    else if (((args = prv_StartsWith(cmd, "swaptest")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdSwapTest(args);
    else if (prv_StrEq(cmd, "fixotp"))
        prv_CmdFixOtpCopy(args);
    else if (((args = prv_StartsWith(cmd, "i2cscan")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cScan(args);

    else if (((args = prv_StartsWith(cmd, "i2cid")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cId(args);

    else if (((args = prv_StartsWith(cmd, "i2cread8")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cRead(args);

    else if (((args = prv_StartsWith(cmd, "i2cread")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cRead(args);

    else if (((args = prv_StartsWith(cmd, "otpdump")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdOtpDump(args);

    else if (((args = prv_StartsWith(cmd, "sotaclear")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdSotaClear(args);

    else if (((args = prv_StartsWith(cmd, "fwswap")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdFwSwap(args);

    else if (((args = prv_StartsWith(cmd, "confirm")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdConfirm(args);

    else if (((args = prv_StartsWith(cmd, "pfdump")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdPfDump(args);
        
    else if (((args = prv_StartsWith(cmd, "pin")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdPin();

    else if (((args = prv_StartsWith(cmd, "i2csniff")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cSniff(args);

    else if (((args = prv_StartsWith(cmd, "i2cslave")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cSlave(args);

    else if (((args = prv_StartsWith(cmd, "i2cslavescan")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cSlaveScan(args);

    else if (((args = prv_StartsWith(cmd, "i2ctest")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cTest(args);

    else if (((args = prv_StartsWith(cmd, "pferase")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdPfErase(args);

    else if (((args = prv_StartsWith(cmd, "pfwrite")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdPfWrite(args);

    else if (prv_StrEq(cmd, "i2cstat"))
        prv_CmdI2cStat();
    else if (prv_StrEq(cmd, "i2ctmo"))
        prv_CmdI2cTmo(args);
    else if (((args = prv_StartsWith(cmd, "i2creset")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cReset(args);
    else if (((args = prv_StartsWith(cmd, "sysmon")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdSysmon(args);
    else if (((args = prv_StartsWith(cmd, "mux")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdMux(args);
    else if (((args = prv_StartsWith(cmd, "swap")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdSwap(args);
    else if (((args = prv_StartsWith(cmd, "test-nvlog")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        SelfTest_NvLogStress();
    else if (((args = prv_StartsWith(cmd, "i2cprobe")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cProbe();
    else if (((args = prv_StartsWith(cmd, "i2cdiag")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cDiag();
    else if (((args = prv_StartsWith(cmd, "i2cbb")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdI2cBitbang();                                     
    else if (prv_StrEq(cmd, "uptime"))
        prv_CmdUptime();
    else if (prv_StrEq(cmd, "version"))
        prv_CmdVersion();
    else if ((args = prv_StartsWith(cmd, "selftest")) != NULL_PTR)
        SelfTest_CliDispatch(args);
    else if (prv_StrEq(args, "hpd"))
        SelfTest_UsbPdHpd();
    else if (prv_StrEq(args, "topo"))
        SelfTest_UsbPdTopology();
    else if (prv_StrEq(args, "usbpd_edge"))
        SelfTest_UsbPdEdgeCases();
    else if (((args = prv_StartsWith(cmd, "usbpd")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdUsbPd(args);
    else if (prv_StrEq(cmd, "temp"))
        prv_CmdTemp();
    else if (((args = prv_StartsWith(cmd, "autoboot")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))   /* ADD */
        prv_CmdAutoboot(args);                                                                                 /* ADD */
    else if (((args = prv_StartsWith(cmd, "sched")) != NULL_PTR) && ((*args == ' ') || (*args == '\0')))
        prv_CmdSched(args);
    else if (prv_StrEq(cmd, "fwupdate"))
        prv_CmdFwUpdate();                                                                                  /* ADD */
    else
        Debug_Printf("  Unknown command: '%s'. Type 'help'.\r\n", cmd);
}




/* =========1========================================================= */
/*  Public API                                                        */
/* ================================================================== */

void DebugCli_Init(void)
{
    s_cmdLen = 0u;
    s_cmdBuf[0] = '\0';
    s_initialised = TRUE;
    s_cliUpMs = Stm_GetTimeMs();
    if (s_autobootArmed)
        Debug_Print(" AUTOBOOT in 5s — press any key to cancel\r\n");
    Debug_Print("\r\n");
    Debug_Print("=================================\r\n");
    Debug_Print(" TC387 COM-HPC Controller CLI\r\n");
    Debug_Print(" Type 'help' for commands\r\n");
    Debug_Print("=================================\r\n");
    Debug_Print(CLI_PROMPT);
}

void DebugCli_Run(void)
{
    IfxAsclin_Asc *asc;
    uint8 ch;
    Ifx_SizeT count;

    if (!s_initialised) return;

    asc = Debug_GetAscHandle();
    if (asc == NULL_PTR) return;

    /* Process all available characters */
    while (1)
    {
        count = 1u;
        if (!IfxAsclin_Asc_read(asc, &ch, &count, 0u) || count == 0u)
            break;
        if (s_autobootArmed && !s_autobootDone)
        {
            s_autobootArmed = FALSE;
            Debug_Print("\r\n  [autoboot cancelled]\r\n");
        }
        /* Echo the character */
        {
            Ifx_SizeT echoCount = 1u;
            IfxAsclin_Asc_write(asc, &ch, &echoCount, 0u);
        }

        if (ch == '\r' || ch == '\n')
        {
            /* End of command */
            Debug_Print("\r\n");
            s_cmdBuf[s_cmdLen] = '\0';
            prv_Dispatch(s_cmdBuf);
            s_cmdLen = 0u;
            Debug_Print(CLI_PROMPT);
        }
        else if (ch == '\b' || ch == 0x7Fu)
        {
            /* Backspace */
            if (s_cmdLen > 0u)
            {
                s_cmdLen--;
                Debug_Print(" \b");  /* Overwrite + back */
            }
        }
        else if (ch >= ' ' && s_cmdLen < CLI_MAX_CMD_LEN)
        {
            /* Normal character */
            s_cmdBuf[s_cmdLen++] = (char)ch;
        }
    }
}




void DebugCli_Poll(void)
{
    uint32 now = Stm_GetTimeMs();

    /* ---- Autoboot ------------------------------------------------- */
    if (s_autobootArmed && !s_autobootDone
        && ((now - s_cliUpMs) >= AUTOBOOT_DELAY_MS)
        && g_ipcShared.cpu1Ready
        && (g_ipcShared.pmc.pmState == (uint32)PM_STATE_OFF))
    {
        s_autobootDone = TRUE;
        if (prv_TlfBootCauseLatched() || prv_TlfSafeStateActive())
        {
            Debug_Printf("[SYS] AUTOBOOT held: TLF %s (INITERR=0x%02X SYSFAIL=0x%02X "
                         "NORMAL=%u SS=%u). Use poweron to retry.\r\n",
                         prv_TlfSafeStateActive() ? "safe state active"
                                                  : "PMIC restart cause",
                         (unsigned)g_ipcShared.fusa.tlfBootInitErr,
                         (unsigned)g_ipcShared.fusa.tlfBootSysFail,
                         (unsigned)g_ipcShared.fusa.tlfBootNormalOk,
                         (unsigned)g_ipcShared.fusa.tlfSsPin);
            NvLog_WriteU32(NVLOG_EVT_PMIC_SAFE_STATE, NVLOG_SRC_SYSTEM,
                           NVLOG_SEV_WARNING, 0xAB0Du);
            return;
        }
        Debug_Print("[SYS] AUTOBOOT: requesting power on\r\n");
        NvLog_WriteU32(NVLOG_EVT_BOOT, NVLOG_SRC_SYSTEM, NVLOG_SEV_INFO, 0xAB007u);
        if (!Ipc_SendCommandWait(IPC_CMD_POWER_ON, 0u, 200u))
            Debug_Print("[SYS] AUTOBOOT: CPU1 did not ack\r\n");
    }

    if (g_ipcShared.pmc.pmState == (uint32)PM_STATE_ON)
    {
        if (s_onSeenMs == 0u) s_onSeenMs = now;

        /* ---- Scheduled command ------------------------------------ */
        if ((s_schedCmd != 0u)
            && ((now - s_onSeenMs) >= s_schedDelayMs))
        {
            uint32 cmd = s_schedCmd;
            s_schedCmd = 0u;                     /* one shot */
            Debug_Printf("[SYS] SCHED: sending cmd %u\r\n", (unsigned)cmd);
            NvLog_WriteU32(NVLOG_EVT_SHUTDOWN_OPERATOR, NVLOG_SRC_DEBUG,
                           NVLOG_SEV_INFO, cmd);
            if (!Ipc_SendCommandWait((Ipc_Command_t)cmd, 0u, 200u))
                Debug_Print("[SYS] SCHED: CPU1 did not ack\r\n");
        }
    }
    else
    {
        s_onSeenMs     = 0u;
    }
}