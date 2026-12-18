/**
 * @file    BiosRom.c
 * @brief   BIOS ROM SPI bus gating — release to Ryzen
 *
 * QSPI0 pin assignments (from GP_AURIX_Subsystem_PinDefn.xlsx):
 *   P22.7  — QSPI0 CLK
 *   P22.9  — QSPI0 MISO (MRST)
 *   P22.10 — QSPI0 MOSI (MTSR)
 *   P22.11 — QSPI0 CS
 *   P22.8  — APU_ROM_SPI_SEL (mux select, GPIO output)
 *
 * Strategy:
 *   1. Do NOT initialise QSPI0 as a peripheral — leave it unclaimed.
 *   2. P22.9 (MISO) and P22.10 (MOSI) stay high-impedance inputs so the
 *      AURIX does not drive those lines.
 *   3. 7D797 v0.1 work-around: P22.7 (CLK) and P22.11 (CS#) are driven as
 *      push-pull outputs HIGH, NOT tri-stated (see note below).
 *   4. Set APU_ROM_SPI_SEL to the state that connects the Ryzen to the
 *      BIOS ROM SPI flash.
 *
 * ---- 7D797 v0.1 BIOS-SPI buffer work-around -----------------------------
 * The v0.1 board adds an auto-bidirectional TXB0604RWB buffer (U61) on the
 * BIOS SPI bus.  If CLK/CS# are tri-stated, the upstream TXU0304 (U52)
 * drives the buffer LOW and the TXB0604 latches BUF_SPI_CS#/BUF_SPI_CLK LOW
 * with its ~4k keeper; when the mux later returns to the APU boot SPI, a weak
 * APU-side pull-up cannot flip the buffer HIGH again, so the APU fails to
 * boot.  Driving P22.7/P22.11 push-pull HIGH keeps the buffer latched HIGH
 * across every AURIX_SPI_SEL (P22.8) toggle.
 * TODO(7D797 v0.2): HW will swap the TXB0604RWB for a unidirectional buffer;
 *  then P22.7/P22.11 can revert to Hi-Z / QSPI0 peripheral mode.
 * -------------------------------------------------------------------------
 *
 * APU_ROM_SPI_SEL polarity (schematic 7D797: Q47 + TS3A5018 U54,
 *   note "H: APU SPI, L: AURIX SPI"):
 *   HIGH = APU/Ryzen owns the bus (default via R555 pull-up / release state)
 *   LOW  = AURIX owns the bus (for future integrity check)
 *   This matches Port_Init.c (PIN_APU_ROM_SPI_SEL=TRUE) and
 *   PowerManager.c prv_BiosRomValidate() (LOW=AURIX, HIGH=APU).
 */

#include "BiosRom.h"
#include "Platform_PinCfg.h"
#include "AppPin.h"
#include "IfxPort.h"
#include "Uart_Debug.h"

/* QSPI0 pin port/pin indices — P22.x */
#define BIOS_SPI_PORT       &MODULE_P22
#define BIOS_SPI_CLK_PIN    7u
#define BIOS_SPI_MISO_PIN   9u
#define BIOS_SPI_MOSI_PIN   10u
#define BIOS_SPI_CS_PIN     11u

/* APU_ROM_SPI_SEL polarity.
 * Per 7D797 schematic (Q47 + TS3A5018 U54, "H: APU SPI, L: AURIX SPI"):
 *   HIGH (1) -> APU/Ryzen owns the bus (release state)
 *   LOW  (0) -> AURIX owns the bus
 * NOTE: this was previously inverted here (RYZEN=0), which did not match
 * Port_Init.c and PowerManager.c.  Corrected so BiosRom_Init() actually
 * releases the bus to the Ryzen. */
#define BIOS_SEL_RYZEN      1u
#define BIOS_SEL_AURIX      0u

static boolean s_released = FALSE;

/* ================================================================== */
/*  Private helpers                                                   */
/* ================================================================== */

/**
 * Set a port pin to high-impedance input (tri-state).
 */
static void prv_TriStatePin(Ifx_P *port, uint8 pin)
{
    IfxPort_setPinModeInput(port, pin, IfxPort_InputMode_noPullDevice);
}

/**
 * Drive a port pin as a push-pull output, HIGH.
 *
 * 7D797 v0.1 work-around: set the output latch HIGH *before* switching the
 * pad to output mode.  Pn_OUT resets to 0, so doing it the other way round
 * produces a brief LOW glitch that the fast TXB0604RWB buffer would latch.
 */
static void prv_DrivePinHigh(Ifx_P *port, uint8 pin)
{
    IfxPort_setPinHigh(port, pin);
    IfxPort_setPinModeOutput(port, pin,
                             IfxPort_OutputMode_pushPull,
                             IfxPort_OutputIdx_general);
}
/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void BiosRom_Init(void)
{
    /* Step 1: MISO/MOSI stay high-impedance so the AURIX doesn't drive
     * those BIOS SPI lines. */
    prv_TriStatePin(BIOS_SPI_PORT, BIOS_SPI_MISO_PIN);
    prv_TriStatePin(BIOS_SPI_PORT, BIOS_SPI_MOSI_PIN);

    /* Step 1b: 7D797 v0.1 work-around — CLK (P22.7) and CS# (P22.11) are
     * driven push-pull HIGH instead of tri-stated, so the auto-bidirectional
     * TXB0604RWB buffer (U61) stays latched HIGH across AURIX_SPI_SEL toggles
     * and the APU can boot.  See file header.
     * TODO(7D797 v0.2): revert to prv_TriStatePin() once HW uses a
     *  unidirectional buffer. */
    prv_DrivePinHigh(BIOS_SPI_PORT, BIOS_SPI_CLK_PIN);
    prv_DrivePinHigh(BIOS_SPI_PORT, BIOS_SPI_CS_PIN);

    /* Step 2: Set APU_ROM_SPI_SEL to release bus to Ryzen */
    if (BIOS_SEL_RYZEN == 0u)
    {
        IfxPort_setPinLow(AppPin_GetPort(PIN_APU_ROM_SPI_SEL.portIdx),
                          PIN_APU_ROM_SPI_SEL.pinIdx);
    }
    else
    {
        IfxPort_setPinHigh(AppPin_GetPort(PIN_APU_ROM_SPI_SEL.portIdx),
                           PIN_APU_ROM_SPI_SEL.pinIdx);
    }

    /* Ensure the SEL pin is configured as output */
    IfxPort_setPinModeOutput(AppPin_GetPort(PIN_APU_ROM_SPI_SEL.portIdx),
                             PIN_APU_ROM_SPI_SEL.pinIdx,
                             IfxPort_OutputMode_pushPull,
                             IfxPort_OutputIdx_general);

    s_released = TRUE;

    Debug_Print("[BIOS_ROM] Init: MISO/MOSI Hi-Z, CLK/CS# driven HIGH (v0.1 w/a), SPI_SEL -> Ryzen\r\n");
}

void BiosRom_ReleaseBus(void)
{
    if (s_released) return;

    /* MISO/MOSI back to Hi-Z; CLK/CS# held push-pull HIGH for the
     * 7D797 v0.1 TXB0604RWB buffer work-around (see file header).
     * TODO(7D797 v0.2): revert CLK/CS# to prv_TriStatePin() on HW with a
     *  unidirectional buffer. */
    prv_TriStatePin(BIOS_SPI_PORT, BIOS_SPI_MISO_PIN);
    prv_TriStatePin(BIOS_SPI_PORT, BIOS_SPI_MOSI_PIN);
    prv_DrivePinHigh(BIOS_SPI_PORT, BIOS_SPI_CLK_PIN);
    prv_DrivePinHigh(BIOS_SPI_PORT, BIOS_SPI_CS_PIN);

    if (BIOS_SEL_RYZEN == 0u)
        IfxPort_setPinLow(AppPin_GetPort(PIN_APU_ROM_SPI_SEL.portIdx),
                          PIN_APU_ROM_SPI_SEL.pinIdx);
    else
        IfxPort_setPinHigh(AppPin_GetPort(PIN_APU_ROM_SPI_SEL.portIdx),
                           PIN_APU_ROM_SPI_SEL.pinIdx);

    s_released = TRUE;
    Debug_Print("[BIOS_ROM] Bus released to Ryzen\r\n");
}

boolean BiosRom_IsReleased(void)
{
    return s_released;
}