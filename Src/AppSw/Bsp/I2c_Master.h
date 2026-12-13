/**
 * @file    I2c_Master.h
 * @brief   Polling I2C master wrapper over iLLD IfxI2c.
 *
 * Configured for I2C0, 400 kHz Fast Mode, P13.1 (SCL) / P13.2 (SDA).
 * All transactions are blocking with a STM-based timeout guard.
 * TODO: temporary parallel of iLLD write2/read2 until Infineon adds
 * a bounded transfer. See I2c_Master.c.
 * The CYPD6129 HPI register access protocol uses 2-byte little-endian
 * register addresses, so both raw byte-array and addressed-read helpers
 * are provided.
 */

#ifndef I2C_MASTER_H
#define I2C_MASTER_H

#include "Ifx_Types.h"

/** I2C bus frequency — 400 kHz Fast Mode. */
#define I2C_MASTER_FREQ_HZ      400000u

/** Bound for "bus idle before START" (and one reinit retry). */
#define I2C_MASTER_TIMEOUT_MS   10u

/** Bound for each RIS / TX_END wait inside a transfer.
 *  iLLD 1.20.0 write2/read2 spin forever on RIS==0; we never call those. */
#define I2C_XFER_TIMEOUT_MS     20u

/** Per-wait bound for the CYPD6129 PD controllers on bus 0 only. They may
 *  stretch SCL for tens of ms while busy (Infineon guidance: 100 ms). The
 *  APU targets on the same bus keep the bus timeout. */
#ifndef I2C_PD_XFER_TIMEOUT_MS
#define I2C_PD_XFER_TIMEOUT_MS  100u
#endif
#define I2C_PD_ADDR0            0x40u
#define I2C_PD_ADDR1            0x42u

typedef enum
{
    I2C_OK      = 0,
    I2C_ERR_NAK,
    I2C_ERR_ARB_LOST,
    I2C_ERR_TIMEOUT,
    I2C_ERR_BUS_BUSY
} I2c_Status_t;

/**
 * @brief Initialise I2C0 master. Call after Stm_Init().
 */
void I2cMaster_Init(void);

/**
 * @brief Write len bytes from pData to the device at addr (7-bit).
 */
I2c_Status_t I2cMaster_Write(uint8 addr7bit, const uint8 *pData, uint16 len);

/**
 * @brief Read len bytes from the device at addr into pBuf.
 *        Performs a combined write (register address) then repeated-START read.
 *        regAddr is sent as a 2-byte little-endian value to match the
 *        CYPD6129 HPI addressing scheme.
 */
I2c_Status_t I2cMaster_ReadReg16_Bus(uint8 busIdx, uint8 addr7bit,
                                      uint16 regAddr, uint8 *pBuf,
                                      uint16 len);
/**
 * @brief Write len bytes to a 16-bit register address.
 */
I2c_Status_t I2cMaster_WriteReg16_Bus(uint8 busIdx, uint8 addr7bit,
                                       uint16 regAddr, const uint8 *pData,
                                       uint16 len);


/**
 * @brief Reads bytes from 8-bit register
 */
I2c_Status_t I2cMaster_ApmlReadByte(uint8 addr7bit, uint8 regAddr, uint8 *pData);

/**
 * @brief Reads bytes from 8-bit register with bus index
 */
I2c_Status_t I2cMaster_ReadReg8_Bus(uint8 busIdx, uint8 addr7bit,
                                    uint8 regAddr, uint8 *pData);

/**
 * @brief Write one command byte, repeated-START, then read len bytes.
 *        This is the APU USB-PD I2C target read format (Guide 57239
 *        Figure 4): Type-3 = 80h/3 bytes, Type-4 = A0h/4, Type-5 = A2h/1.
 */
I2c_Status_t I2cMaster_ReadCmd8_Bus(uint8 busIdx, uint8 addr7bit,
                                    uint8 cmd, uint8 *pBuf, uint16 len);
/**
 * @brief Reinitialise an I2C peripheral to recover from a stuck bus.
 * @param busIdx  0 = I2C0 (CYPD/HPI), 1 = I2C1 (APML/SB-TSI)
 */
void I2cMaster_ReinitBus(uint8 busIdx);

/**
 * @brief Abort an in-flight master transfer: stop kernel, clear FIFOs,
 *        re-init the module.  Does not call iLLD releaseBus (that waits
 *        forever for TX_END — the same hang we are escaping).
 */
void I2cMaster_AbortBus(uint8 busIdx);

/**
 * @brief Leave-S0 hygiene: abort/reinit the I2C1 APML master.
 *        Call from PowerManager on S0→S5 / S0i3 / fault / forced-off.
 *        Does not touch the I2C0 sideband slave.
 */
void I2cMaster_OnLeaveS0(void);

/**
 * @brief Re-enter-S0 hygiene: reinit the I2C1 APML master.
 *        Call from PowerManager when entering PM_STATE_ON.
 */
void I2cMaster_OnEnterS0(void);

uint32 I2cMaster_GetRawBusStatus(uint8 busIdx);

/**
 * @brief Set the per-transfer wait timeout for one bus at run time.
 *        0 = I2C0 (CYPD/HPI), 1 = I2C1 (APML). Default is
 *        I2C_XFER_TIMEOUT_MS. The PD targets on bus 0 always get at least
 *        I2C_PD_XFER_TIMEOUT_MS. Clamped to [1, 1000] ms.
 */
void I2cMaster_SetXferTimeoutMs(uint8 busIdx, uint32 ms);

/**
 * @brief Read the per-bus diagnostic counters (any out pointer may be NULL).
 * @param timeouts       total bounded-wait timeouts on this bus
 * @param longestWaitMs  longest single RIS/TX_END wait observed (ms)
 * @param transfers      total master transactions started on this bus
 * @param xferTimeoutMs  the current per-transfer timeout for this bus
 */
void I2cMaster_GetStats(uint8 busIdx, uint32 *timeouts, uint32 *longestWaitMs,
                        uint32 *transfers, uint32 *xferTimeoutMs);

/** @brief Clear the per-bus diagnostic counters (keeps the timeout setting). */
void I2cMaster_ResetStats(uint8 busIdx);

/**
 * @brief Cross-core bus-lock statistics (any out pointer may be NULL).
 *        Every master transaction on a bus is serialised by one cross-core
 *        lock; these show whether two cores actually collided on it.
 * @param pContended  acquires that had to wait because another core held it
 * @param pTimeouts   acquires that gave up after the lock timeout (holder stuck)
 * @param pMaxWaitMs  longest time spent waiting for the lock (ms)
 */
/* Number of STOP conditions sent to end combined (repeated-start) reads, and
 * how many of those timed out. */
void I2cMaster_GetStopStats(uint8 busIdx, uint32 *pSent, uint32 *pFailed);

/* Line recoveries run after a timeout or a stuck-busy bus (SCL pulses until
 * SDA is released, then a STOP), how many found SDA held low, and how many
 * left the bus still busy after the module reinit. */
void I2cMaster_GetRecoveryStats(uint8 busIdx, uint32 *pRuns,
                                uint32 *pSdaStuck, uint32 *pStillBusy);

void I2cMaster_GetLockStats(uint8 busIdx, uint32 *pContended,
                            uint32 *pTimeouts, uint32 *pMaxWaitMs);

#endif /* I2C_MASTER_H */
