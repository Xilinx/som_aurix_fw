/**
 * @file    Version.c
 * @brief   Firmware version + reproducible build-fingerprint reporting.
 *
 * See Version.h for the reporting model.  This file never uses __DATE__ or
 * __TIME__: the fingerprint must be reproducible for a given commit+config.
 */

#include "Version.h"
#include "BuildInfo.h"      /* auto-generated: FW_GIT_SHA / FW_GIT_DIRTY /
                             *                 FW_CFG_HASH / FW_GIT_BRANCH /
                             *                 FW_GIT_COMMIT_DATE */
#include "Crc32.h"
#include "Swap.h"
#include "PFlash.h"
#include "Uart_Debug.h"

/* Compute the running-image CRC at boot (1) or skip it (0). */
#ifndef VERSION_IMAGE_CRC_ENABLE
#define VERSION_IMAGE_CRC_ENABLE    1u
#endif

/* CRC the flash in 4 KB chunks, servicing the watchdog between chunks. */
#define VERSION_CRC_CHUNK           4096u

/* Append a "-dirty" marker to the SHA when the working tree had uncommitted
 * changes at build time.  This is still reproducible: a clean checkout of the
 * same commit is never "-dirty". */
#if (FW_GIT_DIRTY != 0)
#define FW_GIT_SHA_STR              FW_GIT_SHA "-dirty"
#else
#define FW_GIT_SHA_STR              FW_GIT_SHA
#endif

static uint32  s_imageCrc = 0u;
static boolean s_crcValid = FALSE;

/* ================================================================== */
/*  Private                                                           */
/* ================================================================== */

/**
 * CRC-32 the active PFlash bank.  Erased regions read as 0xFF, so the result
 * is deterministic for a given linked image (identical build -> identical CRC).
 */
static uint32 prv_CrcActiveBank(void (*keepAliveCb)(void))
{
    uint32 base = Swap_GetActiveLogicalBase();
    uint32 size = PFLASH_BANK_A_SIZE;   /* both banks are 4 MB */
    uint32 off  = 0u;
    uint32 crc  = Crc32_Init();

    if (base == 0u)
    {
        base = PFLASH_BANK_A_BASE;      /* SWAP not mapped: still PF0 */
    }

    while (off < size)
    {
        uint32 chunkLen = size - off;
        if (chunkLen > VERSION_CRC_CHUNK)
        {
            chunkLen = VERSION_CRC_CHUNK;
        }

        crc  = Crc32_Update(crc, (const uint8 *)(base + off), chunkLen);
        off += chunkLen;

        if (keepAliveCb != NULL_PTR)
        {
            keepAliveCb();
        }
    }

    return Crc32_Final(crc);
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void Version_Init(void (*keepAliveCb)(void))
{
#if (VERSION_IMAGE_CRC_ENABLE == 1u)
    s_imageCrc = prv_CrcActiveBank(keepAliveCb);
    s_crcValid = TRUE;
#else
    (void)keepAliveCb;
#endif
}

uint32 Version_GetImageCrc(void)
{
    return s_imageCrc;
}

void Version_PrintBanner(void)
{
    /* Image CRC is not available yet at banner time (PFlash not initialised),
     * so the banner reports the source+config identity only. */
    Debug_Printf("\r\n%s %s%s [MULTICORE]\r\n",
                 FW_PRODUCT_NAME, FW_VERSION_SEMVER, FW_BOARD_TAG);
    Debug_Printf("  build %s  cfg %s\r\n", FW_GIT_SHA_STR, FW_CFG_HASH);
}

void Version_PrintCompact(void)
{
    if (s_crcValid)
    {
        Debug_Printf("  %s %s (build %s, cfg %s, img CRC 0x%08X)\r\n",
                     FW_PRODUCT_NAME, FW_VERSION_SEMVER,
                     FW_GIT_SHA_STR, FW_CFG_HASH, (unsigned)s_imageCrc);
    }
    else
    {
        Debug_Printf("  %s %s (build %s, cfg %s, img CRC n/a)\r\n",
                     FW_PRODUCT_NAME, FW_VERSION_SEMVER,
                     FW_GIT_SHA_STR, FW_CFG_HASH);
    }
}

void Version_PrintFull(void)
{
    Debug_Printf("  FW:       %s %s%s\r\n",
                 FW_PRODUCT_NAME, FW_VERSION_SEMVER, FW_BOARD_TAG);
    Debug_Printf("  Build:    %s  (cfg %s)\r\n", FW_GIT_SHA_STR, FW_CFG_HASH);
    if (s_crcValid)
    {
        Debug_Printf("  Img CRC:  0x%08X\r\n", (unsigned)s_imageCrc);
    }
    else
    {
        Debug_Printf("  Img CRC:  n/a\r\n");
    }
    /* Informational only — NOT part of the fingerprint identity. */
    Debug_Printf("  Source:   branch %s  commit %s\r\n",
                 FW_GIT_BRANCH, FW_GIT_COMMIT_DATE);
}
