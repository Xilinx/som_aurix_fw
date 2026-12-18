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
#include "Uart_Debug.h"

/* Bounds of the PROGRAMMED flash image, provided by the linker
 * (tc387.ld .fw_fingerprint section).  We CRC only this range: reading past
 * __fw_image_end into erased/virgin PFlash would raise an uncorrectable-ECC
 * bus trap on TC3xx.  These mark the pfls0 (default_rom) image, which holds
 * the full application. */
extern const uint8 __fw_image_start[];
extern const uint8 __fw_image_end[];

/* Compute the running-image CRC at boot (1) or skip it (0). */
#ifndef VERSION_IMAGE_CRC_ENABLE
#define VERSION_IMAGE_CRC_ENABLE    1u
#endif

/* CRC the flash in 4 KB chunks, servicing the watchdog between chunks. */
#define VERSION_CRC_CHUNK           4096u

/* Hard safety cap on the CRC length.  pfls0 is 0x110000 (1 MB) on this device;
 * if the linker symbols ever yield a length of 0 or > this, we SKIP the CRC
 * rather than risk reading erased flash (which traps on TC3xx). */
#define VERSION_IMAGE_MAX_LEN       0x110000u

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
 * CRC-32 the programmed flash image, bounded by the linker symbols so we never
 * read erased flash.  Deterministic for a given linked image (identical build
 * -> identical CRC).  Covers the pfls0 application image.
 */
static uint32 prv_CrcImage(void (*keepAliveCb)(void))
{
    const uint8 *base = __fw_image_start;
    uint32 size = (uint32)(__fw_image_end - __fw_image_start);
    uint32 off  = 0u;
    uint32 crc  = Crc32_Init();

    while (off < size)
    {
        uint32 chunkLen = size - off;
        if (chunkLen > VERSION_CRC_CHUNK)
        {
            chunkLen = VERSION_CRC_CHUNK;
        }

        crc  = Crc32_Update(crc, base + off, chunkLen);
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
    uint32 size = (uint32)(__fw_image_end - __fw_image_start);

    /* Refuse to scan an implausible range (0 or beyond pfls0): reading erased
     * flash would raise an uncorrectable-ECC bus trap. */
    if ((size == 0u) || (size > VERSION_IMAGE_MAX_LEN))
    {
        s_crcValid = FALSE;
        return;
    }

    s_imageCrc = prv_CrcImage(keepAliveCb);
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
