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
#include "Uart_Debug.h"

/*
 * Image CRC-32: computed at BUILD time over the final binary and patched into
 * the reserved word below by tools/patch_image_crc.py (a "reserve-and-patch"
 * step run after objcopy).  Firmware only READS this one word — it never scans
 * flash at runtime.  That is deliberate: a linear read across the flash image
 * would hit erased/virgin cells (section-alignment gaps, the boot-header page,
 * the unused tail of the bank), and on TC3xx a read of never-programmed flash
 * raises an uncorrectable-ECC bus trap (this caused an early-boot hang).
 *
 * Reproducible: identical source+config -> identical binary -> identical CRC.
 * The placeholder means "not patched" (e.g. a raw ELF loaded in a debugger
 * that skipped the post-build step); firmware then reports the CRC as n/a.
 */
#define FW_IMAGE_CRC_PLACEHOLDER    0xFFFFFFFFu

const volatile uint32 g_FwImageCrc
    __attribute__((used, section(".fw_image_crc"))) = FW_IMAGE_CRC_PLACEHOLDER;

/* Append a "-dirty" marker to the SHA when the working tree had uncommitted
 * changes at build time.  Still reproducible: a clean checkout of the same
 * commit is never "-dirty". */
#if (FW_GIT_DIRTY != 0)
#define FW_GIT_SHA_STR              FW_GIT_SHA "-dirty"
#else
#define FW_GIT_SHA_STR              FW_GIT_SHA
#endif

/* ================================================================== */
/*  Private                                                           */
/* ================================================================== */

static boolean prv_CrcValid(void)
{
    return (g_FwImageCrc != FW_IMAGE_CRC_PLACEHOLDER);
}

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

void Version_Init(void (*keepAliveCb)(void))
{
    /* No runtime flash scan — the image CRC is baked in at build time.
     * Retained for call-site/API compatibility. */
    (void)keepAliveCb;
}

uint32 Version_GetImageCrc(void)
{
    return g_FwImageCrc;
}

void Version_PrintBanner(void)
{
    Debug_Printf("\r\n%s %s%s [MULTICORE]\r\n",
                 FW_PRODUCT_NAME, FW_VERSION_SEMVER, FW_BOARD_TAG);
    Debug_Printf("  build %s  cfg %s\r\n", FW_GIT_SHA_STR, FW_CFG_HASH);
}

void Version_PrintCompact(void)
{
    if (prv_CrcValid())
    {
        Debug_Printf("  %s %s (build %s, cfg %s, img CRC 0x%08X)\r\n",
                     FW_PRODUCT_NAME, FW_VERSION_SEMVER,
                     FW_GIT_SHA_STR, FW_CFG_HASH, (unsigned)g_FwImageCrc);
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
    Debug_Printf("  Build:    %s  (cfg %s, %s)\r\n",
                 FW_GIT_SHA_STR, FW_CFG_HASH, FW_BUILD_PROFILE);
    if (prv_CrcValid())
    {
        Debug_Printf("  Img CRC:  0x%08X\r\n", (unsigned)g_FwImageCrc);
    }
    else
    {
        Debug_Printf("  Img CRC:  n/a (image not patched)\r\n");
    }
    /* Informational only — NOT part of the fingerprint identity.
     * The branch name is deliberately NOT printed: it would be compiled into
     * the image, making the img CRC depend on which branch was built, so the
     * same commit + config would no longer give the same bits.  The branch is
     * recorded host-side in manifest.json instead. */
    Debug_Printf("  Source:   commit %s\r\n", FW_GIT_COMMIT_DATE);
}
