/**
 * @file    Version.h
 * @brief   Single source of truth for firmware version + build fingerprint.
 *
 * Reporting model (agreed with Wes, 7D797 factory-update traceability):
 *
 *   1. Semantic version "vX.Y" (FW_VERSION_SEMVER below) is the ONLY
 *      customer-facing version.  It is hand-edited here and bumped ONLY on
 *      an official release.  The boot banner and both CLI handlers
 *      (`version`, `status`) all derive their text from this one header, so
 *      they can never drift apart (previously the string was duplicated in
 *      three places).
 *
 *   2. Build fingerprint = git short SHA + a 4-hex configuration hash.
 *      Both come from the auto-generated BuildInfo.h (tools/gen_buildinfo.py,
 *      run as a pre-build step).  The fingerprint is REPRODUCIBLE: building
 *      the same commit with the same configuration on any machine yields the
 *      same SHA+CFG pair (and the same bits).  Nothing that varies between
 *      builders (build timestamp, builder name, branch) is part of the
 *      identity, and __DATE__/__TIME__ are deliberately NOT used anywhere.
 *        - SHA  : identifies the source revision.
 *        - CFG  : CRC-16 over the normalized build inputs (opt level, -D
 *                 defines, debug/release, linker script, toolchain version),
 *                 so a debug build cannot be mistaken for a release build of
 *                 the same commit.
 *
 *   3. Image CRC-32 is the authoritative check that the flashed bits actually
 *      changed.  Computed at BUILD time over the final image and patched into
 *      a reserved word (tools/patch_image_crc.py); firmware only reads that
 *      word.  No runtime flash scan — a linear read would hit erased flash and
 *      trap on TC3xx.  Identical source+config -> identical image -> same CRC.
 *
 * Displayed format:
 *   version :  TC387 COM-HPC Controller v0.4-rc (build 1a2b3c4, cfg 9E21, img CRC 0x8F3AC11D)
 *   status  :  full multi-line detail (adds branch / commit date as INFO only)
 */

#ifndef VERSION_H
#define VERSION_H

#include "Ifx_Types.h"

/* ================================================================== */
/*  Customer-facing semantic version — bump ONLY on official release  */
/* ================================================================== */
#define FW_PRODUCT_NAME     "TC387 COM-HPC Controller"
#define FW_VERSION_MAJOR    0u
#define FW_VERSION_MINOR    4u
/* Pre-release qualifier: "" for a final release, "-rc"/"-dev" otherwise. */
#define FW_VERSION_SUFFIX   "-rc"
#define FW_VERSION_SEMVER   "v0.4" FW_VERSION_SUFFIX

/* Board tag appended to the human-readable strings. */
#if defined(TARGET_EVAL_BOARD)
#define FW_BOARD_TAG        " [EVAL BOARD]"
#else
#define FW_BOARD_TAG        ""
#endif

/* ================================================================== */
/*  Public API                                                        */
/* ================================================================== */

/**
 * @brief  Version subsystem init (no-op; kept for call-site compatibility).
 *
 * The image CRC is baked in at build time, so there is nothing to compute at
 * runtime and no flash is scanned.  @p keepAliveCb is ignored.
 */
void Version_Init(void (*keepAliveCb)(void));

/** @brief  Build-time image CRC-32 (0xFFFFFFFF if the image was not patched). */
uint32 Version_GetImageCrc(void);

/** @brief  Boot banner: product, semantic version, build SHA + cfg hash. */
void Version_PrintBanner(void);

/** @brief  Compact one-line form used by the `version` CLI command. */
void Version_PrintCompact(void);

/** @brief  Full multi-line detail used by the `status` CLI command. */
void Version_PrintFull(void);

#endif /* VERSION_H */
