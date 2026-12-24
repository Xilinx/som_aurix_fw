#!/usr/bin/env python3
"""
gen_manifest.py - emit a per-build release manifest for factory verification.

Collects everything the factory needs to confirm, against a single file, that a
board is running the intended image:

  product, version, profile, git sha (+dirty), cfg hash,
  image CRC-32, image byte count, and the sha256 of the .hex file.

The image CRC is recomputed from the .hex with the exact same definition the
firmware reports (CRC-32 over all programmed bytes, excluding the reserved
g_FwImageCrc word), so manifest == device == file by construction.

Usage:
  gen_manifest.py --elf <elf> --hex <hex> [--nm tricore-elf-nm]
                  [--version-header Src/AppSw/Main/Version.h]
                  [--buildinfo Src/AppSw/Main/BuildInfo.h]
                  [--out <path without extension>]   (default: <hex dir>/manifest)
"""

import argparse
import binascii
import hashlib
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch_image_crc import find_symbol_addr, parse_hex  # noqa: E402


def _image_crc(data, addr):
    """CRC-32 over every programmed byte except the 4-byte reserved word
    (same definition the firmware reports and patch_image_crc.py patches)."""
    word = set(range(addr, addr + 4))
    stream = bytes(data[x] for x in sorted(data) if x not in word)
    return binascii.crc32(stream) & 0xFFFFFFFF, len(stream)


def _macros(path):
    out = {}
    if path and os.path.exists(path):
        for m in re.finditer(r'#define[ \t]+(\w+)[ \t]+(.+)', open(path).read()):
            out[m.group(1)] = m.group(2).strip()
    return out


def _semver(vh):
    m = _macros(vh)
    maj = re.sub(r'[uU]$', '', m.get("FW_VERSION_MAJOR", "0"))
    mino = re.sub(r'[uU]$', '', m.get("FW_VERSION_MINOR", "0"))
    suf = m.get("FW_VERSION_SUFFIX", '""').strip('"')
    name = m.get("FW_PRODUCT_NAME", '"unknown"').strip('"')
    return name, "v%s.%s%s" % (maj, mino, suf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", required=True)
    ap.add_argument("--hex", required=True)
    ap.add_argument("--nm", default="tricore-elf-nm")
    ap.add_argument("--symbol", default="g_FwImageCrc")
    ap.add_argument("--version-header", default="Src/AppSw/Main/Version.h")
    ap.add_argument("--buildinfo", default="Src/AppSw/Main/BuildInfo.h")
    ap.add_argument("--out")
    a = ap.parse_args()

    product, version = _semver(a.version_header)
    bi = _macros(a.buildinfo)

    addr = find_symbol_addr(a.nm, a.elf, a.symbol)
    data, _ = parse_hex(a.hex)
    crc, nbytes = _image_crc(data, addr)

    with open(a.hex, "rb") as f:
        sha256 = hashlib.sha256(f.read()).hexdigest()

    dirty = int(bi.get("FW_GIT_DIRTY", "0"))
    sha = bi.get("FW_GIT_SHA", '"unknown"').strip('"')

    manifest = {
        "product":      product,
        "version":      version,
        "profile":      bi.get("FW_BUILD_PROFILE", '"unknown"').strip('"'),
        "git_sha":      sha,
        "git_dirty":    bool(dirty),
        "cfg_hash":     bi.get("FW_CFG_HASH", '"0000"').strip('"'),
        "image_crc32":  "0x%08X" % crc,
        "image_bytes":  nbytes,
        "hex_sha256":   sha256,
        "git_branch":   bi.get("FW_GIT_BRANCH", '"?"').strip('"'),
        "commit_date":  bi.get("FW_GIT_COMMIT_DATE", '"?"').strip('"'),
    }

    base = a.out or os.path.join(os.path.dirname(a.hex), "manifest")
    with open(base + ".json", "w") as f:
        json.dump(manifest, f, indent=2)
        f.write("\n")

    display_sha = sha + ("-dirty" if dirty else "")
    lines = [
        "%s %s" % (product, version),
        "  profile    : %s" % manifest["profile"],
        "  build      : %s  (cfg %s)" % (display_sha, manifest["cfg_hash"]),
        "  image CRC32 : %s  (%d bytes)" % (manifest["image_crc32"], nbytes),
        "  hex sha256  : %s" % sha256,
        "  source      : branch %s  commit %s" %
        (manifest["git_branch"], manifest["commit_date"]),
    ]
    with open(base + ".txt", "w") as f:
        f.write("\n".join(lines) + "\n")

    sys.stderr.write("[manifest] %s.json  (%s %s, CRC %s%s)\n" %
                     (base, product, version, manifest["image_crc32"],
                      "  WARNING: built -dirty" if dirty else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
