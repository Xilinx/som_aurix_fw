#!/usr/bin/env python3
"""
patch_image_crc.py - compute the firmware image CRC-32 and patch it into the
reserved word g_FwImageCrc (.fw_image_crc section) inside the Intel HEX.

Why build-time patch instead of a runtime flash scan:
  The firmware must NOT CRC flash at runtime - a linear read across the image
  hits erased/virgin cells (section-alignment gaps, boot-header page, unused
  bank tail) and on TC3xx that raises an uncorrectable-ECC bus trap (boot hang).
  Instead we CRC the final image here and bake the result into one word that the
  firmware simply reads.

CRC definition (reproducible):
  binascii.crc32 over every programmed byte of the HEX in ascending address
  order, EXCLUDING the 4 bytes of the reserved word itself.  Identical source +
  config -> identical HEX -> identical CRC.

Usage:
  patch_image_crc.py --elf <elf> --hex <hex> [--nm tricore-elf-nm]
                     [--symbol g_FwImageCrc]
"""

import argparse
import binascii
import subprocess
import sys


def find_symbol_addr(nm, elf, symbol):
    out = subprocess.check_output([nm, elf]).decode("utf-8", "replace")
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == symbol:
            return int(parts[0], 16)
    raise SystemExit("patch_image_crc: symbol %s not found in %s" % (symbol, elf))


def parse_hex(path):
    """Return (data: dict addr->byte, trailer_records: list of raw lines)."""
    data = {}
    trailers = []          # type 03/05 start-address records, re-emitted as-is
    upper = 0
    with open(path, "r") as f:
        for raw in f:
            raw = raw.strip()
            if not raw or raw[0] != ":":
                continue
            b = bytes.fromhex(raw[1:])
            count, addr_hi, addr_lo, rectype = b[0], b[1], b[2], b[3]
            payload = b[4:4 + count]
            addr = (addr_hi << 8) | addr_lo
            if rectype == 0x00:          # data
                base = (upper << 16) | addr
                for i, byte in enumerate(payload):
                    data[base + i] = byte
            elif rectype == 0x04:        # extended linear address
                upper = (payload[0] << 8) | payload[1]
            elif rectype == 0x02:        # extended segment address
                upper = ((payload[0] << 8) | payload[1]) >> 12
            elif rectype == 0x01:        # EOF
                pass
            elif rectype in (0x03, 0x05):  # start address - preserve verbatim
                trailers.append(raw)
    return data, trailers


def hex_record(rectype, addr16, payload):
    count = len(payload)
    body = bytes([count, (addr16 >> 8) & 0xFF, addr16 & 0xFF, rectype]) + bytes(payload)
    chk = (-sum(body)) & 0xFF
    return ":" + body.hex().upper() + "%02X" % chk


def emit_hex(path, data, trailers, row=16):
    addrs = sorted(data)
    lines = []
    upper = None
    i = 0
    n = len(addrs)
    while i < n:
        start = addrs[i]
        # gather a contiguous run that stays within one row and one 64 KB page
        run = [data[start]]
        a = start
        while (i + len(run) < n and
               addrs[i + len(run)] == a + 1 and
               len(run) < row and
               ((a + 1) >> 16) == (start >> 16)):
            a += 1
            run.append(data[a])
        hi = start >> 16
        if hi != upper:
            lines.append(hex_record(0x04, 0, [(hi >> 8) & 0xFF, hi & 0xFF]))
            upper = hi
        lines.append(hex_record(0x00, start & 0xFFFF, run))
        i += len(run)
    lines.extend(trailers)
    lines.append(":00000001FF")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", required=True)
    ap.add_argument("--hex", required=True)
    ap.add_argument("--nm", default="tricore-elf-nm")
    ap.add_argument("--symbol", default="g_FwImageCrc")
    a = ap.parse_args()

    addr = find_symbol_addr(a.nm, a.elf, a.symbol)
    data, trailers = parse_hex(a.hex)

    word = set(range(addr, addr + 4))
    missing = [x for x in word if x not in data]
    if missing:
        raise SystemExit("patch_image_crc: CRC word @0x%08X not present in HEX" % addr)

    # CRC over every programmed byte except the reserved word, ascending address.
    stream = bytes(data[x] for x in sorted(data) if x not in word)
    crc = binascii.crc32(stream) & 0xFFFFFFFF

    # Patch the word, little-endian.
    for i in range(4):
        data[addr + i] = (crc >> (8 * i)) & 0xFF

    emit_hex(a.hex, data, trailers)
    sys.stderr.write("[image-crc] %s  g_FwImageCrc@0x%08X = 0x%08X  (%d bytes)\n"
                     % (a.hex, addr, crc, len(stream)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
