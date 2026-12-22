# v0.4 COM-HPC AURIX Firmware

**Tag:** `v0.4`  •  **Commit:** `e0e3e0a`  •  **Release date:** 22 Dec 2026  •  **Target:** `main`

> Format follows the previous [v0.3 release](https://github.com/Xilinx/som_aurix_fw/releases).

## Summary

v0.4 is an **early PD-Controller enablement** snapshot on top of v0.3. It brings up
the AURIX EC ↔ APU USB-PD hand-off with the interrupt-driven crossbar protocol
required by the AMD USB Power Delivery I2C Target Programming Guide (57239 Rev 1.00),
adds USB4/TBT3 mode support, and hardens the PD-to-EC Busy hand-off. The snapshot
(`e0e3e0a`) is the head of `main`.

A few PD-Controller items from the ongoing hand-off specification discussion remain
open (0xE5 handling and related refinements). They do not affect the content of this
snapshot and are scoped for v0.5.

## What's New in v0.4

- **APU crossbar protocol compliance** — the EC reads the APU Type-3 port-status
  register only after a USBC_PD_INT interrupt that reports a pending port-status
  source (Type-5 b0/b1/b2); the crossbar write-gate uses the EC's internal
  Crossbar-Ready mirror; the mirror is refreshed only from an interrupt-driven read
  and only when the port command status is not "in progress"; the mirror is cleared
  on APU reset. This removes the out-of-protocol reads that previously returned
  invalid port-status frames and blocked a port from coming up.
- **Hand-off robustness** — Busy is held while the APU is not ready; a Safe request
  while the crossbar is not ready completes at once with no APU write; the EC never
  autonomously forces the APU off; Busy is cleared only by the EC, including on
  command completion, port disable and detach.
- **USB4 / TBT3** — Type-1 command support for USB4/TBT3 mode with the correct
  Phase-1 USB4/TBT3 flag handling.
- **Type-5 decode** — the APU interrupt-status byte is decoded into its PHY /
  transfer-error / command-complete / crossbar-change / mailbox fields in the trace.
- **Diagnostics** — `usbpd trace`, `usbpd apustat`, `usbpd handoff`, and HPI reads
  via `i2cid` / `i2cread8` for PD identity and status.
- **Build** — `.fw_image_crc` output-section flags derived from the input section to
  remove an incompatible section-flags warning; the CRC word still lands in flash.

## Validation

- Both PD ports bring up USB3 → DP4 (display) and USB mass-storage, including
  concurrent dual-port use; disconnect/reconnect repeats cleanly.
- Every APU Type-3 read is valid (`50 xx 40`, Crossbar-Ready = 1), APU error flags = 0,
  and across the plug matrix: 0 command timeouts, 0 NAK, 0 reject, 0 abort, no 0xC0.
  Configure times 3–19 ms.
- PD identity: CYPD6129, `DEVICE_MODE = 0x0092` (FW2), `SILICON_ID = 0x3E00`,
  PD FW `0.2.0x09` on both ports.
- Crossbar-Ready is set before the OS (confirmed in BIOS setup: Type-3 `50 40 40`,
  Type-5 `0x80`).
- USB4/TBT3 configuration is included and was validated on the companion PD
  bring-up (USB4 and DP alternate modes); this SoM cycle covered USB3, DP4 and
  USB mass-storage.

## Open Items (scoped to v0.5)

- 0xE5 detach-flow handling in the EC.
- Remaining PD-Controller refinements under the hand-off specification revision.

### Carried from v0.3

OTA/SOTA safety, NV event logging, FuSa SPI slave, Debug CLI, self-test suite, APU
sideband protocol, TLF35585 safety support, APML temperature monitoring, multicore
architecture (USB-PD on CPU3), virtual HPD, topology config and I2C diagnostics.
See the [v0.3 notes](https://github.com/Xilinx/som_aurix_fw/releases) for the full list.

## Images

| Variant | Image CRC | Size (bytes) |
|---|---|---|
| System-on-Module, Debug | `0x96693E0B` | 316019 |
| System-on-Module, Release | `0x2FA4F71C` | 205179 |
| Eval Board, Debug | `0x4529FD91` | 304787 |
| Eval Board, Release | `0xDB86B3D5` | 197421 |

All four build from `e0e3e0a` with the HIGHTEC TriCore GCC 4.9.4 toolchain.

> **Eval Board images exclude the USB-PD stack** (and SysMonitor / ComHpcWdt). The
> PD-Controller enablement in this release applies to the **System-on-Module** images;
> the Eval images are provided for non-PD bring-up only.

**Verifying a flashed image:** after flashing, the EC `status` command reports
`Img CRC`, which must match the value above for that variant (e.g. SoM Debug =
`0x96693E0B`).
