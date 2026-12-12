# DS5Dongle-OTS (Other Target Support)

An unofficial fork of [DS5Dongle](https://github.com/awalol/DS5Dongle) by
[awalol](https://github.com/awalol), for boards that are **not** RP2350-based.

DS5Dongle turns a small board into a wireless adapter for the DualSense: the
controller connects over Bluetooth and appears to the PC as a wired one, with
HD haptics, the speaker and headset jack, and the microphone.

**Using a Raspberry Pi Pico 2 W or another RP2350 board, such as Waveshare's
RP2350B-Plus-W? Use [DS5Dongle](https://github.com/awalol/DS5Dongle) itself.**
This fork doesn't publish RP2350 firmware.

## This branch: based on DS5Dongle v0.7.2

This is `release/v0.7.2-ots`, the source of the `v0.7.2-ots.*` releases. It is
DS5Dongle v0.7.2 (`v0.7.2-hotfix`) with this fork's two ports added: the same
ports as on `OTS`, which is based on DS5Dongle v0.8.0, carried back to v0.7.2's
code. The firmware behaves as DS5Dongle v0.7.2; nothing from DS5Dongle after
v0.7.2 is included. Each port's README lists where this branch differs from the
v0.8.0 one.

**This branch has not been tested on hardware.** The hardware testing in the
table below was done on the v0.8.0 base.

## Supported boards

| Board | Status (v0.8.0 base) | Build and flash |
| --- | --- | --- |
| Maple ESP32S31 Alef | Tested on hardware | [ports/esp32s31](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/ports/esp32s31/README.md) |
| Haute42 Adapter 4DS (BL616) | Pairing, speaker and microphone tested on hardware; single core, little headroom while audio streams | [ports/bl616_haute](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/ports/bl616_haute/README.md) |

Firmware for each board is attached to the [Releases](https://github.com/up2urheadlights/DS5Dongle-OTS/releases).
Each release also has a Windows flasher EXE for each board, with the image built
in: [Alef](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/ports/esp32s31/README.md#flashing-with-the-windows-flasher),
[Haute42 Adapter 4DS](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/ports/bl616_haute/README.md#flash).

## How this fork relates to DS5Dongle

- Board-specific code sits behind a platform layer, so DS5Dongle's own code
  stays as close to upstream as possible.
- `master` is an exact copy of awalol's `master`. `OTS`, the default branch, is
  where the ports live, and awalol's `master` is merged into it regularly.
- Fixes that aren't specific to a board are offered back to DS5Dongle as pull
  requests.
- Release tags name the upstream version they're based on, for example
  `v0.8.0-ots.1`.

For DS5Dongle v0.7.2's features, pairing, the BOOTSEL/BOOT button actions and
configuration, see [DS5Dongle's README](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/README.md)
on this branch.

## Issues

Report problems with the boards above here. Problems that also happen on a
Pico 2 W belong in [DS5Dongle's issues](https://github.com/awalol/DS5Dongle/issues).

## License and credit

DS5Dongle is © 2026 awalol, MIT License ([LICENSE](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.7.2-ots/LICENSE)). The changes in
this fork are under the same license. `src/audio.cpp` carries its own
Mozilla Public License 2.0 header, which applies to that file.
