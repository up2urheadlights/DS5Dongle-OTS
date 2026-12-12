# DS5Dongle-OTS (Other Target Support)

An unofficial fork of [DS5Dongle](https://github.com/awalol/DS5Dongle) by
[awalol](https://github.com/awalol), for boards that are **not** RP2350-based.

DS5Dongle turns a small board into a wireless adapter for the DualSense: the
controller connects over Bluetooth and appears to the PC as a wired one.

**This branch, `release/v0.6.0-hotfix-ots`, is DS5Dongle v0.6.0-hotfix with the
ports added.** It is for anyone who wants the v0.6.0-hotfix firmware on one of
the boards below. On v0.6.0-hotfix the adapter carries input, rumble, HD
haptics, the lightbar and player lights, and speaker audio. It has no
microphone and none of the later DS5Dongle features (see "What this release
does not have" below). The newest firmware for these boards is on the default
branch, `OTS`.

**Using a Raspberry Pi Pico 2 W or another RP2350 board? Use
[DS5Dongle](https://github.com/awalol/DS5Dongle) itself.** This fork doesn't
publish RP2350 firmware.

## Supported boards

| Board | Status | Build and flash |
| --- | --- | --- |
| Maple ESP32S31 Alef | Builds; this release has not been run on hardware | [ports/esp32s31](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/ports/esp32s31/README.md) |
| Haute42 Adapter 4DS (BL616) | Builds; this release has not been run on hardware | [ports/bl616_haute](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/ports/bl616_haute/README.md) |

The ports were first written and tested against later DS5Dongle versions. On
this branch they are adapted to the v0.6.0-hotfix code, and that combination
has been built but not tested on either board.

Firmware for each board is attached to the release `v0.6.0-hotfix-ots.1` on
the [Releases](https://github.com/up2urheadlights/DS5Dongle-OTS/releases) page.
The release also has a Windows flasher EXE for each board, with the image built
in: [Alef](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/ports/esp32s31/README.md#flashing-with-the-windows-flasher),
[Haute42 Adapter 4DS](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/ports/bl616_haute/README.md#flash).

## What this release does not have

These are in the newer releases on `OTS` but not in v0.6.0-hotfix:

- the microphone (the USB device lists one, but it carries no sound);
- the board's button: pairing, reboot and clearing pairings by button are not
  in v0.6.0-hotfix, so the button does nothing;
- USB wake (the wake keyboard), button remapping and shortcuts, the controller
  blacklist and the status GPIO;
- the settings DS5Dongle added after v0.6.0-hotfix.

The adapter looks for a controller in pairing mode for as long as none is
connected.

## What differs from DS5Dongle v0.6.0-hotfix

Besides the platform layer and the two ports:

- the speaker and haptics resamplers are the ports' own, in single precision:
  the haptics one gives exactly what v0.6.0-hotfix's linear resampler gave;
  the speaker one is DS5Dongle's later 12-tap filter, where v0.6.0-hotfix
  interpolated linearly (`tests/` checks both against WDL);
- on the two boards only, the Bluetooth changes the ports need: the lightbar
  handover on each link, inquiry in bursts, no repeated HCI replies, the page
  scan setting, feature requests retried when the controller is busy, and the
  USB reconnect finished from the main loop;
- in the shared Bluetooth code, as in the ports' later releases: a connect
  that the controller cannot take at once is retried, the search starts again
  after a failed connect, and a pad found in pairing mode is not offered an
  old key.

## How this fork relates to DS5Dongle

- Board-specific code sits behind a platform layer, so DS5Dongle's own code
  stays as close to upstream as possible.
- `master` is an exact copy of awalol's `master`. `OTS`, the default branch, is
  where the ports live, and awalol's `master` is merged into it regularly.
  Branches named `release/<version>-ots` hold the ports on an older DS5Dongle
  release.
- Fixes that aren't specific to a board are offered back to DS5Dongle as pull
  requests.
- Release tags name the upstream version they're based on, here
  `v0.6.0-hotfix-ots.1`.

For DS5Dongle itself, see [DS5Dongle's README](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/README.md)
as of v0.6.0-hotfix.

## Issues

Report problems with the boards above here. Problems that also happen on a
Pico 2 W belong in [DS5Dongle's issues](https://github.com/awalol/DS5Dongle/issues).

## License and credit

DS5Dongle is © 2026 awalol, MIT License ([LICENSE](https://github.com/up2urheadlights/DS5Dongle-OTS/blob/release/v0.6.0-hotfix-ots/LICENSE)).
The changes in this fork are under the same license.
