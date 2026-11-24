# Xiaomi 15 physical buttons

KMDF/VHF HID source for dada's power and volume keys. Hardware bindings are
verified against the live device tree: PMK8550 PON HLOS `SID0:0x1300` reports
power on bit7 and volume down on bit6; PM8550 GPIO6 `SID1:0x8d00` reports volume
up on active-low bit0. The read-only protocol follows the Ace `qcom-keys`
reference; haptics, hall sensors, and board-specific audio feedback are excluded.

## Operation

The ROOT device reserves the SPMI v7 map, owner table, and observer aperture.
Only PPIDs `0x013` and `0x18d` are accessed after checking ownership and device
subtypes. Observer commands read peripheral registers; there are no PMIC reset,
GPIO configuration, regulator, or interrupt writes. Sampling runs every 10 ms
at passive level, with 32 ms debounce and volume repeat after 400 ms/every 80 ms.

Report 1 exposes standard System Power Down; report 2 exposes Consumer Volume
Increment/Decrement. VHF submits reports only when its read credit is available.
A bounded queue preserves transitions; overflow releases keys and disables
input. Four failed samples release pressed keys, and keys held during start,
mode change, or read failure must be released before generating another press.

Input is initially disabled. The admin-only `\\.\DadaKeys` interface returns a
fixed 128-byte diagnostic snapshot and accepts an input mask: power=1, up=2,
down=4. Use the parent repository's `tools/windows11/read-keys.ps1 -InputMask 6`
for volume-only testing; mask7 enables all keys and mask0 returns to observation.
Windows power policy determines power-key behavior. Configure display-off
behavior before enabling power input. System sleep/wake requires separate
device acceptance; polling alone does not establish wake from deep idle.

## Build and validation

From the parent repository:

```sh
clang-18 -std=c17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  sources/woa-oneplus-ace5-pro/src/dada-keys/core.c \
  sources/woa-oneplus-ace5-pro/src/dada-keys/tests/core_test.c \
  -o /tmp/dada-keys-core-test
/tmp/dada-keys-core-test
python3 tools/build-dada-keys.py --kit '/mnt/d/Windows Kits/10' \
  --output artifacts/dada-keys-UNUSED
```

The native build retains Microsoft's GS unwind/push/pop-cookie support from
the official WDK. Three VHF external interlocked calls use full-barrier 32-bit
atomic wrappers, with concurrent CAS tests in `tests/compat_test.c`.
Host tests cover decoding, bounce, independent keys, repeat timing, clock wrap,
startup suppression, and failure recovery. Hardware capture, actual HID input,
display transitions, and reboot persistence remain separate acceptance steps.

## Device acceptance, 2026-11-24

On Windows 11 ARM64 with R44, package `26.11.24.3` (`oem9.inf`) loaded both VHF
HID collections. SPMI v7 selected PON APID581 and GPIO APID610; GPIO6 was already
configured as an enabled input with pull-up and VIN1. Each button produced
three presses and releases in observation mode, with zero read failures.

The user confirmed volume increment/decrement, hold-to-repeat, and stopping
on release. Power input was enabled after setting AC/DC `PBUTTONACTION` to 4
(display off), as requested; the user confirmed short-press display off/on.
The final snapshot had no read failures, no queued reports, and balanced key
press/release counts. WLAN, Bluetooth, touch, and battery remained running.
The driver and resources were installed online without a new boot image or
Windows partition rewrite. Subsequent reboot persistence and deep sleep/wake
have not yet been tested.
