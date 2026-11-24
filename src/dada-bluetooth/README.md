# Xiaomi 15 Bluetooth UART transport

Adapted from `../qcom-bt/` for dada's WCN7861/BRAHMA 2.0 radio. This is a
development driver; successful host builds do not establish device acceptance.
The Microsoft Bluetooth stack attaches to the child PDO's `MS_BTHX_BTHMINI`
compatible ID. Classic/LE transport uses H4 UART and IBS flow control; Bluetooth
audio and wake from sleep are not yet validated.

## Hardware contract

The live dada device tree specifies GENI SE14 at `0x00898000`, length `0x4000`,
GIC SPI 461 (GSI 493), and TLMM GPIO24–27. BT enable is PM8550VE_F GPIO3,
SPMI PPID `0x58a`. Runtime mode requires these resources and BRAHMA ROM identity
`0x40210200`; unexpected identity, ownership, reset configuration, or an active
UART fails initialization. No WLAN reset pin or regulator voltage is changed.

The driver saves/restores UART, pinmux, SE14 clock roots, and BT enable. It
removes only a newly acquired SE14 clock vote; shared QUP bus votes stay on.
Firmware download has a 20-second deadline. RX packets and queues have bounded
lengths, and a transport fault stops the device without an automatic restart.

## Firmware and installation

Collect private inputs from Android with the parent repository's
`tools/collect-dada-bluetooth-android.py`, then run
`tools/prepare-dada-bluetooth-firmware.py`. Firmware comes from
`/vendor/bt_firmware/image`; TMEL comes from `/vendor/firmware_mnt/image`.
Copy validated files to `C:\Windows\System32\drivers\dada-bt`.
`address.bin` contains the verified original Android address in HCI byte order.
Never commit firmware, the address, signing keys, or private device logs.

NVM files are validated before touching the radio and selected by the actual
board response. Board zero uses `brhbtnv20.bin`; known nonzero board IDs use
their corresponding `.bXX` file. Missing or unknown boards fail explicitly.

Use `ROOT\DADABLUETOOTH` with `tools/windows11/prepare-bluetooth-root.ps1` for
initial online diagnostics. Runtime uses `ACPI\DADB7861` in the updated boot
firmware: this Windows build leaves ROOT GSI 493 untranslated as level 493,
which cannot be connected. Invalid translated levels are rejected before D0.
The default mode probes GCC and SPMI without UART
transactions, reset toggles, interrupt connection, or child enumeration.
`EnableBluetooth=1` under the driver's service `Parameters` key enables runtime
mode on device-stack recreation; resource translation must be verified first.
`tools/windows11/read-bluetooth.ps1` reports probe values and initialization
stages. Set `EnableBluetooth=0` and run `pnputil /restart-device` on the ACPI
instance to return to probes. Windows accepts device restart on this fixed ACPI
node; direct disable is rejected. Runtime activation uses
`tools/windows11/enable-bluetooth.ps1` after validating interrupt translation.

## Device acceptance, 2026-11-24

R44 booted Windows 11 ARM64 with this driver package (`oem6.inf`, version
`26.11.24.2`). ACPI translated GSI493 into vector2560, level10. BRAHMA reported
identity `0x40210200`, board zero, and LMP subversion `0x80ab`; the selected NVM
was `brhbtnv20.bin`. All firmware initialization stages completed successfully.
The Windows radio address matched the original Android address.

Bluetooth Radio, the Microsoft classic/LE enumerators, BthMini, and BTHPORT
loaded successfully. The user confirmed discovery and pairing, and the desktop
API independently returned an authenticated peer. WLAN, touch, and battery
drivers remained running. Audio, separate BLE peripheral use, sleep/wake, and
subsequent system-reboot persistence still require device acceptance.

## Host validation

From the parent repository:

```sh
clang-18 -std=c17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  sources/woa-oneplus-ace5-pro/src/dada-bluetooth/tests/protocol_test.c \
  -o /tmp/dada-bt-protocol-test
/tmp/dada-bt-protocol-test
python3 tools/build-dada-bluetooth.py --kit '/mnt/d/Windows Kits/10' \
  --output artifacts/dada-bluetooth-UNUSED
```

Tests cover fragmented H4 headers, maximum ACL length, malformed NVM without
partial mutation, board replies, and IBS wake/retry/timeout transitions.
Device acceptance additionally requires stack enumeration, discovery, pairing,
and verification that WLAN, touch, and battery continue working.
