# Xiaomi 15 (`dada`) PMIH0108 HAP530 Haptics Driver

Standalone KMDF 1.33 + `mshidkmdf.sys` Windows 11 ARM64 driver (`ROOT\DADAHAPTICS`) for Xiaomi 15's
Qualcomm `PMIH0108` `HAP530` high-voltage LRA haptics peripheral on SPMI bus 0 `SID 7`
(`cfg = 0xf000` PPID `0x7f0`, `ptn = 0xf100` PPID `0x7f1`).

## Hardware & Protocol

- Verified against `dada_linux` (`drivers/input/misc/qcom-pmih0108-haptics.c`,
  `sm8750-xiaomi-dada-mainline.dts`), `woa_oneplus_ace5_pro` (`src/qcom-keys/haptics.inc`),
  and live Android SPMI regmap state on Xiaomi 15:
  - Peripheral identity checked before any register write (`rev_major = 0x05`,
    `type = 0x15`, `cfg_subtype = 0x0a`, `ptn_subtype = 0x0b`, `HV_DRIVER_BIT = 1`,
    SPMI v7 `write_ee = 0`).
  - Direct-play sinusoidal drive capped at stock `2050 mV` (`0x48 = 0x29`, `500 mV`
    headroom `0x67 = 0x0a`), with closed-loop drive paused (`0x6f` / `0x4a`) during
    `VMAX` update and always restored.
  - Preserves factory-calibrated `TLRA_OL` when within Xiaomi 15's stock `[160..180 Hz]`
    (`5555..6250 us`, e.g. `5930 us` = `168.6 Hz` on reference hardware) and falls back
    to nominal `5880 us` (`170 Hz`), with hardware auto-resonance (`0x63 = 0xb9`) enabled.
  - Programs Xiaomi 15's stock closed-loop sine brake pattern `{0xff, 0x3f, 0x1f}` at
    `ptn + 0x70..0x77` for crisp tactile clicks and clean shutdown.
  - Suppresses ambient feedback and stops active playback immediately when the display
    turns off (`GUID_CONSOLE_DISPLAY_STATE`) or on `D0Exit` / removal.

## Interfaces

1. **Windows 11 HID `SimpleHapticsController` (`Usage Page 0x0E, Usage 0x01`)** via `mshidkmdf.sys`
   (`VID 0x17CB`, `PID 0x8755`): exposes standard `Click` (`0x1003`), `Buzz` (`0x1004`),
   `Rumble` (`0x1005`), `Press` (`0x1006`), and `Release` (`0x1007`) waveforms with
   `0..100%` intensity, repeat count, and retrigger period for `Windows.Devices.Haptics`.
2. **Kernel & Admin Control Device (`\Device\QcomHaptics`, `\\.\QcomHaptics`, `\\.\DadaHaptics`)**:
   supports `QH_PULSE`, `DADA_HAPTICS_PLAY_IOCTL`, `DADA_HAPTICS_STOP_IOCTL`,
   `DADA_HAPTICS_CONFIG_IOCTL`, and read-only `DADA_HAPTICS_SNAPSHOT_IOCTL`.
