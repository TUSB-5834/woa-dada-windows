# Xiaomi 15 (`dada`) PMIH0108 HAP530 Linear Haptics Driver

Standalone KMDF 1.33 + `mshidkmdf.sys` Windows 11 ARM64 driver (`ROOT\DADAHAPTICS`) for Xiaomi 15's
Qualcomm `PMIH0108` `HAP530` high-voltage X-axis LRA haptics peripheral on SPMI bus 0 `SID 7`
(`cfg = 0xf000` PPID `0x7f0`, `ptn = 0xf100` PPID `0x7f1`, optional RO `hboost = 0xf200` PPID `0x7f2`)
and `PMK8550` calibration SDAM (`SID 0` `0x9d00` PPID `0x09d`).

## Hardware & Linear FIFO Protocol

- Verified against Xiaomi SM8750 `qcom-hv-haptics.c` (`HAP530_HV` rev 5.1) and stock Xiaomi 15
  `live.dtb` (`qcom,hv-haptics@f000`):
  - **Hardware FIFO Waveform Mode (`HAP_FIFO_PLAY`)**:
    - Enables `HAP_EN_BIT (0x46)` + `FIFO_READY (0x08)` and maps the full 8 KiB FIFO SRAM
      (`HAP_PTN_MMAP_FIFO_REG 0xa0 = 0xff`) before flushing (`0x2d`) and preloading 4-byte-minimum
      aligned 2's-complement signed 8-bit samples (`-127..+127`) into `HAP_PTN_FIFO_DIN_1B_REG (0x2c)`,
      clocked directly by PMIH0108 hardware at `T_LRA`, `T_LRA/2`, `T_LRA/4`, `T_LRA/8`, or `8 kHz`
      (`HAP_WF_NO_MODULATION` + calibrated manual RC clock count, automatically restored to
      `HAP_WF_SINE` + auto RC calibration on stop).
    - Supports short-burst (`<= 45 ms`) HV overdrive up to Xiaomi 15's stock DT custom peak
      (`8200 mV` per `qcom,custom_vmax_mv = 0x2008`, with automatic `500/1000/1500 mV` headroom based
      on SDAM nominal LRA impedance and `HBOOST` 5 V clamp status) while capping long bursts (`> 45 ms`)
      to `3600 mV`.
    - Includes 12 built-in linear presets tuned for Xiaomi 15 (`170.65 Hz`, `T_LRA = 5860 us`): 9 crisp
      `8 kHz` smooth zero-crossing deadbeat active-braked clicks (`< 2%` residual ringing, 6–16 ms),
      2 smooth positive-only `HAP_WF_SINE` ramps (`RAMP_UP`, `RAMP_DOWN`), and exact stock DT
      `effect_2` (`STOCK_DT`).
  - **Continuous `DIRECT_PLAY` Mode**:
    - Retained for sustained `Buzz` / `Rumble` and diagnostic pulses, strictly capped at stock
      `2050 mV` (`500 mV` headroom) with hardware auto-resonance (`0x63 = 0xb9`) and stock closed-loop
      sine brake pattern `{0xff, 0x3f, 0x1f}`.
  - **SDAM & Closed-Loop F0 Calibration**:
    - Resolves resonant `TLRA` within `[160..180 Hz]` (`5555..6250 us`) in priority order: persisted
      registry calibration -> hardware `CAL_TLRA_CL_STS` -> PMIC `TLRA_OL` -> `PMK8550` SDAM
      (`0x64/0x65`) -> nominal `5880 us` (`170 Hz`), and supports on-demand closed-loop F0
      auto-resonance calibration via `DADA_HAPTICS_CALIBRATE_IOCTL` (persisted to driver `Parameters`).
  - **Automatic Linear Upgrade for Touch & Physical Keys**:
    - Existing `dada_touch` and `dada_keys` ambient pulses automatically play crisp `8 kHz` deadbeat
      FIFO presets (`TOUCH_HOLD -> HEAVY_CLICK`, `KEYS -> CLICK`, `VOLUME_LIMIT -> repeated CLICK`,
      `TOUCH_TAP -> LIGHT_CLICK` when enabled) unless `DADA_HAPTICS_PLAY_FORCE_DIRECT` is set.
    - Default `FeedbackMask` is `0x1e` (touch tap disabled by default; touch hold, physical keys,
      volume limits, and Windows HID haptics enabled).

## Interfaces

1. **Windows 11 HID `SimpleHapticsController` (`Usage Page 0x0E, Usage 0x01`)** via `mshidkmdf.sys`
   (`VID 0x17CB`, `PID 0x8755`, v2.00): exposes 8 HUTRR63b waveforms — `Click` (`0x1003`, FIFO),
   `Buzz` (`0x1004`, Direct), `Rumble` (`0x1005`, Direct), `Press` (`0x1006`, FIFO), `Release`
   (`0x1007`, FIFO), `Hover` (`0x1008`, FIFO), `Success` (`0x1009`, FIFO), and `Error` (`0x100A`,
   FIFO) — with `0..100%` intensity, repeat count, and retrigger period.
2. **Kernel & Admin Control Device (`\Device\QcomHaptics`, `\\.\QcomHaptics`, `\\.\DadaHaptics`)**:
   supports `QH_PULSE`, `DADA_HAPTICS_PLAY_IOCTL`, `DADA_HAPTICS_FIFO_IOCTL`,
   `DADA_HAPTICS_CALIBRATE_IOCTL`, `DADA_HAPTICS_STOP_IOCTL`, `DADA_HAPTICS_CONFIG_IOCTL`,
   `DADA_HAPTICS_SNAPSHOT_IOCTL`, and `DADA_HAPTICS_EXT_SNAPSHOT_IOCTL`.
