# Xiaomi 15 (`dada`, SM8750) USB Type-C, Power, Fast Charging & DisplayPort Driver

Standalone KMDF 1.33 Windows 11 ARM64 driver (`ROOT\DADAPOWER`, `dada_power.sys`) paired with
the `PMIC_RTR_ADSP_APPS` GLINK broker extension in `dada_sensors.sys` (`src/dada-sensors/pmic_glink.*`).

## Architecture & Capabilities

1. **PMIC GLINK Broker (`src/dada-sensors/pmic_glink.{h,c}`, `pmic_client.{h,c}`)**
   - Opens `PMIC_RTR_ADSP_APPS` on ADSP GLINK alongside existing sensor channels.
   - Multiplexes Xiaomi `MCA` (`owner = 0x8002`) telemetry/control requests, `UCSI` (`owner = 0x800B`),
     and `USBC_PAN` (`owner = 0x800E`) Type-C orientation/mux notifications.
   - Reads battery gauge telemetry (`vbat`, `ibat`, `soc`, `tbat`) directly via `MCA`, with safe
     fallback to `dada_battery` when needed.

2. **Safe Wired Buck Charging (`buck_policy.{h,c}`)**
   - Full Xiaomi 15 JEITA thermal state machine (`COLD_STOP <0°C`, `COOL_LOW/MID/HIGH`,
     `NORMAL 15–45°C`, `WARM_LOW/HIGH`, `HOT_STOP >=55°C`) with temperature hysteresis.
   - Automatic charger-type ICL/VINDPM control (`SDP/CDP/DCP/FLOAT/TYPEC/PD/PPS`) and safe
     fallback when gauge telemetry is unavailable.

3. **Type-C OTG, USB 2.0/3.0 & Reversible Orientation (`usb_typec.{h,c}`, `spmi_v7.{h,c}`)**
   - Dynamic Apps SMMU bypass SMR provisioning for `DWC3` (`SID 0x40`) matching `UFS` (`SID 0x60`).
   - Qualcomm `eUSB2` repeater (`SPMI SID 7, PPID 0x7FD`) stock Xiaomi 15 host tuning sequence
     kept continuously enabled to preserve the `M31 eUSB2 PHY ↔ PMIC repeater` RAP link.
   - Reversible `QMP Combo v8` (`0x088E8000`) Type-C orientation switching using verified
     `QPHY_V3_DP_COM_TYPEC_CTRL` (`0x10`) and `QPHY_V3_DP_COM_RESET_OVRD_CTRL` (`0x1C`).

4. **Guarded Wired Fast Charging — SC8585 4:1 & 2:1 PPS (`fastchg.{h,c}`, `sc8585.{h,c}`, `i2c_gpio.{h,c}`)**
   - Supports `SC8585` (`I2C5`, `0x64`) 4:1 (up to 20V PPS APDO) and 2:1 (up to 11V PPS APDO)
     direct charge pump modes with seamless 4:1 -> 2:1 handoff, fixed 9V PD buck fallback,
     3-tick PPS keepalive, thermal derating, die-temperature / `REG_13` hardware fault lockout,
     and collision-safe `I2C5` sharing with `dada_battery.sys`.

5. **Wireless Charging — NU1652 (`nu1652.{h,c}`)**
   - `I2C11` (`0x41`) probe, telemetry, and policy scaffold (live pad testing pending).

6. **External USB-C DisplayPort Alt-Mode Controller (`dp_wcd939x.{h,c}`, `dp_phy_ctrl.{h,c}`, `dp_edid.{h,c}`)**
   - `WCD939x@0e` (`I2C3` / `QUP1_SE3`, `GPIO 44/45`, reset `GPIO 152`) SBU1/SBU2 DP AUX
     CC1/CC2 polarity switching while keeping USB 2.0/3.0 paths active.
   - Strictly GDSC/CBCR-gated `DISPCC` (`0x0AF00000`) + `MDSS DP` (`0x0AF54000`, `hwVer=0x10050001`)
     + `QMP v8 3nm Combo DP PHY/PLL` (`0x088E8000`, `phyRev=0x80000000`) bring-up.
   - Full DPCD + 128/256-byte I2C-over-AUX EDID reader, link bandwidth / MVID / NVID / TU
     calculator, CR/EQ Link Training (verified on HBR2 5.4 Gbps × 1-lane), Stage 1 TPG, and
     Stage 2 live DPU 12.0 `INTF_0` video-stream IOCTL (`DADA_POWER_DP_VIDEO_IOCTL = 0x80022018`)
     consumed by `qcdxkm8750.sys`.

## On-Device Verification (Xiaomi 15, Windows 11 ARM64)

- **Wired Buck & SC8585 4:1 / 2:1 PPS Fast Charging**: Verified live on Xiaomi 15 hardware with
  stable sustained PPS charging, seamless 4:1 -> 2:1 handoff, and zero `I2C5` bus faults.
- **Type-C USB 2.0 OTG Host**: Verified live with external USB keyboard (HID enumeration, typing,
  and Caps Lock LED).
- **DisplayPort Stage 1 & Stage 2 Live Silicon Verification (Type-C HDMI Dock + 1080p60 Sink)**:
  - `dada_power_cli.exe dpprobe`: `ok=1` (`WCD939x@0e present=1`, `MDSS_DP hwVer=0x10050001`, `QMP_DP phyRev=0x80000000`).
  - `dada_power_cli.exe dpsbu`: `ok=1` (`CC1=0xF8/0x54`, `CC2=0xF8/0x94`, clean USB restore `0x98/0x14`).
  - `dada_power_cli.exe dppll`: `ok=1`, `mask=0x7` — RBR (1.62G), HBR (2.7G), and HBR2 (5.4G) PLLs
    all locked (`C_READY(0x2F0)=0x03`, `CMN_STATUS(0x2C8)=0xA3`, `DP_PHY_STATUS(0x0E4)=0x07`).
  - `dada_power_cli.exe dpedid`: `ok=1`, `conn=1`, `edidLen=256`, `mode=1920x1080@60Hz pclk=148500kHz`.
  - `dada_power_cli.exe dpvid 1080p` + `qcdxkm8750.sys` `32.0.8750.226` (`dada_power.sys` `26.12.14.57`):
    - SM8750 3nm Combo DP PHY (`+0x034/+0x038=0x60`, `DP_PHY+0x074=0x10`, `DP_PHY+0x0C8=0x22`) verified
      0 diffs across all 139 non-zero `dp_phy`/`dp_ln_tx0`/`dp_pll` registers vs Android golden.
    - `LT(cr=1,eq=1)` on HBR2 `5400Mbps × 1-lane` (`Pin D`, `QMP_COM_PHY_MODE_CTRL=0x03`) on both `CC1`
      and `CC2` with simultaneous USB 3.0 SuperSpeed dock coexistence (`PORTSC2=0x00000e03`).
    - Real 256B EDID enumerated in Windows (`DISPLAY\IDVED11` `AOC28E850.HDR`, `1920x1080@72Hz`),
      `dpuIntf0=1 dma2Pipe=1 intfFrames=9212`, `mlRdy=0x00008001`.
    - Hardware HPD via ADSP `USBC_PAN` (`0xFF010016`) with lockstep `PAN_ACK` recovery: bare dock
      reports `hpd=0` (no phantom monitor), plugging/unplugging HDMI sink into a live dock auto-adds
      and auto-removes the external display within ~2 s without disturbing USB 3.0 storage.

## CLI Usage (`dada_power_cli.exe`)

- `dada_power_cli.exe` — print live power, Type-C, fast-charging, and wireless telemetry.
- `dada_power_cli.exe dpprobe` — probe `WCD939x`, `DISPCC`, `MDSS DP`, and `QMP DP PHY`.
- `dada_power_cli.exe dpsbu` — run CC1/CC2 SBU AUX routing self-test and restore USB mode.
- `dada_power_cli.exe dppll` — run RBR/HBR/HBR2 QMP DP PLL lock self-test and restore USB mode.
- `dada_power_cli.exe dptpg` / `dpoff` — run DPCD/EDID/Link Training + 1080p60 color-bar TPG
  on an attached Type-C DP/HDMI monitor, or disable DP cleanly.
- `dada_power_cli.exe dpedid` / `dpvid` / `dpstat` — probe real EDID over AUX, enable live DPU
  video-stream DP link (`TPG=0, BIST=0`), or query active DP stream telemetry.

## Host ASan/UBSan Unit Tests

From the repository root:

```sh
cc -fsanitize=address,undefined -Wall -Wextra -Werror -Isrc/dada-sensors -Isrc/dada-usb-power \
   src/dada-power/tests/test_pmic_glink.c src/dada-sensors/pmic_glink.c src/dada-usb-power/mca_wire.c -o /tmp/test_pmic_glink && /tmp/test_pmic_glink

cc -fsanitize=address,undefined -Wall -Wextra -Werror -Isrc/dada-power \
   src/dada-power/tests/test_buck_policy.c src/dada-power/buck_policy.c -o /tmp/test_buck_policy && /tmp/test_buck_policy

cc -fsanitize=address,undefined -Wall -Wextra -Werror -Isrc/dada-power \
   src/dada-power/tests/test_fastchg.c src/dada-power/fastchg.c -o /tmp/test_fastchg && /tmp/test_fastchg

cc -fsanitize=address,undefined -Wall -Wextra -Werror -Isrc/dada-power \
   src/dada-power/tests/test_dp_edid.c src/dada-power/dp_edid.c -o /tmp/test_dp_edid && /tmp/test_dp_edid
```
