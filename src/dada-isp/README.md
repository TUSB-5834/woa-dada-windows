# `dada-isp` — Xiaomi 15 (dada, SM8750) Full Hardware ISP Driver

ARM64 KMDF 1.33 driver (`dada_isp.sys`, `Class=Camera`, hardware ID `ROOT\DADAISP`, device `\\.\DadaIsp`) and freestanding user-mode CLI collector (`dada_isp_collector.exe`) targeting the full Qualcomm Titan 980 hardware ISP stack on Xiaomi 15 (`dada`):

- **Dual Xtensa LX7 ICP Firmware Cores (Live Hardware-Verified on Xiaomi 15 Windows 11 ARM64)**:
  - **ICP0** (`0x0AC06000` CSR, GICv3 IRQ 495): `PAS 0x21`, 8 MiB carveout `0x9B300000` (inside UEFI `Dada_Reserved_5`), `CAMERA_ICP.mdt/.b*` (`CICP.FW.8.0-00002`), drives **IPE0** (`0x0AC42000`) + CDM.
  - **ICP1** (`0x0AC16000` CSR, GICv3 IRQ 689): `PAS 0x32`, 8 MiB carveout `0x9BB00000` (inside UEFI `Dada_Reserved_5`), `CAMERA_ICP_1.mdt/.b*` (`CICP.FW.8.0-00002.2`), drives **OFE** (`0x0AC2A000`) + CDM.
- **DWARF- & Hardware-Verified ICP v2.1 HFI Protocol** (`hfi_proto.h` / `hfi_proto.c`):
  - `HFI_QUEUE_TABLE_HEADER_TYPE` (`0x18` bytes) & 64B cache-line padded `HFI_QUEUE_HEADER_TYPE` (`0x03BC` bytes).
  - 4 strictly non-overlapping Xtensa LX7 MPU regions in 2 MiB `<4 GiB` `MmNonCached` memory (`256 KiB FWUNCACHED`, `1 MiB SEC_HEAP`, `704 KiB SHARED`, `64 KiB QDSS`).
  - CSR handshake (`+0x024` `HFI_VERSION=0x01000100`, `+0x044` `API_VERSION=0x03000016`, `+0x02C` `ICP_INIT_RESP=1`, `+0x200..+0x210` OB IRQ, `+0x300` `HOST2ICPINT` doorbell).
  - Domain-0 System HFI: `SYS_INIT` (`0x00010001` -> `0x00020001`) & `SYS_PING` (`0x00010005` -> `0x00020006` `PING_ACK`), verified live solo and concurrently on both ICP0 and ICP1.
  - Domain-1 (`IPE0`) & Domain-4 (`OFE`) Engine Handles: `IPEBPS_CREATE_HANDLE` (`0x01010008` -> `0x01020008`) & `OFE_CREATE_HANDLE` (`0x04010008` -> `0x04020008`), verified live for both RT (`type=2`) and NRT (`type=3`) sessions.
- **Xiaomi 15 Hardware Sensor Probes & Complete Single-Exposure RAW10 Capture (`CSIPHY3 -> CSID0 -> MC_TFE0`)**:
  - **主摄 (`OVX9100` / OV50H)** *(live verified `0x5650` + live C-PHY 3L streaming + complete 6,144,000 B single-exposure RAW10 DDR capture)*: `CCI0 M1 (0x0AC7B000)`, 7-bit `0x10`, `idReg=0x300A`, `chipId=0x5650`, `CSIPHY3 (0x0ADAF000)` -> `CSID0 (0x0AD27000)` (`EPD` enabled at `+0x404 = 0x141`, OVX9100 `0x4684 = 0x2B`, `2,402` packets/frame at Mode 24 `2560×1920@30fps`, `stride = 3,200 B`) -> paired `CSID0 RDI0 / MC_TFE0 WM23` (`buf0`, `PA[8]==0`) + `CSID0 RDI1 / MC_TFE0 WM24` (`buf1` at `((frame_bytes + 0xFFF) & ~0xFFF) | 0x100`, `PA[8]==1`). Both pipes run simultaneously via `RUP/AUP = 0x300` so both even and odd 256-byte frame sectors route through `CAM_HF_0`, are verified against identical hardware `SOF0==SOF1 && EOF0==EOF1` timestamps, and are stitched into `C:\ProgramData\Dada\Isp\capture_raw10.bin` (`6,144,000 B`, `24,000/24,000` 256B sectors populated, Bayer seam/interior ratio `0.9974`, `ntStatus = 0x00000000`).
  - **长焦 3x / Tele 3x (`S5KJN5`)**: `CCI1 M0 (0x0AC7C000)`, 7-bit `0x2D`, `idReg=0x0000`, `chipId=0x38E5`, D-PHY 4L (`CSIPHY1 0x0ADAB000`), `GT9764V` VCM (`0x0C`), `BU24619` OIS (`0x3C` primary, `0x3E` fallback, `.prog`/`.coeff`/`.mem`).
  - **超广角 / Ultrawide (`S5KJN1`)**: `QUPv3_2 SE0 (0x00880000)` (`QUPv3_2` GPI DMA), 7-bit `0x3D`, `idReg=0x0000`, `chipId=0x38E1`, D-PHY 4L (`CSIPHY2` -> `CSID2` -> `MC_TFE2`).
  - **前摄 / Front (`OV32B40`)**: `QUPv3_2 SE1 (0x00884000)` (`QUPv3_2` GPI DMA), 7-bit `0x10`, `idReg=0x300A`, `chipId=0x3242` (`alt_chip_id=0x5632`, live `observedChipId=0x5632`), D-PHY 4L (`CSIPHY4` -> `CSID0`/`MC_TFE0`), `Panel=Front`, `270°` orientation.
- **Companion Quad-Camera AVStream Minidriver (`dada_cam_avstream.sys`) & HW ISP Policy**:
  - Exposes 4 standard RGB video/still cameras (`KSCATEGORY_CAPTURE`, `KSCATEGORY_VIDEO`, `KSCATEGORY_VIDEO_CAMERA`) backed strictly by the Qualcomm hardware ISP (`DADA_ISP_STREAM_FLAG_USE_OFE | DADA_ISP_STREAM_FLAG_USE_IPE`), with no software demosaic fallback for live video/still streams.
  - Supports 4K@60fps video (`3840x2160` 主摄/长焦, native `3456x2160` + optional ICA `3840x2160` 超广角, native `3264x1836` + optional ICA `3840x2160` 前摄), 50MP/32MP still capture (`8192x6144` 主摄/长焦, `8160x6144` 超广角, `6528x4896` 前摄), PM8550 SPMI flash/torch + still flash sync (`0x1EE`), closed-loop 3A (AE/AWB/AF), and 主摄/长焦 VCM/OIS.
  - **Windows Hello Constraint (`EnableDiagnosticSensorCamera = 0` Default-OFF)**: Xiaomi 15 (`dada`) has **4 RGB Bayer sensors only and no physical IR imaging sensor** (`dada-ir` on `QUPv3_2` SE7 is a TX-only SPI IR remote-control blaster LED). Live evaluation (`Hello.Face.20134~~~~0.0.1.0` Installed) confirmed that default `EnableDiagnosticSensorCamera = 0` keeps `KSCATEGORY_SENSOR_CAMERA`, `KSPROPERTY_CAMERACONTROL_EXTENDED_FACEAUTH_MODE`, and `GRAY_L8` disabled; even when opted in (`EnableDiagnosticSensorCamera = 1`) for diagnostics, Windows `FrameServer`/`WbioSrvc` only register `Windows Hello Face Virtual Software Device` and WinBio fails (`0x80070032`) due to no physical IR imaging camera, confirming Windows Hello Face is unsupported on `dada` hardware (`EnableDiagnosticSensorCamera` reverted to `0`).

## Firmware & Sensor Register Table Staging (Read-Only on Windows)

Stage the unmodified stock Xiaomi 15 firmware split segments and locally exported `DSRG`/`DSR2` sensor mode register tables into:

```text
C:\ProgramData\Dada\Isp\
  *.bin                                   (17 DSR2 mode tables + ovx9100_mode24.bin / s5kjn5_tele3x.bin / s5kjn1_ultra.bin / ov32b40_front.bin)
  dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.{prog,coeff,mem}
  firmware\CAMERA_ICP.mdt, CAMERA_ICP.b00 .. CAMERA_ICP.b20
  firmware\CAMERA_ICP_1.mdt, CAMERA_ICP_1.b00 .. CAMERA_ICP_1.b20
```

## Safety Guarantees

1. **Cold-Boot Clock-Gate Guard**: `DadaIspFillSnapshot` checks `GCC_CAMERA_AHB_CBCR (0x00126004)` bit 31 (`CLK_OFF == 0`) before mapping/reading `CAMCC (0x0ADE0000)`, preventing AHB/NOC bus hangs when camera clocks are gated off at boot. `dada_isp.inf` installs as non-`BootCritical` `Class=Camera`.
2. **Carveout Exclusion**: Verifies `0x9B300000/8MiB` and `0x9BB00000/8MiB` do not overlap any `MmGetPhysicalMemoryRanges()` Windows RAM region before writing firmware segments.
3. **PASSIVE_LEVEL SCM**: Runs `PAS_INIT_IMAGE`, `PAS_MEM_SETUP`, `PAS_AUTH_AND_RESET`, and `PAS_SHUTDOWN` at `PASSIVE_LEVEL` with `QCOM_SCM_QUIRK_A6` and `WAITQ` handling, unmapping WC carveouts before authentication.
4. **Power/Clock Gating & Shared RSC_DRV2 Safety**: Acquires SM8750 RPMh ARC corners (`cx/mx/mxc/mmcx.lvl`), GCC camera gates, `cam_cc_titan_top_gdsc`, PLL0, BCM, CRM, and CPAS before touching ICP CSR or CCI MMIO, parks every CAMCC RCG onto XO before disabling PLL0, and keeps shared `APPS_RSC DRV2` (`0x16520000`) ARC/BCM/`ldof1`/`ldog3` votes active on release (`restore_on_release = FALSE`) so Windows display/DWM never loses shared `MM0`/`SH0`/`ldof1`/`ldog3` rails.
5. **SMMU Isolation**: Audits Apps SMMU (`0x15000000`) read-only under the shared platform lock; camera SID routing onto non-stalling isolated Context Banks (`CB63`/`CB62`, `DADA_SMMU_MAP_ISOLATED_IOCTL = 0x00222610`, keeping Windows UFS `CB0` untouched) is delegated exclusively to `\Device\DadaSmmu` (`src/dada-smmu/`, with `\Device\DadaTouchDiag` fallback).

## Host Tests & Build

### Host ASan/UBSan Regression Suite (`dada-isp` Base + Extended & `dada-smmu`)

```bash
# dada-isp Base suite
clang -std=c11 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Isrc/dada-isp \
  src/dada-isp/tests/dada_isp_test.c \
  src/dada-isp/hfi_proto.c \
  src/dada-isp/sensor_desc.c \
  src/dada-isp/aaa_ctrl.c \
  -lm -o /tmp/dada_isp_test && \
/tmp/dada_isp_test [<CAMERA_ICP.mdt>] [<CAMERA_ICP_1.mdt>]

# dada-isp Extended suite
clang -std=c11 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DDADA_ISP_TEST_EXTENDED -Isrc/dada-isp \
  src/dada-isp/tests/dada_isp_test.c \
  src/dada-isp/hfi_proto.c \
  src/dada-isp/sensor_desc.c \
  src/dada-isp/aaa_ctrl.c \
  -lm -o /tmp/dada_isp_test_ext && \
/tmp/dada_isp_test_ext [<CAMERA_ICP.mdt>] [<CAMERA_ICP_1.mdt>]

# dada-smmu suite (isolated CB / Stage-1 / fault / access-control checks)
clang -std=c11 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Isrc/dada-smmu \
  src/dada-smmu/tests/dada_smmu_test.c \
  src/dada-smmu/core.c \
  src/dada-touch/drv/smmu_snapshot.c \
  -o /tmp/dada_smmu_test && \
/tmp/dada_smmu_test
```

### ARM64 WDK (`10.0.26100.0`) + KMDF `1.33` Build & Tri-Catalog Signing

Built and linked with `clang --target=aarch64-windows-msvc` and `lld-link` against Windows 11 WDK `10.0.26100.0` + KMDF `1.33` (`-std=c17 -Os -Wall -Wextra -Werror -ffreestanding -nostdinc`, stripping `.impcall` from WDK/KMDF libs and linking `ks.lib` + `ksguid.lib` for `dada_cam_avstream.sys`, KMDF `1.33` for `dada_isp.sys` and `dada_smmu.sys`, and `kernel32`/`ucrtbase` for `dada_isp_collector.exe`), then Authenticode- and tri-catalog-signed (`osslsigncode`):

- `dada_isp.sys` + `dada_isp.inf` + `dada_isp.cat`
- `dada_cam_avstream.sys` + `dada_cam_avstream.inf` + `dada_cam_avstream.cat`
- `dada_smmu.sys` (`src/dada-smmu/{driver.c,core.c}` + `src/dada-touch/drv/smmu_snapshot.c`) + `dada_smmu.inf` + `dada_smmu.cat`
- `dada_isp_collector.exe`
