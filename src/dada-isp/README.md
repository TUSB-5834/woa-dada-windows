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
- **Xiaomi 15 Hardware Sensor Probes & Front-End Capture (`CSIPHY3 -> CSID0 -> MC_TFE0`)**:
  - **Wide (`OVX9100` / OV50H)** *(live verified `0x5650` + live C-PHY 3L streaming + `CAM_HF_0` DDR writeout)*: `CCI0 M1 (0x0AC7B000)`, 7-bit `0x10`, `idReg=0x300A`, `chipId=0x5650`, `CSIPHY3 (0x0ADAF000)` -> `CSID0/1/2 (0x0AD27000/0x0AD2A000/0x0AD2D000)` (`2,402` packets/frame at Mode 24 `2560×1920@30fps` RAW10) -> `MC_TFE0/1/2 (0x0AC86000/0x0AC8D000/0x0AC94000)` WM23 (`DADA_ISP_CAPTURE_RAW_IOCTL`). Even 256-byte blocks (`IOVA[8]==0`, `CAM_HF_0`) write valid RAW10 pixels to DDR (`<4 GiB` and `>4 GiB`, both Bypass and Stage-1 `CB63` LPAE); odd 256-byte blocks (`IOVA[8]==1`, `CAM_HF_1`) are under active `MMSS_NOC`/`CAM_HF_QTB` Port 1 investigation (`mnocerr` discriminator wired in `26.12.06.30`).
  - **Tele 3x (`S5KJN5`)** *(live verified `0x38E5`)*: `CCI1 M0 (0x0AC7C000)`, 7-bit `0x2D`, `idReg=0x0000`, `chipId=0x38E5`, D-PHY 4L (`CSIPHY1 0x0ADAB000`).

## Firmware & Sensor Register Table Staging (Read-Only on Windows)

Stage the unmodified stock Xiaomi 15 firmware split segments and locally exported `DSRG` sensor mode register table into:

```text
C:\ProgramData\Dada\Isp\
  ovx9100_mode24.bin                      (exported locally via parse-dada-sensormodule.py --export-dsrg)
  firmware\CAMERA_ICP.mdt, CAMERA_ICP.b00 .. CAMERA_ICP.b20
  firmware\CAMERA_ICP_1.mdt, CAMERA_ICP_1.b00 .. CAMERA_ICP_1.b20
```

## Safety Guarantees

1. **Cold-Boot Clock-Gate Guard**: `DadaIspFillSnapshot` checks `GCC_CAMERA_AHB_CBCR (0x00126004)` bit 31 (`CLK_OFF == 0`) before mapping/reading `CAMCC (0x0ADE0000)`, preventing AHB/NOC bus hangs when camera clocks are gated off at boot. `dada_isp.inf` installs as non-`BootCritical` `Class=Camera`.
2. **Carveout Exclusion**: Verifies `0x9B300000/8MiB` and `0x9BB00000/8MiB` do not overlap any `MmGetPhysicalMemoryRanges()` Windows RAM region before writing firmware segments.
3. **PASSIVE_LEVEL SCM**: Runs `PAS_INIT_IMAGE`, `PAS_MEM_SETUP`, `PAS_AUTH_AND_RESET`, and `PAS_SHUTDOWN` at `PASSIVE_LEVEL` with `QCOM_SCM_QUIRK_A6` and `WAITQ` handling, unmapping WC carveouts before authentication.
4. **Power/Clock Gating & Shared RSC_DRV2 Safety**: Acquires SM8750 RPMh ARC corners (`cx/mx/mxc/mmcx.lvl`), GCC camera gates, `cam_cc_titan_top_gdsc`, PLL0, BCM, CRM, and CPAS before touching ICP CSR or CCI MMIO, parks every CAMCC RCG onto XO before disabling PLL0, and keeps shared `APPS_RSC DRV2` (`0x16520000`) ARC/BCM/`ldof1`/`ldog3` votes active on release (`restore_on_release = FALSE`) so Windows display/DWM never loses shared `MM0`/`SH0`/`ldof1`/`ldog3` rails.
5. **SMMU Isolation**: Audits Apps SMMU (`0x15000000`) read-only under the shared platform lock; camera SID bypass and Stage-1 LPAE Context Bank (`CB63`, `CB_TCR2 = 0x00038071`) configuration are delegated exclusively to `\Device\DadaSmmu` (with `\Device\DadaTouchDiag` fallback).

## Host Tests & Build

```bash
python3 tools/test-dada-isp.py --output artifacts/dada-isp-host-tests-v30
python3 tools/build-dada-isp.py --kit "<path-to-wdk-c>" --output artifacts/dada-isp-build-v30
python3 tools/sign-dada-isp.py --build artifacts/dada-isp-build-v30 --output artifacts/dada-isp-signed-v30
```
