# `dada-isp` — Xiaomi 15 (dada, SM8750) Full Hardware ISP Driver

ARM64 KMDF 1.33 driver (`dada_isp.sys`, hardware ID `ROOT\DADAISP`, device `\\.\DadaIsp`) and freestanding user-mode CLI collector (`dada_isp_collector.exe`) targeting the full Qualcomm Titan 980 hardware ISP stack on Xiaomi 15 (`dada`):

- **Dual Xtensa LX7 ICP Firmware Cores**:
  - **ICP0** (`0x0AC06000` CSR, `0x0AC08000` IRQ, GICv3 IRQ 495): `PAS 0x21`, 8 MiB carveout `0x9B300000` (inside UEFI `Dada_Reserved_5`), `CAMERA_ICP.mdt/.b*` (`CICP.FW.8.0-00002`), drives **IPE0** (`0x0AC42000`) + CDM.
  - **ICP1** (`0x0AC16000` CSR, `0x0AC18000` IRQ, GICv3 IRQ 689): `PAS 0x32`, 8 MiB carveout `0x9BB00000` (inside UEFI `Dada_Reserved_5`), `CAMERA_ICP_1.mdt/.b*` (`CICP.FW.8.0-00002.2`), drives **OFE** (`0x0AC2A000`) + CDM.
- **DWARF-Verified ICP v2.1 HFI Protocol** (`hfi_proto.h` / `hfi_proto.c`):
  - `HFI_QUEUE_TABLE_HEADER_TYPE` (`0x18` bytes) & 64B cache-line padded `HFI_QUEUE_HEADER_TYPE` (`0x03BC` bytes).
  - CSR handshake (`+0x024` `HFI_VERSION=0x01000100`, `+0x044` `API_VERSION=0x03000016`, `+0x028..+0x048`).
  - HFI `SYS_INIT` (`0x01000001`) / `SYS_PING` (`0x01000005`) / `IPEBPS_CREATE_HANDLE` (`0x01010008`).
- **Xiaomi 15 Hardware Sensor Probes**:
  - **Wide (`OVX9100` / OV50H)**: `CCI0 M1 (0x0AC7B000)`, 7-bit `0x10`, `idReg=0x300A`, `chipId=0x5650`, C-PHY 3L (`CSIPHY3 0x0ADAF000`).
  - **Tele 3x (`S5KJN5`)**: `CCI1 M0 (0x0AC7C000)`, 7-bit `0x2D`, `idReg=0x0000`, `chipId=0x38E5`, D-PHY 4L (`CSIPHY1 0x0ADAB000`).

## Firmware Staging (Read-Only on Windows)

Stage the unmodified stock Xiaomi 15 firmware split segments into:

```text
C:\ProgramData\Dada\Isp\firmware\
  CAMERA_ICP.mdt, CAMERA_ICP.b00 .. CAMERA_ICP.b20
  CAMERA_ICP_1.mdt, CAMERA_ICP_1.b00 .. CAMERA_ICP_1.b20
```

## Safety Guarantees

1. **Carveout Exclusion**: Verifies `0x9B300000/8MiB` and `0x9BB00000/8MiB` do not overlap any `MmGetPhysicalMemoryRanges()` Windows RAM region before writing firmware segments.
2. **PASSIVE_LEVEL SCM**: Runs `PAS_INIT_IMAGE`, `PAS_MEM_SETUP`, `PAS_AUTH_AND_RESET`, and `PAS_SHUTDOWN` at `PASSIVE_LEVEL` with `QCOM_SCM_QUIRK_A6` and `WAITQ` handling, unmapping WC carveouts before authentication.
3. **Power/Clock Gating**: Acquires SM8750 RPMh ARC corners (`cx/mx/mxc/mmcx.lvl`), GCC camera gates, and `cam_cc_titan_top_gdsc` before touching ICP CSR or CCI MMIO, and restores every modified register and RPMh vote on probe exit or ICP shutdown.
4. **SMMU Isolation**: Audits Apps SMMU (`0x15000000`) read-only; never mutates SMMU registers directly (SMMU ownership stays with `dada-touch` broker).

## Host Tests & Build

```bash
python3 tools/test-dada-isp.py --output artifacts/dada-isp-host-tests-v1
python3 tools/build-dada-isp.py --kit "<path-to-wdk-c>" --output artifacts/dada-isp-build-v1
python3 tools/sign-dada-isp.py --build artifacts/dada-isp-build-v1 --output artifacts/dada-isp-signed-v1
```
