# Xiaomi 15 (`dada`, SM8750-AB) MPSS Modem Control Stack (Phase 1–2)

Self-contained Windows 11 ARM64 Snapdragon X80 on-SoC MPSS bringup stack for Xiaomi 15 (`dada`, `SM8750-AB`, `gsm.version.baseband=MPSS.DE.7.0-CN-6e06ff7bad`).

## Components

- **`dada_modem.sys`** (`ROOT\DADAMODEM`, `\\.\DadaModem`, KMDF 1.33):
  - `PASSIVE_LEVEL` MPSS PAS loader (`modem_dtb` PAS `0x26` @ `0x9B000000` 512 KiB, `modem` PAS `4` @ `0x8BA00000` 246 MiB / 228 MiB span) with `QCOM_SCM_QUIRK_A6`, `QCOM_SCM_INTERRUPTED`, `QCOM_SCM_WAITQ_SLEEP`, and 7-arg `HYP_MEM_PROTECT_ASSIGN` (`0x42000C16`, `arginfo=0x1117`).
  - Assigns DSM1 (`0x84A00000`, 73 MiB) and DSM2 (`0x89300000`, 10.5 MiB) to `MSS_MSA (0x0F)` RW, and allocates 4 MiB `<4GB` `MmNonCached` RMTFS shared memory assigned to `{HLOS (0x03), MSS_MSA (0x0F)}` RW (with 3-VM `{HLOS, MSS_MSA, NAV}` attempted first).
  - Votes AOSS QMP `load_state=modem`, RPMh ARC rails `cx.lvl` + `mss.lvl`, and SM8750 BCMs (`CE0`, `SN3`, `SH1`, `MC0`) under `PlatformLock`.
  - Drives APSS (`0`) ↔ MPSS (`1`) SMEM private partition (`0xE7000`, 496 KiB) + global SMEM partition (`0xFFFE/0xFFFE`) for crash reason `421` (`SMEM_SSR_REASON_MSS0`), SMP2P (`in=435 / 0x1B3`, `out=428 / 0x1AC`, 20-byte header with `"master-kernel"` + `RESTART_ACK`), and GLINK-SMEM (`478/479/480`, IPCC Client `2`, Signal `0` GLINK / Signal `2` SMP2P) for `IPCRTR` (QRTR) and `DS` (AT).
- **`dada_modem_service.exe`**: Freestanding Win32 service/console daemon serving QRTR **RMTFS (`14` / `0x0E`)**, **PD-Mapper / SERVREG_LOC (`64` / `0x40`, instance `0x0101`)**, and **TQFTP (`4096` / `0x1000`, RRQ + CoW WRQ)**.
  - **EFS Safety Red Line**: All EFS writes are strictly isolated into Copy-on-Write files under `C:\ProgramData\Dada\Modem\rw\efs\` seeded from read-only snapshots under `C:\ProgramData\Dada\Modem\ro\efs\`. Raw Android UFS LUNs (`Disk 1..5`: `modem_a`, `modemst1`, `modemst2`, `fsg`, `fsc`) are NEVER written.
- **`dada_modem_collector.exe`**: Diagnostic & Phase 2 QMI control CLI (`--snapshot`, `--boot`, `--shutdown`, `--probe-qmi`, `--at ATI`).
- **`tests/dada_modem_test.c`**: Host Clang ASan + UBSan unit tests covering QRTR v1/v2, RMTFS allowlist & CoW I/O, PD-Mapper (`qmi_instance_id` & `qmi-instance-id`), TQFTP RRQ/WRQ/path-traversal rejection, and QMI DMS/UIM/NAS decoders.

## Live Hardware Verification Status (`Xiaomi 15`, Windows 11 `26300.9457` ARM64)

- **Verified on device (`v1` & `v4`)**:
  - Zero BSOD across full MPSS cold boot.
  - `RMTFS` 4 MiB `{HLOS, MSS_MSA}` assign (`0x0`), `DSM1` + `DSM2` assign (`0x0`), AOSS QMP `load_state=modem` (`0x0`), RPMh `cx.lvl` + `mss.lvl` + BCMs (`0x0`).
  - `modem_dtb.mdt` (`0x26`) + `modem.mdt` (`0x04`, 42 segments) `PAS_INIT_IMAGE`, `PAS_MEM_SETUP`, segment load, and `PAS_AUTH_AND_RESET` all returned `0x0`.
  - `SMP2P` inbound verified (`smp2pInValid=1`, `smp2pInEntries=2`, `smp2pSlaveBits=0x107`: `ready|handover|err_ready|fatal`).
  - `GLINK` version handshake (`glinkVersionReady=1`) and `IPCRTR` channel open (`ipcrtrOpen=1`) verified.
- **Ready to test on next clean Windows 11 cold boot (`v5`, `DriverVer=26.11.28.5`)**:
  - Fixed GLINK RX intent advertisement order (advertise 8 `IPCRTR` intents strictly after `OPEN + OPEN_ACK`, matching `live.dts` and working `qcom-audio/link.c`).
  - Fixed `GLINK_CMD_RX_DONE_REUSE` / `GLINK_CMD_INTENT_REQ_ACK` to use local `Cid`.
  - Added global SMEM partition (`0xFFFE/0xFFFE`) lookup for item `421` so any MPSS fatal string is surfaced directly in `crashReason`.

See `docs/dada-modem-handoff.md` in the parent `xiaomi15-woa` repository for the complete build, signing, asset extraction, deployment, and Phase 2–4 continuation guide.
