# Xiaomi 15 (`dada`, SM8750-AB) MPSS Modem Control Stack (Phase 1–2)

Self-contained Windows 11 ARM64 Snapdragon X80 on-SoC MPSS bringup stack for Xiaomi 15 (`dada`):

- **`dada_modem.sys`**: KMDF 1.33 function driver for `ROOT\DADAMODEM` (`\\.\DadaModem`):
  - `PASSIVE_LEVEL` MPSS PAS loader (`modem_dtb` PAS `0x26` @ `0x9B000000`, `modem` PAS `4` @ `0x8BA00000`) with full `QCOM_SCM_QUIRK_A6`, `QCOM_SCM_INTERRUPTED`, `QCOM_SCM_WAITQ_SLEEP`, and 7-arg `HYP_MEM_PROTECT_ASSIGN` (`0x42000C16`) for DSM1 (`0x84A00000`), DSM2 (`0x89300000`), and 4 MiB RMTFS shared memory (`HLOS + MSS_MSA [+ NAV]`).
  - Votes AOSS QMP `load_state=modem`, RPMh `cx.lvl` + `mss.lvl`, and SM8750 BCMs (`CE0`, `SN3`, `SH1`, `MC0`) under `PlatformLock`.
  - Drives APSS (`0`) ↔ MPSS (`1`) SMEM partition, SMP2P (`out=435` / `in=428`), SMEM crash-reason (`421`), and GLINK-SMEM (`478/479/480`, IPCC Client `2`) for `IPCRTR` (QRTR) and `DS` (AT).
- **`dada_modem_service.exe`**: Freestanding Win32 daemon serving QRTR **RMTFS (`14`)**, **PD-Mapper (`66`)**, and **TQFTP (`4096`)**. All EFS writes are strictly isolated into Copy-on-Write files under `C:\ProgramData\Dada\Modem\rw\efs\` seeded from `C:\ProgramData\Dada\Modem\ro\efs\`; raw Android UFS LUNs are never written.
- **`dada_modem_collector.exe`**: Diagnostic & Phase 2 QMI control CLI (`--snapshot`, `--boot`, `--shutdown`, `--probe-qmi`, `--at`).
