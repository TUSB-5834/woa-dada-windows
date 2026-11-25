# Xiaomi 15 (`dada`) ADSP Sensor Hub Stack

Self-contained Windows 11 ARM64 sensor stack for Xiaomi 15 (`SM8750-AB`, codename `dada`), decoupled from OnePlus audio/GPIO/UFCS paths:

- **`dada_sensors.sys`**: KMDF 1.33 HID Sensor Hub lower filter (`mshidkmdf.sys` on `ROOT\DADASENSORS`) + ADSP transport:
  - Maps `SMEM` (`0x81D00000`), `TCSR` mutex 3 (`0x01F43000`), and `IPCC` (`0x00406000`).
  - Negotiates `SMP2P` (`443`/`429`) and `GLINK` (`478`/`479`/`480`) with stock Xiaomi 15 ADSP.
  - Requests ADSP FastRPC `compute-cb@1` (`reg = <3>`, SMRs `0x80801003` and `0x80201043`, consolidated IOVA `| 0x300000000ULL`) from the single SMMU MMIO owner (`dada_touch` `\Device\DadaTouchDiag` `DADA_SMMU_FASTRPC_IOCTL`).
  - Speaks QMI/protobuf over QRTR (`IPCRTR`, SSC service `400` v1) for `ambient_light` + `ambient_light_raw` (`OEM_CONFIG` `0x800` `BACKLIGHT=0` hardware VSync unlock and 64-byte ALS frame decoding), `accel` (LSM6DSV), `gyro` (LSM6DSV), `mag` (AK0991x), `rotv`, `gravity`, `linear_accel`, `game_rv`, `geomag_rv`, `proximity` (TCS3720), `pedometer`, and `motion_detect`/`ar`.
  - Exposes HID Sensor collections for Ambient Light, Simple Orientation (Windows auto-rotation), 3D Gyroscope, 3D Accelerometer, Device Orientation, 3D Gravity, 3D Linear Acceleration, 3D Compass, Relative Orientation, and Geomagnetic Orientation, plus diagnostic snapshot IOCTLs on `\\.\DadaSensorsRpc`.
- **`dada_sensors_service.exe`**: Freestanding Win32 service serving reverse FastRPC `apps_std` and `sns_registry` requests from `%ProgramData%\Dada\Sensors\ro` with writable state confined to `%ProgramData%\Dada\Sensors\rw\persist\sensors` and Xiaomi 15 synthetic sysfs (`panel_info` and `soc0`).
- **`dada_sensors_collector.exe`**: Read-only diagnostic CLI reporting live SMEM/GLINK/SMMU/FastRPC/QRTR state and sensor samples as JSON.
