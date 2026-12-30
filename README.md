# 小米 15 Windows 11 ARM64 驱动仓库 (`woa-dada-windows`)

本仓库存放 **Xiaomi 15（代号 `dada`，`Qualcomm SM8750-AB` / Snapdragon 8 Elite）** 运行 Windows 11 Pro ARM64 所需的全部内核与用户态驱动源码，作为主仓库 [`xiaomi15-woa`](https://github.com/TUSB-5834/xiaomi15-woa) 的子模块（挂载路径 `sources/woa-dada`）维护。

> 构建、签名、主机测试与安装脚本统一位于主仓库 `tools/` 目录；完整开发与部署流程见主仓库 `README.md` 与 `docs/DEVELOPER_GUIDE.md`。

---

## 驱动模块一览

| 目录 | 驱动 / 组件 | 功能说明 |
| --- | --- | --- |
| `src/qcom-gpu` + `src/dada-accelerators` | `qcdxkm8750` / `dada_adreno` | Adreno 830 WDDM 3.2/2.9 GPU 与 DPU 驱动：默认开启全局 UBWC 5.0、DRR/LTPO（120↔60↔10 Hz）、MPO 直通翻转、Iris VPU35 硬件编解码、HDR10/FP16 scRGB 与硬件光标 |
| `src/dada-display` | `dada_display` | 独立 Display-Only WDDM 备用显示驱动 |
| `src/dada-smmu` | `dada_smmu` | 独立 Apps SMMU（`ROOT\DADASMMU`）通用流表路由基础服务 |
| `src/dada-touch` | `dada_touch` | Synaptics S3910 TouchComm HID 纯触摸驱动 |
| `src/dada-wlan` + `src/qcom-wlan` | `dada_wlan` | Qualcomm WCN7861 WiFiCx 无线网卡与 2.4/5 GHz 移动热点驱动 |
| `src/dada-bluetooth` | `dada_bluetooth` | WCN7861 蓝牙 UART 传输、H4 SCO 与 Win11 HFP 全双工通话 |
| `src/dada-modem` + `src/dada-wwan` | `dada_modem` / `dada_wwan` | Snapdragon X80 MPSS 5G 基带（MBBCx 1.0 / MBIMEx 2.0、IMS VoNR/VoLTE 与双向短信） |
| `src/dada-power` + `src/dada-battery` | `dada_power` / `dada_battery` | Type-C 角色、Buck / SC8585 PPS 快充、NU1652 无线充、USB-C DisplayPort 与 BQ27Z561 电量遥测 |
| `src/dada-sensors` | `dada_sensors` | Windows `PASSIVE_LEVEL` ADSP PAS、逆向 FastRPC VFS、TCS3720 屏下光感自发光补偿及 11 类 HID 传感器（自动亮度 / 自动旋转） |
| `src/dada-audio` | `dada_audio` | AudioReach PortCls WaveRT 双 CS35L42 立体声扬声器与 WCD9395 主麦录音 |
| `src/dada-haptics` | `dada_haptics` | PMIH0108 HAP530 SPMI 线性马达 HID 触感驱动 |
| `src/dada-keys` | `dada_keys` | 音量键 / 电源键 HID 驱动（含熄屏 30 ms 低功耗退避） |
| `src/dada-cpupwr` | `dada_cpupwr` | SCMI 4.0 CPU 调频（最高 4.32 GHz）、PSCI C4、温控阶梯与 LPDDR5X / LLCC 动态调频 |
| `src/dada-nfc` | `dada_nfc` / `dada_nfc_hw` | ST54L 双层 KMDF/UMDF `NfcCx0102`（实体卡读写、MIFARE Classic、Type-4A HCE、P2P） |
| `src/dada-ir` | `dada_ir` | QUPv3_2 SE7 GPI-DMA 红外遥控发射驱动 |
| `src/dada-fp` | `dada_fp` | Qualcomm QFS4008 超声波屏下指纹驱动与 WinBio 适配器 |
| `src/dada-isp` | `dada_isp` / `dada_cam_avstream` | Qualcomm Titan 980 硬件 ISP 与 AVStream 四摄相机驱动 |
| `src/qcom-npu` + `src/dada-accelerators` | `dada_cdsp` / `dada_npu_mcdm` | Hexagon CDSP PAS、SMMU Stage-1 与 MCDM 计算驱动 |
| `src/platform` | 跨驱动公共头与锁 | `PlatformPilLock` / `PlatformGccVoteLock` 等跨驱动同步原语 |

---

## 构建与测试

请在主仓库根目录运行对应驱动的构建、签名与主机测试脚本（例如）：

```bash
python3 tools/test-dada-sensors.py --output artifacts/test-sensors
python3 tools/build-dada-sensors.py --kit environment/windows-driver-kit --output artifacts/sensors-build
python3 tools/sign-dada-sensors.py --build artifacts/sensors-build --output artifacts/sensors-signed
```

## 开源协议与合规

- 本仓库采用 **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)** 开源，详见 [LICENSE](LICENSE)；部分源自高通/上游项目的头文件保留其原有 BSD / MIT 协议声明。
- 部分板级基础框架参考 [AnyLaySys/woa-dada](https://github.com/AnyLaySys/woa-dada) 与 [7Night-kqx/linux](https://github.com/7Night-kqx/linux)。
- 本仓库**严禁提交**任何原厂专有固件二进制（`adsp*`、`modem*`、`CAMERA_ICP*`、`gen80000_zap.mbn`、`vpu35_4v.mbn` 等）、单机校准文件（`lightSensorCali.json`）、设备日志或签名私钥。
- **免责声明**：内核驱动涉及底层硬件操作，使用与测试风险自担，请提前做好设备数据备份。
