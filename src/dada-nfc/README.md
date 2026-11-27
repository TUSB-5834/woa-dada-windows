# Xiaomi 15 (`dada`) ST54L NFC Driver (`dada_nfc_hw` + `dada_nfc`)

Windows 11 ARM64 NFC Reader/Writer & Smart Card (`PC/SC` + `Windows.Networking.Proximity`)
driver stack for Xiaomi 15's STMicroelectronics **`ST54L`** raw NCI 2.0 controller on
`QUPv3 Wrapper 1 / SE0` (`0x00A80000`, `100 kHz`, I2C address `0x08`). Runs on existing
**R49** UEFI without modifying UEFI/ACPI or system partitions.

## Hardware & Protocol Contract

Verified against `dada_linux` (`drivers/nfc/st54l_i2c.c`,
`sm8750-xiaomi-dada-mainline.dts`, `sm8750.dtsi`, `gcc-sm8750.c`, `pinctrl-sm8750.c`,
`qcom-pdc.c`) and Xiaomi 15's stock `live.dtb` (`st21nfc@08`):

- **I2C Bus**: `i2c@00a80000` (`QUP1 SE0`), `19.2 MHz` TCXO RCG (`0x18014`), `100 kHz`
  standard mode (`GENI_SER_M_CLK_CFG = 0x71`, `SE_I2C_SCL_COUNTERS = (10<<20)|(12<<10)|26`),
  GCC branch votes `0x52008` bits `18..22` guarded by `PlatformLock`.
- **TLMM (`0x0F100000`) & PDC (`0x0B220000`)**:
  - `GPIO_32` (`SDA`) & `GPIO_33` (`SCL`): `qup1_se0` (`func=1`), pull-up, 2 mA, Apps eGPIO claim (`BIT(12)` when `BIT(11)` present).
  - `GPIO_34` (`RESET`): output, no-pull, 2 mA (`0 -> 20ms -> 1 -> 10ms -> 0 -> 20ms -> 1 -> 80ms`; kept high on close because ST54L shares its package with the eSE).
  - `GPIO_35` (`CLKREQ`, PDC wakeup pin `68`): input, no-pull, `INTR_CFG` `WAKEUP_ENABLE` (`BIT(7)`) + PDC pin `68` `PDC_EDGE_DUAL` (`0x7`) forwarding enabled so ST54L's RF PLL receives hardware XO clock without `0xE6` (`ST54L_PLL_ERROR`).
  - `GPIO_75` (`IRQ`): input, pull-down, active-high level indicating a complete NCI frame.
- **ST54L NCI Quirk Handling**:
  - Strips leading `0x7e` sync bytes before NCI headers (`up to 64 bytes`) and retries address NACKs (`up to 5x`) without retrying partial reads.
  - Drains unsolicited boot notifications and verifies ST54L hardware & 4-byte firmware revision (`60 00 ... 20 02 ... 06 <rev> <fw0..3>`).
  - Transparently executes ST54L's proprietary RF-mode activation (`2F 02 02 02 01` + `60 00 ... A0` reset) on the first `CORE_INIT_CMD` after reset.
  - Translates ST54L's `0x90` MIFARE Classic protocol/interface to standard NCI `T2T` / `FRAME` (and appends `NCI_STATUS_OK` to 16-byte bare MIFARE Classic `READ` responses).

## Two-Layer Driver Architecture

1. **`dada_nfc_hw.sys` (`ROOT\DADANFCHW`)**: KMDF 1.33 hardware & NCI transport driver exposing `\Device\DadaNfcHw` (`\\.\DadaNfcHw`) to `NT AUTHORITY\LocalService` (`WUDFHost.exe`), `SY`, and `BA`, plus `DADA_NFC_SELFTEST_IOCTL` and `DADA_NFC_SNAPSHOT_IOCTL`.
2. **`dada_nfc.dll` (`ROOT\DADANFC`)**: UMDF 2.33 + `NfcCx0102` (`Class=Proximity`) client driver exposing NFC-A, NFC-B, NFC-F (212/424), ISO-15693, and MIFARE discovery to Windows `Proximity` and `WinSCard` (`PC/SC` Smart Card Reader).
