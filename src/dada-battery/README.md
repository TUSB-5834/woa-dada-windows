# Xiaomi 15 battery display

The KMDF battery miniport reads the real gauge at I2C address `0x55`, using
GPIO52/53 and the bus binding from dada's live Android DTB. It adapts the Windows
battery-class callbacks from Ace `ti-batt`; the Ace dual-cell binding is excluded.

The persistent root device is `ROOT\DEVGEN\DADABATTERY`. Its forced resource
configuration contains GPIO pages `0x0f134000..0x0f135fff` and SE5
`0x00a94000..0x00a97fff`. SE is mapped read-only. Only the two GPIO control/output
pairs can be written, and their original configuration is restored after every
sample and failure. A busy controller or low idle bus aborts the sample.

Read commands are limited to temperature, voltage, current, SOC, remaining/full
and design capacities, cycles, and flags. No unseal, dataflash, charge-pump, FET,
PMIC or charging configuration command is implemented. Capacity and current use
the battery class's relative mAh/mA units; unavailable samples are never replaced
with a fabricated charge percentage.

Native ARM64 build and catalog-signing tools are in the parent repository:
`tools/build-dada-battery.py`, `tools/sign-dada-battery.py`. The Windows resource
setup and status queries are `tools/windows11/prepare-battery-root.ps1` and
`tools/windows11/read-battery.ps1`. Install the signed package with `pnputil` after
assigning the verified resources. The existing Windows partition and R43 UEFI
remain usable; there is no ACPI or partition-image replacement.

Host validation covers malformed measurements and GPIO restoration on NACK,
clock-stretch timeout and low idle lines under ASan/UBSan. Online device testing
returned gauge SOC 58%, Windows system percentage 58%, 3952 mV, -476 mA, full
capacity 4925 mAh, design capacity 5400 mAh, and 628 cycles. The gauge design value
differs from the DTB's 5300 mAh configuration; the driver reports the gauge value.

Cold boot and charging/unplug transitions still need validation. AC-line state
is inferred from gauge current/flags; this is a display driver, not a full charger
control or complete external-power detection implementation.
