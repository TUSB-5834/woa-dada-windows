# Xiaomi 15 display adaptation

Reference: Ace `../qcom-gpu/wddm/`, SM8750 DPU12/DSI Linux drivers, and the
device's active `qcom,mdss_dsi_o3_42_0d_0a_dsc_cmd` tree. The Linux panel driver
at reference commit `77be43d` describes an experimental Meizu table transplant;
its calibration is not proof of Xiaomi DDIC compatibility.

The first-stage `dada_display_probe` is an admin-only, unloadable WDM observer.
It maps display clock, MDSS/MDP and DSI0 registers read-only, checks MDSS power
and AHB eligibility before sampling, and returns a bounded 768-byte snapshot.
Default mode0 is strictly read-only. Explicit `EnableAhbDebug=1` adds one
software-enable lease on the display AHB branch at `0xaf080b0`, only with the
MDSS GDSC already on. It checks the branch transition and removes its added
bit on unload; panel/link/DSC and other clock fields are preserved. Stop the
probe before another display driver takes that software clock lease. Sampled
INTF frame counters allow live cadence measurement without acknowledging IRQs.

Kernel dependencies use normal exported API names and preserve WDK import ABI.
No kernel version, timestamp or function RVA is an admission condition. Build
against an audited ARM64 export source with the parent tool's `--kernel` option.

Brightness and refresh switching require device validation before a display
miniport takes ownership. The active panel is 1200x2670, DCS backlight, and has
board-specific fixed/adaptive timing sets; the Ace brightness range and its
registry-only 60/120 reporting must not substitute for physical panel commands.

Standard DCS reads and guarded brightness writes share a bounded FIFO transport.
`packet.h` handles short/long embedded headers, 0xff payload padding and the
additional zero FIFO DWORD for odd lengths without inflating DMA length. A DMA
still active after the deadline blocks further transactions; it is not reset.
Brightness uses HS DCS 0x51 in big-endian order and verifies 0x52 readback. The
initial range is 25..2731 (the board factory limit), excluding HBM. Failed writes
attempt to restore the prior in-range level. The service is still a diagnostic
driver, not a Windows display miniport.

The DT's `mi,panel-id` is a configured model identifier, not a comparison against
standard DA/DB/DC readbacks. It explicitly uses DA as the panel **build ID**.
Observed DA/DB/DC are C0/46/00; initial brightness 0x0133 matches this board's
`qcom,mdss-brightness-init-level`. Avoid treating DT name 42/0D/0A as a DCS ID.

Run the host packet tests with Clang ASan/UBSan, for example:
`clang -fsanitize=address,undefined tests/packet_test.c -o /tmp/dada-packet-test`.
Device readback and visible brightness acceptance are separate checks.

Fixed refresh modes use the active stock DT's exact 60/90/120 commands. GPIO86
TE is sampled read-only for a bounded half second; the median period must match
the requested nominal rate within 5%. Failed switching attempts restore the
measured prior mode. Initial hardware validation measured 60.9/90.6/121.7 Hz;
the host INTF1 count also follows the panel rate. No DPU/PHY/DSC reset or clock
frequency write is used.

`dod/` provides a WDDM 1.2 display-only miniport for the dedicated
`ACPI\DADG8750` adapter introduced by R49. The original attempt to replace the
`ROOT\BasicDisplay` fallback stalled boot and was withdrawn; never bind this
driver to the fallback node. It acquires the POST framebuffer through
dxgkrnl and validates 1200x2670/4800-byte stride, implements the internal monitor's
brightness interface and bounded CPU
dirty/move blits. It keeps software rendering. Stop the diagnostic probe before
installing this miniport to give it sole panel-transport/clock-lease ownership.
Initialization now includes the interrupt/DPC callbacks and display-capability
extension query used by Microsoft's KMDOD sample. It does not access panel
registers or measure TE in StartDevice. Stop/shutdown has no panel transactions.
The current native desktop candidate omits both GetScanLine and ControlInterrupt
and leaves all target frequencies unspecified, retaining the inherited physical
120 Hz cadence. Windows refresh selection is disabled until real VSync support
is separately validated. `EnablePanelControl=0` defers brightness panel access;
enable it only after successful StartDevice, CommitVidPn and first Present.
The driver records bounded registry breadcrumbs
including failed startup stage and returned POST display information.
Windows UI/device acceptance of this revision is still pending.

Ace's `qcom-gpu/wddm/display.c` fills only the V1 target-mode fields returned by
the OS factory. Follow that ownership rule: do not zero the whole modern SDK
structure or assign its WDDM 2.9 `MinimumVSyncFreq` tail. The captured 0x113/7
crash occurs in V1 `AddModeImpl` when that tail differs from its UNINITIALIZED
sentinel (`0xffffffff`); NOTSPECIFIED (`0xfffffffe`) also fails this check.
The failure is a DDI contract violation, not evidence of a VSync timer fault.
SYS VERSIONINFO must also match INF DriverVer, and GetScanLine/ControlInterrupt
must be registered together or both omitted.

Run the Windows x64 host ABI regression from the parent repository under WSL:
`python3 tools/test-dada-display-target-mode.py --build artifacts/display-build-new --output artifacts/display-target-test-new`.
It uses the real SDK structure, protects its factory ID/tail and surrounding
canaries, and replays both rejected frequency-tail inputs. This does not replace
device acceptance. Ace's registry 60/120 reporting and panel-specific DSI reset
sequence are not Xiaomi refresh commands; retain Xiaomi's validated transport.
