# Xiaomi 15 display adaptation

Reference: Ace `../qcom-gpu/wddm/`, SM8750 DPU12/DSI Linux drivers, and the
device's active `qcom,mdss_dsi_o3_42_0d_0a_dsc_cmd` tree. The Linux panel driver
at reference commit `77be43d` describes an experimental Meizu table transplant;
its calibration is not proof of Xiaomi DDIC compatibility.

The first-stage `dada_display_probe` is an admin-only, unloadable WDM observer.
It maps display clock, MDSS/MDP and DSI0 registers read-only, checks MDSS power
and AHB eligibility before sampling, and returns a bounded 768-byte snapshot.
It has no panel trigger, acknowledgement, reset, brightness or mode setter.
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

The third package adds only standard DCS read requests for power mode, brightness,
and manufacturer ID. They use a bounded LP PIO transaction and restore controller
configuration; no panel brightness, display-on/off or timing setters exist yet.
