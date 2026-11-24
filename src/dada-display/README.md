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
