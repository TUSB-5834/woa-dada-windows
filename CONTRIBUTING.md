# Dada Driver Development

Continue all Dada driver fixes on `night/dada-fix`. This branch starts from
`fix/dada-display` and includes the previously committed touch, WLAN, battery,
Bluetooth, buttons, CPU power and fixed-rate display adaptations. The parent
repository and firmware source use the same branch name.

The display baseline is `26.11.24.20`; LTPO experiments remain on
`fix/dada-ltpo`. Existing component branches are retained for history.

Build and verification tools live in the parent repository's `tools/` directory.
Run the affected component's host tests, verify ARM64 packaging and signatures,
then record hardware acceptance separately. Preserve existing wire widths,
bounds checks and board-specific resource contracts.

Commit driver changes here before updating the parent's submodule pointer and
`sources.lock.json`. The driver's build receipt must identify the source commit
that produced the binary. Keep device firmware, logs, private keys and build
outputs local. Run `git diff --check` before committing.

Every remote push requires the user's explicit consent. Follow the parent
`CONTRIBUTING.md` for the shared workflow.
