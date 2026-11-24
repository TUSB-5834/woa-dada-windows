# Xiaomi 15 CPU power management

Adapted from `../qcom-cpupwr/` for dada, MIDR `0x513f0014/0x514f0014`, eight
processors, and two SCMI performance domains. Domain0 has six cores and factory
levels up to 3,532,800 kHz; domain1 has two cores and levels up to 4,320,000 kHz.
Every firmware table entry must match the expected factory table before use.

## Probe and runtime modes

`EnableRuntime=0` under `Services\dada_cpupwr\Parameters` enables observation
only. SCMI queries verify protocol4.0, domains, indexed performance levels, and
current firmware-selected levels. This mode cannot issue a level setter or
register a PEP; it can unload. Queries continue at a bounded rate after errors. The admin-only `\\.\DadaCpuPower` interface
provides a fixed 384-byte snapshot, including thermal validity and RPC counts.

Runtime is installed as a primitive boot-start service, before processor
enumeration. `EnableRuntime=1` registers Microsoft's PEP interface and enables
the firmware governor. Windows requests bound demand; idle domains drop to
their lowest level. Feedback uses firmware-reported current levels. All eight
processor IDs must register before the governor runs. A registered PEP keeps
callbacks for the boot lifetime and cannot unload.

The SCMI host slot is `0x17b4e000/0x200`, doorbell `0x17830104`. A busy channel
is never overwritten. Responses require matching headers/tokens, bounded
aligned lengths, successful firmware status, and a 100 ms deadline. One worker
owns all runtime requests. No voltage, firmware power-limit, or thermal setup
register is written.

A busy firmware/channel response gets at most three same-command attempts.
Other errors enter recovery: request minimum levels, keep temperature and
current-level sampling alive, and resume demand only after three healthy
cycles. A stuck channel is never reset or overwritten. Snapshot version2
preserves raw SCMI error status, the failed command/domain, recovery counts,
and observation age; feedback older than 500 ms is unavailable. The first
runtime boot exposed a permanent-stop bug after a current-level query error;
this recovery path replaces that stop. Reboot acceptance remains separate.

## Thermal and idle behavior

TSENS0/1 at `0x0c228000/0x0c229000` are read only. Missing/invalid sensors select
the lowest operating point. Heating limits apply immediately; cooling recovery
waits 500 ms. Warm/critical bands and hysteresis follow the Ace reference.
This frequency change exposes only the existing WFI idle state. CPU retention,
system suspend, and other PSCI transitions are excluded from this adaptation.

## Build and acceptance

Use the parent repository's `tools/build-dada-cpupwr.py` and local test signer.
The native kernel import preserves WDK DATA/CONSTANT ABI, including PsThreadType.
The fixed working kernel provides the secure-device export directly.

```sh
clang-18 -std=c17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  sources/woa-oneplus-ace5-pro/src/dada-cpupwr/tests/policy_test.c \
  -o /tmp/dada-cpupwr-policy-test
/tmp/dada-cpupwr-policy-test
```

Tests exercise state ordering, all demand/ceiling combinations, thermal
hysteresis, error/recovery sequences, busy classification, and malformed SCMI replies. Device acceptance separately requires
original table verification, cold-boot PEP registration, changing idle/load
frequencies, thermal limits, and continued operation of existing drivers.
