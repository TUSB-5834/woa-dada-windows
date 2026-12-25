#include <assert.h>
#include "../dod/ltpo.h"

int main(void) {
    // Config normalization and clamping.
    DADA_LTPO_CONFIG cfg = DadaLtpoNormalizeConfig(0, 1, 24, 1500);
    assert(cfg.Enabled == 0 && cfg.IdleHz == 24 && cfg.IdleDelayMs == 1500);
    cfg = DadaLtpoNormalizeConfig(1, 1, 90, 100);
    assert(cfg.Enabled == 1 && cfg.IdleHz == DADA_LTPO_DEFAULT_IDLE_HZ &&
           cfg.IdleDelayMs == DADA_LTPO_MIN_DELAY_MS);
    cfg = DadaLtpoNormalizeConfig(1, 1, 60, 60000);
    assert(cfg.Enabled == 1 && cfg.IdleHz == 60 && cfg.IdleDelayMs == DADA_LTPO_MAX_DELAY_MS);
    cfg = DadaLtpoNormalizeConfig(1, 0, 30, 2000);
    assert(cfg.Enabled == 0 && cfg.IdleHz == 30 && cfg.IdleDelayMs == 2000);

    // LTPO desired rate transitions.
    uint64_t t0 = 100000000ull;
    uint64_t d1500 = 1500ull * 10000ull;
    assert(DadaLtpoDesiredRate(120, 24, t0 + d1500 - 1, t0, 1500, 1, 1) == 120);
    assert(DadaLtpoDesiredRate(120, 24, t0 + d1500, t0, 1500, 1, 1) == 24);
    assert(DadaLtpoDesiredRate(90, 30, t0 + d1500, t0, 1500, 1, 1) == 30);
    // Target <= idle floor never steps down or up.
    assert(DadaLtpoDesiredRate(24, 24, t0 + d1500, t0, 1500, 1, 1) == 24);
    assert(DadaLtpoDesiredRate(30, 60, t0 + d1500, t0, 1500, 1, 1) == 30);
    // Disabled, panel off, zero timestamp, or clock wrap stays at target.
    assert(DadaLtpoDesiredRate(120, 24, t0 + d1500, t0, 1500, 0, 1) == 120);
    assert(DadaLtpoDesiredRate(120, 24, t0 + d1500, t0, 1500, 1, 0) == 120);
    assert(DadaLtpoDesiredRate(120, 24, t0 + d1500, 0, 1500, 1, 1) == 120);
    assert(DadaLtpoDesiredRate(120, 24, t0 - 1, t0, 1500, 1, 1) == 120);
    assert(DadaLtpoDesiredRate(144, 24, t0 + d1500, t0, 1500, 1, 1) == 0);

    // Physical TE sync / adapter-restart desync fix.
    // 1. Controls disabled: 120 Hz is a zero-I/O no-op, other rates rejected.
    assert(DadaRateSyncAction(0, 0, 120, 0, 120) == DadaRateActionNoop);
    assert(DadaRateSyncAction(0, 0, 120, 0, 60) == DadaRateActionReject);
    // 2. Cold boot with controls enabled: panel already at 120 Hz (or TE busy-poll preempted -> 0) -> sync without DSI write.
    assert(DadaRateSyncAction(1, 0, 120, 120, 120) == DadaRateActionSyncOnly);
    assert(DadaRateSyncAction(1, 0, 120, 0, 120) == DadaRateActionSyncOnly);
    assert(DadaRateSyncAction(1, 0, 120, 0, 60) == DadaRateActionSwitch);
    // 3. Adapter restart after prior switch to 60 Hz: cached 120 != physical 60 -> MUST switch!
    assert(DadaRateSyncAction(1, 0, 120, 60, 120) == DadaRateActionSwitch);
    // 4. Adapter restart while panel was at 24 Hz and Windows commits 24 Hz -> sync only.
    assert(DadaRateSyncAction(1, 0, 120, 24, 24) == DadaRateActionSyncOnly);
    // 5. Synced normal operation and LTPO wake via CommitVidPn.
    assert(DadaRateSyncAction(1, 1, 120, 0, 120) == DadaRateActionNoop);
    assert(DadaRateSyncAction(1, 1, 24, 0, 120) == DadaRateActionSwitch);
    assert(DadaRateSyncAction(1, 1, 120, 0, 40) == DadaRateActionSwitch);
    assert(DadaRateSyncAction(1, 1, 120, 0, 75) == DadaRateActionReject);
    return 0;
}
