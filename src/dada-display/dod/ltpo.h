#ifndef DADA_DOD_LTPO_H
#define DADA_DOD_LTPO_H
#include <stdint.h>
#include "../rates.h"

#define DADA_LTPO_DEFAULT_IDLE_HZ 24u
#define DADA_LTPO_DEFAULT_DELAY_MS 1500u
#define DADA_LTPO_MIN_DELAY_MS 500u
#define DADA_LTPO_MAX_DELAY_MS 10000u

typedef struct {
    int Enabled;
    uint32_t IdleHz;
    uint32_t IdleDelayMs;
} DADA_LTPO_CONFIG;

typedef enum {
    DadaRateActionReject = 0,
    DadaRateActionNoop = 1,
    DadaRateActionSyncOnly = 2,
    DadaRateActionSwitch = 3
} DADA_RATE_SYNC_ACTION;

static inline DADA_LTPO_CONFIG DadaLtpoNormalizeConfig(int controlsEnabled, int requestedEnabled,
                                                       uint32_t requestedIdleHz,
                                                       uint32_t requestedDelayMs) {
    DADA_LTPO_CONFIG cfg;
    cfg.Enabled = (controlsEnabled && requestedEnabled) ? 1 : 0;
    cfg.IdleHz = DadaRateIsLtpoIdleFloor(requestedIdleHz) ? requestedIdleHz : DADA_LTPO_DEFAULT_IDLE_HZ;
    if (requestedDelayMs < DADA_LTPO_MIN_DELAY_MS) cfg.IdleDelayMs = DADA_LTPO_MIN_DELAY_MS;
    else if (requestedDelayMs > DADA_LTPO_MAX_DELAY_MS) cfg.IdleDelayMs = DADA_LTPO_MAX_DELAY_MS;
    else cfg.IdleDelayMs = requestedDelayMs;
    return cfg;
}

static inline uint32_t DadaLtpoDesiredRate(uint32_t targetHz, uint32_t idleHz,
                                           uint64_t now100ns, uint64_t lastPresent100ns,
                                           uint32_t idleDelayMs, int enabled, int panelOn) {
    if (!DadaRateSupported(targetHz)) return 0;
    if (!enabled || !panelOn || !DadaRateIsLtpoIdleFloor(idleHz) || targetHz <= idleHz) return targetHz;
    if (!lastPresent100ns || now100ns < lastPresent100ns) return targetHz;
    uint64_t delay100ns = (uint64_t)idleDelayMs * 10000ull;
    return (now100ns - lastPresent100ns) >= delay100ns ? idleHz : targetHz;
}

static inline DADA_RATE_SYNC_ACTION DadaRateSyncAction(int controlsEnabled, int synced,
                                                       uint32_t currentPhysicalHz,
                                                       uint32_t measuredPhysicalHz,
                                                       uint32_t requestedHz) {
    if (!DadaRateSupported(requestedHz)) return DadaRateActionReject;
    if (!controlsEnabled) return requestedHz == 120u ? DadaRateActionNoop : DadaRateActionReject;
    if (synced) return currentPhysicalHz == requestedHz ? DadaRateActionNoop : DadaRateActionSwitch;
    if (!measuredPhysicalHz && requestedHz == 120u) return DadaRateActionSyncOnly;
    return measuredPhysicalHz == requestedHz ? DadaRateActionSyncOnly : DadaRateActionSwitch;
}
#endif
