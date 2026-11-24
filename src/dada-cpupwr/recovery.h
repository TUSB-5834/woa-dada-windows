#pragma once
#include <stdint.h>

typedef struct {
    uint32_t Active, HealthySamples, Recoveries;
} SM_RECOVERY;

/* A failed cycle enters recovery. Three complete, healthy, minimum-level
 * cycles are required before load-driven transitions can resume. */
static inline uint32_t SmRecoverySample(SM_RECOVERY *state, int healthy) {
    if (!healthy) {
        state->Active = 1;
        state->HealthySamples = 0;
    } else if (state->Active && ++state->HealthySamples >= 3) {
        state->Active = 0;
        state->HealthySamples = 0;
        state->Recoveries++;
    }
    return state->Active;
}
