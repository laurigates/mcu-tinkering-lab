// Per-wheel step counts since boot, integrated from the rate each motor's pulse
// generator runs at. Pure C with no SDK includes so the host tests compile it
// (tests/host/test_step_count.c); float only, safe on core 1.
//
// This counts commanded steps, like the LQR's position: there are no encoders,
// so a skipped step or a slipping wheel does not show. The PIO rounds each
// period down to a whole microsecond, so the wheels run up to 0.4 % further
// than counted at 4000 steps/s, and less at lower rates.
#ifndef BALANCEBOT_STEP_COUNT_H
#define BALANCEBOT_STEP_COUNT_H

#include <stdint.h>

typedef struct {
    int32_t steps;   // whole steps; wraps after six days at 4000 steps/s
    float fraction;  // the part of a step not in `steps` yet, inside (-1, 1)
} step_count_t;

// One control tick at `rate_sps` (signed). A float total would stop counting
// single steps past 2^24 and lose accuracy long before, hence the split.
void step_count_add(step_count_t *c, float rate_sps, float dt);

#endif  // BALANCEBOT_STEP_COUNT_H
