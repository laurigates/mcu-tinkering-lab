#include "step_count.h"

void step_count_add(step_count_t *c, float rate_sps, float dt)
{
    const float moved = c->fraction + rate_sps * dt;
    const int32_t whole = (int32_t)moved;  // towards zero
    // Unsigned, so passing INT32_MAX wraps instead of being undefined.
    c->steps = (int32_t)((uint32_t)c->steps + (uint32_t)whole);
    c->fraction = moved - (float)whole;
}
