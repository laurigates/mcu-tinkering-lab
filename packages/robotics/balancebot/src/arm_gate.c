#include "arm_gate.h"

#include <math.h>

void arm_gate_observe(arm_gate_t *g, uint32_t mount, bool ok, const float accel_g[3],
                      const float gyro_dps[3])
{
    g->sample_ok = ok;
    if (!ok) {
        g->check = (imu_gravity_check_t){0};
        return;
    }
    for (int i = 0; i < 3; i++) {
        g->accel_g[i] = accel_g[i];
        g->gyro_dps[i] = gyro_dps[i];
    }
    g->check = imu_gravity_check(mount, accel_g, gyro_dps);
}

bool arm_gate_allows(arm_gate_t *g, uint32_t mount)
{
    if (!g->sample_ok) {
        return true;
    }
    const imu_gravity_check_t now = imu_gravity_check(mount, g->accel_g, g->gyro_dps);
    if (!imu_gravity_refuses_arm(&now)) {
        return true;
    }
    g->refusals++;
    g->refused_up_g = now.up_g;
    return false;
}

bool arm_gate_mount_accepted(uint32_t current, uint32_t requested, bool running)
{
    return !running && (requested == IMU_MOUNT_UP || requested == IMU_MOUNT_DOWN) &&
           requested != current;
}

bool arm_gesture_held_off(uint32_t now_tick, uint32_t until_tick)
{
    return (int32_t)(until_tick - now_tick) > 0;
}

uint32_t arm_holdoff_extend(uint32_t now_tick, uint32_t until_tick, float seconds,
                            uint32_t ticks_per_s)
{
    if (!(seconds > 0.0f)) {  // also rejects NaN
        return until_tick;
    }
    if (seconds > ARM_HOLDOFF_MAX_S) {
        seconds = ARM_HOLDOFF_MAX_S;
    }
    const uint32_t wanted = now_tick + (uint32_t)(seconds * (float)ticks_per_s);
    // Never shorten a hold-off already running past `wanted`.
    if (arm_gesture_held_off(now_tick, until_tick) && (int32_t)(until_tick - wanted) > 0) {
        return until_tick;
    }
    return wanted;
}

fault_cause_t run_fault_cause(bool imu_ok, float pitch_deg, float cutoff_deg, bool pack_low)
{
    if (!imu_ok) {
        return FAULT_CAUSE_IMU;
    }
    if (fabsf(pitch_deg) > cutoff_deg) {
        return FAULT_CAUSE_TILT;
    }
    if (pack_low) {
        return FAULT_CAUSE_PACK_LOW;
    }
    return FAULT_CAUSE_NONE;
}
