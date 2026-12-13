#include "cli_gate.h"

#include <math.h>

#include "ipc.h"

cli_gate_t cli_gate_arm(bool synced, uint8_t state, bool imu_ok, const imu_gravity_check_t *gravity)
{
    if (!synced) {
        return CLI_GATE_BUSY;
    }
    if (state == BAL_STATE_FAULT && !imu_ok) {
        return CLI_GATE_FAULT_NO_IMU;
    }
    if (state != BAL_STATE_IDLE) {
        return CLI_GATE_NOT_IDLE;
    }
    if (!imu_ok) {
        return CLI_GATE_NO_IMU;
    }
    if (imu_gravity_refuses_arm(gravity)) {
        return CLI_GATE_UPSIDE_DOWN;
    }
    return CLI_GATE_SEND;
}

cli_gate_t cli_gate_mount(bool synced, uint8_t state)
{
    if (!synced) {
        return CLI_GATE_BUSY;
    }
    if (state == BAL_STATE_RUN) {
        return CLI_GATE_ARMED;
    }
    return CLI_GATE_SEND;
}

cli_gate_t cli_gate_load(bool synced, uint8_t state)
{
    return cli_gate_mount(synced, state);
}

cli_gate_t cli_gate_save(bool synced, uint8_t state)
{
    return cli_gate_mount(synced, state);
}

cli_gate_t cli_gate_bench(bool synced, uint8_t state)
{
    if (!synced) {
        return CLI_GATE_BUSY;
    }
    if (state != BAL_STATE_IDLE) {
        return CLI_GATE_NOT_IDLE;
    }
    return CLI_GATE_SEND;
}

cli_gate_t cli_gate_ctrl(uint32_t want, bool have_k, float steps_per_m)
{
    if (want != CTRL_LQR) {
        return CLI_GATE_SEND;
    }
    if (!have_k) {
        return CLI_GATE_NO_K;
    }
    if (!isfinite(steps_per_m) || !(steps_per_m > 0.0f)) {
        return CLI_GATE_NO_SCALE;
    }
    return CLI_GATE_SEND;
}

cli_ctrl_outcome_t cli_ctrl_outcome(bool synced, uint32_t applied, uint32_t requested)
{
    if (!synced) {
        return CLI_CTRL_NO_ANSWER;
    }
    return applied == requested ? CLI_CTRL_APPLIED : CLI_CTRL_REFUSED;
}

cli_save_outcome_t cli_save_outcome(uint32_t count_before, uint32_t count_now, bool save_ok)
{
    if (count_now == count_before) {
        return CLI_SAVE_NOT_RUN;
    }
    return save_ok ? CLI_SAVE_OK : CLI_SAVE_FAILED;
}

cli_arm_outcome_t cli_arm_outcome(bool synced, uint32_t refusals_before, uint32_t refusals_now,
                                  uint8_t state, uint8_t fault_cause)
{
    if (!synced) {
        return CLI_ARM_NO_ANSWER;
    }
    if (refusals_now != refusals_before) {
        return CLI_ARM_REFUSED;
    }
    switch (state) {
        case BAL_STATE_RUN:
            return CLI_ARM_OK;
        case BAL_STATE_FAULT:
            switch (fault_cause) {
                case FAULT_CAUSE_TILT:
                    return CLI_ARM_FAULTED_TILT;
                case FAULT_CAUSE_IMU:
                    return CLI_ARM_FAULTED_NO_IMU;
                case FAULT_CAUSE_PACK_LOW:
                    return CLI_ARM_FAULTED_PACK_LOW;
                default:
                    return CLI_ARM_FAULTED;
            }
        default:
            return CLI_ARM_NOT_ARMED;
    }
}

cli_mount_outcome_t cli_mount_outcome(bool synced, uint32_t applied, uint32_t requested)
{
    if (!synced) {
        return CLI_MOUNT_NO_ANSWER;
    }
    return applied == requested ? CLI_MOUNT_APPLIED : CLI_MOUNT_DROPPED;
}
