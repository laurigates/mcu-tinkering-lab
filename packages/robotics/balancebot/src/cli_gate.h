// Core 0's checks before `arm`, `mount`, `load`, `save`, `rate`, `cal` and
// `ctrl` send anything, decided on
// the snapshot cli.c reads, and what the CLI reports once core 1 has drained
// them. Pure C (no SDK dependencies) so the host tests run the same decision
// code the CLI runs (tests/host/test_cli_gate.c).
#ifndef BALANCEBOT_CLI_GATE_H
#define BALANCEBOT_CLI_GATE_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_filter.h"

typedef enum {
    CLI_GATE_SEND = 0,      // send the command
    CLI_GATE_BUSY,          // core 1 has not applied earlier commands: the snapshot is stale
    CLI_GATE_NOT_IDLE,      // arm, rate, cal: core 1 takes them only in IDLE
    CLI_GATE_ARMED,         // mount, load: core 1 ignores the mount in RUN
    CLI_GATE_UPSIDE_DOWN,   // arm: a still IMU reads upside down under the mount core 1 applies
    CLI_GATE_FAULT_NO_IMU,  // arm: FAULT with the IMU not responding; only `disarm` clears it
    CLI_GATE_NO_IMU,        // arm: IDLE with the IMU not responding; core 1 would arm and fault
    CLI_GATE_NO_K,          // ctrl lqr: no valid K
    CLI_GATE_NO_SCALE,      // ctrl lqr: steps per metre not positive and finite
} cli_gate_t;

// `arm`. `synced` is false when core 1 had not applied the commands sent
// before it within the CLI's wait: the snapshot may predate a `mount`, so
// nothing in it is judged. `state` is balance_state_t; `imu_ok` is the
// snapshot's last IMU read (core 1 clears FAULT by a hold only while it
// reads); `gravity` is the snapshot's check under the mount core 1 applies.
cli_gate_t cli_gate_arm(bool synced, uint8_t state, bool imu_ok,
                        const imu_gravity_check_t *gravity);

// `mount up|down`. Refused in RUN: core 1 ignores CMD_SET_IMU_MOUNT there.
cli_gate_t cli_gate_mount(bool synced, uint8_t state);

// `load`. Refused in RUN: core 1 applies the parameters, gains and controller
// live but ignores CMD_SET_IMU_MOUNT, which would leave the CLI's mirror
// holding a mount core 1 is not applying.
cli_gate_t cli_gate_load(bool synced, uint8_t state);

// `save`. Refused in RUN: core 1 ignores CMD_SAVE there (a sector erase
// stalls both cores), and the CLI used to print "saving" regardless.
cli_gate_t cli_gate_save(bool synced, uint8_t state);

// `rate` and `cal`, the disarmed bench commands. Refused outside IDLE: core 1
// applies CMD_OPEN_LOOP_RATE and CMD_CALIBRATE only there and drops them in
// RUN and FAULT.
cli_gate_t cli_gate_bench(bool synced, uint8_t state);

// `ctrl pid|lqr`. `want` is ctrl_mode_t; `have_k` is whether core 0 holds a
// solved K it sent; `steps_per_m` is the mirror's wheel scale. Core 1 refuses
// LQR without either (ctrl_switch_request()), so the CLI refuses first and
// names which. PID is always sent.
cli_gate_t cli_gate_ctrl(uint32_t want, bool have_k, float steps_per_m);

typedef enum {
    CLI_CTRL_APPLIED = 0,  // core 1 runs the law that was sent
    CLI_CTRL_REFUSED,      // core 1 kept the other law
    CLI_CTRL_NO_ANSWER,    // core 1 did not drain the command within the CLI's wait
} cli_ctrl_outcome_t;

// After `ctrl` sent CMD_SET_CONTROLLER: `applied` is the snapshot's
// ctrl_mode once core 1 drained it. The CLI's mirror takes `applied` on
// APPLIED and REFUSED, so `get` and `save` never disagree with `stat`.
cli_ctrl_outcome_t cli_ctrl_outcome(bool synced, uint32_t applied, uint32_t requested);

typedef enum {
    CLI_SAVE_OK = 0,   // core 1 ran the save and param_store_save() reported success
    CLI_SAVE_FAILED,   // core 1 ran the save and it failed
    CLI_SAVE_NOT_RUN,  // save_count did not move: core 1 skipped it (armed meanwhile) or is slow
} cli_save_outcome_t;

// What `save` reports from the snapshot's save_count before and after, and
// save_ok after.
cli_save_outcome_t cli_save_outcome(uint32_t count_before, uint32_t count_now, bool save_ok);

typedef enum {
    CLI_ARM_OK = 0,            // core 1 is in RUN
    CLI_ARM_NO_ANSWER,         // core 1 did not drain the arm within the CLI's wait
    CLI_ARM_REFUSED,           // core 1's gravity gate refused (arm_refusals moved)
    CLI_ARM_FAULTED_TILT,      // armed, then FAULT on the tilt cutoff in the same tick
    CLI_ARM_FAULTED_NO_IMU,    // armed, then FAULT because the IMU read failed
    CLI_ARM_FAULTED_PACK_LOW,  // armed, then FAULT on the pack cutoff
    CLI_ARM_FAULTED,           // armed, then FAULT with no cause recorded
    CLI_ARM_NOT_ARMED,         // still IDLE with no refusal counted
} cli_arm_outcome_t;

// What `arm` reports from the snapshot taken after core 1 drained CMD_ARM.
// `refusals_before` is arm_refusals from the snapshot the gate judged;
// `fault_cause` is the snapshot's (fault_cause_t), recorded in the tick core 1
// faulted, so an IMU read that failed then and recovered since is still
// reported as the IMU.
cli_arm_outcome_t cli_arm_outcome(bool synced, uint32_t refusals_before, uint32_t refusals_now,
                                  uint8_t state, uint8_t fault_cause);

typedef enum {
    CLI_MOUNT_APPLIED = 0,  // core 1 applies the mount that was sent
    CLI_MOUNT_DROPPED,      // core 1 applies another one: it armed before the command drained
    CLI_MOUNT_NO_ANSWER,    // core 1 did not drain the command within the CLI's wait
} cli_mount_outcome_t;

// After `mount` or `load` sent CMD_SET_IMU_MOUNT: `applied` is the snapshot's
// imu_mount once core 1 drained it. On APPLIED or DROPPED the CLI's mirror
// takes `applied`, so it never holds a mount core 1 is not applying.
cli_mount_outcome_t cli_mount_outcome(bool synced, uint32_t applied, uint32_t requested);

#endif  // BALANCEBOT_CLI_GATE_H
