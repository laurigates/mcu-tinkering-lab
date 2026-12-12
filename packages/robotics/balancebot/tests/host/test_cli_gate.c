// Host unit tests for cli_gate.c (no Pico SDK): what the CLI's `arm`, `mount`
// and `load` decide from the snapshot before sending anything to core 1, and
// what they report once core 1 has drained the command.
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "cli_gate.h"
#include "ipc.h"

// assert() aborts without flushing a redirected stdout, so print and flush
// the failing case's name first (.claude/rules/testing.md).
static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        fflush(stdout);
    }
    assert(cond);
}

static const imu_gravity_check_t UPRIGHT = {.still = true, .upside_down = false, .up_g = 1.0f};
static const imu_gravity_check_t UPSIDE_DOWN = {.still = true, .upside_down = true, .up_g = -1.0f};

// 'mount down' + 'save' + 'arm' pasted: the save's sector erase stalls core 1
// past the CLI's wait, so the snapshot predates the mount. Nothing in it is
// judged, not even a gravity check that would refuse.
static void test_arm_stale_snapshot_not_judged(void)
{
    check(cli_gate_arm(false, BAL_STATE_IDLE, true, &UPRIGHT) == CLI_GATE_BUSY,
          "stale, upright: busy, not sent");
    check(cli_gate_arm(false, BAL_STATE_IDLE, true, &UPSIDE_DOWN) == CLI_GATE_BUSY,
          "stale, upside down: busy");
    check(cli_gate_arm(false, BAL_STATE_FAULT, true, &UPRIGHT) == CLI_GATE_BUSY,
          "stale, fault: busy");
    check(cli_gate_arm(false, BAL_STATE_FAULT, false, &UPRIGHT) == CLI_GATE_BUSY,
          "stale, fault, no IMU: busy");
}

// Core 1 arms only from IDLE; in FAULT or RUN it ignores CMD_ARM.
static void test_arm_needs_idle(void)
{
    check(cli_gate_arm(true, BAL_STATE_FAULT, true, &UPRIGHT) == CLI_GATE_NOT_IDLE,
          "fault: refused");
    check(cli_gate_arm(true, BAL_STATE_RUN, true, &UPRIGHT) == CLI_GATE_NOT_IDLE, "run: refused");
    // The state is reported before the gravity check: in FAULT the robot may
    // be lying down, and 'check mount' would send the user the wrong way.
    check(cli_gate_arm(true, BAL_STATE_FAULT, true, &UPSIDE_DOWN) == CLI_GATE_NOT_IDLE,
          "fault, upside down: state named first");
}

// Core 1 also enters FAULT when the IMU read fails, and clears FAULT by a hold
// only while the IMU reads. With the IMU silent, the refusal must not offer the
// hold: only 'disarm' clears it.
static void test_arm_fault_without_imu(void)
{
    check(cli_gate_arm(true, BAL_STATE_FAULT, false, &UPRIGHT) == CLI_GATE_FAULT_NO_IMU,
          "fault, IMU silent: only disarm clears it");
    check(cli_gate_arm(true, BAL_STATE_RUN, false, &UPRIGHT) == CLI_GATE_NOT_IDLE,
          "run, IMU silent: already armed");
}

// Core 1 arms from IDLE with the IMU silent and faults in the same tick. The
// CLI refuses it up front instead of reporting it afterwards (#1128 item 4).
static void test_arm_idle_without_imu(void)
{
    check(cli_gate_arm(true, BAL_STATE_IDLE, false, &UPRIGHT) == CLI_GATE_NO_IMU,
          "idle, IMU silent: refused, not sent");
    check(cli_gate_arm(false, BAL_STATE_IDLE, false, &UPRIGHT) == CLI_GATE_BUSY,
          "stale, idle, IMU silent: busy");
}

static void test_arm_idle(void)
{
    check(cli_gate_arm(true, BAL_STATE_IDLE, true, &UPRIGHT) == CLI_GATE_SEND,
          "idle, upright: sent");
    check(cli_gate_arm(true, BAL_STATE_IDLE, true, &UPSIDE_DOWN) == CLI_GATE_UPSIDE_DOWN,
          "idle, upside down: refused");
    const imu_gravity_check_t moving = {.still = false, .upside_down = true, .up_g = -1.0f};
    check(cli_gate_arm(true, BAL_STATE_IDLE, true, &moving) == CLI_GATE_SEND,
          "idle, moving: not refused by the gravity check");
}

// Core 1 ignores CMD_SET_IMU_MOUNT in RUN. `mount` judges a snapshot taken
// after the commands before it drained: a pasted 'disarm' + 'mount down' is
// judged on the IDLE that disarm leaves, not a stale RUN.
static void test_mount(void)
{
    check(cli_gate_mount(true, BAL_STATE_RUN) == CLI_GATE_ARMED, "run: refused");
    check(cli_gate_mount(true, BAL_STATE_IDLE) == CLI_GATE_SEND, "idle: sent");
    check(cli_gate_mount(true, BAL_STATE_FAULT) == CLI_GATE_SEND, "fault: sent (mount accepted)");
    check(cli_gate_mount(false, BAL_STATE_IDLE) == CLI_GATE_BUSY, "stale idle: busy");
    check(cli_gate_mount(false, BAL_STATE_RUN) == CLI_GATE_BUSY,
          "stale run: busy, not judged on the stale RUN");
}

// Core 1 ignores CMD_SET_IMU_MOUNT in RUN, so a load there would apply
// everything but the mount.
static void test_load(void)
{
    check(cli_gate_load(true, BAL_STATE_RUN) == CLI_GATE_ARMED, "run: refused");
    check(cli_gate_load(true, BAL_STATE_IDLE) == CLI_GATE_SEND, "idle: sent");
    check(cli_gate_load(true, BAL_STATE_FAULT) == CLI_GATE_SEND, "fault: sent (mount accepted)");
    check(cli_gate_load(false, BAL_STATE_IDLE) == CLI_GATE_BUSY, "stale: busy");
}

// After CMD_ARM drained. Core 1 arms in the command drain and runs the RUN
// branch in the same tick, so a robot lying past the tilt cutoff, an IMU that
// does not read, or a latched pack cutoff shows FAULT in the first snapshot
// after the arm. The cause comes from the snapshot's fault_cause, recorded in
// the tick core 1 faulted, not from a later tick's imu_ok (#1128 item 3).
static void test_arm_outcome(void)
{
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_RUN, FAULT_CAUSE_NONE) == CLI_ARM_OK, "run: OK");
    check(cli_arm_outcome(false, 3, 3, BAL_STATE_IDLE, FAULT_CAUSE_NONE) == CLI_ARM_NO_ANSWER,
          "not drained: no answer, nothing judged");
    check(cli_arm_outcome(false, 3, 4, BAL_STATE_IDLE, FAULT_CAUSE_NONE) == CLI_ARM_NO_ANSWER,
          "not drained, refusal moved: still no answer");
    check(cli_arm_outcome(true, 3, 4, BAL_STATE_IDLE, FAULT_CAUSE_NONE) == CLI_ARM_REFUSED,
          "refusals moved: core 1 refused");
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_FAULT, FAULT_CAUSE_TILT) == CLI_ARM_FAULTED_TILT,
          "armed past the tilt cutoff: faulted, not OK");
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_FAULT, FAULT_CAUSE_IMU) == CLI_ARM_FAULTED_NO_IMU,
          "armed with the IMU silent: faulted on the IMU");
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_FAULT, FAULT_CAUSE_PACK_LOW) ==
              CLI_ARM_FAULTED_PACK_LOW,
          "armed with the pack cutoff latched: faulted on the pack");
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_FAULT, FAULT_CAUSE_NONE) == CLI_ARM_FAULTED,
          "fault with no recorded cause: faulted, cause not guessed");
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_IDLE, FAULT_CAUSE_NONE) == CLI_ARM_NOT_ARMED,
          "still idle, no refusal: not armed, not OK");
    // The refusal counter wraps; a change is a change.
    check(cli_arm_outcome(true, 0xFFFFFFFFu, 0u, BAL_STATE_IDLE, FAULT_CAUSE_NONE) ==
              CLI_ARM_REFUSED,
          "refusal counter wrapped: refused");
}

// The misreport #1128 item 3 describes: the IMU read failed in the arm tick
// and recovered by the snapshot. imu_ok is true again, but the fault was the
// IMU, not the tilt cutoff.
static void test_arm_outcome_recovered_imu(void)
{
    check(cli_arm_outcome(true, 3, 3, BAL_STATE_FAULT, FAULT_CAUSE_IMU) == CLI_ARM_FAULTED_NO_IMU,
          "IMU failed in the arm tick, reads again now: still the IMU");
}

// After CMD_SET_IMU_MOUNT drained (`mount`, or the mount in `load`'s burst).
// If the hold-upright gesture armed core 1 first, core 1 dropped the mount and
// the CLI's mirror must take the mount core 1 applies.
static void test_mount_outcome(void)
{
    check(cli_mount_outcome(true, IMU_MOUNT_DOWN, IMU_MOUNT_DOWN) == CLI_MOUNT_APPLIED, "applied");
    check(cli_mount_outcome(true, IMU_MOUNT_UP, IMU_MOUNT_DOWN) == CLI_MOUNT_DROPPED,
          "core 1 kept another mount: dropped");
    check(cli_mount_outcome(false, IMU_MOUNT_UP, IMU_MOUNT_DOWN) == CLI_MOUNT_NO_ANSWER,
          "not drained: no answer");
    check(cli_mount_outcome(false, IMU_MOUNT_DOWN, IMU_MOUNT_DOWN) == CLI_MOUNT_NO_ANSWER,
          "not drained, same mount: still no answer");
}

static void test_save(void)
{
    check(cli_gate_save(true, BAL_STATE_RUN) == CLI_GATE_ARMED, "save in run: refused");
    check(cli_gate_save(true, BAL_STATE_IDLE) == CLI_GATE_SEND, "save idle: sent");
    check(cli_gate_save(true, BAL_STATE_FAULT) == CLI_GATE_SEND, "save fault: sent");
    check(cli_gate_save(false, BAL_STATE_IDLE) == CLI_GATE_BUSY, "save stale: busy");
    check(cli_save_outcome(3, 4, true) == CLI_SAVE_OK, "count moved, ok");
    check(cli_save_outcome(3, 4, false) == CLI_SAVE_FAILED, "count moved, failed");
    check(cli_save_outcome(3, 3, true) == CLI_SAVE_NOT_RUN,
          "count unchanged: not run, whatever save_ok says from an earlier save");
}

// `rate` and `cal`: core 1 applies CMD_OPEN_LOOP_RATE and CMD_CALIBRATE only
// in IDLE, so RUN and FAULT are refused rather than reported as done (#1128).
static void test_bench(void)
{
    check(cli_gate_bench(true, BAL_STATE_IDLE) == CLI_GATE_SEND, "bench idle: sent");
    check(cli_gate_bench(true, BAL_STATE_RUN) == CLI_GATE_NOT_IDLE, "bench in run: refused");
    check(cli_gate_bench(true, BAL_STATE_FAULT) == CLI_GATE_NOT_IDLE, "bench in fault: refused");
    check(cli_gate_bench(false, BAL_STATE_IDLE) == CLI_GATE_BUSY, "bench stale: busy");
}

// `ctrl lqr`: core 1 refuses LQR without a valid K or with a non-positive
// steps-per-metre scale (ctrl_switch_request()), so the CLI refuses both up
// front (#1128 item 4). PID is always taken.
static void test_ctrl(void)
{
    check(cli_gate_ctrl(CTRL_PID, false, 0.0f) == CLI_GATE_SEND, "pid: always sent");
    check(cli_gate_ctrl(CTRL_LQR, true, 2546.5f) == CLI_GATE_SEND, "lqr with K and scale: sent");
    check(cli_gate_ctrl(CTRL_LQR, false, 2546.5f) == CLI_GATE_NO_K, "lqr without K: refused");
    check(cli_gate_ctrl(CTRL_LQR, true, 0.0f) == CLI_GATE_NO_SCALE, "lqr, zero scale: refused");
    check(cli_gate_ctrl(CTRL_LQR, true, -1.0f) == CLI_GATE_NO_SCALE,
          "lqr, negative scale: refused");
    check(cli_gate_ctrl(CTRL_LQR, true, NAN) == CLI_GATE_NO_SCALE, "lqr, NaN scale: refused");
    check(cli_gate_ctrl(CTRL_LQR, true, INFINITY) == CLI_GATE_NO_SCALE,
          "lqr, infinite scale: refused");
    check(cli_gate_ctrl(CTRL_LQR, false, 0.0f) == CLI_GATE_NO_K, "lqr, neither: K named first");
}

// After CMD_SET_CONTROLLER drained: `ctrl` confirms from the snapshot's
// ctrl_mode instead of printing OK on the send (#1128 item 4).
static void test_ctrl_outcome(void)
{
    check(cli_ctrl_outcome(true, CTRL_LQR, CTRL_LQR) == CLI_CTRL_APPLIED, "applied");
    check(cli_ctrl_outcome(true, CTRL_PID, CTRL_LQR) == CLI_CTRL_REFUSED,
          "core 1 kept PID: refused");
    check(cli_ctrl_outcome(false, CTRL_PID, CTRL_LQR) == CLI_CTRL_NO_ANSWER,
          "not drained: no answer");
    check(cli_ctrl_outcome(false, CTRL_LQR, CTRL_LQR) == CLI_CTRL_NO_ANSWER,
          "not drained, same mode: still no answer");
}

int main(void)
{
    test_save();
    test_bench();
    test_arm_stale_snapshot_not_judged();
    test_arm_needs_idle();
    test_arm_fault_without_imu();
    test_arm_idle();
    test_arm_idle_without_imu();
    test_mount();
    test_load();
    test_arm_outcome();
    test_arm_outcome_recovered_imu();
    test_ctrl();
    test_ctrl_outcome();
    test_mount_outcome();
    printf("test_cli_gate: all tests passed\n");
    return 0;
}
