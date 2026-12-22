/**
 * @file core_load.h
 * @brief Bench diagnostic: which tasks have core 1, and what IDLE1 is left with.
 *
 * Needs CONFIG_ROBOCAR_CORE_LOAD_LOG, for finding what starves IDLE1
 * past the task watchdog (issue #1346). The watchdog's own backtrace names the
 * task that happened to be running, not the ones that used the time.
 */

#ifndef CORE_LOAD_H
#define CORE_LOAD_H

/** Log core 1's load since the previous call; empty in a normal build. One caller. */
void core_load_log(void);

#endif /* CORE_LOAD_H */
