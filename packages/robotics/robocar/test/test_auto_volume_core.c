/**
 * @file test_auto_volume_core.c
 * @brief Host tests for the volume that follows the room's noise (issue #966).
 *
 * Pins what an ear would only catch after minutes in the wrong room: the volume
 * stays between the owner's setting and the ceiling, the console wins, and
 * neither talk, a dropout nor a dead microphone moves it.
 */
#include <stdio.h>

#include "auto_volume_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                            \
        }                                                            \
    } while (0)

#define BASE 30
#define MAX 60
#define QUIET_DB 25
#define FRAME_MS 64u

static auto_volume_t s;
static uint32_t s_now;
static unsigned s_changes;

#define TEST(name)                            \
    static void name(void);                   \
    static void run_##name(void)              \
    {                                         \
        printf("- %s\n", #name);              \
        auto_volume_core_init(&s, BASE, MAX); \
        s_now = 5000u;                        \
        s_changes = 0u;                       \
        name();                               \
    }                                         \
    static void name(void)

/** Hear a steady floor for @p seconds, counting volume changes. */
static void hear(int16_t floor_db, unsigned seconds)
{
    for (uint32_t t = 0; t < seconds * 1000u; t += FRAME_MS) {
        const uint8_t before = auto_volume_core_pct(&s);
        s_now += FRAME_MS;
        auto_volume_core_note(&s, floor_db, s_now);
        s_changes += auto_volume_core_pct(&s) != before;
    }
}

TEST(test_a_quiet_room_plays_at_the_owners_volume)
{
    ASSERT(auto_volume_core_pct(&s) == BASE);
    hear(QUIET_DB, 600);
    ASSERT(auto_volume_core_pct(&s) == BASE);
    ASSERT(s_changes == 0u);
}

TEST(test_steady_noise_raises_the_volume_and_quiet_brings_it_back)
{
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 14, 60);
    /* (14 - 6) * 0.5 = 4 dB over 30 % is 47.5 %; the 2 dB steps may stop short. */
    ASSERT(auto_volume_core_pct(&s) >= 38 && auto_volume_core_pct(&s) <= 48);
    ASSERT(auto_volume_core_noise_db(&s) == 14u);
    hear(QUIET_DB, 60);
    ASSERT(auto_volume_core_pct(&s) == BASE);
}

TEST(test_the_ceiling_holds_in_any_noise)
{
    hear(QUIET_DB, 90);
    hear(90, 600);
    ASSERT(auto_volume_core_pct(&s) == MAX);
    auto_volume_core_set_max(&s, 45);
    ASSERT(auto_volume_core_pct(&s) == 45);
}

TEST(test_a_small_rise_changes_nothing)
{
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 6, 300);
    ASSERT(auto_volume_core_pct(&s) == BASE);
}

TEST(test_the_volume_moves_slowly_and_in_few_steps)
{
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 30, 5);
    ASSERT(auto_volume_core_pct(&s) == BASE);
    hear(QUIET_DB + 30, 120);
    ASSERT(auto_volume_core_pct(&s) == MAX);
    ASSERT(s_changes >= 2u && s_changes <= 4u);
}

TEST(test_a_floor_wavering_at_a_step_does_not_pump)
{
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 16, 120);
    s_changes = 0u;
    for (int i = 0; i < 100; i++) {
        hear(QUIET_DB + 15, 3);
        hear(QUIET_DB + 17, 3);
    }
    ASSERT(s_changes <= 1u);
}

TEST(test_a_room_noisy_from_boot_waits_for_quiet)
{
    hear(60, 600);
    ASSERT(auto_volume_core_pct(&s) == BASE);
    hear(QUIET_DB, 120);
    ASSERT(auto_volume_core_pct(&s) == BASE);
    hear(60, 120);
    ASSERT(auto_volume_core_pct(&s) > BASE);
}

TEST(test_an_odd_start_is_not_the_quiet_reference)
{
    /* ambient_audio's floor climbing 1 dB/s from a near-silent first frame. */
    for (int16_t db = 1; db <= 40; db++) {
        hear(db, 1);
    }
    hear(40, 300);
    ASSERT(auto_volume_core_pct(&s) == BASE);
}

TEST(test_a_dropout_or_dead_microphone_is_not_a_quiet_room)
{
    hear(40, 90);
    hear(5, 3);
    hear(40, 120);
    ASSERT(auto_volume_core_noise_db(&s) <= 2u);
    hear(0, 600);
    hear(40, 120);
    ASSERT(auto_volume_core_pct(&s) == BASE);
}

TEST(test_the_console_volume_wins_until_released)
{
    hear(QUIET_DB, 90);
    auto_volume_core_hold(&s, 10);
    hear(QUIET_DB + 40, 300);
    ASSERT(auto_volume_core_pct(&s) == 10);
    auto_volume_core_hold(&s, 100); /* over the ceiling on purpose */
    ASSERT(auto_volume_core_pct(&s) == 100);
    auto_volume_core_release(&s);
    ASSERT(auto_volume_core_pct(&s) == MAX); /* the room was followed meanwhile */
}

TEST(test_a_new_owner_volume_ends_a_hold_and_a_new_ceiling_does_not)
{
    auto_volume_core_hold(&s, 10);
    auto_volume_core_set_max(&s, 80);
    ASSERT(auto_volume_core_pct(&s) == 10);
    auto_volume_core_set_base(&s, 20);
    ASSERT(auto_volume_core_pct(&s) == 20);
}

TEST(test_a_ceiling_at_or_below_the_base_turns_the_raise_off)
{
    auto_volume_core_set_base(&s, 70);
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 40, 300);
    ASSERT(auto_volume_core_pct(&s) == 70);
}

TEST(test_a_muted_base_stays_silent)
{
    auto_volume_core_set_base(&s, 0);
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 40, 300);
    ASSERT(auto_volume_core_pct(&s) == 0);
}

TEST(test_percent_never_passes_full_scale)
{
    auto_volume_core_set_base(&s, 255);
    ASSERT(auto_volume_core_pct(&s) == 100);
    auto_volume_core_hold(&s, 200);
    ASSERT(auto_volume_core_pct(&s) == 100);
}

TEST(test_a_gap_is_not_listening_time)
{
    hear(QUIET_DB, 90);
    s_now += 600000u; /* a long Live session held the microphone */
    auto_volume_core_note(&s, QUIET_DB + 40, s_now);
    ASSERT(auto_volume_core_pct(&s) == BASE);
}

TEST(test_the_clock_wrap_is_an_ordinary_frame)
{
    s_now = UINT32_MAX - 95000u;
    hear(QUIET_DB, 90);
    hear(QUIET_DB + 40, 5);
    ASSERT(auto_volume_core_pct(&s) == BASE);
    hear(QUIET_DB + 40, 120);
    ASSERT(auto_volume_core_pct(&s) == MAX);
}

int main(void)
{
    run_test_a_quiet_room_plays_at_the_owners_volume();
    run_test_steady_noise_raises_the_volume_and_quiet_brings_it_back();
    run_test_the_ceiling_holds_in_any_noise();
    run_test_a_small_rise_changes_nothing();
    run_test_the_volume_moves_slowly_and_in_few_steps();
    run_test_a_floor_wavering_at_a_step_does_not_pump();
    run_test_a_room_noisy_from_boot_waits_for_quiet();
    run_test_an_odd_start_is_not_the_quiet_reference();
    run_test_a_dropout_or_dead_microphone_is_not_a_quiet_room();
    run_test_the_console_volume_wins_until_released();
    run_test_a_new_owner_volume_ends_a_hold_and_a_new_ceiling_does_not();
    run_test_a_ceiling_at_or_below_the_base_turns_the_raise_off();
    run_test_a_muted_base_stays_silent();
    run_test_percent_never_passes_full_scale();
    run_test_a_gap_is_not_listening_time();
    run_test_the_clock_wrap_is_an_ordinary_frame();

    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
