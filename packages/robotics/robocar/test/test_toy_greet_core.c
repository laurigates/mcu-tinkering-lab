/**
 * @file test_toy_greet_core.c
 * @brief Host tests for toy_greet_core.c (issue #1380): the mode names, the
 *        cooldown ring, the reply screen, the banter transcript and the
 *        look-only goal.
 */

#include "toy_greet_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "scene_change.h"

static int test_count = 0;

static void test_assert(int cond, const char *file, int line, const char *expr)
{
    if (!cond) {
        printf("FAIL: %s:%d assertion failed: %s\n", file, line, expr);
        fflush(stdout);
        assert(cond);
    }
}

#define ASSERT(cond) test_assert((cond), __FILE__, __LINE__, #cond)
#define RUN(fn)                                          \
    do {                                                 \
        printf("[%d] Running: %s\n", ++test_count, #fn); \
        fflush(stdout);                                  \
        fn();                                            \
    } while (0)

static const uint16_t k_bear_box[4] = {400, 450, 700, 600}; /* centre 550,525 */
static const uint16_t k_far_box[4] = {100, 50, 300, 150};   /* centre 200,100 */
#define MIN_MS (60u * 1000u)

static void mode_names_round_trip(void)
{
    for (int m = 0; m < TOY_MODE_COUNT; m++) {
        toy_mode_t out = TOY_MODE_COUNT;
        ASSERT(toy_mode_from_name(toy_mode_name((toy_mode_t)m), &out));
        ASSERT(out == (toy_mode_t)m);
    }
    ASSERT(strcmp(toy_mode_name(TOY_MODE_GREET), "greet") == 0);
    ASSERT(strcmp(toy_mode_name((toy_mode_t)42), "off") == 0);

    toy_mode_t out = TOY_MODE_BANTER;
    ASSERT(!toy_mode_from_name("GREET", &out));
    ASSERT(!toy_mode_from_name("", &out));
    ASSERT(!toy_mode_from_name(NULL, &out));
    ASSERT(!toy_mode_from_name("greeting", &out));
    ASSERT(out == TOY_MODE_BANTER); /* untouched on failure */
}

static void running_mode_records_its_source(void)
{
    toy_greet_set_mode(TOY_MODE_OFF, TOY_SOURCE_DEFAULT);
    ASSERT(toy_greet_mode() == TOY_MODE_OFF);
    toy_greet_set_mode(TOY_MODE_BANTER, TOY_SOURCE_CONSOLE);
    ASSERT(toy_greet_mode() == TOY_MODE_BANTER);
    ASSERT(toy_greet_source() == TOY_SOURCE_CONSOLE);
    ASSERT(strcmp(toy_source_name(TOY_SOURCE_REMOTE), "remote") == 0);
    ASSERT(strcmp(toy_source_name(TOY_SOURCE_CACHE), "cache") == 0);
    toy_greet_set_mode((toy_mode_t)9, TOY_SOURCE_REMOTE); /* out of range reads as off */
    ASSERT(toy_greet_mode() == TOY_MODE_OFF);
    toy_greet_set_mode(TOY_MODE_OFF, TOY_SOURCE_DEFAULT);
}

static void box_validity(void)
{
    const int ok[4] = {0, 0, 1000, 1000};
    const int flat[4] = {500, 100, 500, 200};
    const int inverted[4] = {100, 600, 300, 400};
    const int over[4] = {0, 0, 1001, 10};
    const int neg[4] = {-1, 0, 10, 10};
    ASSERT(toy_box_valid(ok));
    ASSERT(!toy_box_valid(flat));
    ASSERT(!toy_box_valid(inverted));
    ASSERT(!toy_box_valid(over));
    ASSERT(!toy_box_valid(neg));
    ASSERT(!toy_box_valid(NULL));
}

static void recall_same_name_within_cooldown(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);
    ASSERT(!toy_recall_recent(&r, "red plush bear", k_bear_box, SCENE_POSE_CENTRE, 1000));
    toy_recall_note(&r, "red plush bear", k_bear_box, SCENE_POSE_CENTRE, 1000);

    /* Same name, case and spaces ignored, anywhere in the frame. */
    ASSERT(toy_recall_recent(&r, "Red Plush Bear ", k_far_box, SCENE_POSE_LEFT, 1000 + MIN_MS));
    /* Expired after the cooldown. */
    ASSERT(!toy_recall_recent(&r, "red plush bear", k_bear_box, SCENE_POSE_CENTRE,
                              1000 + 10 * MIN_MS));
    /* A different toy elsewhere is not the bear. */
    ASSERT(!toy_recall_recent(&r, "blue toy car", k_far_box, SCENE_POSE_CENTRE, 2000));
}

static void recall_same_place_same_pose(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);
    toy_recall_note(&r, "red plush bear", k_bear_box, SCENE_POSE_CENTRE, 0);

    /* The model calls it something else, but it sits where the bear was. */
    const uint16_t nudged[4] = {420, 470, 720, 640};
    ASSERT(toy_recall_recent(&r, "brown teddy", nudged, SCENE_POSE_CENTRE, 5000));
    /* Same place in a frame taken at another pose is another place. */
    ASSERT(!toy_recall_recent(&r, "brown teddy", nudged, SCENE_POSE_LEFT, 5000));
    /* An unknown pose never matches by place. */
    ASSERT(!toy_recall_recent(&r, "brown teddy", nudged, SCENE_POSE_NONE, 5000));
    /* Far enough away is another toy. */
    ASSERT(!toy_recall_recent(&r, "brown teddy", k_far_box, SCENE_POSE_CENTRE, 5000));
}

static void recall_wraps_millis(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);
    const uint32_t before_wrap = 0xFFFFFFFFu - 1000u;
    toy_recall_note(&r, "doll", k_bear_box, SCENE_POSE_CENTRE, before_wrap);
    ASSERT(toy_recall_recent(&r, "doll", NULL, SCENE_POSE_NONE, 5000u)); /* 6 s later */
    ASSERT(!toy_recall_recent(&r, "doll", NULL, SCENE_POSE_NONE, before_wrap + 10 * MIN_MS));
}

static void recall_overwrites_oldest(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);
    char name[16];
    for (int i = 0; i < TOY_RECALL_N + 1; i++) {
        snprintf(name, sizeof(name), "toy %d", i);
        toy_recall_note(&r, name, NULL, SCENE_POSE_NONE, (uint32_t)(1000 + i));
    }
    ASSERT(!toy_recall_recent(&r, "toy 0", NULL, SCENE_POSE_NONE, 2000));
    ASSERT(toy_recall_recent(&r, "toy 1", NULL, SCENE_POSE_NONE, 2000));
    snprintf(name, sizeof(name), "toy %d", TOY_RECALL_N);
    ASSERT(toy_recall_recent(&r, name, NULL, SCENE_POSE_NONE, 2000));
}

static void recall_list_newest_first_whole_names(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);
    char out[TOY_RECENT_LIST_MAX];
    ASSERT(toy_recall_list(&r, 0, out, sizeof(out)) == 0);
    ASSERT(out[0] == '\0');

    toy_recall_note(&r, "red plush bear", NULL, SCENE_POSE_NONE, 1000);
    toy_recall_note(&r, "blue toy car", NULL, SCENE_POSE_NONE, 2000);
    ASSERT(toy_recall_list(&r, 3000, out, sizeof(out)) > 0);
    ASSERT(strcmp(out, "blue toy car; red plush bear") == 0);

    /* Expired ones leave the list. */
    ASSERT(toy_recall_list(&r, 1500 + 10 * MIN_MS, out, sizeof(out)) > 0);
    ASSERT(strcmp(out, "blue toy car") == 0);

    /* Too small for the second name: the first only, never half a name. */
    char small[16];
    toy_recall_list(&r, 3000, small, sizeof(small));
    ASSERT(strcmp(small, "blue toy car") == 0);
}

static toy_call_t bear_call(toy_mode_t offered)
{
    toy_call_t c;
    toy_call_clear(&c);
    c.present = true;
    c.has_box = true;
    memcpy(c.box, k_bear_box, sizeof(c.box));
    snprintf(c.toy, sizeof(c.toy), "red plush bear");
    snprintf(c.line, sizeof(c.line), "Hello, little bear, how are you today?");
    snprintf(c.toy_reply, sizeof(c.toy_reply), "Very well, thank you!");
    snprintf(c.answer, sizeof(c.answer), "Splendid, enjoy the shelf.");
    c.offered = offered;
    return c;
}

static void screen_verdicts(void)
{
    toy_recall_t r;
    toy_recall_init(&r, 10 * MIN_MS);

    toy_call_t none;
    toy_call_clear(&none);
    ASSERT(toy_greet_screen(&none, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_NONE);
    ASSERT(toy_greet_screen(NULL, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_NONE);

    toy_call_t c = bear_call(TOY_MODE_OFF);
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_NOT_OFFERED);

    c = bear_call(TOY_MODE_GREET);
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_GREET);
    c = bear_call(TOY_MODE_BANTER);
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_BANTER);

    /* Banter offered, but the reply has no toy line: a plain greeting. */
    c.toy_reply[0] = '\0';
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_GREET);

    c = bear_call(TOY_MODE_GREET);
    c.has_box = false;
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_INVALID);
    c = bear_call(TOY_MODE_GREET);
    c.line[0] = '\0';
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_INVALID);
    c = bear_call(TOY_MODE_GREET);
    c.toy[0] = '\0';
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 0) == TOY_VERDICT_INVALID);

    c = bear_call(TOY_MODE_GREET);
    toy_recall_note(&r, c.toy, c.box, SCENE_POSE_CENTRE, 0);
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, MIN_MS) == TOY_VERDICT_RECENT);
    ASSERT(toy_greet_screen(&c, &r, SCENE_POSE_CENTRE, 10 * MIN_MS) == TOY_VERDICT_GREET);

    ASSERT(strcmp(toy_verdict_name(TOY_VERDICT_RECENT), "recent") == 0);
    ASSERT(strcmp(toy_verdict_name(TOY_VERDICT_NOT_OFFERED), "not_offered") == 0);
}

static void dialogue_three_labelled_lines(void)
{
    const toy_call_t c = bear_call(TOY_MODE_BANTER);
    char out[320];
    const size_t n = toy_greet_dialogue("Teuvo", &c, out, sizeof(out));
    ASSERT(n == strlen(out));
    ASSERT(strcmp(out, "Teuvo: Hello, little bear, how are you today?\n"
                       "Toy: Very well, thank you!\n"
                       "Teuvo: Splendid, enjoy the shelf.") == 0);
}

static void dialogue_refuses_what_does_not_fit(void)
{
    const toy_call_t c = bear_call(TOY_MODE_BANTER);
    char out[40];
    ASSERT(toy_greet_dialogue("Teuvo", &c, out, sizeof(out)) == 0);
    ASSERT(out[0] == '\0');

    toy_call_t missing = bear_call(TOY_MODE_BANTER);
    missing.answer[0] = '\0';
    char big[320];
    ASSERT(toy_greet_dialogue("Teuvo", &missing, big, sizeof(big)) == 0);
    ASSERT(toy_greet_dialogue(NULL, &c, big, sizeof(big)) == 0);
    ASSERT(toy_greet_dialogue("", &c, big, sizeof(big)) == 0);
}

static void toy_voice_is_never_the_robots(void)
{
    const char *v = toy_greet_toy_voice("Schedar");
    ASSERT(v != NULL && v[0] != '\0');
    ASSERT(strcmp(v, "Schedar") != 0);
    const char *again = toy_greet_toy_voice(v);
    ASSERT(strcmp(again, v) != 0);
    ASSERT(toy_greet_toy_voice(NULL) != NULL);
}

static void toy_voice_follows_the_preference(void)
{
    /* The toy-voice flag: a known prebuilt voice is taken, anything else is
     * refused and the preference stays. */
    ASSERT(toy_greet_set_toy_voice("Fenrir"));
    ASSERT(strcmp(toy_greet_toy_voice("Schedar"), "Fenrir") == 0);
    ASSERT(strcmp(toy_greet_toy_voice(NULL), "Fenrir") == 0);
    ASSERT(!toy_greet_set_toy_voice("fi-FI-Chirp3-HD-Aoede"));
    ASSERT(!toy_greet_set_toy_voice("fenrir"));
    ASSERT(!toy_greet_set_toy_voice(""));
    ASSERT(!toy_greet_set_toy_voice(NULL));
    ASSERT(strcmp(toy_greet_toy_voice("Schedar"), "Fenrir") == 0);
    /* Still never the robot's own. */
    ASSERT(strcmp(toy_greet_toy_voice("Fenrir"), "Fenrir") != 0);
    ASSERT(toy_greet_set_toy_voice("Leda"));
    ASSERT(strcmp(toy_greet_toy_voice("Leda"), "Leda") != 0);
    ASSERT(toy_greet_voice_known("Sulafat"));
    ASSERT(!toy_greet_voice_known("Sulafa"));
    ASSERT(toy_greet_set_toy_voice(TOY_VOICE_DEFAULT));
}

static void look_goal_aims_without_driving(void)
{
    const toy_call_t c = bear_call(TOY_MODE_GREET);
    goal_t g;
    memset(&g, 0, sizeof(g));
    g.kind = GOAL_KIND_DRIVE;
    g.params.drive.distance_cm = 50;
    g.params.drive.speed_pct = 60;
    g.head_pan_deg = 12;
    toy_greet_look_goal(&c, &g);
    ASSERT(g.kind == GOAL_KIND_TRACK);
    ASSERT(g.params.track.ymin == 400 && g.params.track.xmin == 450);
    ASSERT(g.params.track.ymax == 700 && g.params.track.xmax == 600);
    ASSERT(g.params.track.max_speed_pct == 0);
    ASSERT(!goal_moves_wheels(&g, true));
    ASSERT(g.head_pan_deg == 12); /* the capture pose is the caller's */
}

int main(void)
{
    RUN(mode_names_round_trip);
    RUN(running_mode_records_its_source);
    RUN(box_validity);
    RUN(recall_same_name_within_cooldown);
    RUN(recall_same_place_same_pose);
    RUN(recall_wraps_millis);
    RUN(recall_overwrites_oldest);
    RUN(recall_list_newest_first_whole_names);
    RUN(screen_verdicts);
    RUN(dialogue_three_labelled_lines);
    RUN(dialogue_refuses_what_does_not_fit);
    RUN(toy_voice_is_never_the_robots);
    RUN(toy_voice_follows_the_preference);
    RUN(look_goal_aims_without_driving);
    printf("\nAll %d toy_greet_core tests passed.\n", test_count);
    return 0;
}
