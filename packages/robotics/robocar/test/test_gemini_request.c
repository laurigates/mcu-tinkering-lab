/**
 * @file test_gemini_request.c
 * @brief The request bodies gemini_request.c builds (ADR-030 section 2).
 *
 * The bodies the planner, narrate and the pre-OTA announcement send, built
 * from the same inputs gemini_backend.c passes: which tools a request offers,
 * which clauses its prompt carries, that the closing "function calls only"
 * constraint survives a persona that would fill the buffer, and that the same
 * seed builds the same bytes (what a twin cassette is keyed by).
 */

#include "gemini_request.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "dialogue_style.h"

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

static void test_run(const char *name, void (*fn)(void))
{
    test_count++;
    printf("[%d] Running: %s...\n", test_count, name);
    fflush(stdout);
    fn();
    printf("     PASS\n");
}

static const char *const k_openers[] = {"Start with a question."};
static const char *const k_shapes[] = {"Keep it under ten words."};

static const voice_persona_t k_persona = {
    .name = "Teuvo",
    .text_brief = "Speak plain English.",
    .tag_brief = "You may use [sighs].",
    .openers = {k_openers, 1},
    .shapes = {k_shapes, 1},
    .avoid_lead = "Do not begin with:",
};

static gemini_plan_request_t base_request(void)
{
    return (gemini_plan_request_t){
        .b64_image = "QUJD",
        .persona = &k_persona,
        .note_offer = NOTE_TRIGGER_NONE,
        .view = SPEECH_SENSE_UNKNOWN,
        .sound = SPEECH_SENSE_UNKNOWN,
        .period_s = 15,
    };
}

/** The prompt text of a plan body; the parsed root is returned for freeing. */
static const char *plan_text(cJSON *root)
{
    const cJSON *parts = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "contents"), 0), "parts");
    ASSERT(cJSON_GetArraySize(parts) == 2);
    const cJSON *text = cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(parts, 1), "text");
    ASSERT(cJSON_IsString(text));
    return text->valuestring;
}

static bool declares(cJSON *root, const char *name)
{
    const cJSON *decls = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "tools"), 0),
        "functionDeclarations");
    const cJSON *fn = NULL;
    cJSON_ArrayForEach(fn, decls)
    {
        const cJSON *n = cJSON_GetObjectItemCaseSensitive(fn, "name");
        if (cJSON_IsString(n) && strcmp(n->valuestring, name) == 0) {
            return true;
        }
    }
    return false;
}

static cJSON *build(const gemini_plan_request_t *req)
{
    char *body = gemini_request_plan_json(req);
    ASSERT(body != NULL);
    cJSON *root = cJSON_Parse(body);
    free(body);
    ASSERT(root != NULL);
    return root;
}

static void test_plan_body_carries_the_frame_and_forces_a_call(void)
{
    const gemini_plan_request_t req = base_request();
    cJSON *root = build(&req);

    const cJSON *img = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(
            cJSON_GetObjectItemCaseSensitive(
                cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "contents"), 0), "parts"),
            0),
        "inlineData");
    ASSERT(strcmp(cJSON_GetObjectItemCaseSensitive(img, "mimeType")->valuestring, "image/jpeg") ==
           0);
    ASSERT(strcmp(cJSON_GetObjectItemCaseSensitive(img, "data")->valuestring, "QUJD") == 0);
    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(root, "toolConfig"),
                                         "functionCallingConfig"),
        "mode");
    ASSERT(strcmp(mode->valuestring, "ANY") == 0);
    const cJSON *budget = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(root, "generationConfig"),
                                         "thinkingConfig"),
        "thinkingBudget");
    ASSERT(cJSON_IsNumber(budget) && budget->valuedouble == 0);
    cJSON_Delete(root);
}

static void test_a_quiet_request_has_no_speech_half(void)
{
    const gemini_plan_request_t req = base_request();
    cJSON *root = build(&req);
    const char *text = plan_text(root);

    ASSERT(declares(root, "drive") && declares(root, "stop"));
    ASSERT(!declares(root, "speak") && !declares(root, "sound") && !declares(root, "note"));
    ASSERT(strstr(text, "You may ALSO call 'speak'") == NULL);
    ASSERT(strstr(text, "Speak plain English.") == NULL);
    ASSERT(strncmp(text, "You are the planning brain of a small wheeled robot.", 52) == 0);
    cJSON_Delete(root);
}

static void test_a_speaking_request_names_its_evidence_and_cadence(void)
{
    gemini_plan_request_t req = base_request();
    req.may_speak = true;
    req.view = SPEECH_SENSE_CHANGED;
    req.period_s = 30;
    dialogue_style_reset_recent();
    dialogue_style_note_spoken("I see a chair.");
    cJSON *root = build(&req);
    const char *text = plan_text(root);

    ASSERT(declares(root, "speak"));
    ASSERT(strstr(text, speech_evidence_clause(SPEECH_SENSE_CHANGED, SPEECH_SENSE_UNKNOWN)) !=
           NULL);
    ASSERT(strstr(text, "consulted about every 30 seconds") != NULL);
    ASSERT(strstr(text, "Speak plain English.") != NULL);
    ASSERT(strstr(text, "You may use [sighs].") != NULL);
    ASSERT(strstr(text, "For this one line only: ") != NULL);
    ASSERT(strstr(text, "\"I see a chair\"") != NULL); /* the ring trims the full stop */
    dialogue_style_reset_recent();
    cJSON_Delete(root);
}

static void test_range_and_note_clauses_follow_their_inputs(void)
{
    gemini_plan_request_t req = base_request();
    cJSON *root = build(&req);
    ASSERT(strstr(plan_text(root), "rangefinder") == NULL);
    cJSON_Delete(root);

    const planner_range_t range = {.front_cm = 42, .rear_cm = 120};
    char clause[PLANNER_RANGE_CLAUSE_MAX];
    ASSERT(planner_range_clause(&range, clause, sizeof(clause)) > 0);
    req.range = &range;
    req.note_offer = NOTE_TRIGGER_REFLEX;
    root = build(&req);
    ASSERT(strstr(plan_text(root), clause) != NULL);
    ASSERT(strstr(plan_text(root), note_trigger_reason(NOTE_TRIGGER_REFLEX)) != NULL);
    ASSERT(declares(root, "note"));
    cJSON_Delete(root);
}

static void test_the_closing_constraint_survives_a_long_persona(void)
{
    static char brief[GEMINI_SYSTEM_PROMPT_MAX * 2];
    memset(brief, 'x', sizeof(brief) - 1);
    brief[sizeof(brief) - 1] = '\0';
    voice_persona_t persona = k_persona;
    persona.text_brief = brief;
    gemini_plan_request_t req = base_request();
    req.persona = &persona;
    req.may_speak = true;
    req.view = SPEECH_SENSE_CHANGED;
    cJSON *root = build(&req);
    const char *text = plan_text(root);

    /* The brief saturates the buffer, and the closing sentence is cut from
     * the end: this pins where the reserve stops working, so a change to it
     * is a decision, not an accident. */
    ASSERT(strlen(text) == GEMINI_SYSTEM_PROMPT_MAX - 1);
    cJSON_Delete(root);

    /* With a brief that leaves room, the recall clause is shortened before
     * the closing sentence is. */
    static char fair[1200];
    memset(fair, 'y', sizeof(fair) - 1);
    fair[sizeof(fair) - 1] = '\0';
    persona.text_brief = fair;
    dialogue_style_reset_recent();
    for (int i = 0; i < 12; i++) {
        char line[96];
        snprintf(line, sizeof(line), "Line number %d about something else entirely here.", i);
        dialogue_style_note_spoken(line);
    }
    root = build(&req);
    text = plan_text(root);
    const char *closing = "Respond ONLY with function calls — no prose, no markdown.";
    ASSERT(strlen(text) >= strlen(closing));
    ASSERT(strcmp(text + strlen(text) - strlen(closing), closing) == 0);
    dialogue_style_reset_recent();
    cJSON_Delete(root);
}

/** The property names of @p tool in @p root's declarations, comma-joined. */
static void tool_params(cJSON *root, const char *tool, char *out, size_t cap)
{
    const cJSON *decls = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "tools"), 0),
        "functionDeclarations");
    out[0] = '\0';
    const cJSON *fn = NULL;
    cJSON_ArrayForEach(fn, decls)
    {
        const cJSON *n = cJSON_GetObjectItemCaseSensitive(fn, "name");
        if (!cJSON_IsString(n) || strcmp(n->valuestring, tool) != 0) {
            continue;
        }
        const cJSON *props = cJSON_GetObjectItemCaseSensitive(
            cJSON_GetObjectItemCaseSensitive(fn, "parameters"), "properties");
        const cJSON *p = NULL;
        cJSON_ArrayForEach(p, props)
        {
            if (out[0] != '\0') {
                strncat(out, ",", cap - strlen(out) - 1);
            }
            strncat(out, p->string, cap - strlen(out) - 1);
        }
    }
}

/* Issue #1380: greet_toy and its clause only when the flag is on AND the
 * request may speak; banter adds the reply parameters; the recently greeted
 * toys are named so the model leaves them alone. */
static void test_toy_greeting_follows_flag_and_speech_gate(void)
{
    gemini_plan_request_t req = base_request();
    req.may_speak = true;
    req.view = SPEECH_SENSE_CHANGED;

    req.toy_mode = TOY_MODE_OFF;
    cJSON *root = build(&req);
    ASSERT(!declares(root, "greet_toy"));
    ASSERT(strstr(plan_text(root), "greet_toy") == NULL);
    ASSERT(strstr(plan_text(root), "toy") == NULL);
    ASSERT(gemini_request_toy_offered(&req) == TOY_MODE_OFF);
    cJSON_Delete(root);

    req.toy_mode = TOY_MODE_GREET;
    req.toy_recent = "blue toy car";
    root = build(&req);
    ASSERT(declares(root, "greet_toy"));
    ASSERT(declares(root, "speak"));
    char params[128];
    tool_params(root, "greet_toy", params, sizeof(params));
    ASSERT(strcmp(params, "toy,box_2d,line") == 0);
    const char *text = plan_text(root);
    ASSERT(strstr(text, "'greet_toy'") != NULL);
    ASSERT(strstr(text, "never a person") != NULL);
    ASSERT(strstr(text, "blue toy car") != NULL);
    ASSERT(strstr(text, "toy_reply") == NULL);
    ASSERT(gemini_request_toy_offered(&req) == TOY_MODE_GREET);
    cJSON_Delete(root);

    req.toy_mode = TOY_MODE_BANTER;
    req.toy_recent = NULL;
    root = build(&req);
    tool_params(root, "greet_toy", params, sizeof(params));
    ASSERT(strcmp(params, "toy,box_2d,line,toy_reply,answer") == 0);
    ASSERT(strstr(plan_text(root), "'toy_reply'") != NULL);
    ASSERT(strstr(plan_text(root), "already greeted") == NULL);
    ASSERT(gemini_request_toy_offered(&req) == TOY_MODE_BANTER);
    cJSON_Delete(root);

    /* No speech this cycle: no greeting either, whatever the flag says. */
    req.may_speak = false;
    root = build(&req);
    ASSERT(!declares(root, "greet_toy"));
    ASSERT(strstr(plan_text(root), "greet_toy") == NULL);
    ASSERT(gemini_request_toy_offered(&req) == TOY_MODE_OFF);
    cJSON_Delete(root);
}

static void test_the_same_seed_builds_the_same_bytes(void)
{
    gemini_plan_request_t req = base_request();
    req.may_speak = true;
    req.sound = SPEECH_SENSE_CHANGED;
    dialogue_style_seed(7);
    char *a = gemini_request_plan_json(&req);
    dialogue_style_seed(7);
    char *b = gemini_request_plan_json(&req);
    ASSERT(a != NULL && b != NULL && strcmp(a, b) == 0);
    free(a);
    free(b);
}

static void test_refuses_a_missing_image_or_persona(void)
{
    gemini_plan_request_t req = base_request();
    req.b64_image = NULL;
    ASSERT(gemini_request_plan_json(&req) == NULL);
    req = base_request();
    req.persona = NULL;
    char *quiet = gemini_request_plan_json(&req); /* no speech half: no persona needed */
    ASSERT(quiet != NULL);
    free(quiet);
    req.may_speak = true;
    ASSERT(gemini_request_plan_json(&req) == NULL);
    ASSERT(gemini_request_plan_json(NULL) == NULL);
}

static void test_narrate_and_announce_bodies(void)
{
    char *body = gemini_request_narrate_json(&k_persona, "camera=ok", false);
    ASSERT(body != NULL);
    cJSON *root = cJSON_Parse(body);
    free(body);
    const cJSON *gen = cJSON_GetObjectItemCaseSensitive(root, "generationConfig");
    ASSERT(cJSON_GetObjectItemCaseSensitive(gen, "maxOutputTokens")->valuedouble == 2048);
    ASSERT(cJSON_GetObjectItemCaseSensitive(gen, "temperature")->valuedouble == 0.9);
    ASSERT(strcmp(cJSON_GetObjectItemCaseSensitive(
                      cJSON_GetObjectItemCaseSensitive(gen, "thinkingConfig"), "thinkingLevel")
                      ->valuestring,
                  "low") == 0);
    const cJSON *text = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(
            cJSON_GetObjectItemCaseSensitive(
                cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "contents"), 0), "parts"),
            0),
        "text");
    ASSERT(strstr(text->valuestring, "named Teuvo") != NULL);
    ASSERT(strstr(text->valuestring, "camera=ok") != NULL);
    ASSERT(strstr(text->valuestring, "introducing yourself") != NULL);
    cJSON_Delete(root);
    ASSERT(gemini_request_narrate_json(NULL, "x", false) == NULL);

    body = gemini_request_announce_json(NULL, "- faster turns");
    ASSERT(body != NULL);
    ASSERT(strstr(body, "named Robocar") != NULL);
    ASSERT(strstr(body, "- faster turns") != NULL);
    free(body);
}

static void test_describe_body_carries_the_frame_and_the_question(void)
{
    char *body = gemini_request_describe_json("QUJD", "what is on the \"table\"");
    ASSERT(body != NULL);
    cJSON *root = cJSON_Parse(body);
    free(body);
    ASSERT(root != NULL);
    const cJSON *parts = cJSON_GetObjectItemCaseSensitive(
        cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "contents"), 0), "parts");
    ASSERT(cJSON_GetArraySize(parts) == 2);
    const cJSON *inline_data =
        cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(parts, 0), "inlineData");
    ASSERT(strcmp(cJSON_GetObjectItemCaseSensitive(inline_data, "mimeType")->valuestring,
                  "image/jpeg") == 0);
    ASSERT(strcmp(cJSON_GetObjectItemCaseSensitive(inline_data, "data")->valuestring, "QUJD") == 0);
    const char *text =
        cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(parts, 1), "text")->valuestring;
    ASSERT(strstr(text, "what is on the \"table\"") != NULL);
    ASSERT(strstr(text, "plain text") != NULL);
    /* Prose, not a tool call: no tools, and thinking held at the planner's. */
    ASSERT(cJSON_GetObjectItemCaseSensitive(root, "tools") == NULL);
    const cJSON *gen = cJSON_GetObjectItemCaseSensitive(root, "generationConfig");
    ASSERT(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(gen, "thinkingConfig"),
                                            "thinkingBudget")
               ->valueint == GEMINI_THINKING_BUDGET);
    ASSERT(cJSON_GetObjectItemCaseSensitive(gen, "maxOutputTokens")->valueint ==
           GEMINI_DESCRIBE_MAX_OUTPUT_TOKENS);
    cJSON_Delete(root);

    /* No question still asks for a general look. */
    body = gemini_request_describe_json("QUJD", "");
    ASSERT(body != NULL && strstr(body, "what you can see") != NULL);
    free(body);
    ASSERT(gemini_request_describe_json(NULL, "x") == NULL);
}

static void test_the_shipped_personas_build_on_the_host(void)
{
    /* voice_persona_table.c links with no NVS or RTOS shim, so the twin can
     * build its bodies from the personas the robot ships. Each one must fit
     * the prompt whole on a speaking request. */
    for (size_t i = 0; i < VOICE_PERSONA_COUNT; ++i) {
        const voice_persona_t *p = voice_persona_at(i);
        ASSERT(p != NULL && p->slug != NULL && p->text_brief != NULL);
        gemini_plan_request_t req = base_request();
        req.persona = p;
        req.may_speak = true;
        req.view = SPEECH_SENSE_CHANGED;
        cJSON *root = build(&req);
        const char *text = plan_text(root);
        ASSERT(strstr(text, p->text_brief) != NULL);
        ASSERT(strstr(text, "Respond ONLY with function calls") != NULL);
        cJSON_Delete(root);
    }
    ASSERT(voice_persona_at(VOICE_PERSONA_COUNT) == NULL);
}

static void test_the_conversation_clause_and_follow_up_evidence(void)
{
    /* ADR-043 step 2. The clause rides every request that has lines, speaking
     * or not; the follow-up evidence only a speaking one with lines. */
    gemini_plan_request_t req = base_request();
    req.context_lines = "10 s ago, a person said: \"what is that\"; ";
    cJSON *root = build(&req);
    const char *text = plan_text(root);
    ASSERT(strstr(text, "Said near you in the last few minutes") != NULL);
    ASSERT(strstr(text, "a person said: \"what is that\"") != NULL);
    ASSERT(strstr(text, speech_evidence_follow_up()) == NULL);
    cJSON_Delete(root);

    req.may_speak = true;
    req.follow_up = true;
    root = build(&req);
    text = plan_text(root);
    ASSERT(declares(root, "speak"));
    ASSERT(strstr(text, speech_evidence_follow_up()) != NULL);
    /* The conversation comes before the speech half that points at it. */
    ASSERT(strstr(text, "Said near you") < strstr(text, speech_evidence_follow_up()));
    cJSON_Delete(root);

    /* No lines: neither the clause nor evidence that would point at nothing. */
    req.context_lines = NULL;
    root = build(&req);
    text = plan_text(root);
    ASSERT(strstr(text, "Said near you in the last") == NULL);
    ASSERT(strstr(text, speech_evidence_follow_up()) == NULL);
    cJSON_Delete(root);
}

int main(void)
{
    test_run("plan_body_carries_the_frame_and_forces_a_call",
             test_plan_body_carries_the_frame_and_forces_a_call);
    test_run("a_quiet_request_has_no_speech_half", test_a_quiet_request_has_no_speech_half);
    test_run("a_speaking_request_names_its_evidence_and_cadence",
             test_a_speaking_request_names_its_evidence_and_cadence);
    test_run("the_conversation_clause_and_follow_up_evidence",
             test_the_conversation_clause_and_follow_up_evidence);
    test_run("range_and_note_clauses_follow_their_inputs",
             test_range_and_note_clauses_follow_their_inputs);
    test_run("the_closing_constraint_survives_a_long_persona",
             test_the_closing_constraint_survives_a_long_persona);
    test_run("toy_greeting_follows_flag_and_speech_gate",
             test_toy_greeting_follows_flag_and_speech_gate);
    test_run("the_same_seed_builds_the_same_bytes", test_the_same_seed_builds_the_same_bytes);
    test_run("refuses_a_missing_image_or_persona", test_refuses_a_missing_image_or_persona);
    test_run("narrate_and_announce_bodies", test_narrate_and_announce_bodies);
    test_run("describe_body_carries_the_frame_and_the_question",
             test_describe_body_carries_the_frame_and_the_question);
    test_run("the_shipped_personas_build_on_the_host", test_the_shipped_personas_build_on_the_host);
    printf("\nAll %d tests passed\n", test_count);
    return 0;
}
