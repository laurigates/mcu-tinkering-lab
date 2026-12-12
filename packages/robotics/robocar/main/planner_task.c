/**
 * @file planner_task.c
 * @brief Gemini planner task implementation (PLANNER_LOOP_PERIOD_MS, 15 s default).
 *
 * Captures a JPEG frame, calls Gemini Robotics-ER 2 via gemini_backend_plan(),
 * and writes the resulting goal into goal_state.  On any failure the planner
 * writes a STOP goal so the reactive executor immediately falls back to safe
 * hold rather than running stale.
 */

#include "planner_task.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "ambient_audio.h"
#include "attention_core.h"
#include "camera.h"
#include "context.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "event_report.h"
#include "frame_dump.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "gemini_backend.h"
#include "gemini_request.h" /* GEMINI_TOY_CLAUSE_MAX */
#include "goal_state.h"
#include "note_gate.h"
#include "plan_activity.h"
#include "plan_budget.h"
#include "planner_cycle_core.h"
#include "quest_prompt.h"
#include "quest_store.h"
#include "reactive_controller.h"
#include "scene_change.h"
#include "sdkconfig.h"
#include "servo_controller.h"
#include "speech_budget.h"
#include "speech_queue.h"
#include "toy_greet_core.h"
#include "voice_persona.h"
#include "voice_turn.h"
#include "wall_clock.h"

static const char *TAG = "planner";

/* =========================================================================
 * Task constants
 * ========================================================================= */

/* 10 KB rather than 8: gemini_backend.c's build_request_json() frame holds the
 * system prompt (GEMINI_SYSTEM_PROMPT_MAX) plus the variation directive and the
 * recalled-lines list, which together grew past 4 KB when the robot gained a
 * memory of what it had said. Grow this with those buffers, not after a stack
 * overflow reports it. 11.5 KB since the rangefinder clause: the prompt buffer
 * grew by PLANNER_RANGE_CLAUSE_MAX and the frame gained the clause's own
 * buffer and a telemetry snapshot, about 1 KB. 12.5 KB since the quest clause
 * (ADR-039 §3): the prompt buffer grew by QUEST_CLAUSE_MAX. Plus
 * GEMINI_TOY_CLAUSE_MAX since toy greetings (issue #1380), for the same
 * reason. Plus GEMINI_CONTEXT_CLAUSE_MAX since the recent-conversation clause
 * (ADR-043 step 2); the ring's rendered lines are file-scope in
 * gemini_backend.c, so only the prompt buffer grows. */
#define PLANNER_TASK_STACK_SIZE \
    (11776U + QUEST_CLAUSE_MAX + GEMINI_TOY_CLAUSE_MAX + GEMINI_CONTEXT_CLAUSE_MAX)
#define PLANNER_TASK_PRIORITY 3U
#define PLANNER_TASK_CORE 1

/* =========================================================================
 * Static task state
 * ========================================================================= */

static TaskHandle_t s_planner_task_handle;

/* =========================================================================
 * Goal kind name — for human-readable logging
 * ========================================================================= */

static const char *goal_kind_name(goal_kind_t kind)
{
    switch (kind) {
        case GOAL_KIND_NONE:
            return "none";
        case GOAL_KIND_STOP:
            return "stop";
        case GOAL_KIND_DRIVE:
            return "drive";
        case GOAL_KIND_TRACK:
            return "track";
        case GOAL_KIND_ROTATE:
            return "rotate";
        default:
            return "unknown";
    }
}

/* =========================================================================
 * Planner notes (ADR-033)
 *
 * File-scope rather than on the planner stack: the task is the only writer,
 * and PLANNER_TASK_STACK_SIZE is sized for the prompt frame, not for another
 * ~500 bytes of note and goal history.
 * ========================================================================= */

static gemini_note_t s_note;

/* =========================================================================
 * The active quest (ADR-039 §3)
 *
 * File-scope for the same reason as the note: the offer holds a clause of up
 * to QUEST_CLAUSE_MAX bytes. The planner task is the only user.
 * ========================================================================= */

static EXT_RAM_BSS_ATTR quest_offer_t s_quest_offer;
static quest_reply_t s_quest_reply;
static quest_ration_t s_quest_ration;
/** The previous request's goal was `track`: evidence for `log_discovery`. */
static bool s_tracked_last_request;

/** Build this request's quest offer from the log. No log (store not ready)
 *  means no quest clause and no quest tools. */
static void quest_offer_prepare(void)
{
    memset(&s_quest_offer, 0, sizeof(s_quest_offer));
    const quest_log_t *log = quest_store_lock();
    if (log == NULL) {
        return;
    }
    const quest_prompt_inputs_t in = {
        .view_changed = plan_activity_view_changed(),
        .tracked_last_cycle = s_tracked_last_request,
    };
    quest_prompt_build(log, &in, &s_quest_ration, &s_quest_offer);
    quest_store_unlock(false);
    if (s_quest_offer.quest_id != 0) {
        ESP_LOGI(TAG, "Quest #%u in the prompt (request %" PRIu32 "), offering%s%s%s",
                 (unsigned)s_quest_offer.quest_id, s_quest_ration.requests,
                 s_quest_offer.offer_discovery ? " log_discovery" : "",
                 s_quest_offer.offer_done ? " quest_done" : "",
                 (s_quest_offer.offer_discovery || s_quest_offer.offer_done) ? "" : " no tools");
    }
}

/** Write the reply's quest calls into the log under what the offer allowed. */
static void quest_reply_apply(char pose)
{
    const bool any = s_quest_reply.discovery[0] != '\0' || s_quest_reply.done;
    if (!any) {
        return;
    }
    quest_log_t *log = quest_store_lock();
    if (log == NULL) {
        return;
    }
    quest_apply_result_t r;
    const bool changed =
        quest_prompt_apply(log, &s_quest_offer, &s_quest_reply, pose, wall_clock_now(), &r);
    quest_store_unlock(changed);

    if (r.unoffered) {
        ESP_LOGW(TAG, "Quest call in a reply that did not offer it — dropped");
    }
    if (r.stale) {
        ESP_LOGI(TAG, "Quest #%u changed during the request — reply not applied",
                 (unsigned)s_quest_offer.quest_id);
    }
    if (r.noted) {
        ESP_LOGI(TAG, "Quest #%u noted (%c): \"%s\"", (unsigned)s_quest_offer.quest_id, pose,
                 s_quest_reply.discovery);
    } else if (r.note_err != QUEST_OK) {
        ESP_LOGI(TAG, "Quest #%u discovery not stored (%s): \"%s\"",
                 (unsigned)s_quest_offer.quest_id, quest_err_name(r.note_err),
                 s_quest_reply.discovery);
    }
    if (r.closed) {
        ESP_LOGI(TAG, "Quest #%u closed as %s: \"%s\"", (unsigned)s_quest_offer.quest_id,
                 quest_state_name(r.closed_as), s_quest_reply.outcome);
    }
}

/* =========================================================================
 * Toy greetings (issue #1380)
 *
 * File-scope like the note and the quest: the planner task is the only user,
 * and the transcript is SPEECH_TEXT_MAX bytes the stack is not sized for.
 * ========================================================================= */

static toy_offer_t s_toy_offer;
static toy_call_t s_toy_call;
static toy_recall_t s_toy_recall;
static char s_toy_dialogue[SPEECH_TEXT_MAX];

/** Post an accepted greeting: banter as one two-voice clip when the
 *  transcript fits, else the greeting line alone. */
static esp_err_t post_greeting(toy_verdict_t verdict, const char *line)
{
    const voice_persona_t *persona = voice_persona_get();
    if (verdict == TOY_VERDICT_BANTER && persona != NULL &&
        toy_greet_dialogue(persona->name, &s_toy_call, s_toy_dialogue, sizeof(s_toy_dialogue)) >
            0) {
        char voice[VOICE_PERSONA_VOICE_MAX];
        voice_persona_effective_voice(voice, sizeof(voice));
        return speech_queue_post_dialogue(s_toy_dialogue, toy_greet_toy_voice(voice));
    }
    if (verdict == TOY_VERDICT_BANTER) {
        ESP_LOGI(TAG, "Toy banter does not fit one utterance — greeting only");
    }
    return speech_queue_post(line);
}

/** The last EVENT_REPORT_NOTE_GOALS goals as short lines, oldest first once
 *  read through goal_history_collect(). */
static char s_goal_history[EVENT_REPORT_NOTE_GOALS][40];
static uint32_t s_goal_history_next;

static void goal_history_note(const char *line)
{
    snprintf(s_goal_history[s_goal_history_next % EVENT_REPORT_NOTE_GOALS],
             sizeof(s_goal_history[0]), "%s", line);
    s_goal_history_next++;
}

static size_t goal_history_collect(const char **out)
{
    const uint32_t n = s_goal_history_next < EVENT_REPORT_NOTE_GOALS ? s_goal_history_next
                                                                     : EVENT_REPORT_NOTE_GOALS;
    for (uint32_t i = 0; i < n; i++) {
        out[i] = s_goal_history[(s_goal_history_next - n + i) % EVENT_REPORT_NOTE_GOALS];
    }
    return n;
}

/* =========================================================================
 * Threshold readbacks — the logged score is useless without the number it is
 * being compared against, and plan_activity/plan_budget expose theirs through
 * out-parameter getters rather than scalars.
 * ========================================================================= */

static uint8_t plan_scene_threshold(void)
{
    uint8_t scene = 0;
    plan_activity_get(&scene, NULL);
    return scene;
}

static uint8_t plan_range_threshold(void)
{
    uint8_t range = 0;
    plan_activity_get(NULL, &range);
    return range;
}

static uint32_t budget_max_requests(void)
{
    uint32_t max_requests = 0;
    plan_budget_get(&max_requests, NULL);
    return max_requests;
}

/* =========================================================================
 * Dormancy evidence
 * ========================================================================= */

/**
 * @brief Collect this cycle's on-device evidence for plan_activity.
 *
 * Every field is free — a fingerprint the frame decode already produced, a
 * telemetry snapshot the executor already maintains, a latch the microphone
 * task already fills. That is the whole reason dormancy can be decided before
 * the request rather than inside it.
 */
static plan_evidence_t gather_evidence(const scene_fingerprint_t *fp, uint32_t now_ms)
{
    plan_evidence_t ev = {0};
    ev.frame = *fp;

    /* ambient_audio_EVENT, not ambient_audio_novel(). novel() additionally
     * reports a room never spoken about as new — correct for speech, fatal
     * here: the robot only speaks when awake, so a dormant robot would see that
     * branch stay true forever and never go quiet at all. See ambient_audio.h. */
    ev.audio_event = ambient_audio_event(now_ms);

    reactive_telemetry_t tele = {0};
    if (reactive_controller_get_telemetry(&tele) == ESP_OK) {
        ev.distance_cm = tele.distance_cm;
        /* A failed rangefinder holds its last good mean, so an unguarded
         * reading would sit perfectly still — a sensor that appears to agree
         * that nothing is happening. Before the first good reading the value
         * is a placeholder, which must not become the reference (#1187). */
        ev.range_valid = tele.distance_valid && !tele.sensor_failed;
        ev.robot_moving = tele.manual_active;
    }

    goal_t current = {0};
    bool fresh = false;
    if (!ev.robot_moving && goal_state_read(&current, &fresh) == ESP_OK) {
        ev.robot_moving = goal_moves_wheels(&current, fresh);
    }

    return ev;
}

/** One line per goal for a note's history: the kind and the parameter that
 *  says most about it. */
static void describe_goal(const goal_t *g, planner_result_action_t result, char *out, size_t cap)
{
    if (result != PLANNER_RESULT_WRITE_GOAL) {
        snprintf(out, cap, "stop (request failed)");
        return;
    }
    switch (g->kind) {
        case GOAL_KIND_DRIVE:
            snprintf(out, cap, "drive %d deg %u cm %u%%", (int)g->params.drive.heading_deg,
                     (unsigned)g->params.drive.distance_cm, (unsigned)g->params.drive.speed_pct);
            break;
        case GOAL_KIND_TRACK:
            snprintf(out, cap, "track [%u,%u,%u,%u] %u%%", (unsigned)g->params.track.ymin,
                     (unsigned)g->params.track.xmin, (unsigned)g->params.track.ymax,
                     (unsigned)g->params.track.xmax, (unsigned)g->params.track.max_speed_pct);
            break;
        case GOAL_KIND_ROTATE:
            snprintf(out, cap, "rotate %d deg", (int)g->params.rotate.angle_deg);
            break;
        default:
            snprintf(out, cap, "%s", goal_kind_name(g->kind));
            break;
    }
}

/** Queue the note the model wrote, with the structure the firmware attaches. */
static void report_note(note_trigger_t trigger, uint32_t reflex_trips)
{
    const voice_persona_t *persona = voice_persona_get();
    event_report_note_t n = {
        .trigger = note_trigger_name(trigger),
        .kind = note_kind_name(s_note.kind),
        .text = s_note.text,
        .persona = persona != NULL ? persona->slug : "",
        .reflex_trips = reflex_trips,
        .scene_score = scene_change_score(),
        .still_score = plan_activity_scene_score(),
        .plan_requests = plan_budget_requests(),
    };
    n.goal_count = goal_history_collect(n.goals);
    const esp_err_t err = event_report_send_note(&n);
    if (err == ESP_OK) {
        note_gate_noted(); /* `plan` counts notes queued, not notes written */
    }
    ESP_LOGI(TAG, "Note (%s, %s)%s: \"%s\"", n.trigger, n.kind, err == ESP_OK ? "" : " NOT queued",
             s_note.text);
}

/* =========================================================================
 * Planner task body
 * ========================================================================= */

static void planner_task(void *pvParameters)
{
    (void)pvParameters;

    ESP_LOGI(TAG, "Planner task started on core %d, period %u ms", xPortGetCoreID(),
             PLANNER_LOOP_PERIOD_MS);

    TickType_t last_wake_time = xTaskGetTickCount();

    /* Backoff periods and the dormant/budget announce latches. Their reasons
     * are documented on the struct in planner_cycle_core.h. */
    planner_cycle_state_t cycle = {0};
    toy_recall_init(&s_toy_recall, (uint32_t)CONFIG_ROBOCAR_TOY_COOLDOWN_S * 1000u);

    while (1) {
        /* ---- 1. Capture frame ---- */
        camera_fb_t *fb = camera_capture();
        if (!fb) {
            ESP_LOGW(TAG, "Camera capture failed — forcing stop");
            goal_state_force_stop();
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(PLANNER_LOOP_PERIOD_MS));
            continue;
        }

        /* Where the head was pointing when this frame was taken. The reactive
         * executor aims the head between plans (issue #511), so by the time the
         * goal comes back — seconds later — the head has usually moved, and a
         * box or drive heading read against the head's pose at that moment
         * would be read in the wrong coordinates. Sampled right after the
         * capture returns: the head slews at most HEAD_SLEW_DEG_PER_TICK per
         * 33 ms, so the gap costs a few degrees at worst. Zero with no servos,
         * which is the head-forward assumption the robot always made. */
        servo_position_t head_at_capture = {0};
        bool head_settled = true;
        if (servo_is_initialized()) {
            (void)servo_get_position(&head_at_capture);
            /* The idle gaze moves the head between dwell poses (ADR-029), and
             * the frame began exposing before this sample, so a head that only
             * just arrived may be moving in the picture. Unsettled means the
             * frame belongs to no dwell pose. */
            reactive_telemetry_t tele = {0};
            head_settled =
                (reactive_controller_get_telemetry(&tele) == ESP_OK) && tele.head_settled;
        }

        /* ---- 1b. Measure and (if armed) dump the frame ----
         * Placed here, before gemini_backend_plan() and while the planner still
         * holds the buffer, so what is measured and dumped is byte-identical to
         * what the model is about to be shown — and so a frame still lands even
         * if the HTTP call later hangs or 429s.
         *
         * The fingerprint is recorded before the request is built, because
         * gemini_backend reads scene_change_novel() while deciding whether to
         * offer the `speak` tool at all. */
        scene_fingerprint_t fp;
        frame_stats_log(fb->buf, fb->len, &fp);
        /* Which dwell pose the frame was taken at: both scene gates keep one
         * reference per pose and cannot measure a frame taken between poses
         * (ADR-029 §2), or one taken before the head settled. A head with no
         * servos reads as centred, so it keeps the single centre reference the
         * gates always had. */
        fp.pose = head_settled ? (uint8_t)scene_pose_from_head(head_at_capture.pan_angle,
                                                               head_at_capture.tilt_angle)
                               : (uint8_t)SCENE_POSE_NONE;
        scene_change_note(&fp);
        frame_dump_maybe(fb->buf, fb->len);

        /* ---- 1c. Decide whether this cycle is worth a request at all ----
         * The evidence loop above runs every tick regardless; only the network
         * call below is gated. Capturing and fingerprinting a frame costs CPU
         * and nothing else, which is what keeps wake latency at one tick even
         * when the planner has been dormant for hours. */
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        const plan_evidence_t ev = gather_evidence(&fp, now_ms);
        const planner_cycle_decision_t decision = planner_cycle_decide(&cycle, &ev, now_ms);

        if (decision.action != PLANNER_CYCLE_REQUEST) {
            /* No request; planner_cycle_gate() explains each case. */
            switch (decision.action) {
                case PLANNER_CYCLE_SKIP_BUDGET_ANNOUNCE:
                    ESP_LOGE(TAG,
                             "PLANNER BUDGET EXHAUSTED (%s) — %" PRIu32 " requests, %llu tokens. "
                             "No further requests until `plan resume`.",
                             (plan_budget_state() == PLAN_BUDGET_TRIP_REQUESTS) ? "request ceiling"
                                                                                : "token ceiling",
                             plan_budget_requests(), (unsigned long long)plan_budget_tokens());
                    goal_state_force_stop();
                    break;
                case PLANNER_CYCLE_SKIP_DORMANT_ANNOUNCE:
                    ESP_LOGI(TAG,
                             "Dormant — nothing has changed for the whole ladder. Still watching "
                             "every %u ms; a moving view, a sound, a range change or any console "
                             "command wakes it.",
                             PLANNER_LOOP_PERIOD_MS);
                    goal_state_force_stop();
                    break;
                case PLANNER_CYCLE_SKIP_IDLE:
                    /* Logged at INFO with every score beside its threshold, the
                     * same way the speech gates are. */
                    ESP_LOGI(TAG,
                             "Idle: no request | pose: %c | still: %u/%u | range: %u/%u cm | "
                             "loud: %u/%u dB | rung: %u/%u every %" PRIu32 " ms | why: %s",
                             scene_pose_letter(plan_activity_pose()), plan_activity_scene_score(),
                             (unsigned)plan_scene_threshold(), plan_activity_range_score(),
                             (unsigned)plan_range_threshold(), ambient_audio_loud_score(now_ms),
                             (unsigned)ambient_audio_loud_threshold(),
                             (unsigned)plan_activity_step() + 1u, (unsigned)PLAN_LADDER_STEPS,
                             plan_activity_period_ms(), plan_activity_verdict());
                    break;
                case PLANNER_CYCLE_SKIP_DORMANT_QUIET:
                    ESP_LOGD(TAG, "Dormant: still %u/%u | range %u/%u cm",
                             plan_activity_scene_score(), (unsigned)plan_scene_threshold(),
                             plan_activity_range_score(), (unsigned)plan_range_threshold());
                    break;
                case PLANNER_CYCLE_SKIP_BUDGET_SILENT:
                case PLANNER_CYCLE_REQUEST:
                default:
                    break;
            }

            camera_return_fb(fb);
            if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(PLANNER_LOOP_PERIOD_MS)) ==
                pdFALSE) {
                vTaskDelay(pdMS_TO_TICKS(PLANNER_LOOP_PERIOD_MS));
                last_wake_time = xTaskGetTickCount();
            }
            continue;
        }

        if (decision.announce_waking) {
            ESP_LOGI(TAG, "Waking — %s", plan_activity_verdict());
        }

        /* ---- 1d. Offer the note tool? (ADR-033) ----
         * After the request gate, so a skipped cycle never spends an offer;
         * the triggers it would have raised are cumulative (the reflex count)
         * or latched (BLIND) and are seen by the next request. */
        reactive_telemetry_t note_tele = {0};
        (void)reactive_controller_get_telemetry(&note_tele);
        const planner_note_inputs_t note_in = {
            .reflex_trips = note_tele.reflex_trips,
            .cliff_trips = note_tele.cliff_trips,
            .blind = !scene_change_has_measurement(),
        };
        const note_trigger_t note_offer = planner_cycle_note_offer(&cycle, &note_in, now_ms);
        if (note_offer != NOTE_TRIGGER_NONE) {
            ESP_LOGI(TAG, "Offering note (%s), %" PRIu32 "/%u this boot",
                     note_trigger_name(note_offer), note_gate_offers(),
                     (unsigned)NOTE_GATE_MAX_PER_BOOT);
        }

        /* ---- 1e. The active quest's clause and tools (ADR-039 §3) ---- */
        quest_offer_prepare();

        /* ---- 1f. Toy greetings (issue #1380): the flag as it stands now, and
         * the toys still in their cooldown. gemini_backend_plan() declares
         * greet_toy only if `speak` is offered too. */
        s_toy_offer.mode = toy_greet_mode();
        toy_recall_list(&s_toy_recall, now_ms, s_toy_offer.recent, sizeof(s_toy_offer.recent));

        /* ---- 2. Call Gemini planner ---- */
        goal_t goal = {0};
        uint32_t latency_ms = 0;
        char speech[SPEECH_TEXT_MAX] = {0};
        /* Read before the request: gemini_backend_plan() decides whether to
         * offer `speak` (and with which evidence clause) from the state now. */
        planner_speech_snapshot_t at_request = {0};
        at_request.speech_notes = speech_budget_notes();
        at_request.voice_turns = voice_turn_count();
        esp_err_t ret = gemini_backend_plan(fb->buf, fb->len, &goal, &latency_ms, speech,
                                            sizeof(speech), note_offer, &s_note, &s_quest_offer,
                                            &s_quest_reply, &s_toy_offer, &s_toy_call);

        /* Notes the call whatever the outcome, then samples which gate opened
         * (or held) THIS cycle — see planner_cycle_after_request(). */
        const char *const gate_verdict =
            planner_cycle_after_request(now_ms, (uint32_t)(esp_timer_get_time() / 1000));

        /* ---- 2b. Hand any utterance to the TTS task ----
         * Posted before the goal is written and regardless of whether the
         * motion goal parsed, so the robot can speak while holding position.
         * Non-blocking: a full queue drops the line rather than stalling the
         * planner loop.
         *
         * Screened first for near-repeats and for a person speaking during the
         * request (planner_cycle_screen_speech()). Only generated lines are
         * screened — console auditions and status reports go straight to the
         * queue. */
        planner_speech_snapshot_t after_request = {0};
        after_request.voice_busy = voice_turn_is_busy();
        after_request.voice_turns = voice_turn_count();
        after_request.speech_notes = speech_budget_notes();

        /* A greeting the screen accepts takes the place of any `speak` line
         * (one utterance per cycle), skips the near-repeat check and keeps the
         * person check (planner_cycle_screen_greeting()). */
        const uint32_t reply_ms = (uint32_t)(esp_timer_get_time() / 1000);
        const toy_verdict_t toy_verdict =
            toy_greet_screen(&s_toy_call, &s_toy_recall, fp.pose, reply_ms);
        const bool greeting = toy_verdict == TOY_VERDICT_GREET || toy_verdict == TOY_VERDICT_BANTER;
        if (toy_verdict == TOY_VERDICT_NOT_OFFERED) {
            ESP_LOGW(TAG, "greet_toy in a reply that did not offer it — dropped");
        } else if (toy_verdict == TOY_VERDICT_INVALID) {
            ESP_LOGI(TAG, "greet_toy without a toy, a line or a usable box — dropped");
        } else if (toy_verdict == TOY_VERDICT_RECENT) {
            ESP_LOGI(TAG, "Toy \"%s\" greeted within the cooldown — not again", s_toy_call.toy);
        }
        if (greeting) {
            if (speech[0] != '\0') {
                ESP_LOGI(TAG, "Greeting replaces the speak line: \"%s\"", speech);
            }
            snprintf(speech, sizeof(speech), "%s", s_toy_call.line);
        }
        const planner_speech_verdict_t speech_verdict =
            greeting ? planner_cycle_screen_greeting(speech, &at_request, &after_request)
                     : planner_cycle_screen_speech(speech, &at_request, &after_request);
        bool greeted = false;
        if (speech_verdict == PLANNER_SPEECH_SUPPRESS_REPEAT) {
            ESP_LOGI(TAG, "Suppressed near-repeat: \"%s\"", speech);
        } else if (speech_verdict == PLANNER_SPEECH_SUPPRESS_PERSON_SPOKE) {
            ESP_LOGI(TAG, "Suppressed: person spoke during the request: \"%s\"", speech);
        } else if (speech_verdict == PLANNER_SPEECH_POST) {
            const esp_err_t sp_ret =
                greeting ? post_greeting(toy_verdict, speech) : speech_queue_post(speech);
            if (sp_ret == ESP_OK) {
                const uint32_t spoke_ms = (uint32_t)(esp_timer_get_time() / 1000);
                planner_cycle_note_spoken(speech, spoke_ms);
                if (greeting) {
                    char toy_line[CONTEXT_TEXT_MAX];
                    /* Bounded precisions (40 + 2 + 110 < CONTEXT_TEXT_MAX):
                     * the ring cuts long lines anyway, and the build's
                     * -Wformat-truncation=2 rejects an unbounded %s here. */
                    snprintf(toy_line, sizeof(toy_line), "%.40s: %.110s", s_toy_call.toy, speech);
                    context_note(CONTEXT_SAID_TOY, toy_line);
                    toy_recall_note(&s_toy_recall, s_toy_call.toy, s_toy_call.box, fp.pose,
                                    spoke_ms);
                    greeted = true;
                    ESP_LOGI(TAG, "Toy greeting (%s) to \"%s\": \"%s\"",
                             toy_verdict_name(toy_verdict), s_toy_call.toy, speech);
                } else {
                    context_note(CONTEXT_SAID_PLANNER, speech);
                    ESP_LOGI(TAG, "Speech: \"%s\"", speech);
                }
            } else if (sp_ret == ESP_ERR_NO_MEM) {
                ESP_LOGD(TAG, "still speaking — dropped: \"%s\"", speech);
            }
        }

        /* ---- 3 / 4. Write goal or force stop ---- */
        const planner_result_action_t result = planner_cycle_result(&cycle, ret);

        /* A greeting faces the toy: the goal becomes a look-only track at its
         * box, so the head aims and the wheels are not asked to drive. */
        if (greeted && result == PLANNER_RESULT_WRITE_GOAL) {
            toy_greet_look_goal(&s_toy_call, &goal);
        }

        /* ---- 4b. Notes: record the goal, raise what this cycle supports, and
         * report a note the model wrote on an offered request. */
        char goal_line[40];
        describe_goal(&goal, result, goal_line, sizeof(goal_line));
        goal_history_note(goal_line);
        planner_cycle_note_outcome(&cycle, result, goal.kind, speech_verdict, note_offer);
        if (note_offer != NOTE_TRIGGER_NONE && s_note.kind != NOTE_KIND_NONE) {
            report_note(note_offer, note_tele.reflex_trips);
        }
        /* The discovery carries the dwell pose the frame was taken at. */
        quest_reply_apply(scene_pose_letter(fp.pose));
        s_tracked_last_request =
            (result == PLANNER_RESULT_WRITE_GOAL) && (goal.kind == GOAL_KIND_TRACK);
        if (result == PLANNER_RESULT_WRITE_GOAL) {
            goal.head_pan_deg = head_at_capture.pan_angle;
            goal.head_tilt_deg = head_at_capture.tilt_angle;
            /* A goal from the Live session (look, stop) holds this one off
             * for a while, so the next cycle does not undo what a person just
             * asked for (ADR-043 step 3). Reflexes outrank both. */
            if (!attention_planner_may_steer((uint32_t)(esp_timer_get_time() / 1000))) {
                ESP_LOGI(TAG, "Live goal holds — planner goal %s not written",
                         goal_kind_name(goal.kind));
            } else {
                esp_err_t write_ret = goal_state_write(&goal, 0 /* use default TTL */);
                if (write_ret != ESP_OK) {
                    ESP_LOGW(TAG, "goal_state_write failed: %d", write_ret);
                }
            }
            /* Every gate's live score sits beside its own threshold, so all of
             * them can be chosen from real numbers in a monitor log rather than
             * guessed — see scene_change.h, ambient_audio.h and plan_activity.h.
             *
             * pose=  the dwell pose this frame was taken at (C/L/R/F), or `-`
             *        between poses, where scene= and still= read 0 because the
             *        frame cannot be measured rather than because nothing moved.
             * scene= distance from the frame the robot last spoke about at the
             *        same pose.
             * loud=  peak excursion above the adaptive noise floor since then.
             * sound= how far the room's spectral shape has moved since then.
             * floor= the adaptive floor itself, which is what explains loud=:
             *        a high floor with no excursion is a noisy but unchanging
             *        room, and is the difference between a working gate and a
             *        deaf one.
             * gate=  which branch decided whether to SPEAK
             *        (planner_cycle_gate_verdict).
             * still= distance from the frame the robot last PLANNED on at the
             *        same pose, and
             *        why=/step= the request gate's own verdict and ladder rung.
             *        Distinct from scene= on purpose: the two references move at
             *        different moments, so a single field could not serve both.
             * spent= requests and tokens charged against the fuse this boot. */
            /* Scores are read at log time, after the request's latency, so the
             * printed latch age matches what the gate would decide right now. */
            const uint32_t log_ms = (uint32_t)(esp_timer_get_time() / 1000);
            ESP_LOGI(TAG,
                     "Goal: %s | latency: %" PRIu32 " ms | pose: %c | scene: %u/%u | "
                     "loud: %u/%u dB | sound: %u/%u dB | floor: %d dB | gate: %s | "
                     "still: %u/%u | why: %s | step: %u/%u | spent: %" PRIu32 "/%" PRIu32
                     " req, %llu tok",
                     goal_kind_name(goal.kind), latency_ms, scene_pose_letter(scene_change_pose()),
                     scene_change_score(), (unsigned)scene_change_threshold(),
                     ambient_audio_loud_score(log_ms), (unsigned)ambient_audio_loud_threshold(),
                     ambient_audio_shape_score(log_ms), (unsigned)ambient_audio_shape_threshold(),
                     (int)ambient_audio_floor_db(), gate_verdict, plan_activity_scene_score(),
                     (unsigned)plan_scene_threshold(), plan_activity_verdict(),
                     (unsigned)plan_activity_step() + 1u, (unsigned)PLAN_LADDER_STEPS,
                     plan_budget_requests(), budget_max_requests(),
                     (unsigned long long)plan_budget_tokens());
        } else if (result == PLANNER_RESULT_STOP_IDLE) {
            /* No WiFi link or no key: no backoff (planner_cycle_result()). */
            ESP_LOGD(TAG, "no WiFi link or no key — planner idle, holding STOP");
            goal_state_force_stop();
        } else {
            ESP_LOGW(TAG,
                     "gemini_backend_plan failed (%s) — forcing stop, backing off %" PRIu32
                     " extra period(s)",
                     esp_err_to_name(ret), cycle.backoff_periods);
            goal_state_force_stop();
        }

        /* ---- 5. Return framebuffer ---- */
        camera_return_fb(fb);

        /* ---- 6. Sleep until next period ----
         * A request slower than the period (a 21 s DNS timeout beats a 15 s
         * period) leaves the wake deadline in the past, and xTaskDelayUntil
         * then returns immediately — so the loop would spin at full tilt
         * exactly when the backend is already struggling. Resync on overrun
         * so the pacing holds. */
        if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(PLANNER_LOOP_PERIOD_MS *
                                                           planner_cycle_wait_periods(&cycle))) ==
            pdFALSE) {
            vTaskDelay(pdMS_TO_TICKS(PLANNER_LOOP_PERIOD_MS));
            last_wake_time = xTaskGetTickCount();
        }
    }
}

/* =========================================================================
 * Public API
 * ========================================================================= */

esp_err_t planner_task_init(void)
{
    if (s_planner_task_handle != NULL) {
        /* Idempotent — already running */
        return ESP_OK;
    }

    esp_err_t ret = gemini_backend_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "gemini_backend_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Stack in PSRAM: internal RAM is the scarce pool. The task must never
     * touch flash or NVS (the Gemini key is loaded in app_main first). */
    BaseType_t created = xTaskCreatePinnedToCoreWithCaps(
        planner_task, "planner", PLANNER_TASK_STACK_SIZE, NULL, PLANNER_TASK_PRIORITY,
        &s_planner_task_handle, PLANNER_TASK_CORE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create planner task");
        gemini_backend_deinit();
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Planner task created (stack %u, priority %u, core %d)", PLANNER_TASK_STACK_SIZE,
             PLANNER_TASK_PRIORITY, PLANNER_TASK_CORE);
    return ESP_OK;
}

esp_err_t planner_task_stop(void)
{
    if (s_planner_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Force stop first so the executor falls back to safe hold immediately */
    goal_state_force_stop();

    vTaskDeleteWithCaps(s_planner_task_handle);
    s_planner_task_handle = NULL;

    gemini_backend_deinit();

    ESP_LOGI(TAG, "Planner task stopped");
    return ESP_OK;
}
