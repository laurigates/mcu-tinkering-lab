# ADR-043: One Attention State for the Planner, Banter and Live

**Status**: accepted (Lauri, 2026-12-06: "C then A", and the B tools)
**Date**: 2026-12-06
**Confidence**: 6/10 (step 1 is host-tested; nothing here has run on the robot)
**Extends**: [ADR-032](ADR-032-robocar-live-conversation.md) §5,
[ADR-020](ADR-020-ambient-audio-speech-gate.md), the attended window
(`gemini_gate_core.h`)

---

## Context

A review on 2026-12-06 (main at 5b79a83) found the planner, toy banter and the
Live session working as three loops that share no content and compete for one
speech ration:

- The planner sees Live's replies only as a "don't repeat these" list
  (`dialogue_style`). What the person said reaches only the log.
- A Live session gets the persona and the `wait` tool: no frame, goal, toys or
  quest.
- Each Live reply spends `speech_budget`, the planner's ration, and `greet_toy`
  is offered only beside `speak`, so a conversation silences remarks and
  banter for minutes.
- ADR-032 §5 says the planner's `speak` is withheld while a session is open.
  The code withheld it only after the reply, so the planner paid for a line
  and then dropped it.
- The attended window (`gemini_gate`) counts a console line, an authenticated
  MQTT command or a person's reset as presence, never speech. A person
  talking to the robot did not keep it attended.
- Whether the robot is asleep, ambient or in conversation was a state nowhere;
  it emerged from busy flags, budgets and timers in five modules.

## Decision

Three steps, one PR each, in this order.

### 1. The attention state (`attention_core.c`)

A pure-C module, host-tested and compiled into the behaviour twin with
`planner_cycle_core.c`, owns one state:

```
DORMANT --evidence--> AMBIENT --session opens--> ENGAGED --session closes--> FOLLOW-UP
   ^                     |                                                       |
   +------nothing--------+<---------------- ATTENTION_FOLLOW_UP_MS --------------+
```

| State | Means | Planner `speak` / `greet_toy` |
|---|---|---|
| DORMANT | the planner's ladder reached dormancy | no request is made |
| AMBIENT | awake, no conversation | the usual gates (budget, scene or sound) |
| ENGAGED | a voice session (Live or the old turn) is running | withheld at request time |
| FOLLOW-UP | `ATTENTION_FOLLOW_UP_MS` (60 s) after a session | the usual gates, after `ATTENTION_QUIET_AFTER_MS` (5 s) |

- `voice_turn.c` reports a session's start and end; `planner_cycle_decide()`
  reports dormancy; `planner_cycle_speak_inputs()` reads the state, so the
  request body offers no speech while ENGAGED (the twin's too).
- The planner is woken (`plan_activity_wake()`) when a session ends, so the
  first FOLLOW-UP cycle plans at once.
- **Live replies no longer spend `speech_budget`.** A session is rationed by
  `voice_budget` (one request per session) as before. The audio evidence is
  still marked spent: the sound was handled by the conversation.
- **Presence (option b).** A Live turn the model answered (not `wait`) counts
  as presence, but only within `CONFIG_ROBOCAR_GEMINI_VOICE_PRESENCE_CAP_MIN`
  (240 min) of the last console line, authenticated MQTT command or attended
  reset. A session can only open inside the window, so speech extends an open
  window and never reopens a closed one; a radio cannot keep a robot nobody
  touched spending for longer than the cap. 0 turns it off. The cap is
  Kconfig only: the attended window is a safety path and reads no flag
  (ADR-042).
- FOLLOW-UP has no evidence of its own in this step. Without step 2 the
  planner would have nothing true to say about the conversation, so the state
  only wakes the planner and keeps the gates as they are (stateless-model
  gating §4).

### 2. Shared context ring (`context_core.c`)

A bounded ring of recent events both sides read: heard text and said text with
its source (Live, planner, banter), toys seen and greeted, the current goal,
the active quest, a range summary.

- The planner prompt gets a "recent conversation" clause, sized against
  `GEMINI_SYSTEM_PROMPT_MAX` with `PLANNER_TASK_STACK_SIZE` grown in the same
  commit. In FOLLOW-UP the clause is the evidence that may open `speak`.
- Each Live setup gets a short snapshot in its system instruction: what the
  planner last saw, what the body is doing, toys in view.

### 3. Live tools (`look`, `stop`, `describe_view`)

As built (2026-12-06, after the ER 2 input below): `describe_view` takes a
new frame and asks the planner model over HTTP rather than reading the ring,
and the tool is `look(direction)` with ahead, left, right, up or down. A look
stays inside the pan where the executor would turn the body, so "look-only"
holds for the wheels too. A Live goal holds the planner's goals off for 20 s
(`ATTENTION_LIVE_GOAL_HOLD_MS`); the planner's own STOP on a failure is not
held. Points (a box in the describe answer) are not used yet.

While a session is open, Live declares these beside `wait`:

- `describe_view` returns the planner's latest scene line from the ring (no
  new request).
- `look_at(direction)` and `stop` become goals. **This makes the Live session
  a second goal source**, which the robocar rules forbid today ("planner_task
  is the only goal source"). The rule changes to: goals are written by
  `planner_task` and by the Live tool handler, both through
  `goal_state_write()`, and a Live goal is look-only or stop (no wheels)
  unless wander is on (ADR-029). The executor's reflexes outrank both as
  they do now.
- Banter stays on the planner outside sessions: Live speaks in one voice, and
  banter needs multi-speaker TTS.
- **Input from the Gemini Robotics 2 assessment (2026-12-06).** ER 2
  streaming is Live-only, text-out, 1 fps video and blocking tools only, so it
  cannot merge with the voice session; the HTTP ER 2 planner stays. That
  points step 3 at: `look`/`describe_view` as a Live tool that sends one
  frame and the question to ER 2 over HTTP, returns its text (and points) as
  the tool response, writes it to the ring, and is charged to `plan_budget`.
  Live stays audio-only (no audio+video session cap, no video billing), and
  ADR-032 phase 2's frame at session start becomes optional. Any high-rate
  vision mode is gated by the attention state (ENGAGED only, time-capped),
  which also arbitrates the camera. Step 2's ring stays text and
  planner-agnostic, so an HTTP or a streaming ER can write to it, and it
  reaches Live as `clientContent` text. Confirmed with Lauri before step 3.

## Consequences

- A conversation no longer mutes remarks and banter for the speech window; it
  mutes them only while it runs and for 5 s after.
- The planner's request during a session is cheaper: no speech half.
- A person talking keeps the robot attended for up to 4 h after the last
  console or MQTT sign, which is more paid time than before by design.
- An OTA or panic reboot still starts with the window closed. Talking cannot
  reopen it; a console line, an MQTT command or the reset button does.

## Implementation

- [x] Step 1: `attention_core.c`, `test_attention_core.c`, the voice presence
      cap in `gemini_gate_core.c`, wiring in `voice_turn.c`, `live_session.c`
      and `planner_cycle_core.c`, the `attention:` line in `voice`.
- [x] Step 2: `context_core.c` (8 lines, 5 min, whole lines dropped oldest
      first) behind `context.c`; heard text captured per answered Live turn
      in `live_session_core.c` (a `wait` drops it); the planner's
      "Said near you" clause on every request with lines; the follow-up
      evidence (`speech_evidence_follow_up()`), offered once per session
      through `attention_follow_up_open()`; the Live setup snapshot; the
      `context:` line in `voice`.
- [x] Step 3: `live_tools_core.c` (look goals, head only); `look`, `stop`
      and `describe_view` declared in `live_proto.c` behind
      `CONFIG_ROBOCAR_LIVE_BODY_TOOLS`, blocking; the handler in
      `live_session.c`; `gemini_backend_describe()` (one frame and the
      question to the planner model over HTTP, `plan_budget`, the same
      refusals as a planner request); `attention_planner_may_steer()` holding
      planner goals off for 20 s after a Live goal; `CONTEXT_SAW` in the ring;
      the goal-source rule in the robocar CLAUDE.md.
- Bench: a line per step on the robocar bench queue.
