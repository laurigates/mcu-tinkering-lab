# ADR-045: What Teuvo Does When He Hears an Alarm, a Crash or a Laugh

**Status**: proposed
**Date**: 2026-12-11
**Confidence**: 5/10 (the mapping and the gates are designed to be host- and
twin-tested; every threshold is a placeholder until shadow mode has run at
home)
**Depends on**: [ADR-044](ADR-044-robocar-sound-event-placement.md) (the
classifier and the alarm detector, on the robot)
**Extends**: [ADR-043](ADR-043-robocar-attention-state.md) (attention state,
context ring), [ADR-042](ADR-042-ofrep-feature-flags.md) (flags and
tighten-only rows), [ADR-022](ADR-022-planner-dormancy-and-spend-ceiling.md)
(the dormancy ladder), PRD-017 US-B4

---

## Context

ADR-044 gives the firmware a stream of per-window class scores and an alarm
detector. This ADR decides what each event is allowed to change, so that a
classifier that will be wrong some of the time cannot make the robot unsafe,
expensive or chatty. Three existing seams take the events:

- **Reflex layer** (`reactive_controller.c`, `apply_wheels()`): the only place
  that may stop the wheels outside a goal. Stopping is always a safe action,
  so a false positive costs a pause.
- **Attention state** (`attention_core.c`, ADR-043): whether the planner is
  dormant, ambient or in conversation, and whether it may speak.
- **Shared context ring** (`context_core.c`): what happened recently, read by
  the planner prompt and the Live setup snapshot.

The first cut proposed eight classes: crying/scream, laughter, smoke alarm,
glass/crash, thump/bang, clapping, dog, silence. Known weak spots of AudioSet
models indoors: TV and speech fire constantly, creaks and squeaks score
poorly, and Teuvo's own motors and speaker score as Mechanisms, Whir and
Speech.

## Decision

### 1. Classes and where they go

| Event | Detector | Layer | Action |
|---|---|---|---|
| Smoke/CO alarm (T3 or T4) | alarm detector, not the model | reflex | Timed hold of the wheels (`SOUND_ALARM_HOLD_MS`, re-armed while the pattern continues), `speech_queue_flush()`, current playback stopped, planner `speak`/`greet_toy`/Live start withheld until the pattern has been absent 60 s. Alarm LED pattern. One GlitchTip note per episode. |
| Glass break / crash | model | reflex | Timed hold of the wheels (`SOUND_CRASH_HOLD_MS`, 5 s); context ring entry. No speech of its own. |
| Scream | model | reflex | As crash, plus speech withheld for `sound-quiet-s`. |
| Crying | model | attention | Planner `speak` and `greet_toy` withheld for `sound-quiet-s`; no approach goal is offered (`drive` withheld) for the same time; context ring entry. |
| Laughter | model | attention | `plan_activity_wake()`; evidence that may open `speak` (§3); context ring entry. |
| Clapping | model | attention | As laughter. |
| Dog bark | model | context ring | Entry only. |
| Thump / bang | model | context ring | Entry only. The ambient level gate already wakes the planner on a loud transient. |
| Self (Teuvo's motors, servos, speaker) | model, training class | none | Suppresses every other class in that window; counted. |
| Other | model | none | Nothing. |

**Silence is not a class.** `ambient_audio` already tracks the room floor;
"quiet" is a level below that floor for a time, read from there. A learned
silence class would only duplicate it, with a model's errors.

### 2. What an event may never do

- **Open or extend the attended window.** No sound event calls
  `gemini_gate_note_presence()` or the voice-presence path. A TV laughing all
  night cannot keep the robot spending. Within an open window an event may
  wake the planner (`plan_activity_wake()`), which is what the ambient gate
  already does.
- **Start a conversation.** Only VAD and `listen` start a voice turn or a Live
  session.
- **Write a moving goal.** The reflex classes only stop; the attention classes
  only wake, withhold or add evidence. No class adds a sixth goal source.

### 3. What the planner is told

US-B4 and #618 say an audio clause names only that the sound changed and that
its source is unknown. That stays true for every unclassified sound. A
classified event gets its own clause, built on-device in `speech_evidence.c`:

> "Your sound classifier labelled a recent sound as laughter. It can be
> wrong. Do not describe the sound beyond that label."

It is offered only for laughter and clapping, only when the event's window was
LISTENING (§4), once per event, and never while ENGAGED. Crying, scream and
alarm withhold speech instead of explaining it. Context ring entries render as
`heard: dog bark, 40 s ago` in the existing clause and in the Live snapshot
(a new `CONTEXT_SOUND` kind).

### 4. The classifier fails closed

Each 0.96 s window is LISTENING or BLIND. Only LISTENING windows produce
events, and a run of BLIND windows produces nothing, never "silence".

A window is BLIND when any of its frames:

- was not read (listener not running, mic lock held by a voice turn or Live,
  a read failure, a gap in the frame ring because the task fell behind);
- failed `ambient_capture_allowed()` (playback or its hangover), overlapped
  the start cue, or failed `ambient_head_quiet()`;
- fell within `SOUND_WHEEL_HANGOVER_MS` of non-zero wheel PWM. This gate is
  new: the ambient path does not hold wheel motion out today. It needs a
  `reactive_controller_last_wheel_ms()` accessor like `servo_last_move_ms()`.

The alarm detector uses the same gates except the wheel and head ones: an
alarm pulse is narrow-band at 3.1 kHz or 520 Hz and loud, and the robot must
hear it while driving. The head gate would have left it all but deaf, because
the idle gaze moves the head every 3–8 s and the T3 rhythm needs 4.5 s without
a gap (changed 2026-12-24, with step 1). Its tone test is checked against
recorded motor and servo noise on the bench.

The `self` class is the second line behind these gates, for what they miss
(wheel noise just after the hangover, a servo creak).

The console's `sound` line prints the state with a word for blind
(`sound: BLIND (mic held by live)`), the last events with their scores, and
per-class counts of fired, suppressed-by-self and blind windows.

### 5. Debounce and thresholds

A class fires when `k` of the last `n` LISTENING windows score at or above its
threshold, then waits out its cooldown. Starting values, chosen to favour
missing an event over inventing one:

| Class | Threshold (‰) | k / n | Cooldown |
|---|---|---|---|
| Crash | 800 | 1 / 1 | 30 s |
| Scream | 850 | 2 / 3 | 30 s |
| Crying | 700 | 3 / 5 | 120 s |
| Laughter | 700 | 2 / 3 | 120 s |
| Clapping | 750 | 2 / 3 | 60 s |
| Dog bark | 700 | 2 / 4 | 300 s |
| Thump / bang | 800 | 1 / 1 | 60 s |

Alarm: three pulses of 0.5 s ± 0.15 s at one of the two bands, 1.5 s ± 0.3 s
pause, then the first pulse of the next cycle (~4.5 s from the first pulse).
T4 (CO) is four pulses of 0.1 s with a 5 s pause, so ~5.8 s. A steady tone never fires.
These are Kconfig constants, not flags.

### 6. Flags

Per ADR-042, a `sound-events` string flag and integer tunables in
`k_int_flags`, each with a Kconfig default and a flagd entry with
`defaultVariant: null`:

- `sound-events`: `off` | `shadow` | `on`, default `shadow`. `shadow`
  classifies, logs, counts and writes the context ring, and acts on nothing.
  The rollout runs in shadow for at least a week of home time first.
- `sound-thr-<class>`, in permille, one per model class in §5.
- `sound-cooldown-<class>-s`, one per class.
- `sound-quiet-s` (default 300): speech withheld after crying or a scream.

Rules that keep this inside ADR-042's "no safety path reads a flag":

- **The alarm detector and its hold read no flag.** They are on whenever the
  build has `CONFIG_ROBOCAR_SOUND_ALARM`, whatever `sound-events` says.
- **Reflex-class thresholds (crash, scream) are tighten-only rows**: a flag
  may lower the threshold, making the stop more eager, and never raise it
  above the Kconfig value. `off` stops the model's reflex classes from being
  read; the alarm stays.
- The `sound-thr-*` rows for attention and context classes are ordinary rows
  in both directions.

### 7. Testing without the bench

The decision logic is pure C and compiled three ways (`testing.md`,
shared-core pattern):

- `sound_event_core.c`: window verdicts in, events out: gating, `self`
  suppression, k-of-n, cooldowns, class to action, the flag modes. Host suite
  `test_sound_event_core.c`, including the day-49 millisecond wrap.
- `alarm_detect_core.c`: PCM in, alarm state out. Host suite on synthesised
  signals: T3 at 3.1 kHz, a 520 Hz square-wave T3, T4, a steady 3 kHz tone
  (must not fire), T3 under recorded motor noise, music.
- Both compile into the behaviour twin with `planner_cycle_core.c`. The twin
  does not run the model: a new world event scripts its output.

```yaml
world:
  - {at: 40s, sound_event: {class: laughter, score: 900, dur: 3s}}
  - {at: 90s, alarm: {pattern: t3, band: 3100, dur: 30s}}
```

New stories for PRD-017, section G (oracle D, CI-safe):

| ID | Story | Acceptance |
|---|---|---|
| US-G1 | When a smoke alarm sounds, he stops and goes quiet | Wheels held within 5 s of the first pulse, also with `sound-events: off`; queued speech flushed; no utterance, no request with `speak`, until 60 s after the last pulse |
| US-G2 | A crash while he drives stops him | Wheels held at the first LISTENING window over threshold; released after `SOUND_CRASH_HOLD_MS`; no utterance from the event |
| US-G3 | Laughter wakes him when someone is with him | Dormant inside the attended window: one request within a tick, carrying the laughter clause. Window closed: no request |
| US-G4 | When a child cries, he does not chatter | No planner utterance or `greet_toy` for `sound-quiet-s`; no `drive` offered |
| US-G5 | His own voice, servos and wheels are not events | Scores scripted during playback, its hangover, a head move or wheel motion produce no event, and `sound` reads BLIND |
| US-G6 | In shadow mode nothing changes | The same scenarios with `shadow`: identical requests and motion, events present in the trace and the context ring |
| US-G7 | A TV cannot keep him awake or spending | Laughter every 20 s for 8 h with no console line: the attended window closes on schedule and no request follows it |

Model accuracy is outside the twin. A host evaluation runs the student and the
teacher over held-out recordings and Teuvo's self-noise set and reports
per-class precision and recall; the bench measures false positives per hour
with the TV on, in shadow mode.

## Consequences

- An alarm reaction is deterministic and testable, and does not wait on a
  model, the network or a flag.
- The worst false positive of the model is a 5 s stop, or five minutes of
  quiet; neither moves the robot or spends money.
- A TV still produces context ring lines. They are true ("heard: laughter")
  and the clause says the label can be wrong.
- US-B4 gains an exception for classified sounds; its wording in PRD-017
  changes with the step that adds the clause.
- The tunables add about 16 rows to `k_int_flags` and flagd; `test_flag_defaults.py`
  holds them in step.

## Found while building step 1 (2026-12-24)

- **A crash during a drive is not heard.** §4 makes every window under wheel
  motion BLIND, so the crash and scream holds only keep a standing robot
  standing. US-G2 as first written ("a crash while he drives stops him") does
  not hold. Drives last at most 3 s (ADR-029 §4), so the gate stays unless the
  bench shows the model tells a crash from motor noise.
- **A 520 Hz alarm is in the voice band** and starts a hands-free turn, which
  takes the microphone from the listener. In the twin the alarm is then
  recognised 8.5 s after its first pulse instead of 4.6 s; a Live session could
  hold the microphone for up to 5 min. Step 2 has to feed the detector while a
  turn or a session has the microphone
  (`us-g1-low-alarm-is-heard-late.yaml`).
- **Only T3 and T4 are recognised.** An alarm with another rhythm is not heard.
  Which rhythm the alarms at home use has not been checked.

## Implementation

One PR per step, in order:

- [x] `sound_event_core.c` and `alarm_detect_core.c` with host suites; the
      twin's `sound_event` and `alarm` world events; scenarios for what the
      rules ask for in US-G1 to US-G6; PRD-017 section G.
- [ ] Firmware wiring with no model: the alarm detector on listener frames and
      on the frames a voice turn or Live session reads,
      the timed sound hold in `apply_wheels()`, `CONTEXT_SOUND`, the wheel
      hangover accessor, the `sound` console line, the flag and its tunables.
      The US-G scenarios then check the wheels, requests and utterances, and
      US-G7 gets one.
- [ ] The classifier task from ADR-044 behind `sound-events`, starting in
      `shadow`.
- [ ] The laughter/clapping evidence clause in `speech_evidence.c`, with the
      US-B4 change.
- [ ] After a shadow week: thresholds from the logged scores, then `on`.
- Bench (robocar bench queue): the rhythm and pitch of the alarms at home, from
  their test buttons; a real smoke alarm's T3 at 1, 3 and 6 m with
  the wheels running; false positives per hour with the TV on; core 1 time
  with the classifier running.
