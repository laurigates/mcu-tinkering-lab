# Gemini Live API probe (issue #619)

A workstation-only probe of the Gemini Live API (`BidiGenerateContent` over a
WebSocket), run before any firmware is written for real-time conversation. It
opens one session as Teuvo, streams one spoken question at real-time pace, and
records what comes back. No board is involved.

```bash
just robocar::live-probe-models   # Live models the key can reach (1 ListModels call)
just robocar::live-probe          # synthesise the question, run one session on gemini-3.8-live
just robocar::live-probe clip=/path/to/any-16bit.wav
just robocar::live-probe model=gemini-3.1-flash-live-preview
just robocar::live-probe-memory   # does it store what it should? (§ Memory cases)
just robocar::live-probe-test     # offline tests, no key or network
```

Outputs land in the repo's `tmp/live-probe/`, uncommitted like the other voice
recipes' output: `question.wav` (the rendered
prompt, reused on later runs), `report.json`, and `reply.wav` — the last only
when every reply chunk declared the same rate, since a WAV at a guessed rate
plays back pitch-shifted.

## Interactive play

`play.py` turns the probe into a play session. Teuvo watches through a
workstation camera, listens on its mic and talks through its speaker while a
child plays. Every session leaves a transcript to tune the game against. Tool
calls are answered by a stub and logged, unless `--robot` sends them to the
real robot (below).

```bash
just robocar::live-play-devices                       # camera and audio indices
just robocar::live-play                               # building game, built-in camera
just robocar::live-play moomins 2                     # Moomin game, Desk View camera
just robocar::live-play building 0 gemini-3.8-live --barge-in   # headphones: never mute the mic
```

The session ends on Ctrl-C, on `--max-minutes` (default 10), or on the server's
`GoAway`. Each run writes `tmp/live-probe/play/<UTC stamp>-<game>/`:

| File | Contents |
|---|---|
| `transcript.md` | Who said what and when, heartbeats, tool calls. Read this first |
| `instruction.txt` | The exact system instruction sent |
| `session.json` | Duration, end reason, heartbeat, turn and tool-call counts, last usage |
| `events.jsonl` | Every logged event, for scripts |
| `frames/` | Each JPEG sent, numbered as in the transcript |
| `teuvo.wav`, `mic.wav` | Teuvo's audio (24 kHz) and what the mic sent (16 kHz) |

### How a session works

- **Instruction**: the persona from `main/voice_persona_table.c` (as in the latency
  probe), then `games/register.fi.txt`, then the game's `prompt`. The register
  covers how Teuvo plays in every game: short lines, the child leads, he
  comments only on what is visible, and he calls `wait` when nothing is new.
- **Games** are TOML files in `games/` with `title`, `prompt`, `heartbeat` and
  `opening`, and optionally `drive = true` (offer the `drive` tool) and
  `heartbeat_s`. A new game is a new file. Set `drive` only for a game played on
  the floor: the building and Moomin games run on a table.
- **Frames** go in at 1 per second, the documented video rate. A frame alone
  never starts a reply. The game's `heartbeat` text goes out at most every
  `--heartbeat-s` (8 s), and only after `--quiet-s` (2.5 s) of silence from
  both sides. It is never sent while Teuvo is talking, since a prompt during
  generation cancels it.
- **Silence is a tool call.** `wait` lets Teuvo answer a heartbeat by saying
  nothing. With proactive audio and "stay silent" in the prompt alone, a
  30-second run on 2026-11-16 with nothing in view drew a spoken reply to 4 of
  4 heartbeats, one of them about a tower that was not there. With `wait`, a
  45-second run gave the greeting and then answered 4 of 4 heartbeats with
  `wait`.
- **Tools**: `wait`, `look(pan_deg, tilt_deg)`, `sound(name)` and, in a game
  that asks for it, `drive(direction, seconds)`. The sound
  names are extracted from `main/sound_clips_core.c`. All of them are
  `NON_BLOCKING`, and the stub's answers go back with `SILENT` scheduling so
  Teuvo does not talk about them.
- **Echo**: the mic is muted from Teuvo's first reply sample until
  `--hangover-ms` (400 ms) after the last one, so laptop speakers do not make
  him interrupt himself. `--barge-in` turns that off.
- **Session length**: context-window compression is on. Without it an
  audio+video session ends after 2 minutes.
- **Off by default**: `enable_affective_dialog`. The docs list it for
  `gemini-3.8-live`, but on 2026-11-16 it closed the session with 1007
  "invalid argument" on both v1beta and v1alpha. A bisect that kept every other
  field showed it alone causes the close. `--affective-dialog` turns it on, to
  re-check after a model or google-genai update (#1209).

### Playing with the real robot

```bash
just robocar::live-play-robot                          # hide-and-seek, built-in camera
just robocar::live-play-robot hide-and-seek http://<phone>:8080/video gemini-3.8-live --camera-on-robot
```

`--robot` (`robot.py`, #1208) turns each tool call into a console line on
`robocar/commands`. It needs the three `ROBOCAR_MQTT_*` settings
`just robocar::cmd` uses, and a robot with a broker login: without one the topic
is read-only. The session refuses to start if the robot has not published its
status within 10 s or reports `mqtt_commands=read-only`.

| Tool | Lines sent | Limit |
|---|---|---|
| `drive` | `forward`, `backward`, `rotate_ccw`, `rotate_cw`, `stop` | 0.2 to 2 s per call. The word is repeated every 0.5 s, because the firmware holds it for 1 s; if the link drops, the wheels stop within that second |
| `look` | `servo pan <deg>`, `servo tilt <deg>` | Clamped to the firmware's travel limits. Renewed every 20 s, before the 30 s head lease ends |
| `sound` | `sound <clip>` | The mic is muted for 2 s, since the clip plays on the robot |

- **Reflexes stay in charge.** Movement goes through `dispatch_movement()`, so
  the obstacle and cliff reflexes still hold the wheels. The tool result can say
  only that a line was sent, not that the robot moved.
- **An interruption stops the wheels.** With the default half-duplex mic a child
  is not heard while Teuvo talks, so "seis!" works then only with `--barge-in`.
- **The robot's own mind is paused.** At the start the session sends `voice vad
  off`, `voice live stop` and `plan requests 1`. Without them the robot would
  answer the child itself and its planner would drive between play's movements.
  A robot that has just booted can still make one planner request. At the end it
  sends `plan requests 500` (the firmware default), `plan resume` and `voice vad
  on`. If you run with another ceiling, for example from a flag, pass
  `--planner-requests <n>`. After a crash of `play.py`, reboot the robot to get
  the normal settings back.
- **Teuvo's voice** still comes from the workstation's speaker, and he listens
  through its mic. Only sound clips play on the robot.
- **The camera is not Teuvo's own yet.** The firmware sends no video over the
  network; `snap` works over USB only. By default the frames come from the
  workstation's camera, and the instruction tells Teuvo that it stands still in
  the room. `--camera` also takes a stream URL, so a phone or a `cam-webserver`
  board fixed to the robot can stand in; add `--camera-on-robot` with it.

Not yet tried with a real robot or a live session: whether 1 frame per second is
enough for searching while driving.

### When Teuvo answers something nobody said

A run on 2026-11-16 transcribed "안녕 하세요" and "León" with nobody talking
(#1209). A [forum report](https://discuss.ai.google.dev/t/gemini-3-8-live-hallucinates-user-speech-que-when-nobody-has-said-anything-3-1-does-not/191293)
from 2026-10-22 describes the same on `gemini-3.8-live`: 450 ms of quiet
background sound gave a one-word phantom in 3 of 3 runs, and in 0 of 3 on
`gemini-3.1-flash-live-preview`. Low start sensitivity stopped it there (0 of 9)
but also dropped short real words such as "Hey" (2 of 2). A child's "joo" may go
the same way, so the default is unchanged and these are options:

| Option | Live API field |
|---|---|
| `--start-sensitivity low\|high` | `start_of_speech_sensitivity` |
| `--end-sensitivity low\|high` | `end_of_speech_sensitivity` |
| `--vad-prefix-ms <n>` | `prefix_padding_ms` |
| `--vad-silence-ms <n>` | `silence_duration_ms` |

Pass them through the recipe's `args`. To tell speaker leakage from room noise,
compare a run on speakers with one on headphones, both without talking:

```bash
just robocar::live-play building 0 gemini-3.8-live "--max-minutes 1"
just robocar::live-play building 0 gemini-3.8-live "--max-minutes 1 --barge-in"   # headphones
just robocar::live-play building 0 gemini-3.8-live "--max-minutes 1 --start-sensitivity low"
```

A phantom shows as a **Lapsi** line in `transcript.md`; `mic.wav` holds what was
sent, and `session.json` records the detection settings.

## Memory cases

`memory_probe.py` checks when the Live model calls `remember` and `forget`
([ADR-047](../../../../../docs/decisions/ADR-047-teuvo-long-term-memory.md)
step 3): it stores what it is told, stays quiet in ordinary talk, and says the
fact back.

```bash
just robocar::live-probe-memory                          # 7 cases, 3 sessions each
just robocar::live-probe-memory 1 "--case small-talk"    # one session of one case
```

Each case in `memory_cases.json` has a Finnish sentence, the facts Teuvo already
has, the calls expected (`forget 2` and `remember 2` name the note deleted or corrected,
`remember+` is one or more, `or_calls` is another set that is as good) and words the reply must
contain. The setup and the tool answers come from the firmware's own C, built
from `test/live_memory_host.c` (cJSON needed, as for `just robocar::test`). Each
run prints what was heard and said, and `memory-report.json` in
`tmp/live-probe/memory/` has the details. The recipe fails when a run does not
match, which with a model is a rate to judge rather than a broken build.

The clips are one synthetic adult voice in a quiet room.

| Run | Matched | Misses |
|---|---|---|
| 2026-12-27, `gemini-3.8-live`, call conditions only in the tool descriptions | 14 of 21 | a correction only called `forget` (3 of 3), a name told in passing was not stored (3 of 3), a stored fact was not said back (1 of 3) |
| 2026-12-27, the conditions also in the system instruction (`MEMORY_STORE_LINE`), `remember` with `replaces` | 21 of 21 | none; `forget` was confirmed without naming the fact in 2 of 3, which no case checks |

The transcripts missed words in both runs ("ei", "Teuvo", "kylmä" heard as
"kuuma"), which is why he says each stored fact back.

## What it measures

| `report.json` field | Meaning |
|---|---|
| `model` | The Live model used, checked against ListModels — see below |
| `connect_ms` | Connect start → the SDK's `connect()` returning, which it does after `setupComplete`. `connect_to_setup_complete_ms` stays `None` on a live run, because the SDK consumes that message itself |
| `first_audio_after_speech_end_ms` | Last clip sample sent → first reply audio byte. The number a listener feels |
| `first_audio_after_stream_end_ms` | Same, from `audio_stream_end` (after the trailing silence) |
| `turn_complete_after_speech_end_ms` | End of speech → `turnComplete` |
| `output_mime_types`, `output_rate_hz` | As sent by the server, never assumed. `None` if chunks disagree |
| `arrival_rtf` | Reply audio seconds ÷ wall-clock seconds it took to arrive. Below 1.0 the device would need a preroll gate, as the TTS path has |
| `input_transcription`, `output_transcription` | What the model heard, and what it said |
| `usage_last` | The session's last `usageMetadata` (token counts). The probe keeps reading for 1.5 s after `turnComplete`, because the docs do not promise usage arrives before it |
| `go_away_time_left` | Set if the server announced a connection end |

Three choices make the latency number mean something:

- **The clip is streamed in 100 ms chunks at wall-clock pace**, then 800 ms of
  silence (`--tail-silence-ms`) and `audio_stream_end`. That is the shape the
  firmware would send from the microphone, so the server's voice-activity
  detector sees what it would see from the robot.
- **Latency is measured from the end of the speech**, not the end of the stream.
  The silence is for the server's VAD; the listener has been waiting since they
  stopped talking.
- **Input is resampled to 16 kHz mono 16-bit PCM** (`audio/pcm;rate=16000`). A
  16 kHz `mic dump` capture (via `tools/decode-mic-dump.py`) passes through
  unchanged.

**The model id is checked, never assumed.** The probe calls ListModels, keeps
the models that support `bidiGenerateContent`, drops the single-purpose ones
(translate, transcribe), and refuses to guess when more than one conversational
model remains. Seven remained on 2026-11-07, so the recipe passes
`model=gemini-3.8-live`; a retired id fails with the list instead of an opaque
connect error. Rule: `.claude/rules/gemini-api.md` §1.

**The persona is extracted, not retyped**: name, voice, `text_brief` and
`tts_style` of `[VOICE_PERSONA_FI_1950]` come out of `main/voice_persona_table.c`
with the style sweep's C-literal reader, and become the session's system
instruction. Native-audio Live models pick the output language themselves and
take no `language_code`, so the instruction also says to answer in Finnish.
Whether the 1950s delivery survives that move is a listening judgement on
`reply.wav`.

## Facts from the documentation (2026-10-04)

From the Gemini API Live guides, read through the `gemini-api-docs` MCP server:

- Audio is raw little-endian 16-bit PCM both ways. Input is natively 16 kHz;
  **output is always 24 kHz** — the same rate as the TTS path and its ring.
- Without context-window compression, audio-only sessions are limited to
  **15 minutes** and audio+video sessions to **2 minutes**. A connection lasts
  about **10 minutes** and is preceded by a `GoAway` message; session
  resumption carries a session across connections.
- Context window: 128k tokens for native-audio models. Audio accumulates at
  about 25 tokens per second, and billing compounds over the active context,
  which is why the firmware should open a session per conversation and close
  it when idle.
- The guides' current conversational model is `gemini-3.1-flash-live-preview`
  (deprecations table: no shutdown date announced). Affective dialog and
  proactive audio are documented as unsupported on it. Thinking defaults to
  `minimal` for latency.
- Free-tier quotas are not published in the docs; the rate-limits page points
  to AI Studio (`aistudio.google.com/rate-limit`), per project and tier.

## Measured (2026-11-07)

Run from a Claude Code cloud container, not the workstation, so `connect_ms`
and the latencies include that network path. The clip is `question.fi.json`
rendered by `gemini-3.8-flash-tts` (voice Kore, 3.44 s); the session voice is
the persona's own, Schedar. Reports were kept in `tmp/live-probe/` and are
not committed.

| Model | Tail silence | First audio after speech end | After `audio_stream_end` | Reply | `arrival_rtf` | Thinking tokens |
|---|---|---|---|---|---|---|
| `gemini-3.8-live` | 800 ms | 1112 ms | 204 ms | 9.29 s | 6.17 | 95 |
| `gemini-3.8-live` | 800 ms (recipe) | 1199 ms | 292 ms | 5.18 s | 7.87 | 105 |
| `gemini-3.8-live` | 3000 ms | 1432 ms | −1705 ms | 5.64 s | 6.75 | 256 |
| `gemini-3.1-flash-live-preview` | 3000 ms | 1301 ms | −1835 ms | 22.43 s | 4.03 | — |

- **Model.** ListModels offered seven conversational Live models:
  `gemini-3.8-live`, `gemini-3.8-live-extended-thinking`,
  `gemini-3.1-flash-live-preview`, three `gemini-2.5-flash-native-audio-*`, and
  `gemini-robotics-er-2-streaming-preview`. The last refuses an `AUDIO`
  response (close code 1007, "The requested combination of response modalities
  (AUDIO) is not supported"), so it cannot be the voice; it is a candidate for
  a streaming planner. `gemini-3.8-live` kept to "lyhyesti" (5–9 s replies);
  the 3.1 preview answered for 22 s and did not think.
- **Latency.** The server's own VAD ends the turn: with 3 s of trailing
  silence the first audio arrived 1.7 s *before* `audio_stream_end` was sent.
  End of speech to first audio is 1.1–1.4 s on both models, against 11–15 s on
  the current record → `generateContent` → TTS path (#948). `connect_ms` was
  504 ms.
- **Format.** `audio/pcm;rate=24000` in every chunk: the TTS ring's rate. It
  arrives 4–8× faster than it plays, so the device's preroll gate is not on the
  critical path.
- **Tokens.** `gemini-3.8-live`: 630 text tokens for the system instruction,
  255 audio tokens for the 3.44 s clip (the same with 0.8 s or 3 s of trailing
  silence, so post-VAD silence was not counted), and about 25.6 output audio
  tokens per second (238 for 9.29 s). The 3.1 preview counted 456 and 349.
  No `GoAway` arrived in these short sessions.
- **Persona.** Every 3.8 reply was Finnish, in the persona's register
  ("automobiili", "palveluksessanne", "herrasmiesmäinen", formal "Teidät"),
  for example: "Minä olen Teuvo, mekaanisella älyllä varustettu automobiili ja
  palveluksessanne maanteiden pitkillä taipaleilla." The input transcription
  rendered "Hei" as "Hey". Whether the delivery (enunciation, tempo) carried
  over is a listening judgement on `reply.wav`, not yet made.
- **Quota.** Not measured: the runs used a temporary key whose tier is not
  known here.
