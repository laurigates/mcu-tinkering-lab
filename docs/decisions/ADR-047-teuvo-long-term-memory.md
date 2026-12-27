# ADR-047: Teuvo's Long-Term Memory: a Small Fact Store on the Robot, Archived Over MQTT

**Status**: accepted, steps 1 to 3 built (storage mix decided by Lauri, 2026-11-20, #955; what is
remembered about people, 2026-12-22)
**Date**: 2026-12-22
**Confidence**: 5/10 (the caps and expiry times are guesses, and
`remember` matched 21 of 21 synthetic live runs, none in a real room)
**Extends**: [ADR-039](ADR-039-teuvo-quest-log.md) (moves §6's `remember` out
of the quest log), [ADR-043](ADR-043-robocar-attention-state.md) (the Live
setup snapshot)
**Related**: [ADR-028](ADR-028-teuvo-connectivity-resilience.md) (offline
behaviour), [PRD-015](../requirements/PRD-015-teuvo-for-other-owners.md)
(other owners)

---

## Context

Every Gemini request is stateless (`.claude/rules/stateless-model-gating.md`).
What Teuvo knows is what the firmware stores and puts into the request. On main
at 3fb3db4 that is:

| Kept | Where | Survives a reboot |
|---|---|---|
| Last 4 voice replies, 60 s idle timeout | `voice_history.c`, RAM | no |
| Last 8 lines heard, said and seen, up to 5 min old | `context_core.c`, RAM | no |
| Recently spoken lines (anti-repetition) | `dialogue_style.c`, RAM | no |
| Quests and their notes | `quest_store.c`, SPIFFS, `/quest/log.tsv` | yes |
| Credentials, persona, flags, switches | NVS, 16 KB | yes |

The last two rows changed the question since #955 was written. The quest log
gave the robot a file store, and it remembers what Teuvo *finds*. Nothing yet
remembers what people *tell* him. ADR-039 §6 planned a Live tool,
`remember(text)`, that would write such facts to a standing `talked` quest. It
has not been built.

**Decided on 2026-11-20 (Lauri, #955):** a mix. A small working set on the
robot that works offline, plus a remote archive that can be inspected and
edited. microSD is rejected: the Sense board's slot shares D8–D10 with the I2S
lines to the MAX98357A.

## Decision

Teuvo keeps a list of short facts that people told him, in a file beside the
quest log. Each fact is also a retained MQTT message on the home broker. Voice
conversations read the facts; the camera-driven planner does not.

```
person --speech--> Live session --remember()--> memory_core --> /quest/memory.tsv
                        ^                            |
                        +------ memory clause -------+--> MQTT, one retained topic per fact
```

### 1. What is remembered, and for how long

| Memory | Holds | Kept |
|---|---|---|
| Short-term | The context ring, voice history and recall ring, unchanged | minutes, in RAM |
| Facts (new) | What a person told him: "The plant is called Pekka", "Aino likes the horn" | until it expires, is forgotten or is evicted |
| Discoveries | What he found himself: quest notes (ADR-039) | the quest log's own caps |

A fact is `{id, about, text, told_at, last_told_at}`. `about` is `person`,
`thing`, `place` or `self` (how he should behave). Text is at most 160 bytes,
cleaned by the same rules as quest notes. At most 48 facts are kept.

Raw transcripts, audio and frames are never stored. Conversation summaries
("yesterday we talked about trains") are left out of the first version. They
need a model call after each conversation, and the quest curator's `talked`
trigger (ADR-039 §2) already is that call. Add them there once it exists.

### 2. People

Teuvo remembers about a person only what someone says to him, names included.

**Decided on 2026-12-22 (Lauri):** names and told facts are stored, and they go
to the MQTT archive like any other fact. The options turned down were keeping
facts about people on the robot only, and storing nothing about people.

- **No recognition.** No face or voice is stored, compared or matched to a
  name. This keeps ADR-039's rule. The Robotics-ER terms also require notice,
  consent and minimal collection for people near the robot (PRD-015).
- **No inference.** Nothing seen by the camera becomes a fact about a person.
  Only the Live session has the `remember` tool, and the camera planner is not
  given the facts. A planner holding names and a picture would guess who is in
  view. It still gets the last 5 minutes of conversation through the context
  ring (ADR-043), so a name just spoken can reach it that way.
- **Not for sensitive matters.** The tool's description tells the model not to
  store health, money, passwords or conflicts. This is an instruction, so it
  can fail. The enforced controls are the spoken confirmation (§4), the
  archive a person can read (§3), and expiry (§6).

Teuvo cannot tell who is speaking, so anyone in the room can add or remove a
fact, and any fact can be spoken to anyone.

### 3. Storage

**On the robot: SPIFFS, not NVS.** The November decision named NVS. The NVS
partition is 16 KB and holds the WiFi, MQTT and Gemini credentials, so a full
or worn store there could take the robot offline. The `spiffs` partition is
832 KB, already mounted at `/quest`, and needs no partition change, so robots
updated over the air get it too. 48 facts are about 12 KB.

`memory_core.c` is pure C with an injected clock, like `quest_log_core.c`:
versioned tab-separated lines, a whole-file write through a temporary file and
a rename, and a parser that skips a torn or unknown line. NVS holds only the
`memory off` switch.

**Remote: one retained MQTT message per fact**, on `robocar/memory/<id>`, as
JSON. Compared with a home HTTP service:

| | Retained MQTT | Home HTTP service |
|---|---|---|
| New software to run | none | a service, its storage and its credential |
| Inspect | `mosquitto_sub -t 'robocar/memory/#'` | a page or `curl` |
| Edit | a command on `robocar/commands` | an API or a form |
| Search, history | no | yes |

MQTT is enough for tens of facts. Move to a service when search or history is
wanted; the robot's half stays the same.

- The robot's file is the source of truth. The robot does not subscribe to
  `robocar/memory/#`, so publishing there by hand changes nothing on it.
  Editing goes through the console grammar in §5, which MQTT also carries.
- Facts evicted by the cap stay on the broker with `"archived": true`. Facts
  that expire or are forgotten are deleted there too.
- Facts are published only when broker credentials are set, the condition that
  gives MQTT commands full access. MQTT here is plaintext, so anyone with
  read access to the broker, or to the LAN traffic, can read them.
- Retained messages survive a broker restart only if the broker has
  persistence on. Check this before relying on the archive.

### 4. Who writes, and how it is checked

The Live model writes, through `remember(about, text)`. The firmware decides:

- The tool is declared only when memory is on and its store is mounted.
- At most 3 facts are stored per session.
- A session with no input transcript stores nothing.
- A repeat of a stored fact (the same words, by the Sørensen–Dice check
  `dialogue_style.c` uses) refreshes `last_told_at` and adds nothing.
- The tool result carries the stored text, and the instruction is to say it
  back in a few words. The person hears a mishearing at once and can correct
  it. Device code cannot check a fact against speech it only has as a
  possibly wrong transcript, so this is the check.

`forget(id)` is the second tool. The model picks the id from the memory clause, so a
fact left out of the clause (§5) is deleted with the console command instead.
The old voice turn (`listen`, `voice live off`) can neither read nor write
facts (§5).

Discoveries keep going to the quest log through `log_discovery`. `remember`
no longer needs the standing `talked` quest.

### 5. How facts enter a request

| Request | Gets facts | Why |
|---|---|---|
| Live session setup | yes | It is where people ask |
| Old voice turn | no | It sends a camera frame (§2) |
| Quest curator, when built | yes | "Find the ball Aino lost" needs them |
| Planner | no | It has the camera image (§2), and its prompt is a fixed stack buffer that is already divided up |
| Text to speech | no | It speaks a finished line |

The clause is at most `MEMORY_CLAUSE_MAX` bytes (initially 1024), whole lines
only, most recently told first, `self` facts before the rest. It is labelled as
notes people told him that may be wrong, not as instructions. At 160 bytes a
line, a full store does not fit, so the setup also says how many facts were
left out.

The clause is sent to Google with every session, on the same paid tier as the
room audio. The Live API may bill the setup again on each turn (a forum answer,
not confirmed in Google's pricing), which is why the clause starts small.

Console and MQTT, in one grammar:

| Command | Effect |
|---|---|
| `memory` | count, file size, archive state, on or off |
| `memory list` | every fact with its id and age |
| `memory add <about> <text>` | add one by hand |
| `memory forget <id>` | delete one, on the robot and the broker |
| `memory clear yes` | delete all, on the robot and the broker |
| `memory restore` | load the archive into an empty store |
| `memory off` / `on` | no tool, no clause, no publishing; kept in NVS |

An MQTT command line is capped at 63 bytes, so `memory add` needs a larger
`MQTT_COMMAND_MAX_LEN` or stays serial-only for long texts. All of these need
full MQTT access, `memory list` included, unlike other status commands.

### 6. Forgetting

- **Expiry.** A fact not told again for 180 days is deleted. Expiry waits for a
  synced clock.
- **Cap.** The 49th fact evicts the one told longest ago.
- **On request.** By voice ("forget that"), or with the commands above.
- **Offline deletes.** An id deleted while MQTT is down is kept as a tombstone
  in the file, and its retained message is cleared on the next connection.
- **No silent return.** The robot never loads the archive by itself, so a
  cleared memory cannot come back at a reboot. `memory restore` is explicit.

### 7. Logs

Log lines name a fact's id and length, never its text. This matters because
the last 32 log lines go to GlitchTip after a crash
([ADR-033](ADR-033-robocar-error-reporting.md)). The existing `heard:` and
`said:` lines in `live_session.c` already put conversation text there. Moving
those to debug level is a step below.

### 8. Other owners (PRD-015)

- Memory belongs to the robot and its household. Topics follow the per-device
  root (`teuvo/<id>/memory/…`) once PRD-015 FR-033 lands.
- **New board, same owner:** `memory restore` loads the archive. After FR-033
  the ids differ, so the command takes the old device id.
- **Robot given away:** `reset factory` (FR-032) also erases the memory file
  and clears its archive. Run it before handover, while still on the old
  network.
- **A gifted unit has no broker** by default, so its memory stays on the robot.
- The owner card (FR-035) must say that Teuvo remembers what he is told, for
  how long, and how to clear it.

## Consequences

- Teuvo can use a name or a fact days after hearing it, with the network down
  or the archive missing. Speaking about it still needs Gemini.
- Personal facts now exist in two more places: the robot's unencrypted flash
  and the home broker. Someone holding the robot can read them, as they can
  the credentials.
- Anyone in the room can teach him something false or rude. He repeats it when
  storing it, and it stays until forgotten or expired.
- Each Live setup grows by up to 1 KB of text.
- Quests and memory share one partition. The combined worst case is well under
  its size.

## Alternatives considered

- **NVS for the facts:** rejected in §3.
- **microSD:** rejected by the pin conflict (#955).
- **Quest notes only, as ADR-039 §6 planned:** a fact such as a name belongs to
  no quest, quest pruning would delete it, and the planner reads quest notes
  beside the camera image.
- **Archive as the source of truth:** Teuvo would forget everything whenever
  the broker is down.
- **On-device rules that extract facts from transcripts:** Finnish speech with
  transcription errors is a poor fit for pattern rules.
- **Embedding search over a large store:** unnecessary for 48 facts.

## Implementation order

Each step is one PR. An item becomes an issue when someone starts it
(`.claude/rules/issue-hygiene.md`, rule 4).

- [x] 1. `memory_core.c` with host tests: caps, near-repeat refresh, expiry,
      eviction, tombstones, a file cut at every byte. The store, and the
      `memory` commands without `restore`. No model involvement.
- [x] 2. The memory clause in the Live setup.
- [x] 3. `remember` and `forget` in Live, with the per-session cap, and
      `live-probe` cases: stores when told, stays quiet in ordinary talk, says
      the fact back. `heard:` and `said:` move to debug level.
- [ ] 4. The MQTT archive, tombstone clearing and `memory restore`.
- [ ] 5. With the quest curator: facts in its request, and conversation
      summaries.

Bench lines for steps 2–4 go on #1292 with their PRs.

## Step 1 as built (2026-12-22)

What the text above left open or had differently:

- **A repeat means the same words, not nearly the same.** §4 said near-repeat.
  At the 70 % used for quest notes, "The plant is called Ville" counts as a
  repeat of "The plant is called Pekka", so the correction would be dropped and
  the wrong name refreshed. The threshold is 100 %, and the repeat takes the new
  wording. A reworded fact therefore takes a second slot, and a corrected one
  leaves the old fact beside it. Step 3's tool instruction should tell the model
  to `forget` the fact it corrects.
- **Eviction goes by order, not by time.** Facts are kept in the order they were
  last told, so the cap works before the clock has synced.
- **A fact told before the sync is dated at the sync**, so it can expire.
- **A tombstone is left only for a fact marked archived.** Nothing marks one
  until step 4, so none are written yet. Archived facts plus tombstones are held
  to 48, so a deletion always has room for its tombstone.
- **Ids are never restarted**, `memory clear yes` included.
- **For step 4:** the robot keeps no record of an evicted fact, whose message
  stays on the broker. `memory clear yes` has to clear those too, for example by
  clearing every id below `next_id`.
- **Console lines are redacted in the log.** §7 covered the store's own lines,
  but a typed `memory add` was echoed as `Serial cmd:` or `Received command:`,
  and those lines reach GlitchTip too.
- **MQTT accepts ASCII only**, up to 63 bytes, so facts with ä or ö are added on
  serial. The serial line holds 126 bytes.
- **`memory off` changes nothing yet** besides the status line, since the tool,
  the clause and publishing are later steps.

## Steps 2 and 3 as built (2026-12-24)

- **The old voice turn gets no facts** (changed 2026-12-25). It sends a camera
  frame, so §2's reason for keeping facts from the planner applies to it too. §5
  first gave it the facts. An instruction not to guess who is in view would not
  have been a control, so the frame stays and the facts are left out.
  A Live answer can quote a fact, so Live answers no longer go into the voice
  history, which that turn sends as well. After a Live session it does not know
  what Teuvo just said.
- **What is said in Live can still reach a request with a frame**, in three
  ways:
  - The context ring gives the planner the last lines of the conversation for up
    to 5 minutes (ADR-043).
  - The planner's "you have already said these" list holds the last 5 lines
    Teuvo spoke, Live answers included, however old they are.
  - The Live model writes the question that `describe_view` sends with a frame,
    and can put a name in it.
- **A conversation that cannot store says so.** The old voice turn, and a Live
  session with memory off, are told to refuse a "remember this" instead of
  promising it.
- **A correction is one call** (changed 2026-12-27): `remember` has an optional
  `replaces`, the number of the wrong note, and rewrites that note. It was a
  `remember` and a `forget`, and in the first live run the model only called
  `forget`, 3 times in 3, which lost the fact. A correction does not count
  toward the 3 facts of a session.
- **A model that still uses both tools cannot lose both versions.** Until the
  person speaks again, `forget` is refused for a note that `remember` just wrote
  and after a `remember` that stored nothing. Forgetting a note makes room for
  one more, so forgetting first also works after 3 facts.
- **Several calls in one message** are answered together, up to 8. The firmware
  used to read only the first and would have left the model waiting.
- **When to call is in the system instruction**, not only in the tool
  descriptions. With the descriptions alone the model stored no name it was told
  in passing (0 of 3). Google's Live API guidance also says to state the
  conditions. With both, the second live run matched 21 of 21 (2026-12-27).
- **`forget` takes only a note this session was shown** in the clause or stored
  itself. Another id is a guess, and a deletion cannot be undone. The answer
  quotes the deleted text, so the person can tell it again.
- **The transcript can come after the tool call**: the API gives no order
  between them. A memory call waits up to 1.5 s for the first transcript before
  it is refused. The rule covers `forget` too.
- **A repeat does not count** toward the 3 facts of a session.
- **`heard:` and `said:` are compiled out** at the default log level. An INFO
  line gives their lengths, and `voice` prints the last lines said. The "recent
  context" line at session start printed the same words and now gives a length.
- **Still logged at INFO:** what the old voice turn and the planner say, in
  `listen: … reply=`, `spoke … ` and `Speech:`. Neither has the facts, but they
  can repeat what someone just said. The twin's log converter reads those lines.

## Open questions

1. Do 48 facts, 180 days and 1 KB suit a real household? Set them from a month
   of use.
2. Does the Live model call `remember` only when told something worth keeping?
   In the first run of `just robocar::live-probe-memory` (2026-12-27) it stored
   nothing in ordinary talk (6 of 6) and what it was asked to (3 of 3), but not a
   name told in passing (0 of 3). With the conditions in the system instruction
   it did all three (21 of 21). A real room is still untested. If it stores too
   much there, offer the tool only after an explicit "remember this".
3. Is persistence on in the home broker?
