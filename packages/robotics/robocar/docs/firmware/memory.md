# Memory: what people told Teuvo

Short facts a person told him, kept on the robot
([ADR-047](../../../../../docs/decisions/ADR-047-teuvo-long-term-memory.md)).
What he finds himself goes to the quest log instead
([planner.md](planner.md#quest-log)).

Only a Live session reads, stores and deletes them. The planner and the old voice
turn send a camera frame, so they never get them. There is no archive on the
broker yet (step 4).

## In a conversation

- **The clause** (`memory_voice_clause()`) is part of the Live setup: `self` facts first, then the rest, most
  recently told first, whole lines up to 1 kB, then how many were left out. It
  labels them as notes that may be wrong and that do not say who is present.
- **`remember(about, text, replaces)`** and **`forget(id)`** are declared in the Live setup
  when memory is on and its file is mounted. Both block, and the answer carries
  the text so that Teuvo says it back and a mishearing is heard at once.
- **Refused:** a call in a session with no input transcript (it waits 1.5 s for
  one), a 4th new fact in one session, and `forget` for a note that session was
  not shown. Use `memory forget <id>` for those.
- **A correction** is a `remember` with the wrong note's number in `replaces`: the
  note is rewritten under that number. If the model calls `forget` as well, then
  until the person speaks again it keeps a note that `remember` just wrote, and every note after a
  `remember` that stored nothing. A forgotten note makes room for a new fact.
- **When to call** is said in the system instruction (`MEMORY_STORE_LINE`) as well
  as in the tool descriptions. The descriptions alone were not enough in a live
  run (2026-12-27).
- **Without the tools** (the old voice turn, or memory off) the instruction says
  that he cannot store anything, so he does not promise it.
- The rules are in `memory_voice_core.c`; `memory_store_voice_*()` adds the lock
  and logs ids. `just robocar::live-probe-memory` checks when a live model calls
  the tools ([live-probe README](../../tools/live-probe/README.md#memory-cases)).

## The store

- **Records** live in `memory_core.c`, pure C with an injected clock: at most
  48 facts of 160 bytes, each about a `person`, `thing`, `place` or `self` (how
  he should behave). Facts are kept in the order they were last told. The 49th
  evicts the one told longest ago.
- **A repeat** is the same words, ignoring order, ASCII case and punctuation. It
  refreshes the stored fact and takes the new wording. Anything else is a new
  fact, so a correction ("The plant is called Ville") does not replace the old
  one: forget that by id.
- **Expiry** deletes a fact not told again for 180 days, once the clock is
  synced. A fact told before the sync is dated at the sync. It runs each time
  the store is locked and once an hour.
- **The file** is `/quest/memory.tsv` on the `spiffs` partition, in the quest
  log's format and written the same way (`store_file.c`). `quest_store.c`'s task
  mounts the partition and does the flash work for both files, so memory adds no
  task. A failed write is retried at the next change or within an hour.
- **`memory off`** is kept in NVS. It takes the clause and the tools out of
  conversations, a running one included for the tools. `memory add` still works.
- **Archive bookkeeping** is in the core for step 4: a fact marked archived
  leaves a tombstone when deleted, and ids are never restarted. Nothing marks a
  fact archived yet.

`test_memory_core.c` holds the caps, repeats, expiry, tombstones and a file cut
at every byte, and `test_memory_voice_core.c` the clause and the tools' rules.
`test_store_file.c` holds the file states a power loss leaves.

## Don't

- Don't log a fact's text; log its id. The last log lines go to GlitchTip after
  a crash. A console or MQTT line is logged through `console_cmd_log_text()`,
  which redacts every `memory` line.
- Don't raise `heard:`, `said:` or the tools' texts above debug level: they quote
  what people say. `voice` prints the last lines instead.
- Don't add `memory` to the MQTT read-only list. Even the bare form stays behind
  broker credentials (ADR-047 §5).
- Don't lower `MEMORY_REPEAT_PCT` to the thresholds speech and quest notes use.
  At 70 %, "The plant is called Ville" counts as a repeat of "The plant is
  called Pekka" and the correction is lost
  (`a_correction_is_not_taken_for_a_repeat`).
- Don't restart the ids on `memory clear`. A reused id would overwrite another
  fact's archived message.
- Don't give facts to the planner. It has the camera image, and would guess who
  is in view (ADR-047 §2).
