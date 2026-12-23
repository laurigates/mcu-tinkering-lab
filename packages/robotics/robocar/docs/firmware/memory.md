# Memory: what people told Teuvo

Short facts a person told him, kept on the robot
([ADR-047](../../../../../docs/decisions/ADR-047-teuvo-long-term-memory.md)).
What he finds himself goes to the quest log instead
([planner.md](planner.md#quest-log)).

Only step 1 is built: the store and the `memory` command
([console-and-mqtt.md](console-and-mqtt.md)). No Gemini request carries a fact
and no tool stores one yet, and there is no archive on the broker.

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
- **`memory off`** is kept in NVS. It will stop the Live tool, the prompt clause
  and publishing as those steps land. Today nothing reads it but the status
  line, and `memory add` still works.
- **Archive bookkeeping** is in the core for step 4: a fact marked archived
  leaves a tombstone when deleted, and ids are never restarted. Nothing marks a
  fact archived yet.

`test_memory_core.c` holds the caps, repeats, expiry, tombstones and a file cut
at every byte. `test_store_file.c` holds the file states a power loss leaves.

## Don't

- Don't log a fact's text; log its id. The last log lines go to GlitchTip after
  a crash. A console or MQTT line is logged through `console_cmd_log_text()`,
  which redacts every `memory` line.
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
