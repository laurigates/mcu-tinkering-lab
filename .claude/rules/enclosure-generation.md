---
reviewed: 2026-12-25
paths:
  - 'tools/enclosure/**'
  - 'packages/**/hardware/enclosure/**'
wrong-claims: []
---
# Carrier Cases: Use the `enclosure-cad` Skill

Cases are generated from the committed board by `tools/enclosure`
(build123d). The workflow, the gates and the traps are in the
`enclosure-cad` skill (`.claude/skills/enclosure-cad/`). Four matter at edit
time:

1. **Never import build123d under `tools/kicad`.** Its tests run on
   stdlib-only Python in CI and pre-commit.
2. **Read geometry from the board, not from a copy.** Positions and holes come
   from the `.kicad_pcb`, heights from the STEP; only parts with no 3D model
   get an `enclosure.toml` height, with its `source`.
3. **`just enclosure::gen` must exit 0.** It fails on a clash with the board, a
   wall under 2.0 mm, a board that no lift or tilt gets into the case, or a
   board screw no screwdriver can reach; JLC3DP's own upload check is not a
   substitute. `just enclosure::sequence` animates the motions it found.
4. **Name the parts that run hot in `vents`.** The case resin softens at about
   50–65 °C; the skill's "Heat" section says what to vent and measure.
