# Documentation

Project documentation, architecture decisions, and development planning for
MCU Tinkering Lab.

## Structure

```
docs/
├── decisions/            # Architecture Decision Records (ADR-NNN-*.md)
├── requirements/         # Product Requirements Documents (PRD-NNN-*.md)
├── prompts/              # Product Requirement Prompts + implementation plans
├── reference/
│   ├── boards/           # Board profiles (ESP32 variants, STM32, Orange Pi, etc.)
│   ├── datasheets/       # Vendor datasheets for components
│   └── parts/            # Parts registry: hardware.toml pin names -> KiCad symbol pins
├── assets/               # README banner and social preview (`just brand-assets`)
├── schematics/           # Text-defined circuit schematics (Schemdraw)
├── thinkpack/            # ThinkPack user guides
├── flasher/              # Browser-based ESP Web Tools firmware flasher (GitHub Pages)
├── site/                 # Project pages published next to the flasher (GitHub Pages)
└── blueprint/            # Blueprint manifest + feature tracker (tool-generated)
```

## Document types

| Type | Directory | Filename convention |
|------|-----------|---------------------|
| ADR  | `docs/decisions/`    | `ADR-NNN-slug.md` |
| PRD  | `docs/requirements/` | `PRD-NNN-slug.md` |
| PRP  | `docs/prompts/`      | `feature-slug.md` |

## ADRs (Architecture Decision Records)

See `decisions/` for the full list. Use sequential numbering: `ADR-001`,
`ADR-002`, etc. Number a new ADR one above the highest `ADR-NNN-*.md` already
in `decisions/`.

## PRDs (Product Requirements Documents)

See `requirements/` for the full list. Covers robocar, IT troubleshooter,
Xbox bridge, NFC scavenger hunt, audiobook player, gamepad synth, thinkpack,
melody detector, balancebot.

## PRPs (Product Requirement Prompts)

See `prompts/` for active/planned implementation prompts: HIL testing,
host-based unit tests, SLAM, hierarchical AI controller, OTA plan, melody
detector.

## Project pages (GitHub Pages)

Each folder under `site/` is published at
`https://laurigates.github.io/mcu-tinkering-lab/<folder>/`, next to the
flasher. `site/robocar/` is the robocar hardware story and `site/balancebot/`
the balancebot story: each one self-contained `index.html` with its images in
`img/`. `site/radio/` is the radio-hacking story (a guest page for the
separate [laurigates/radio-hacking](https://github.com/laurigates/radio-hacking)
project); it is a self-contained `index.html` with inline SVG and teardown
photos in `img/`. Never add a top-level `site/index.html`; it would replace the
flasher page.

Pages are published by the `assemble-and-deploy` job of
`.github/workflows/build-firmware.yml`, which runs on every release. To
publish an edit without waiting for one, run that workflow from `main` with
`workflow_dispatch` and the latest release tag; it rebuilds that tag's
firmware and takes the pages from `main`.

To continue a story, add a chapter `<section>` with five
`<div class="t" data-l="1..5">` depth variants, keep photos under 500 KB (the
`check-added-large-files` hook), strip EXIF location data before committing a
photo, and update the "Status as of" date in the footer.

## Cross-references

Link related documents with relative paths, e.g.:

```markdown
See [ADR-001: Monorepo Structure](../decisions/ADR-001-monorepo-structure.md)
```
