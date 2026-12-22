---
reviewed: 2026-10-13
paths:
  - 'docs/schematics/**'
  - 'docs/decisions/ADR-021-*'
wrong-claims: []
---
# Schematic Layout: What Is Hand-Authored, and What a Symbol Change Touches

Placement of components in `docs/schematics/circuits/*.py` is hand-authored on
purpose. The router draws wires; it does not place parts. What is generated is
the pin labels, the physical pad order and the net endpoints, read from the
hardware join at render time. The split is ADR-021 § "What stays
hand-authored" (`docs/decisions/ADR-021-hardware-source-of-truth.md`); the
router and its tests are in `docs/schematics/README.md`.

Symbol geometry in `docs/schematics/components.py` (size, pin positions,
padding) is coupled to the test fixtures in `test_routing.py` and to the
`total_length` pin on `robocar` in the same file. After touching
`components.py`, run both:

```sh
just schematics::test
just schematics::metrics
```

A render rasterises a PNG only when its SVG changed or the PNG is missing,
and always in DejaVu Sans, refusing a host that lacks it (#729; the README's
"PNG typeface and bytes"). Before that, a local render rewrote every PNG with
the host's encoder and `sans` face. Use `just schematics::render-one <name>`
for single-circuit work. CI diffs only the SVGs.
