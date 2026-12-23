# Teuvo upgrade plans

One directory per commissioned plan, `<code>-<slug>/`, written by
`.github/workflows/teuvo-plan.yml` and opened as a draft PR
([PRD-014](../../../../docs/requirements/PRD-014-teuvo-sponsored-upgrades.md)
FR-028, FR-029). A plan is documents only. It changes no firmware and no board,
and its PR stays a draft until the upgrade is built or dropped.

`lead-times.csv` holds one row per real parts order, so that ETAs can come from
measurements (FR-031).

## Files

| File | Written by | Holds |
|---|---|---|
| `REQUEST.txt` | the workflow | The request, as Lauri approved it. Not edited |
| `README.md` | Claude | The plan, in the sections below |
| `parts.csv` | Claude, then the pricing step | What to buy |
| `cost.csv` | Claude | What the build costs |
| `renders/*.svg` | Claude, optional | A block diagram |

Anything else in the directory fails the run. A drawing's name is `a-z`, `0-9`,
`_` and `-`. It holds shapes, text, markers, gradients and `<style>` only: no
links, images, scripts or animation, and no reference that leaves the file.

## `README.md`

A title, then exactly these sections, in this order:

```markdown
# <code>: <what it adds>

## Request
## What changes
## Pins and channels
## Power budget
## Gates
## Lead time
## Lauri's checklist
## Open questions
```

- **Request.** What was asked, in one or two sentences, and how it was read.
- **What changes.** Hardware, firmware modules and printed parts, each with the
  file or board it touches, and a table of the parts.
- **Pins and channels.** Every pin, TCA9548A channel, PCA9685 channel and
  MCP23017 pin the upgrade uses, checked against
  [`pin_config.h`](../main/pin_config.h), which says what is free today. Say so
  when nothing suitable is free.
- **Power budget.** Current per rail, typical and peak, against
  [`power-stage-checklist.md`](../../../../.claude/rules/power-stage-checklist.md).
  Lauri signs it off before layout.
- **Gates.** A table of gate, state and who clears it: KiCad-free CI, local KiCad
  gates, layout review, power budget sign-off, physical checks still owed.
- **Lead time.** Per supplier, from `lead-times.csv` where it has rows, else the
  bands in PRD-014 FR-031, marked as estimates.
- **Lauri's checklist.** What only Lauri can do, in order.
- **Open questions.** What the plan could not settle. Write "None" if so.

State what was checked and what is assumed. No names, e-mail addresses or other
personal details, anywhere.

In both CSV files no cell may start with `=`, `+`, `-` or `@`, because a
spreadsheet runs it as a formula. Write `5 V supply`, not `+5 V supply`, and
`negative 5 V`, not `-5 V`. One such cell fails the run.

## `parts.csv`

```csv
ref,qty,source,description
U1,1,C468250,"Buck converter, 5 V 3 A"
M1,2,https://www.aliexpress.com/item/1005001234567890.html,MG90S servo
```

`qty` is per board. `source` is an LCSC number, or an `https://` listing for a
part JLCPCB does not sell. Prices are left out: the workflow adds `class`,
`stock`, `unit_price_usd`, `status` and `priced_on` from JLCPCB, and marks a row
it cannot price `unpriced`. While a row is unpriced, no total is quoted.

## `cost.csv`

```csv
item,quantity,amount,currency,label,source,date
boards,5,,,,,
PCBA setup,1,7.33,EUR,estimate,jlcpcb-order skill,2026-10-22
```

- One `boards` row gives the board quantity the parts are priced at, a whole
  number. A plan without a board says 1.
- Every other row has an amount as a plain number, `estimate` or `quote` as its label, a source and
  the date of that figure.
- Rows to consider: PCBA setup and stencil, the fee per Extended part, shipping,
  VAT, EU duty on parcels under 150 €, 3D printing, AliExpress parts, and build
  hours × rate. The dated figures are in the `jlcpcb-order` and
  `aliexpress-parts` skills.
