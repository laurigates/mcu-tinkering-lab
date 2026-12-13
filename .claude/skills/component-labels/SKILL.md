---
name: component-labels
description: Print and kiss-cut sticker labels for the parts drawers and bins, from tools/labels data files, on the Epson ET-3750 and the Silhouette Portrait 2 (AutoBlade), all from the command line. Use when labelling new stock, adding labels for parts-stock items, reprinting a sheet, or tuning the cutter's depth and force.
argument-hint: <data file, or "new stock">
allowed-tools: Read, Write, Edit, Bash
---

# Component Labels: Print, Then Kiss-Cut

`tools/labels/` turns a TOML data file into A4 sticker pages with Silhouette
registration marks, and a matching cut file per page. Print on the Epson, put
the sheet on the Portrait 2's mat, and the cutter finds the marks and
kiss-cuts each sticker's outline through the face, not the liner. No Silhouette
Studio and no Inkscape GUI: the cut goes through
[inkscape-silhouette](https://github.com/fablabnbg/inkscape-silhouette)'s
`sendto_silhouette.py`, headless.

| Sticker | Size | For |
|---|---|---|
| `[[label]]` | 35 × 35 mm | divided containers: 2.5 mm inside a 40 mm face, clear of the raised rim |
| `lid = {…}` on a label | 18 × 18 mm | 25 × 30 × 20 mm flip-lid SMD boxes: 1 mm inside a 20 mm face |
| `[[strip]]` | 80 × 20 mm | bins of larger things |

## Workflow

```sh
just labels::setup                                   # once: driver + venv in ~/.cache/inkscape-silhouette
just labels::candidates > tmp/labels/new.toml        # draft labels for items no data file labels yet
# review the drafts, move the ones to print into a data file under tools/labels/data/
just labels::check tools/labels/data/<file>.toml     # validate and lay out
just labels::build tools/labels/data/<file>.toml     # tmp/labels/<file>/: labels.pdf, cut-p<N>.svg, page-<N>.png
just labels::print tools/labels/data/<file>.toml     # A4, 100 %, high quality, to the Epson
just labels::test-cut 1 tools/labels/data/<file>.toml   # cut only the first sticker of page 1
just labels::cut 1 tools/labels/data/<file>.toml        # cut page 1
```

The drafts are raw material, not a data file. They carry no `schema = 1` or
`[colors]` table, so `check` rejects the file as written, and their value
and spec are the listing title, too long for a 35 mm sticker. Rewrite each
one: a short value, two spec lines, a colour, and a `render` where a kind
fits. Items whose parts-stock quantity is 0 or level `out` on a recent order
are usually still in transit; put them in a separate `<file>-incoming.toml`
and print it once the parts are in hand.

Look at `page-<N>.png` before printing (`just labels::build <file> true` draws
the cut outlines on the previews). A dry run checks a cut job without touching
the cutter: `just labels::cut 1 <file> true` writes `cut-p1.cmd`, the command
stream a Portrait 2 would receive, and `cut-p1.log`. It never opens the cutter,
so the USB cable can stay plugged in (trap 3).

## Data

A data file has `schema = 1`, a `[colors]` table of named `#rrggbb` colours,
`[[label]]` entries and `[[strip]]` entries. See
`tools/labels/data/drawers-2026-10.toml`. A label:

```toml
[[label]]
cat = "MLCC capacitor"            # header band
color = "cap-blue"                # a [colors] key, or #rrggbb
value = "100 nF"
spec = ["0805 (2012 metric) · 50 V · X7R", "Unmarked"]
foot = "100 pcs · AliExpress 09/2026"
lid = { spec = "0805 · 50 V · X7R" }      # optional 18 mm lid label; value defaults to the label's
render = { kind = "chip", l = 2.0, w = 1.25, term = 0.45 }   # optional drawing (render.typ)
stock = "c0805-100n-50v-x7r"      # the parts-stock slug; candidates skips linked items
```

Every SMD part gets both stickers: the 35 mm drawer label and a `lid`, since
SMD parts live in the flip-lid boxes as well as the divided containers. A
reprint for a missing lid sticker carries the whole entry (there is no
lid-only form), so the drawer label prints again as a spare.

Render kinds and their keys are in `tools/labels/render.typ`; `labels.py`
rejects a kind it does not list. Packages with datasheet dimensions (`chip`,
`tant`, `polymer`, `sop8`, `usbc`, `dip8`, `led`) also get a 1:1 outline; set
`actual = false` to drop it. Module drawings are generic, not to scale.

## Parts-stock

`candidates` reads `~/repos/laurigates/parts-stock` (or `$PARTS_STOCK`, or
`stock=<dir>`) read-only and drafts a label for every item no label in any
`tools/labels/data/*.toml` names with `stock = "<slug>"` (`data=<file>` checks
one file only). Never write into parts-stock from here; it is a private repo
holding order ids and prices. This repo is public, so carry over only label
text: no order ids, listing ids or prices.

## Cutter settings

`cut` and `test-cut` take `depth` (AutoBlade, 0–10, default 1), `pressure`
(1–33, default 10; 0 = media default) and `speed` (1–10, 0 = media default).
The media is inkscape-silhouette's "Sticker Sheet" preset (134: force 20,
speed 10, depth 1). Start every new sticker stock with `test-cut`: the first
sticker should peel off cleanly with the liner unmarked. If the face does not
part, raise `pressure` before `depth`; if the liner is scored through, lower
`depth`. Record the settings that worked in the table below.

`test-cut` cuts sticker 1 only, so a second `test-cut` on the same sheet
passes over the same outline again and says nothing about one pass. Two
no-cut probes come first and cost no sticker:

```sh
just labels::blade 1                                   # set the depth, then read the blade's window
just labels::probe-marks tools/labels/data/<file>.toml # mark search only, on the loaded sheet
```

`blade` sends the depth, then asks what the AutoBlade's window shows, and
sends it again (up to three times) until the answer matches. On 2026-11-12
three requests for 1 read 10, 0 and 1 (#1135), so one send is not proof. `probe-marks` reports `found` or the cutter's reason
code (`top`, `left` arguments move where the search starts). Both follow `LABEL_CUTTER`;
they were used over Bluetooth LE and are untested over USB.

| Sticker stock | depth | pressure | speed | Result |
|---|---|---|---|---|
| A4 sticker sheet of the 2026-11 inventory run | 1 | 20 (the preset) | 0 (preset: 10) | Three pages cut, 2026-11-11. Stickers peel, but under some cuts the liner is cut part-way and tears when a sticker is removed: slightly too much force |
| the same stock, printed as `photographic-matte` | 1 | 10 | 0 (preset: 10) | Test cut clean, then the full page (35 stickers, 2 min over BLE), 2026-11-18 |

Every job waits for the cutter to report `ready` (up to `LABEL_READY_WAIT`,
30 s) and is refused if it does not. The driver itself starts on `moving` too,
and the job that cut 31 stickers through the liner started on `moving` with
the blade ending at 10 (#1135).

Once the window has been read at the right depth, later jobs on the same sheet
can leave the blade alone: `depth=keep` cuts with the plain cut tool and sends
no depth. Read the window before each page either way.

### Cutting stickers free (through cut)

`build` also writes `cut-p<N>-through.svg`: every outline grown by
`[sheet] through_margin` (default 1 mm, under half the 3 mm gap so
neighbours never meet). `cut-through` runs the kiss cut, then the through cut
as a second job on the same loaded sheet with its own settings:

```sh
just labels::cut-through <through-depth> <through-pressure> 1 tools/labels/data/<file>.toml
```

No through-cut settings are known yet (#1110). Find them on scrap first; on
the mat, check that they do not score it.

### Without the mat

`[sheet] mat = false` lays the pages out for a bare sheet (#1134): the marks,
and every sticker, start 30 mm in from the leading edge (a cut 10 mm in tore),
and the bottom mark sits 40 mm short of the trailing edge, so the rollers
still hold the sheet when the sensor reads it. A matless sheet fits fewer
stickers. `cut.sh` sees `mat: false` in the plan and starts the search from 0
with `--cuttingmat=no_mat`. Not yet tried on the cutter.

### Where the mark search starts

The driver starts the mark search at the machine's origin and makes no
allowance for the mat's border. On the Portrait 2 the search then gave up
before the sheet had fed in to the square (reply `1`, "Couldn't find
registration marks"). `cut.sh` starts it 20 mm further in, which found the
marks, and the test cut landed on the sticker (2026-11-11, one sheet).
`LABEL_MARK_TOP` and `LABEL_MARK_LEFT` (mm) move the start along and across
the feed if a sheet sits elsewhere on the mat; they do not move the cut.

A reply of `-1` means the search started too far in. The driver's default
ends a job by feeding to the bottom of the cut and making that the new
origin, so each job left the mat further in and the second or third job on a
sheet failed, until the mat was fed again. `cut.sh` passes
`--endposition=start`, which returns the mat to where the job began; a search
straight after a cut then found the marks. If `-1` appears anyway, unload and
load the mat.

## Bluetooth

`cut` and `test-cut` use USB unless `LABEL_CUTTER` is exported. Over Bluetooth
LE, which needs no pairing:

```sh
just labels::scan                                  # every BLE device in range; find the cutter
LABEL_CUTTER=ble just labels::test-cut 1 tools/labels/data/<file>.toml
LABEL_CUTTER=ble just labels::cut 1 tools/labels/data/<file>.toml
```

The cutter is picked by advertised name, `PORTRAIT2` by default (the name the
driver's model table has for it); a substring is enough. Set
`LABEL_CUTTER_NAME` if the scan shows another name, or `LABEL_CUTTER_ID` to
the scan's local identifier when two cutters match. `LABEL_CUTTER=bluetooth`
with `LABEL_CUTTER_ADDR=<MAC>` is Bluetooth Classic, which the driver has on
Linux and Windows only.

The Portrait 2 advertises over BLE as `Portrait2-<6 hex digits>` (scan on
macOS, 2026-11-11), which the default name matches. Three pages were cut
over BLE that day, mark search included, each in about two minutes. The
cutter was paired in macOS Bluetooth settings by then; the one connection
attempted before pairing was dropped during the handshake, and whether
pairing is required was not tested.

## Traps

1. **Print at 100 % on A4.** The Epson queue defaults to Letter. `labels::print`
   passes `media=A4` and `print-scaling=none`; printing from a viewer with "fit
   to page" moves the marks and every cut lands off its sticker. It also
   passes `sides=one-sided`, since the queue defaults to two-sided and would
   put page 2 on the back of a sticker sheet, and `cupsPrintQuality=High`
   with `MediaType=photographic-matte`: on the 2026-11 sticker stock the
   matte type printed small text visibly clearer than the default `any`
   (2026-11-18). The driverless queue offers 300 dpi only, so there is no
   resolution setting to raise.
2. **The marks own the corners.** The 5 mm square and the 20 mm L marks at the
   top-left, top-right and bottom-left take a 24 mm square each; the layout
   keeps stickers 2 mm clear, so the first row and the last start at x = 32.
3. **Every job goes through `sendto.py`, not the driver directly.** It waits
   for `ready` (above), exits non-zero when the driver reports an error (the
   driver itself exits 0 on "Job aborted"), and keeps a dry run off USB: the
   driver probes USB in a dry run too, opens a plugged-in cutter and reads the
   mark-search reply from it, so the dry run stops at the marks (#1104). The
   plain driver's `--dry_run=True`, run outside `cut.sh`, still needs the
   cable unplugged. Each guard replaces a driver method by name and refuses
   to run if the method is gone, so after a `DRIVER_REV` bump a renamed
   method fails loudly (#1129).
   **The depth needs `J1` before it.** `TF1,1` on its own moved the blade
   but left the indicator on 9, then 6; `J1 TF<d>,1` put it on 1, 5 and 8.
   The pinned driver sends both to a Portrait 2 (inkscape-silhouette#405;
   until then `autoblade.py` did). A transcript without `J1` and
   `TF<depth>,1` before the mark commands, or with them twice, means the
   depth is not set as intended. The cutter takes about 10 s to adjust the
   blade, and the number in the AutoBlade's window shows where it landed.
4. **inkex from PyPI drags in PyGObject**, which needs cairo and
   gobject-introspection to build and which the driver never imports.
   `setup-cutter.sh` installs inkex with `--no-deps` and lists its real
   runtime deps, including `libusb1`, which the driver's `requirements.txt`
   omits but its macOS import needs (`brew install libusb` too), and `bleak`
   for Bluetooth LE. A venv set up before `bleak` was added needs
   `just labels::setup` again, or the scan reports the package missing.
5. **Spec lines from memory.** Some lines in the data files were written from
   memory, not read from a listing; they carry a `# from memory` comment.
   Check those against a datasheet before reprinting them. The lines in
   `drawers-2026-10.toml` were checked on 2026-11-12 (its header lists the
   datasheets); the 2026-11 files still carry theirs.
6. **Kits hide their values.** The film-capacitor kit's value list is only in
   the listing's images and was never read; its label shows one example code.
7. **A new sticker kind starts a new row.** Labels, then lids, then strips,
   each on fresh rows, so a few strips after a full page of labels can take
   a whole sheet alone (inventory-2026-11 page 4: three strips). Move them to
   a file with room to spare, or hold them for the next run.
8. **Text inside a drawing vanishes when the drawing is small.** `render.typ`
   draws a mark only above a size threshold, so a new kind can look fine in
   isolation and print blank on the sticker. Crop the preview
   (`magick page-<N>.png -crop …`) and read it at sticker size.
