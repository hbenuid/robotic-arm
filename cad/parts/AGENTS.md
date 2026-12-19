# parts/ — one part per file

Loads when you work in `parts/`. The rules every folder shares (layering, the lazy kernel, never calling a model
outside a build, no `sys.path` shim, the build call at the end of a model file) are in `cad/AGENTS.md`; the full
regeneration checklist is Recipe C there.

## Authoring a part (`parts/<group>/<name>.py`)
Parts live in subsystem groups (`base`, `joints`, `wrist`, `gripper`, `cycloidal`; templates in
`parts/_templates/`). Groups follow the **physical stage along the arm**, not the name prefix and not
the URDF links (`j1_*` sit in `base/`; the wrist roll drive's parts and `gripper_j3_connector` sit in `wrist/`
as the wrist-side mount, the latter although `assemblies/gripper.py` places it) — put a new part with
the stage it bolts to. The group is only a directory: the part's NAME is its key and `parts.load(name)` & co. are
the only way in (`cad/AGENTS.md` "Rules for every folder"; `import parts` raises on a duplicate name) — a stdlib-only
directory scan in `parts/__init__.py`; note `parts.base` is the *group package*, the part is `parts.load("base")`.
Every part MUST (the model contract and the build call: `tests/test_parts_convention.py`; the kernel:
`tests/test_lazy_kernel.py`; the imports: `tests/test_layering.py`):
- declare ONE model, **`@step(out="<name>.step") def <name>()`** (`from cad import step`; NAME = file stem =
  model name; no parameters; its one output the sibling STEP), that **returns** a valid, labelled
  Part/Compound at its **local origin** — the assembly owns placement; label == module name;
- end with the build call, with no `show()` and no import side effects (`cad/AGENTS.md` "Rules for every folder");
- import `lib` / `parts` plainly (`cad/AGENTS.md`): cad loads `parts/<group>/<name>.py` as the package module
  `parts.<group>.<name>` (it walks the `__init__.py` chain) — the same object `parts.load()` returns;
- pull shared dims from `lib/params.py`;
- **keep the kernel lazy** (`cad/AGENTS.md` "Lazy kernel").

Keep the importable `parts/<group>/<name>.py` naming (tests/assemblies reach them through
`parts.load` / `parts.model`); upstream's `src/` + `STEP/` layout is deliberately not used. A part and
its STEP stay siblings (`out="<name>.step"` is relative to the script).

## Part states
Custom parts declare `REFERENCE = NAME` (`None` for a *measured* or a printed *no reference* one), `CONVERTED` and
`LOCAL_FROM_REF` (`IDENTITY` when left out):
- *wrapper* (`CONVERTED = False`, from `_templates/wrapper.py`): the model returns
  `reference/solidworks/<name>.step` (via `lib.reference.load` → `cad.step.read`, an input of the build)
  in the SolidWorks part-file frame — the day-one state of every custom part (none is left: `tools/bom.py`'s
  print list gives each part's state);
- *parametric* (`CONVERTED = True`, from `_templates/designed.py`): real build123d — see "Converting a part" below.
- *designed* (`CONVERTED = True`, `REFERENCE = NAME`, registered in `lib/reference.py DESIGNED`):
  the cycloidal drive's ported printed parts (`cycloidal_shell_ring`, designed here, is *no reference*) — the
  reference is the CadQuery export they were ported from; `tests/cycloidal/test_port.py` matches them to it (not
  `tests/test_reference_match.py`: its volume / bbox check is weaker) - identical face sets / tessellations (the two
  spline discs: the lobe profile within 1e-6 mm of the reference spline, `helpers.spline_deviation`, and the
  mesh within its chordal error — see `cad/AGENTS.md` "Two machines").
  A drive part that has left its export (`lib/cycloidal/params.py` `DEFAULT_CONFIG` vs the port's `LEGACY_CONFIG` -
  the departures are listed there and in `docs/cycloidal_drive.md` §5) declares `REFERENCE_BUILD`, its
  `LEGACY_CONFIG` build: `test_port` and `test_cots_envelope_tracks_reference_bbox` compare THAT.
  Their geometry helpers live in `lib/cycloidal/` and each module exposes `build(cfg)` for tests
  (reached like any part: `parts.load(name).build(cfg)` — tests never import `parts.<group>` either).
- *native* (`CONVERTED = True`, `REFERENCE = NAME`, registered in `lib/reference.py NATIVE`; the purchased parts in
  `NATIVE_COTS` - neither a SolidWorks export nor a catalog model, the envelope IS the geometry - keep theirs the same
  way; a NEW part designed here keeps none: *no reference*, below):
  designed in this repo with no external origin, so the reference is the build the author ACCEPTED —
  `reference/native/<name>.step` + the manifest entry, written by `tools/reference/import_native.py` (how, and
  re-accepting a changed design: `reference/AGENTS.md` "Regenerating, in this order"; then Recipe C). The
  reference-match test then locks the geometry like every other part's; a native part's own tests hold its design
  intent.
- *no reference* (registered in `lib/reference.py NO_REFERENCE`; printed: `CONVERTED = True`, `REFERENCE = None`;
  purchased: the COTS contract and body, its envelope the geometry, no vendor file): designed in this repo and kept
  with NO reference file - the direction for every new part designed here, as *measured* is for a new export
  (`reference/AGENTS.md` Rules). No file under `reference/`, no manifest entry, no `NATIVE` / `COTS`
  row, so neither the import tools nor the reference checks see it; its own test holds its numbers - volume, bbox,
  pieces, measured on the build and written in - and feature probes (`gt2_pulley_120t`:
  `tests/pulley/test_gt2_pulley_120t.py`; the base_yaw pulley bolts: `tests/base/test_yaw_pulley_bolts.py`). A new
  one: its builder, its `NO_REFERENCE` row, its test, then Recipe C. `tests/test_parts_convention.py` checks the state;
  a vendor model for a purchased one makes it an ordinary COTS part (Recipe A / D).
- *measured* (`CONVERTED = True`, `REFERENCE = None`, registered in `lib/reference.py MEASURED`): converted from an
  export that is measured once and NOT committed (the gripper's `gripper_base`, `gripper_rack`, `gripper_jaw`,
  `gripper_pinion`). No reference file, no manifest entry, so neither the import tools nor
  `tests/test_reference_match.py` see it; `MEASURED` records the export (its product, file and sha256) and the part's
  own tests hold the numbers measured on it (volume, bbox, feature probes: the measured values written into the test,
  `tests/gripper/test_measured_parts.py`), its params tagged `[REFERENCE]`.
  `tests/test_parts_convention.py` checks the state.
- *diverged conversion*: a converted CUSTOM part whose DEFAULT build deliberately leaves its SolidWorks
  reference (e.g. `j2_link`, whose elbow end gave way to the roll joint; `gt2_pulley_90t`, its bolt holes opened to
  `M4_CLEAR`) declares `REFERENCE_BUILD`, a
  zero-arg callable returning the LEGACY configuration that still reproduces the reference —
  `tests/test_reference_match.py` matches THAT build; the default one is locked by the part's own tests.
  A converted CUSTOM part contributes its own build (volume, bbox) to the arm / link totals locks
  (`tests/totals.py`) instead of its SolidWorks record — the record stays in `placements.json` untouched.
- Multi-body parts are registered in `MULTI_BODY` in `tests/test_parts_convention.py`.

## Converting a part (wrapper → parametric)
1. Inspect the reference: `./cadtool inspect reference/solidworks/<name>.step --planes`
   (dimensions: the CAD Viewer's measure tool, `./cadtool cad step inspect <file.step> "<part>/face 7"`, or
   build123d on `cad.step.read(…)`);
   `parts/<group>/<name>.py`'s docstring lists units,
   solids, bounding box and where it is used.
2. Rewrite the model body with `BuildPart`/… code, its numbers in a config in a `lib/` package with `LEGACY` = the
   SolidWorks part and `DEFAULT` = what is built (e.g. `j2_link`: `ForearmConfig` in `lib/forearm/`; each converted
   part's package: `lib/AGENTS.md` What is where). A shared dimension goes in `lib/params.py` (its tag and lock:
   `lib/AGENTS.md` "Shared dimensions (DRY)").
3. Set `CONVERTED = True`. If you pick a nicer local origin than the SolidWorks one, set
   `LOCAL_FROM_REF` to the transform *reference frame → new local frame* (frame data `((x, y, z), (rx, ry, rz))`;
   `IDENTITY` until then); the assemblies compose `placement * to_location(LOCAL_FROM_REF)⁻¹`, so
   `reference/placements.json` never changes.
   A SolidWorks part file can hold its geometry far from its own origin (the removed link caps did, ~1 m) —
   `placements.json` compensates; such a part wants this.
4. `./cadtool pytest tests/test_reference_match.py -k <name>` — volume and bounding box against the
   reference, within the test's default tolerances (per-part overrides: `REF_VOL_TOL`, `REF_BBOX_TOL`).
5. `./cadtool gen parts/<group>/<name>.py` to regenerate the STEP, then
   `./cadtool gen assemblies/arm.py` + `./cadtool snapshot …` to eyeball it in place — and the rest of Recipe C.

A NEW export of a printed part (Recipe E, `reference/AGENTS.md`) goes straight to a *measured* conversion (Part
states): step 1 on the raw file (where the user put it), the part written as in steps 2-3 with `REFERENCE = None` and a
`lib/reference.py MEASURED` row, and in place of step 4 its own tests - the export's numbers written into them,
checked against the raw file once before they are committed; then step 5.

`step.read()` / `import_step()` convert inch-unit files to mm and keep the assembly hierarchy (labels
mangle ` .()` → `_`; `lib.reference.clean_label` mirrors build123d's `import_step`, which the
reference tools keep using).

## Purchased (COTS) parts (`parts/_templates/cots.py`)
`COTS = True`, `MASS_G` (datasheet grams), `PURCHASE_SPEC` (what to order) + `PURCHASE_QTY` (pieces per
occurrence — the whole pattern for a pin / fastener part, so it equals its `MULTI_BODY` count; the drive's are built
from `DEFAULT_CONFIG`, never retyped) + optional `PURCHASE_NOTE` — a printed part declares none of the three —,
`VENDOR_STEP = vendor/<name>.step`, `VENDOR_TO_REF`
(vendor-file frame → SolidWorks frame, as frame data; `IDENTITY` for the SolidWorks re-exports); the model is
hybrid — `return lib.cots.hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)`, the one body every COTS part
shares: `cad.step.read(VENDOR_STEP)` if present (an input of the build, so a swapped vendor file rebuilds the
part), else `_envelope()` from `lib.params`, both in the SolidWorks frame `placements.json` assumes. Every
`lib/reference.py COTS` part keeps a frame/size reference, `reference/<origin>/<name>.step` (`path_of()` resolves the
origin): the SolidWorks re-export in `reference/solidworks/`, for the drive's purchased parts the CadQuery export of
their simplified model in `reference/cycloidal/` (`CYCLOIDAL_COTS`), for a `NATIVE_COTS` part its accepted envelope in
`reference/native/`; `test_cots_vendor_matches_reference_frame` and `test_cots_envelope_tracks_reference_bbox` guard
vendor swaps (`COTS_FRAME_TOL_MM`; the rule: `vendor/AGENTS.md` Rules). Swap procedure (Recipe D): `vendor/AGENTS.md`;
what has been tried in the catalog: `vendor/README.md`.
A NEW purchased part with no catalog model and no export keeps no reference at all: Part states → *no reference*.
The kit parts `nema17_40mm` / `mks_servo42d` live in `parts/joints/` (`parts/cycloidal/` holds the drive's parts only:
`tests/test_parts_convention.py test_cycloidal_group_is_the_drive`); the drive motor's envelope builder is
`lib/cycloidal/motor.py nema17_motor()`, which the 40 mm envelope reuses with other `MotorParams`.

**Recipe A — add a purchased part** (`parts/<group>/<name>.py`): copy `parts/_templates/cots.py` → declare `COTS`,
`MASS_G`, `PURCHASE_SPEC` / `PURCHASE_QTY` / `PURCHASE_NOTE`, an `_envelope()` from `lib/params.py` → register in
`lib/reference.py COTS` (export path `None` when the vendor file IS the reference) → put `vendor/<name>.step` in place
and record it (Recipe D, `vendor/AGENTS.md`: `import_solidworks.py --only <name>`, which needs no export tree, mirrors
it into `reference/solidworks/` with a manifest entry - the one kind of new part that still gets a reference file, an
exception to `reference/AGENTS.md` Rules) → `tests/test_parts_convention.py MULTI_BODY` if it is several solids →
give it an occurrence (a SolidWorks key, a module row, or Recipe B in `assemblies/AGENTS.md`) → Recipe C. With no
vendor model and no export (a fastener pattern, a plain bearing): register it in `NO_REFERENCE` instead, skip the
vendor file and the import, and write its numbers into a test of its own (Part states → *no reference*).

## Modelled, not placed yet
A part may be modelled before an assembly places it (a sensor whose mount is not designed yet), or kept modelled with
no occurrence (none does today). It declares
`UNPLACED = "<why, and what would place it>"` (`parts.unplaced()`); `tests/test_bom.py` then leaves it out of the
"every part is placed" check, and the print and buy lists never see it (they count occurrences). A purchased one still
to be bought keeps its order line as a `tools/bom.py EXTRAS` row (a printed one, or one nobody buys now, has none).
Placing it is ONE commit: the occurrence, `UNPLACED` removed (the test fails while a placed part still declares it)
and its `EXTRAS` row, if any, removed.
Everything else holds as for a placed part: the registry, the reference, `MULTI_BODY`, the part's build in the slow
lane. `./cadtool gen assemblies/arm.py` does not build it: `./cadtool gen parts/<group>/<name>.py`.

## Printed vs. bought
Every part carries the make/buy label once: `COTS = True` in its module means **bought**, anything else is
**printed** (`parts.bought(name)`). Nothing else is kept by hand — the folders follow the arm's physical
stages, not make/buy: never sort parts into make/buy folders or keep a second list by hand. Everything else is
generated from the label:
- **Lists** — `./cadtool python tools/bom.py [--module <module>] [--md|--json]` (kernel-free; `<module>` one of
  `assemblies/arm.py MODULES`) prints what to print (part, quantity, layer height) and what to buy (`PURCHASE_SPEC`, pieces =
  occurrences × `PURCHASE_QTY`, mass, vendor file or envelope), counted from the assembly tables. Purchased items that
  are **not modelled** are the one hand-kept table, `EXTRAS` in that tool (`assemblies/AGENTS.md`).
- **Files to print** — `./cadtool python tools/export_printables.py [--parts …]` writes `print/<name>.step` for every
  printed part (git-ignored, mm, part-local frame, with the quantity to print); bought parts are refused. STEP, not
  STL: the slicer meshes the exact geometry itself. Anything else handed over to print (a fit plate, a copy in a
  `print/` subfolder) goes out as STEP too; a mesh, when a tool needs one, is `./cadtool export <file.step> stl|3mf`.
- **Layer height** — every printed part prints at `lib/params.py LAYER_H`, but a gear, a cycloidal disc or a timing
  pulley at `LAYER_H_FINE`: its module declares `FINE_LAYERS = True` (`parts.fine_layers()`, the print list's
  `layer_mm`, `tests/test_bom.py`). Fine layers smooth tooth and lobe flanks. A bearing seat printed upright gains
  little from them (its diameter lies in the layer plane); a hole or a nut pocket printed on its side changes with the
  layer height - its gauge prints at its part's (Fit gauges, next). No adaptive / variable layer height: a part's fits
  are gauged at one. A fit measured at a layer height is its own constant, and every part printed at that height with
  that fit - the same bought part, the same way up - reads it: at `LAYER_H_FINE` `lib/bearings.py
  BEARING_6806_JOURNAL_FINE` (a journal's press in the 6806), `lib/fasteners.py M4_CLEAR_FINE` / `M4_HEAD_BORE_FINE`
  (an M4 shank's and head's snug holes); at `LAYER_H` `BEARING_6806_JOURNAL`, `M4_CLEAR_UPRIGHT` (the shank's hole
  printed upright), `M4_NUT_UPRIGHT_PRESS_AF` / `M4_NUT_SIDE_PRESS_AF` (the nut's press pocket upright / on its side).
  A print orientation lives in the part's docstring: a fit's constant follows it (an upright hole and one on its side
  are two fits), and a fit not yet measured at its part's height keeps its own size.
- **Fit gauges** — before the first parts: `./cadtool python tools/export_gauges.py` writes the test prints of every fit
  where a bought part meets a printed one (`print/gauges/`, one STEP per plate; `lib/gauges`); the step that fits is the
  constant's value. A gauge prints at the layer height of the parts it tests - a fit printed on its side, whose parts
  print at both, at each. A part that adds a fit adds its `Use` to `lib/gauges/fits.py`. A new test plate made for the
  user is minimal and quick to print: few sizes, short pieces, nothing that tests nothing (no holes copied into a
  journal plug). Ask its scope first (which fits, how many sizes, what to drop), offer extras as options, and when it
  is written show its STEP in the file browser (`open -R <file.step>` on macOS).
- **Printability** — before a printed part's first print, and after its geometry changes: `./cadtool cad step dfm
  print/<name>.step --process printing --angle-limit 45` (wall thickness, overhang area, support volume, and what a
  mesh check cannot judge: pins, embossed details, rounded edges on the plate, each finding's face named by its ref;
  45° is FDM's self-supporting angle in the `cad` skill's `references/manufacturing-printing.md`), and with
  `--candidates` the six axis-aligned build orientations ranked by support; `--json` gives the figures as `measurements`
  and what they show as `findings`. A mesh takes the same check as `./cadtool cad stl dfm <file.stl>` (watertightness
  too). The verdict is the last line and the exit: `OK` (0), `FAILED` (1), `NOT CHECKED` (3, never a pass). A finding
  that holds up the print is a row in `docs/open_issues.md`. The check can miss a thin wall between two faces that meet
  at an angle (it once passed a slanted wall it had flagged, still too thin): confirm a fixed wall by measuring it
  (`closest_points` between its two faces) before calling it fixed.
- **Colours** — the grey of purchased parts in `arm.step` and every module's STEP; a printed part is ivory, or orange
  where it drives, turns or covers or is a small separate print (an idler's spacer, the plate a split part bolts to):
  its module then declares `ACCENT = True` (`parts.accent()`;
  `docs/design_language.md`, `assemblies/AGENTS.md` "What a part is shows as its colour").
