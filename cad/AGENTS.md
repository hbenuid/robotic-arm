# CAD — build123d models (robotic arm)

**Purpose:** the map of `cad/` and the rules that hold in every folder — running things, the regeneration
checklist (Recipe C), layering, the lazy kernel, the two machines. **Audience:** agent; human docs: `README.md`. Each
folder's own rules live in its AGENTS.md — `parts/`, `assemblies/`, `robot/`, `lib/`, `tests/`, `tools/`, `reference/`,
`vendor/` — which loads when you work there; Start here says which file owns which task.

The root `AGENTS.md` loads with this file, so its rules (git, uv, ruff, ty and the hooks, CI, docs) are not repeated
here. The toolchain, its pins and upgrades: `docs/toolchain.md`.

## Start here — task → where to look
| you want to … | read | then follow |
|---|---|---|
| run / build / inspect / snapshot anything | Running things (below) | — |
| add or convert a printed part | `parts/AGENTS.md` | Recipe C after the geometry |
| add a purchased part | `parts/AGENTS.md` Purchased (COTS) parts | Recipe A (there) |
| add a part designed HERE (no SolidWorks / CadQuery origin), or a purchased part with no model at all | `parts/AGENTS.md` Part states → *no reference* | its numbers in a test of its own, then Recipe C |
| place something the SolidWorks capture never had (a motor, a board) | `assemblies/AGENTS.md` → Mounted occurrences | Recipe B (there) |
| produce or swap a vendor STEP | `vendor/AGENTS.md` | Recipe D (there) |
| a new SolidWorks / vendor export was handed over | `reference/AGENTS.md` | Recipe E (there) |
| run or change a tool (bom, exporters, the reference importers) | `tools/AGENTS.md` | its recipe |
| changed any geometry, mass or placement | — | **Recipe C** (below, the regeneration checklist) |
| change a shared dimension | `lib/AGENTS.md` Shared dimensions (its own table) | Recipe C |
| touch the URDF / links / inertials | `robot/AGENTS.md` | Recipe C steps 7–9 |
| print list, buy list, the files to print | `parts/AGENTS.md` Printed vs. bought | — |
| test-print the fits (bearings, pins, screws, nuts, the servo) before the parts, or add a fit | `lib/AGENTS.md` (`gauges/`), `tools/AGENTS.md` (`export_gauges.py`) | a new fit: its `Use` in `lib/gauges/fits.py` |
| bump cad / build123d / OCP / Python, or a pull changed `pyproject.toml` / `uv.lock` | `docs/toolchain.md` | — |
| work on the cycloidal drive / the forearm roll drive / the wrist roll drive | `docs/cycloidal_drive.md` / `docs/forearm_roll.md` / `docs/wrist_roll.md` | — |
| change how the arm looks (shapes, edges, colours, covers) | `docs/design_language.md` (its values: `lib/style.py`) | the preview first (Design choices, below), then Recipe C |
| make a design choice (how far to shrink a part, which fastener, what moves) | Design choices (below) | the preview first, then Recipe C |
| know what is unsettled (fit problems, estimates, unmodelled hardware) | `docs/open_issues.md` | add / remove rows as you go |
| something behaves oddly | Gotchas (below), then the Gotchas of the folder's AGENTS.md and `docs/toolchain.md` | — |

## Recipe C — the regeneration checklist, after ANY geometry / mass / placement change, in this order
1. `./cadtool stop` when `pyproject.toml` / `uv.lock` changed (this venv's workers keep the old packages; a source
   edit needs no restart: the next run names what changed).
2. `shasum -a 256 parts/*/*.step assemblies/*.step robot/links/*.step > /tmp/before.txt` (the hash gate); a fresh
   worktree has no STEPs: run it in the main checkout's `cad/` (same machine, so the same bytes).
3. `./cadtool gen assemblies/arm.py` (every child part runs with it - replayed where nothing it reaches changed - and
   writes its STEP);
   a part whose vendor file is NEW needs `./cadtool gen parts/<group>/<name>.py --force` first (see Gotchas below).
4. `shasum -a 256 -c /tmp/before.txt` on the SAME machine (STEP bytes differ per machine: Two machines, below) —
   only the STEPs you meant to change may fail; a file can still come back with numerical-zero terms (≤ 1e-17, seen
   after a `lib/reference.py` edit): settle float noise with `./cadtool inspect diff <old.step> <new.step>` (the old
   one from the main checkout's `cad/`, or a copy kept before step 3).
5. `./cadtool pytest -m "not slow"`, then `./cadtool pytest --full` (every file: a plain `./cadtool pytest` runs only
   the files a change reaches, `tests/AGENTS.md` "Running the suite"); bump the locks the failures name (`tests/AGENTS.md`
   "Where the locks live"; a drive's `EXPECTED` (`assemblies/<drive>.py`) from
   `./cadtool python -c "from assemblies.<drive> import totals; print(totals(), totals('stator'))"`).
6. A mounted part's geometry changed → `./cadtool python tools/reference/mount_placements.py` (its records carry
   solids / volume / bbox). A mount whose key or place changed needs it BEFORE step 3 as well: the arm places its
   mounted parts from `placements.json`, so a new key fails the arm build with a `KeyError` and a moved mount stays at
   its old place until the records are rewritten. A SolidWorks-derived change →
   `./cadtool python tools/reference/extract_placements.py --monolith <full assembly> --no-pancake`.
7. `./cadtool python tools/robot/derive.py --check robot/arm.urdf robot/arm.sdf robot/arm.xml`; for every link it
   names, copy that link's `<inertial>` block from `--urdf-draft` / `--sdf-draft` / `--mjcf-draft` into
   `robot/arm.urdf` / `arm.sdf` / `arm.xml` (never a generator). `--check` reads the SDF's joints only, and the URDF's
   and `arm.xml`'s inertials within their `rel_inertia`: a link whose parts changed gets its block copied into ALL
   THREE files even when `--check` does not name it.
8. `./cadtool python tools/robot/export_link_meshes.py --links <those links>` and `./cadtool gen robot/links/<link>.py`
   (a mesh left stale fails `tests/test_robot.py`'s slow lane); then their collision pieces,
   `./cadtool python tools/robot/export_collision_pieces.py --links <those links>`, and copy what its `--urdf` /
   `--sdf` print for them into `robot/arm.urdf` / `arm.sdf`, and their `<mesh>` assets and collision geoms from
   `derive.py --mjcf-draft` into `arm.xml` (a mesh that pokes out of its old pieces fails `tests/test_robot.py`, and
   so do elements that no longer name the files).
9. `./cadtool validate robot/arm.urdf --strict` (and `arm.srdf --strict`; `arm.sdf` and `arm.xml` have no cad
   validator, step 7's `--check` is theirs); `--check` again.
10. `./cadtool snapshot assemblies/arm.step snapshots/arm.png --size-profile assembly` (+ each changed
    module's `assemblies/<module>.step`, `robot/arm.urdf`) and LOOK at them.
11. Docs: the doc that owns the changed rule (Docs, below), `docs/open_issues.md`
    rows added / closed. Then commit on the branch, the message being the record — why, and every number that
    changed (root `AGENTS.md` Git workflow).

## Running things (always via `./cadtool`, from `cad/`)
Every command, its flags and what it prints: `./cadtool help` (for people: the `README.md` table). The rules:
- **Never call bare `python`** — the system Python has no build123d (`./cadtool python` is the venv's).
- **Never add `cadquery-ocp`** (the VTK build) or `cad-server` to `pyproject.toml` (why: `docs/toolchain.md`). The venv
  holds the `cad` library (`from cad import step`; never `cadgen`, its deprecated earlier name: `docs/toolchain.md`
  Pins): decorators, geometry, the STEP reader. The machine's `cad` — the command and its one server: engine, viewer,
  snapshots — is a uv tool of the same package at this project's pin (the venv's own `cad` command is never run:
  `./cadtool` reaches the tool's); the `text-to-cad@earthtojake` plugin ships the `/text-to-cad:*` skill docs alone -
  no MCP server for Claude Code, so no `cad_*` tools (`docs/toolchain.md` Pins).
- **Never `cad run`, `cad setup`, `cad update`, `cad plugin install` / `update` or upstream's installer, whatever a
  skill says.**
  The plugin's skills build with `cad run` and, when `cad` is missing, tell you to run `uv tool install cad` or `curl …
  install.sh | sh`: `cad run` builds in an environment of its own (`uv run` with cad at the machine's release), not in
  this venv, and the others take the machine or every agent app's plugin to the newest release whatever the pin says
  (`docs/toolchain.md` Gotchas). Here `./cadtool gen` and `./cadtool setup` replace
  them; a broken install is `./cadtool doctor`.
- **A model is a script you run.** `./cadtool gen <model.py>` hands it to the machine's warm cad server
  (`docs/toolchain.md` Pins), which builds it in a worker of this venv's Python and writes its sibling STEP (git-ignored;
  `@step(out="<name>.step")`); a second run prints `took … nothing ran` — the engine keys every body by the code it
  reaches and the files it reads, and replays what an edit did not reach; a run that rebuilt says what changed
  (`rebuilt: ../lib/assembly.py: label_text changed`). Everything else a build derives — documents, tessellations —
  lives in the server and its cache `~/.cache/cad/documents`, never in the tree.
- **An assembly calls its child models**: `./cadtool gen assemblies/arm.py` runs every part with it (each one's body
  replayed when unchanged, its STEP written once a build) and writes its own STEP; a child's result reaches the parent
  as a copy the parent owns, which the arm re-tints (`assemblies/AGENTS.md`). Pull semantics: a rebuilt part does not
  update the arm until the arm is rebuilt.
- **Look at what you built**: show every created / updated STEP (or URDF) in the CAD Viewer with
  `./cadtool viewer <file>`, from a Claude session as from a terminal: it answers with a link, good for a day - share
  it once, the page follows the file. Snapshot review
  (`./cadtool snapshot …`) is mandatory
  after visible geometry changes; a change inside a housing (a bearing seat, a fit) also gets a cut, the cut faces
  capped — the XZ plane at Y = `<mm>` seen head on: `--display '{"clip":{"axis":"y","at":<mm>,"invert":true}}'
  --camera front` (`axis` `x` / `y` / `z`, `at` the plane's coordinate; without `invert` this camera sees the kept
  half's uncut outside) — and `--display '{"isolated": ["<ref>", …]}'` draws those occurrences alone,
  `{"hidden": [...]}` leaves them out (a ref is an occurrence path, `arm/wrist/gripper/gripper_base`: `./cadtool
  inspect` lists them; one with `*`, `?` or `[` is a glob over every occurrence's name and its path below the root -
  `*screw*`, `wrist/gripper/*`, never `arm/…` - and a glob that matches nothing is refused). No `ocp-vscode`.
- `./cadtool inspect` is a local tool (`tools/step_facts.py`: every leaf's ref and measures, `diff`);
  `./cadtool cad step inspect <file.step> "<ref>"` says what one ref names (the refs the viewer copies). Anything else
  is Python over the model's body (`parts.build(name)`, `lib.models.raw(model)`) or a saved STEP's tree
  (`cad.step.read(path)`: the instance names, each node's location in its parent's frame) + `cad.build123d`
  (`closest_points`, `overlap_volume`, `topology_errors`), kept as a test when it is worth re-running.
- Run pytest only through `./cadtool pytest` (rootdir `cad/`; `software/control/tests/` is the unrelated motor-control
  suite); the suite: `tests/AGENTS.md`.
- A lint fix in a model's import closure rebuilds the model like any source edit — rebuild and hash-gate it
  (Recipe C 2–4); fix the hook's findings before the rebuild, not after. The lint rules: root `AGENTS.md` Toolchain.

## Rules for every folder
- A part's NAME (its module stem, unique across groups) is its key everywhere — the manifest,
  `reference/<origin>/<name>.step`, `placements.json`, `robot/frames.py LINKS` (the URDF links' occurrences). Code
  reaches a part only through `parts.names()` / `parts.load(name)` / `parts.model(name)` / `parts.build(name)` — never
  `from parts import <name>` (`parts/AGENTS.md`).
- Every model file — each part, each assembly, each `robot/links/<link>.py` — ends with
  `if __name__ == "__main__": <name>()` — that call IS the build (`./cadtool gen` runs the file; without it `gen`
  silently builds nothing — source-checked for every part, every assembly and every `robot/links/<link>.py`); no `show()` in the
  file, no import side effects.
- **Belts**: every GT2 belt is a stock length (`lib/belts.py STANDARD_2GT_LENGTHS`: what the belts are bought as,
  never an odd length ordered on its own) and every belt gets a **tensioner** - an idler on its back taking up what the
  stock length has over its open loop (`idler_on_run()`), adjustable; so a belt joint's centre distance is a design
  value, not the belt's. A belt still without its tensioner is a `docs/open_issues.md` row. An idler slot that runs
  across the belt is **symmetrical** - what the word means when asked of a slot: mirrored about the belt's centre line,
  so the idler takes either strand from outside the loop and goes in on its strand until the belt is tight, no end
  stop, its flange `FAR_CLEAR` off the far strand at its deepest (`tests/base/test_yaw_idler.py`,
  `tests/upper_arm/test_elbow_idler.py`, `tests/forearm/test_wrist_idler.py`); how far each end reaches past or short
  of touching its strand is the part's own `slot_*`.
- **Screws into printed parts**: a modelled screw's head sits flush in a closed round counterbore in the print, never
  standing proud and never in an open channel; where the print is too thin for the counterbore, offer moving the part
  to thicken it (with what that costs) before a pad. No screw is cut to length: every screw is a stock length that
  neither bottoms out in its tapped hole or nut nor stands proud (`tests/test_mounts.py` holds the pulley screws to
  it).
- **Running gaps**: a printed part held still and a printed part turning against it, face to face (a plate on a
  turning shell, a fork leg at a drive's end, a rim over the base), stand at least 1.5 mm apart - FDM warp and the
  bearings' axial play eat a smaller one (`ShellParams.plate_relief_depth`, `end_plate_gap`). The sweeps'
  clearance over a joint's whole range is a separate, smaller rule (`tests/test_sweeps.py CLEAR`).
- **Round features print upright**: a bearing seat, a journal, a boss - any round face that fits or runs - prints with
  its axis vertical, so it comes out round; when two of a part's round features need different orientations, split
  the part or make one feature a separate printed spacer (`j2_wall_bracket`, the idler spacers). Small sideways screw
  holes and nut pockets are fine (`lib/fasteners.py`'s sideways sizes). A part's print face is in its docstring.
- Import `lib` / `parts` plainly — **no `sys.path` shim**: `cadtool` exports `PYTHONPATH=cad/`, pytest
  has `pythonpath = ["."]`, `.env` covers VS Code. **Never add `cad/__init__.py`** (the package root would become the
  repo root). The one `sys.path` line in `cad/` is `tools/cycloidal/export_cadquery.py` (`tools/AGENTS.md`).

### Layering
Locked by `tests/test_layering.py` (an AST scan — function-local imports count):
`lib ← parts ← assemblies ← robot ← tools ← tests`; a package imports only itself and the ones to its
left. So `assemblies/` never imports `robot/` (the base frame both need is `lib/datum.py`), `robot/`
builds on `assemblies/_occurrences.py` (`world_rows` reads a designed module's `OCCURRENCES` / `BODIES`),
and inside `lib/` no package or leaf imports `lib/params.py` (`lib/AGENTS.md`).

### Lazy kernel
**Model files never load the CAD kernel at import** (`tests/test_lazy_kernel.py`, fast lane): a model run hands its
build to the engine, and a run the engine finds current never loads the kernel in the calling process — unless the
model's import closure does, and then every run pays the kernel's import.
**Keep the kernel lazy** in every model and its import closure: `import build123d as bd` (cad's import hook,
`cad.pth` in the venv, binds a module the kernel loads into on its first attribute — never
`from build123d import …`, which reads an attribute and loads it) and use `bd.<name>` **inside function bodies only**. No kernel object in a module-level constant, a class body, a decorator or
an argument default (`align=bd.Align.MIN` as a default is eager — `lib/geom.align_min()` is a
function for that reason); kernel types in annotations need `from __future__ import annotations`. The rule
covers the model's whole import closure (`lib/`, `assemblies/_occurrences.py`, `robot/`). Frames a module
declares are **data** — `(position mm, rotation_xyz_deg)`, `lib.datum.IDENTITY` for none — turned into a
`Location` by `lib.datum.to_location()` inside a body; `lib.datum.base_frame()` and
`assemblies.arm.arm_from_w()` are functions, the drives' `OCCURRENCES` rows carry positions.

### Never call a model outside a build
Never call a model to get its geometry outside a build: with no cad build on the thread the
call is a build (it goes to the machine's server and writes the STEP) and returns a document handle, not a shape.
`parts.build(name)` / `lib.models.raw(model)` run the body in-process (tests, tools, previews);
`lib.models.geometry(model)` is what assembly bodies call for a child — the child model's result (`model().shape`)
while a build runs, the raw body otherwise. `tests/conftest.py` makes an accidental top-level call under pytest fail
loudly.

### Design choices
A change that is a design choice — how far to shrink a part, which fastener, what moves — is the user's to make, and
the user picks by eye. Put 2–4 concrete options on a published page FIRST: each built from the part builders with its
config in a scratch script (nothing in the repo), rendered at one camera (a switcher between them), a to-scale section,
and a table of each option's measured numbers explained simply; then ask (AskUserQuestion, or the page's own pick
list) - text-only options the user cannot picture get "no preference". A variant the user asks for joins the same
page. **A pick is not the go-ahead**: then SHOW exactly the picked option against today - matched today / after renders
at one camera per pair, a to-scale overlay or fade, close-ups where the difference is subtle, its numbers - and start
the branch only on an explicit go. Renders at one scale: Gotchas (`snapshot` fits every view).
- **Before the options:** a pasted CAD Viewer reference with a one-line note whose scope or action is open gets its
  questions first - resolve the reference (`./cadtool cad step inspect <file.step> "<ref>"`: its label, its children)
  and ask what it covers and what to do, before any preview, worktree or branch. A face ref is named after the last
  feature that touched the face, not what the user means by it, and "the joint" can mean the link itself.
- **Every option passes the tests' rules** for its feature before its numbers are published: grep `tests/` for the
  feature's params and compute each option with the tests' own helpers and margins, not just a clash scan. Quote a
  wall or a "flush with" only from the real part (`closest_points`, `bounding_box(optimal=True)` in an aligned frame -
  vertices miss round edges).
- **Keep the part's symmetry**: a resize keeps every symmetry the part has (about an axis, a centre plane) and says
  what moves on each side; a one-sided cut only when nothing else fits, said so.
- **Render a part with what it mates with**, never alone: a trim that looks clean on its own reads as a mistake next to
  the round part bolted to it.
- **The page comes before the plan is approved**, in plan mode too (the scratch build and the page touch nothing in
  the repo): a plan whose first step is "build the preview" is not one to ask approval for. A decision that changes
  after that - another option, a round of feedback, even after "start the branch" - gets its own render before the
  repo is touched. What moves (a sensor and its magnet, a bracket on a turning link) gets a posable model with joint
  sliders: `robot/AGENTS.md` "A posable preview". Where plan mode blocks building or publishing the page, say so
  plainly and ask the user to leave it (Shift+Tab); never call ExitPlanMode to get there.
- **Change only what was asked.** Every other dimension stays at the branch's value: an option shown beside an earlier
  round is not carried into the next one. When the asked-for shape clashes with another part, build it anyway, render
  the clash with its numbers (the overlap, the motion it blocks) and ask how to resolve it - a feature a constraint
  forces, added without showing the constraint, reads as a design choice the user never made. A change asked of one
  robot link stays inside that link: when a constraint forces something to move, look for the compensation in that
  link first and say plainly what it alone cannot give; a fix that reaches another link (its inset, its flange and
  bolts) is one more option beside it, with its cost, never folded into the main pick.
- **The gripper stays in line with the base** (the user's requirement): at the home pose the gripper's roll axis R′
  lies in the plane of the base_yaw axis, as `ELBOW_INSET` and `PITCH_INSET` place it (`docs/forearm_roll.md` §1,
  `docs/wrist_roll.md` §5). An option that moves R′ along the pitch axes (wrist_link's `axis_h`, the wrist's or the
  forearm's inset) shows the compensation that brings it back, and its cost, before asking - measured on the
  gripper's own parts in the arm, not on drawn axis rods.

## Two machines (Fedora Linux PC + arm64 Mac)
Push before leaving a machine, pull on arrival — git is the only sync channel (root `AGENTS.md` "Two development
machines"; CI is the third machine: root `AGENTS.md` "CI").
- **Per-machine state git does not carry** — after a pull that changes `pyproject.toml` / `uv.lock`, follow
  `docs/toolchain.md`.
- **What is committed:** only the inputs — `reference/**/*.step`, `vendor/*.step` — and `robot/meshes/*.stl` with
  `robot/collision/*.stl`, plain git files (older commits hold them as Git LFS pointers - `git log -S filter=lfs --
  :/.gitattributes` finds where that ends - so checking one of those out to build it needs `git-lfs`). **No generated
  STEP is committed**, part
  STEPs included (the root `.gitignore`'s `*.step`: `git check-ignore -v cad/parts/<group>/<name>.step` from the repo
  root must print that rule - on the Mac, with `core.ignorecase=true`, its `*.STEP` twin): cad writes deterministic
  bytes per kernel AND per machine — the other machine writes the same geometry with other float noise (≤ 2e-10 mm),
  and the STEP header names the OCCT version — so each machine builds its own; a fresh clone has none until
  `./cadtool gen assemblies/arm.py`. Nothing else lands in the tree: no `__cadgen__/`, no sidecar.
- **Written once, on one machine:** the committed files a tool generates — `robot/meshes/*.stl` and
  `robot/collision/*.stl` (re-exported per change, never as a side effect), `vendor/*.step` (`vendor/AGENTS.md`),
  `reference/native/` (`reference/AGENTS.md`).
- `cadtool` runs on bash 3.2 (root `AGENTS.md`): under `set -u` an empty array is unset — expand optional arrays as
  `${arr[@]+"${arr[@]}"}`. No exact-equality asserts on floating-point results (tessellations of spline geometry
  differ per architecture). Changes must work on both machines by construction; there is no per-machine sign-off to
  track or report.

## Gotchas (all verified)
- The engine keys a body by the files it READ, not the ones it only checked for: a part whose vendor file appears
  after its last build still reads `took … nothing ran` or `built … bodies 1 replayed; 0 misses` (its body never opened
  that file: `lib/cots.hybrid()` asks `exists()` first) — `./cadtool gen <part> --force` once (its next run says
  `changed`); the assemblies then follow.
- The arm can go stale: after a source edit, the arm's next run must name what it rebuilt - `nothing ran` there is a
  stale arm (the engine kept its document under the edited sources' key, in memory or in the shared cache) while each
  part rebuilt alone is right, so the hash gate would pass on old geometry. Seen with a source edited while `gen` ran
  (so never edit sources a running `gen` reaches), with a fresh worktree whose baseline arm came from the cache, and
  with a warm engine through an edit of a constant a module's `DEFAULT` is computed from. `gen assemblies/arm.py
  --force` clears it, before the hash gate (it can rewrite other STEPs' bytes: settle them with `inspect diff`). A
  module-level constant computed at import from another module's `DEFAULT` (`lib/mounts.py`'s idler places) stays old
  in a warm worker even through `--force` - its own source did not change: `./cadtool stop` first, then `--force`, and
  check the moved occurrences in `inspect diff`. The main checkout goes stale the same way after a pull that brings a
  merge: rebuild its arm with `--force` before showing it, then confirm a changed part with `./cadtool inspect`.
- Don't compare large STEP artifacts with `git diff`; compare source, `inspect` output and snapshots. A STEP edited
  (or deleted) by anything but its model comes back on the model's next run, byte for byte (`wrote …`).
- A model run takes no options: `./cadtool gen` refuses any flag but its own `--force` (`CAD_ENGINE_MEMO=0`: every
  kernel call runs again); for anything else (`--totals`, a preview) use `./cadtool python -c`.
- cad writes equal parts as ONE STEP product named after the first of them (the yaw, elbow and roll idler screws
  are one product, `yaw_idler_screw:base_yaw`); each instance keeps its own name. Read a STEP's tree with
  `cad.step.read` (or `./cadtool inspect`), which gives the instance names - build123d's `import_step` gives the
  product's.
- A part whose result sits at the origin is ONE STEP product named after it, its occurrence path `<name>`
  (`j1_coupler`); a result that carries a placement of its own is held in a product of that name, its path
  `<name>/<name>` (`base_tower`). `./cadtool inspect` lists a file's paths; a ref `<name>/face N` resolves in both.
- `./cadtool snapshot` fits every view to its model: the `--camera` JSON's `orthographicHalfHeight` is ignored, whatever
  `--help` says. To render versions at one scale, draw one with `--json`, take the camera it settled on from its report
  (`settledCamera`) and draw each version as a job with that `camera` and `"output": {"tightFrame": false}` - drawn
  exactly, with no fit: `./cadtool snapshot <file> --job job.json` (the job's `outputs` name its pictures, so no
  `<out.png>`).
- A snapshot taken right after a rebuild once drew the STEP's previous version (the same command a minute later drew
  the new one): when a render does not show a change you made, run it again before looking for the cause.

## Docs
- A rule lives in the ONE AGENTS.md / README of the folder it governs; a rule that spans folders lives here. Change it
  there — never restate it in a second file (point at it instead).
- Docs name constants, never numbers, and point at code; they never list inventories (parts, counts) or quote totals
  (leaves / solids / bought pieces / pinned children) — `./cadtool help`, `parts.names()`, the tests and the locks
  (`tests/AGENTS.md` "Where the locks live") are those lists; their history is `git log -p` on the lock files.
- `docs/open_issues.md`, the commit message as the record, no dated history: root `AGENTS.md` Docs / Git workflow.
