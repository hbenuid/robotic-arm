# tools/ — scripts that derive, check and export

Loads when you work in `tools/`. Tools sit near the right end of the layering (`cad/AGENTS.md` Layering): they may
import `lib`, `parts`, `assemblies` and `robot`; only `tests` imports them.

## Rules
- Run a tool from `cad/` as `./cadtool python tools/<path>.py [args]` (the venv, `PYTHONPATH=cad/`) — never bare
  `python`. `./cadtool inspect` is `tools/step_facts.py`.
- A tool is not a model: it may import build123d at module level (the lazy-kernel rule covers models and their
  import closure), and it builds bodies in-process — `parts.build(name)` / `lib.models.raw(model)` — never by calling
  a model (`cad/AGENTS.md` "Never call a model outside a build").
- `tools/cycloidal/export_cadquery.py` runs in the CadQuery venv of a `cycloidal_drive` checkout (a commit in this
  repo's history: `reference/AGENTS.md` "Regenerating"), never ours, and holds `cad/`'s one `sys.path` line
  (`tests/test_layering.py SYS_PATH_ALLOWED`).
- The tools marked *writes* below change committed inputs: run them only as their recipe says — Recipe A
  (`parts/AGENTS.md`), B (`assemblies/AGENTS.md`), C (`cad/AGENTS.md`), D (`vendor/AGENTS.md`), the regeneration order
  (`reference/AGENTS.md`). The ones that write a STEP or STL run on ONE machine per change (`cad/AGENTS.md` "Two machines": Written once,
  on one machine).

## What is here
| tool | does | writes |
|---|---|---|
| `bom.py` | the print list (each part's quantity and layer height, `layer_mm()`) and the buy list from the make/buy label; `EXTRAS` = purchased items with no geometry, and the order line of a part modelled but not placed yet (`parts/AGENTS.md`) | — (stdout) |
| `export_printables.py` | one STEP per printed part into `print/` (git-ignored) | — |
| `export_gauges.py` | the fit gauges (`lib/gauges`): one STEP per bed plate into `print/gauges/` (git-ignored), every coupon a named body; `--list` the gauges, their sizes and the arm's; how to print and read them: its docstring | — |
| `step_facts.py` | `./cadtool inspect` / `inspect diff` of saved STEPs | — |
| `stop_workers.py` | `./cadtool stop`: this venv's idle workers on the machine's one server, from `cad server status --json` | — |
| `robot/derive.py` | joint origins, link inertials, URDF / SDF / MJCF (MuJoCo) drafts; `--check` compares the checked-in files | — (stdout) |
| `robot/export_link_meshes.py` | `robot/meshes/<link>.stl` (`tests/test_robot.py` fails on a stale one) | *writes* |
| `robot/export_collision_pieces.py` | `robot/collision/<link>_<n>.stl`, each link's convex pieces from its committed mesh (CoACD, coarse); `--urdf` / `--sdf` print the `<collision>` elements to copy (`tests/test_robot.py`: convex, holding the link, named exactly in both files) | *writes* |
| `reference/import_solidworks.py` | the SolidWorks exports → `reference/solidworks/`, seeds `vendor/`, `manifest.json`; `--only <name>`: one part whose vendor file is its reference, mirrored, its entry alone (no export tree) | *writes* |
| `reference/extract_placements.py` | the monolith → `placements.json` (+ `vendor/nema17_pancake.step` unless `--no-pancake`) | *writes* |
| `reference/mount_placements.py` | the `lib/mounts.py` records merged into `placements.json` | *writes* |
| `reference/split_mks_motor.py` | the MKS kit exports → `vendor/nema17_40mm`, `mks_servo42d`, `nema17_48mm` | *writes* |
| `reference/trim_mks_servo57d.py` | MKS's 57D finished-motor export → `vendor/mks_servo57d_76mm` (what shows through the cover, re-framed) | *writes* |
| `reference/import_native.py` | a native part's accepted build → `reference/native/`, its manifest entry | *writes* |
| `cycloidal/export_cadquery.py` | the drive's CadQuery exports (in the `cycloidal_drive` checkout, its git-ignored `export/`) | — |
| `cycloidal/import_cadquery.py` | those exports → `reference/cycloidal/`, their manifest entries | *writes* |
