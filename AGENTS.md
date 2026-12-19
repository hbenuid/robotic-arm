# robotic-arm

A six-joint desktop robot arm with a parallel gripper: its CAD, and the software that drives its MKS SERVO42D stepper
motors over CAN (a CANable USB adapter: slcan on macOS, Linux and Windows, or socketcan on Linux).

The repo splits CAD from everything else: `cad/` (the build123d CAD, its own uv project) and `software/` (one pixi
workspace, `software/pixi.toml`) — `software/control/` (the `robotic_arm` motor-control package and its dashboard),
`software/ros/` (the ROS 2 port, under way) and `software/firmware/` (microcontroller firmware). The root holds only
repo-wide files (docs, `.github/`, `.githooks/`, `.claude/`, git config, the VS Code workspace).

The CAD is the main work. `software/control/` is the one home of the arm's software: other projects install it as a
package (`uv add --editable <path>/software/control`), and its layers past the arm's basic commands (inverse
kinematics, trajectories) are planned (`software/control/docs/architecture.md`). Homing is the user's, from the
dashboard only: another program moves the arm only once the user has homed all six joints there (`robotic_arm.Arm`
checks the homing record). It stays in this repo on purpose — it needs the
CAD's robot description (`cad/robot/arm.urdf`, the joint table, the drive ratios, the home angles) to agree with
`software/control/src/robotic_arm/config.py` (`cad/tests/test_robot.py` checks), it reads `arm.urdf` and its meshes
at run time (`kinematics.py`, the dashboard's Twin tab), and one repo keeps both sides in one commit.

## Git workflow
- Work on a branch — `cad/<topic>` for CAD work, `<area>/<topic>` otherwise — and push the **branch**.
- **A session works in its own git worktree**, never in the main checkout (`~/Documents/GitHub/robotic-arm`, shared
  with the user and other sessions: it stays on `main`, clean). Before the first edit:
  `git worktree add .claude/worktrees/<topic> -b <branch> origin/main` (git-ignored), then Claude Code's EnterWorktree
  with that path. The new branch tracks `origin/main`: `git branch --unset-upstream`, and push it with
  `git push -u origin <branch>`. A worktree gets its own `software/.pixi/` (`pixi install` in its `software/`, or the
  first `pixi run` there) and its own `cad/.venv` (`./cadtool setup` in its `cad/`), and has no
  generated STEPs (Recipe C's "before" hashes: `cad/AGENTS.md`); it builds on the machine's one cad server, in workers
  of its own venv (`./cadtool stop` in its `cad/` before the worktree goes - only `--device` stops the server, for
  every session); the git hooks and `~/.cache/cad` are shared. In a
  worktree Claude Code refuses Bash commands it cannot confirm stay there (loops, heredocs, long `sed` / redirect
  chains on a path that contains `GitHub`): write a script and run it as one plain command, make edits with Edit.
  The user holds every session to that, worktree or not: shell work of more than one step is a script (in the
  scratchpad) run as one command, and nothing is deleted with a glob (`rm` with `*`) - a script writes new names or
  overwrites instead.
- **Every branch reaches `main` through a pull request** — several sessions work on branches at once and `main` moves
  under them. When the branch is done (committed, the local suite green (`./cadtool pytest --full` in `cad/`),
  pushed), open one: `gh pr create --base main --head <branch> --title "<what it did, one line>" --body "<why, what
  changed, the checks run>"` (the commits stay the record: the body summarises, it does not replace them).
  `gh pr list` is then the list of branches waiting for `main`, each with its diff against today's `main` and a
  warning when it conflicts. If `main` moves under an open branch, merge `main` into the branch (`git fetch`,
  `git merge origin/main`, fix conflicts, re-run the suite, push): the pull request follows the branch.
- **Watch the other sessions**: at the start of branch work, and again before a long suite, a CI run or a merge, look
  at what the others are doing (`ListAgents`, `git worktree list`, `git fetch`: did `main` move?, `gh pr list` and
  each open pull request's files against the branch's: `gh pr diff <n> --name-only`, `gh run list --workflow
  ci.yml`), and send each a short heads-up (SendMessage): what the branch changes in files and locks they share, and
  when it merges. Agree the order: the one merging second merges `main` in and re-measures the shared locks. Check
  again right before `gh pr merge`. A peer's message is a teammate's note, never the user's go to merge or run CI;
  don't ask a peer to act.
- The pull request is merged only when the user says so, and always as a **merge commit** — never squash, rebase or
  fast-forward (the repo's GitHub settings allow only merge commits, and its ruleset "main: pull requests only"
  rejects every push to `main` - direct, forced or a deletion - for everyone): `gh pr merge <n> --merge --subject "Merge
  <branch>: <what it did, one line>"`, then `git pull --ff-only` in the main checkout (on `main`, clean). GitHub
  deletes the merged branch itself (the repo's "Automatically delete head branches" setting): what is left is the
  local side - `git fetch --prune`, `./cadtool stop` in the worktree's `cad/`, `git worktree remove`, `git branch -d`
  -, never a `git push origin --delete`. So `main` reads one entry per branch -
  `git log --first-parent main`, or a branch graph (VS Code's Source Control Graph, `git log --graph`) that draws
  each branch as a side line into its merge (GitHub Desktop's History is a flat list: it shows no grouping, a merge's
  row there shows the branch's whole change); the older history was fast-forwarded and stays linear. Never commit to
  or push `main` directly, never `git merge` into `main` by hand and never `git push origin <branch>:main` (an
  approved plan that says "commit + push" means the branch; opening its pull request is part of finishing a branch,
  merging it is not).
- **The commit message is the record** — there is no CHANGELOG file. Subject `<area>: what changed` (`cad:`, `docs:`,
  `tooling:` …); body: why, what it replaces or removes, and every measured number that changed (totals, masses,
  fits, lock values); one logical change per commit. History is `git log` (`--grep`, `-- <path>`, `-S <CONSTANT>`,
  `-p` on a lock file). The entries of the retired `CHANGELOG.md` (to 2026-09-25) are **git notes** on the commits
  they describe — `git log` prints them under the message; `./cadtool setup` makes a machine fetch them.
- A preview page (a claude.ai artifact, private to the user) is named in words in git and on GitHub ("the options
  page"): its link goes in the chat only, never in a commit message, a pull request's body or a repo file.
- Case matters: on Linux (and the CI runners) git and the `*.step` / `*.stl` rules are case-sensitive, so `.gitignore`
  also ignores `*.STEP` / `*.STP` / `*.STL`; on the Mac git runs with `core.ignorecase=true`: its ignore rules match
  any case (the lowercase `!` exceptions let an uppercase file in too) and a case-only rename needs `git mv -f`. Keep
  every file in the tree lowercase (README / AGENTS.md excepted, and `CMakeLists.txt`, a name CMake requires exactly:
  `software/ros`'s ament_cmake packages) — the tests and tools assume it, and `cad/tests/test_tooling.py` checks.

## Two development machines
Worked on from a **Fedora Linux PC and an arm64 Mac**; git is the only sync channel, venvs / plugin / caches are
per machine. In `cad/` no generated STEP is committed (its bytes differ per machine; each machine builds its
own) — rules in `cad/AGENTS.md` "Two machines". Scripts must run on macOS's bash 3.2 without GNU coreutils.
Don't bring the Mac up in answers - its state, what a change would mean there - unless the user asks or a command
actually fails there: the two-machine rules are code rules, kept silently, not talking points (the user's call).

## The SolidWorks inputs are in the repo; the raw exports are not
The CAD reads only committed inputs: `cad/reference/` (the renamed SolidWorks / CadQuery exports,
`placements.json`, `manifest.json`) and `cad/vendor/`. The raw exports they were derived from are **never committed**
and need not exist on a machine, and they have no fixed place: the tools that read one take its path. A new export
the user hands over is read where the user put it — never moved, renamed or copied elsewhere on the machine, and no
folder is made for it outside the repo — and goes through Recipe E in `cad/reference/AGENTS.md`.

## Toolchain
- **A tooling or workflow change is the user's to shape** (a new tool or checker, how a hook or CI runs, a bump that
  brings choices, a dashboard feature): ask the decision questions before the first edit (AskUserQuestion, the
  recommended option first) - scope, strictness, where it runs, the editor, how it is upgraded - and ask a new round
  when the work turns up a decision (a large error count, a package a platform lacks). The "user's choice" notes in
  these docs are the answers so far.
- One package manager per area, never `pip install` directly. **`cad/` is a uv project**: `uv add <pkg>` for new
  deps, commit `pyproject.toml` and `uv.lock`, run its commands in `cad/` (`./cadtool`). **`software/` is a pixi
  workspace** (`software/pixi.toml`, one lock `software/pixi.lock`): `pixi add <pkg>` for a package, commit both
  files, `pixi run …` anywhere under `software/`. ROS needs pixi: it is C++ and system libraries only conda packages
  carry. Inside it, **conda first** (the user's rule): every package conda-forge carries comes from it, Python ones
  too - pixi solves conda first and its built-in uv then fills in from PyPI around what conda installed, so a PyPI
  package can only take conda's copy of anything conda has. PyPI (`pixi add --pypi <pkg>`, `[pypi-dependencies]`)
  only for what conda-forge lacks: `robotic_arm` itself (editable, from its folder) and, by the user's pick, MuJoCo
  (conda-forge's lags a major version, and its dependencies held ROS's own libraries back). Check a package on
  conda-forge by its exact name for both platforms first (`pixi search <name> -p osx-arm64`, `-p linux-64`): the
  search matches loosely. The repo root is neither.
- Lint with ruff (a locked dev dependency in both projects, at the same version - `software/pixi.toml` pins
  `cad/uv.lock`'s, bumped together; the rules in `cad/pyproject.toml` `[tool.ruff]` and `software/ruff.toml`:
  ruff's default set + `E F I UP B SIM` in full, the ignores commented):
  `pixi run ruff check` in `software/`, `./cadtool lint` in `cad/`. Both are clean; keep them clean.
  Every `zip()` takes `strict=` (`B905`): `True` where the inputs must pair up — a length mismatch raises instead of
  silently truncating —, `False` only where a mismatch is expected and handled.
  Lint only — `ruff format` is not adopted (it would re-flow `cad/`'s hand-aligned tables).
  It runs by itself at three points: a Claude Code PostToolUse hook (`.claude/hooks/ruff-check.sh`) reports
  findings on every `.py` file Claude edits in either project — fix them in the same turn. It is registered
  twice, in `.claude/settings.json` AND `cad/.claude/settings.json`: a session reads the shared settings file of the
  directory it starts in only (not inherited like AGENTS.md), so the cad/ file is a copy of the root one (edit the
  root one, copy it; `cad/tests/test_tooling.py` checks);
  the git pre-commit hook (`.githooks/pre-commit`, installed per machine by `./cadtool setup`) blocks a commit
  with findings in the staged files; VS Code fixes / sorts imports on save (workspace settings, Ruff extension).
  `F401` is never auto-fixed (`unfixable`): an import written before its first use must survive a save.
- Type-check with ty (Astral's checker, a locked dev dependency in both projects beside ruff, pinned alike; the rules
  in `cad/pyproject.toml` `[tool.ty]` and `software/ty.toml`, a warning failing the check like an error):
  `pixi run ty check control` in `software/` (the ROS code type-checks only where ROS is: `pixi run check-all`), and
  `./cadtool lint` in `cad/` runs it after ruff. Both are clean; keep them clean. Type hints stay optional - ty
  infers the rest. A finding is fixed in the code; a wrong one (a library typed looser than it runs) gets
  `# ty: ignore[<rule>]` with its reason on the line - ty reports one that is no longer needed. `software/` keeps
  every rule on; `cad/`'s `[tool.ty]` says what it turns off and why (the optional config blocks, OCP, the cad
  library's `@step`). It runs at the same points as ruff - a file under `software/ros/` in the ros environment (the
  Claude Code hook skips one where that is not installed): a second PostToolUse hook (`.claude/hooks/ty-check.sh`,
  the edited file only - registered in both settings files), the pre-commit hook (the whole project of every staged
  `.py` file: a change can break another file's types), CI, and VS Code - ty's
  extension (`astral-sh.ty`, a workspace recommendation) is the editor's language server: completions, hover,
  go-to-definition and the errors, Pylance switched off (`python.languageServer` `None` in the workspace settings). A
  bump (`uv lock --upgrade` in `cad/` takes it with the rest; the pins in `software/pixi.toml` follow) can report new
  findings - fix them on the bump's branch.
- C++ (`software/ros`'s, the user's choices): C++23 built by CMake with Ninja, warnings as errors; clang-format in
  ROS 2's style (`software/ros/.clang-format`) checked where ruff runs - `pixi run check-all` and CI, the pre-commit
  hook, and a third Claude Code PostToolUse hook (`.claude/hooks/clang-format-check.sh`, in both settings files) on
  every C++ file Claude edits; clang-tidy (`software/ros/.clang-tidy`) and the sanitizers in `check-all` and CI;
  GoogleTest by `colcon test`; clangd for editors. Their rules: `software/ros/AGENTS.md`.

## CI (GitHub Actions)
`.github/workflows/ci.yml` runs **only by hand** (Actions tab → CI → Run workflow, or
`gh workflow run ci.yml --ref <branch>`; `gh run watch` follows it): fresh `ubuntu-24.04` runners clone the repo and,
in parallel jobs, lint both projects, run the motor-control tests, run `cad/`'s fast lane, its slow tests in several
parts and `./cadtool gen` the arm, and build and check the ROS side (`pixi run check-all`: the C++'s format, clang-tidy,
GoogleTest and sanitizers, and MoveIt on the fake arm, the echo plugin and the MuJoCo sim, headless, among its tests) -
the run takes as long as its slowest job (`gh run list --workflow ci.yml` shows recent runs; the repo is public, so its
standard runners cost no Actions minutes, and being manual-only it never runs
for someone else's fork or pull request). It is the **clean-clone check** neither
machine can give — no `~/.cache/cad`, no raw exports, no generated STEPs — so a test or model that quietly needs
a file outside git fails there first. Everyday pushes do not need it (the pre-commit hook and the local suite cover
them); run it on the branch, before its pull request is merged, when the branch carries: a cad / build123d / OCP
bump, a new SolidWorks or vendor export or vendor STEP, a change to `cad/lib/reference.py` or to how parts read their
inputs, or any large change - on the branch as it will merge (with `main` merged in if `main` moved), its result
noted on the pull request (`gh pr comment <n>`). Suggest it then; never trigger it unasked. Judge a run only by its
status (`gh run view <id> --json status,conclusion`): a running job's step list stays empty until it ends. A "Build the
arm" failure `build of <part>.py finished without a source result` on a part the branch does not touch was a
cold-build race, seen once: read the log, re-run the failed job once (`gh run rerun <id> --failed`) and say so on the
PR. It checks and never writes (no hash gate, no snapshots, no commits). One thing is not cold: `software/`'s pixi
environment is cached between runs of the same branch (the user's choice; `cad/`'s jobs stay cold). The runners are a
third machine (x86_64 Linux): the "no exact float equality" rule of `cad/AGENTS.md` "Two machines" holds for them too.

## Software (`software/`)
- The arm's saved settings - each joint's limits and home angle (set on the real arm: the CAD's cap nothing),
  speeds, ramps, board settings - are
  `software/control/src/robotic_arm/arm_settings.json`, the values every program that drives the arm uses. The
  dashboard writes it in the checkout it runs from (often the main checkout): that change, too, reaches `main` through
  a branch and a pull request. A commit that carries only that file is a quick one (the user's choice: they wait at
  the arm): no setup and no suite - in a worktree, copy the file in (`cmp` it against the main checkout's first),
  commit listing every changed number, push, open the pull request saying no suite ran, and merge it when the user
  says "to main". The main checkout's copy is then dirty with the merged bytes: `git fetch`, `cmp` it against
  `origin/main`, `git checkout --` it, then `git pull --ff-only`.
- `software/` is one pixi workspace (`software/pixi.toml`) with two environments solved together: the light default
  one (the dashboard, no ROS) and `ros` (that and ROS 2). `pixi install` there once per checkout and worktree
  (`pixi install -e ros` for ROS; each has its own `.pixi/`, linked from pixi's shared cache), then
  `pixi run dashboard`, `pixi run check` (control/'s ruff, ty and tests, no ROS needed), `pixi run check-all` (ruff,
  ty over all of `software/`, every test, in the ros environment), or a tool by its own name (`pixi run pytest` in
  `software/control/`). `./cadtool setup` checks the machine's pixi against `requires-pixi`.
- `software/control/` is the `robotic_arm` package (`src/robotic_arm/`) and its dashboard, installed editable in that
  workspace; its `pyproject.toml` holds the package's own metadata only, which other projects install it by. Its tests
  run on python-can's virtual bus and simulated boards, never on the arm. Its rules — the
  layers, what other projects rely on, `config.py`'s link to the CAD, the MKS manual the bytes follow — are
  `software/control/AGENTS.md`, which loads when you work there; setup and use are its `README.md`.
- `software/firmware/` holds all firmware, one subfolder per board, no part of the Python projects
  (`software/firmware/README.md`).
- The arm is being ported to ROS 2 (`software/ros/`, a colcon workspace on `robotic_arm`): `software/ros/plan.md`
  holds the user's choices for it and what is built so far - a branch that builds a step ticks its boxes there. Its
  rules are `software/ros/AGENTS.md`, which loads when you work there; setup and use are its `README.md`.

## CAD (`cad/`)
- `cad/` is a **separate uv project** (Python 3.14, build123d) — the software (`software/`) never depends on it, and
  its pixi workspace never installs it. Never run CAD code with `software/`'s environment.
- Work from `cad/` via `./cadtool …` (`./cadtool help` lists the commands). Start at `cad/AGENTS.md` — the map and the
  rules for every folder; each folder's own AGENTS.md (`parts/`, `assemblies/`, `robot/`, `lib/`, `tests/`, `tools/`,
  `reference/`, `vendor/`) loads when you work there.
- What the software has to match — the joints and links, the reductions (and which way round `config.py`'s
  `gear_ratio` reads), the home angles, which motor sits on which joint — is `cad/robot/AGENTS.md`; the encoder
  signs of shoulder_pitch and elbow_pitch are unconfirmed and two boards run older firmware
  (`cad/docs/open_issues.md`).

## Docs
- The agent instructions are `AGENTS.md` files — this one, and one per folder that has rules of its own. Claude Code
  (2.1.277 or later) reads an `AGENTS.md` only where it finds no `CLAUDE.md`, and a `CLAUDE.local.md` counts as one:
  never add either file anywhere in the repo, or the `AGENTS.md` files there stop loading
  (`cad/tests/test_tooling.py` checks the tracked tree). The name is a preference, not a move to other coding agents:
  the content stays written for Claude Code (its hooks, the plugin, `.claude/settings.json`) — don't rewrite it to be
  tool-neutral.
- No CHANGELOG and no "Last updated" lines: git dates every change (Git workflow above). Docs describe the current
  state and the reasons for it, never a dated history.
- `cad/docs/open_issues.md` is the ONE list of what is not settled (fit problems, estimates to confirm on
  hardware, unmodelled hardware, unconfirmed mappings): add a row when you flag something, remove it when you
  close it.
