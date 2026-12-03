# software/control/ — the arm's motor control

Loads when you work in `software/control/`. The repo-wide rules (git, uv, ruff, ty and the hooks, CI, docs) are the
root `AGENTS.md`; setup, configuring the boards and running the dashboard are `README.md`; the layers and the plan
for the next ones are `docs/architecture.md`; the MKS CAN protocol is `docs/mks_can_protocol.md`.

## Running
- `uv run pytest`, `uv run ruff check` and `uv run ty check` from `software/control/`; all three are clean, keep them
  clean. CI runs all three.
- The one tool is the dashboard: `uv run dashboard` (finds the CANable; `--fake` for simulated boards that move in
  time); `launch_dashboard.bat` runs it on Windows. There is no terminal tool, by the user's choice: the
  dashboard is what they drive the boards with, so new tools and fixes go there. After adding or renaming an entry
  point (`[project.scripts]`), `uv sync`.
- The tests never reach hardware: they use python-can's virtual bus and `robotic_arm.fake` only.
  `dashboard --fake --no-browser --port <n>` serves the page on simulated boards (to drive it with a headless
  browser, say).
- Never run CAD code with this venv: `cad/` is its own uv project.

## Code layout
- `src/robotic_arm/` is the package (hatchling, `packages = ["src/robotic_arm"]`). It imports nothing outside
  itself but python-can and pyserial: other projects install it (`uv add --editable`), so keep it that way.
- Layers, each calling only those below it: `can_interface` → `motor_driver` → `joint` → `arm`; `config` holds the
  arm's constants, `fake` simulates boards. The dashboard (`dashboard/`) sits on top.
- The dashboard (`dashboard/`): `bus.py` is the only code there that touches the CAN bus, on its own thread (a
  CANInterface is not thread-safe), and it never blocks for long, so a stop goes out at once; it polls every board
  and hands every reply and tick to every motor's listener. `bench.py` (one motor) owns every check and safety
  rule; `rig.py` holds the motors on the page - which is active, STOP for all, moves together (every target checked
  before any is sent). The page (`static/`) is trusted with none of them: a move the page asks for is checked in
  `bench.check` (the limits, the speed cap), and the jog keep-alive, the page-silence stop and the run's limit stop
  run on the bus thread's tick. Limits are kept in encoder counts (`Limits.count_lo` / `count_hi`), not in the page's
  units. A shaped (S-curve) move's `shaping.Shaper` sends only under the bench's lock after checking the shaping
  generation, and every stop bumps it (`Bench._stop_shaper`) and purges the queued motion frames (`BusWorker.purge`):
  nothing queued before a stop goes out after it.
  Keep it that way. A new motion command goes through `Bench._start_motion`. A new code that moves the motor goes in
  `RAW_REFUSED`. The server binds 127.0.0.1 only, and checks the page's token and the Host header on every API call.
  It uses the standard library only (`http.server`, no web framework). `saved.py` keeps each joint's speed limits,
  Speed and smoothing between runs, in a file in the machine's settings folder: only `server.main` opens it, and a
  Bench or Rig without `saved` keeps nothing - a test passes its own `SavedJoints(tmp_path / ...)`, never the real
  file. Speed and smoothing are each joint's own (`Bench.speeds`, `Bench.profile`), by the user's choice: nothing
  carries over from one joint to another, so a setting the page shows is the active motor's, held on the server.
- `config.py` imports only the standard library: `cad/tests/test_robot.py` loads it by its path and checks `JOINTS`'
  ratios, limits and home angles against `cad/lib/params.py` (`tests/test_config.py` checks the imports). What the
  table must match - the joints, the reductions and which way round `gear_ratio` reads (output turns per motor
  turn), the home angles - is `cad/robot/AGENTS.md`. Each `sign` is unconfirmed (`cad/docs/open_issues.md`).
- Every MKS byte follows the manual V1.0.9, checked against it (never from memory); `tests/test_motor_driver.py`
  holds the manual's example frames. The boards run mixed firmware (V1.0.9, and V1.0.6 on shoulder_pitch and
  elbow_pitch: `cad/docs/open_issues.md`): a command or byte the version notes date goes in its docstring, and the
  driver takes either reply where the manual shows they differ.
- An experiment's limits are its own: `JointLimits` passed in by the caller. `config.JOINTS` holds only the arm's
  hard limits.
