# software/control/ — the arm's motor control

Loads when you work in `software/control/`. The repo-wide rules (git, pixi and uv, ruff, ty and the hooks, CI, docs)
are the root `AGENTS.md`; setup, configuring the boards and running the pendant are `README.md`; the layers and
the plan for the next ones are `docs/architecture.md`; the MKS CAN protocol is `docs/mks_can_protocol.md`.

## Running
- This folder is part of `software/`'s pixi workspace (`../pixi.toml`; the package installed editable, the tools
  pinned there, their rules `../ruff.toml` and `../ty.toml`). `pixi run check` runs ruff, ty and the tests; each on
  its own: `pixi run pytest` here, `pixi run ruff check` and `pixi run ty check control` from `software/`. All three
  are clean, keep them clean. CI runs all three. `pixi run check-all` adds the ROS side, whose nodes stand on this
  package (`../ros/AGENTS.md`): a change here that they use is checked there too.
- The one tool is the pendant (the user's name for it, after an industrial arm's teach pendant): `pixi run pendant`
  (finds the CANable; `--fake` for simulated boards that move in time). There is no terminal tool, by the user's
  choice: the pendant is what they drive the boards with, so new tools and fixes go there. After adding or renaming
  an entry point (`[project.scripts]`), `pixi reinstall robotic-arm` in `software/`.
- **Port 8765 is usually the user's live pendant**, on the arm. A session's own server goes on another port
  (`pixi run pendant --fake --no-browser --no-scan --port <n>` in `software/`; `lsof -iTCP:<port>` first). Never
  kill the user's pendant: ask them to stop it (Ctrl+C); one the session started itself stops by its own task.
  Before restarting a pendant on the arm, check every motor has stopped (`/api/state`): a restart zeroes the boards
  again and loses a hand-set reference. A change to the page only (`static/`) needs a browser refresh, not a restart
  (the server reads `static/` on every request). The API wants the page's token in the header `X-Pendant-Token`.
- **Before anything moves the arm** (a session's script, a test on the real boards, a first guarded move): say the
  plan in two or three plain lines first - which joint, how far, how fast, which way, what stops it - for the user is
  at the arm. A direction nobody has confirmed is proved with a small guarded move first (a travel guard that sends
  STOP), the guard sized from the routine's own legs, never a round number. After anything unexpected - a wrong
  direction, a stall, no edge found - stop, report plainly and wait: never start the next run on your own.
- **"It moved by itself"**: read the `tx` lines of the pendant's log (`/api/state`) before calling motion a runaway.
  A runaway shows no `tx` move to that board, status "stopped" and an error growing with the position; a steady speed
  at the limit with `F5` moves in the log is the user jogging. Ask before sending Disable or STOP: the user is at the
  arm and does it faster.
- The tests never reach hardware: they use python-can's virtual bus and `robotic_arm.fake` only (and, for the
  adapter's lock, a pseudo-terminal standing in for the CANable).
  `pendant --fake --no-browser --port <n>` serves the page on simulated boards (to drive it with a headless
  browser, say).
- Never run CAD code with `software/`'s environment: `cad/` is its own uv project.

## Code layout
- `src/robotic_arm/` is the package (hatchling, `packages = ["src/robotic_arm"]`). It imports nothing outside
  itself but python-can and pyserial: other projects install it (`uv add --editable`), so keep it that way.
- Layers, each calling only those below it: `can_interface` → `motor_driver` → `joint` → `arm`; `config` holds the
  arm's constants, `settings` the arm's saved settings, `fake` simulates boards. `kinematics` reads the CAD's
  `cad/robot/arm.urdf` (found from its own place in the checkout; standard library only) and places the links for
  given angles; it calls no other layer. The pendant (`pendant/`) sits on top.
- One program on the CANable at a time: `can_interface` takes an slcan adapter's serial device with `flock` before
  python-can writes a byte to it (`take_adapter`; its opening "C" would close the channel of the program using it),
  and a second program is refused, naming the device - the pendant, `robotic_arm.Arm` in another project, and ROS's
  C++ driver (`software/ros/src/mks_servo`'s `SlcanBus`, the same lock) alike. Windows needs none: a COM port opens
  once. socketcan and the virtual bus are shared by design and take none.
- **Homing is the user's** (the user's choices, 2026-12-06): only the user homes, from the pendant, and no other
  program moves the arm until all six joints were homed there by a homing run (a hand-set reference does not count)
  and that homing still holds. `homing.py` is the homing record (`homing.json` in this machine's settings folder,
  `homing.default_path`): each joint's board and sign, where its switch sits on its encoder, the encoders' last
  readings; a joint's homing holds while its encoder reads within `MATCH_COUNTS` of that on the same board and sign.
  `Arm` moves nothing until `check_homing` passes, refuses `USER_ONLY` (homing, Set zero, calibration, restore
  defaults, restart) always, and writes its last readings back in `save_homing` / on leaving a `with` block. The
  pendant's `Rig.sync_homing` keeps the record current (each motor's `Bench.homing_entry`, every
  `HOMING_SYNC_S`, and the last readings on close), and a board's first come-on keeps a recorded homing that holds
  instead of its Set zero (`Bench._keep_homing`). Never add code that homes or zeroes a board on its own, in the
  package or the pendant. A test passes its own record (`homing_path` / `HomingFile`), never this machine's.
- The Twin, the page's middle (`pendant/twin.py`, `static/twin.js`), only draws: it sends nothing, and the page
  gets its angles from the motor cards it already polls (`Bench.twin_view`). It draws each joint at its URDF angle,
  `JointSettings.to_urdf` - the saved `urdf_offset_deg` + `urdf_direction` x its angle - so the arm's 0 (homed, at
  its preset) draws as the arm stands then; the mapping is measured on the arm, and it leaves `sign` and every saved
  angle as they are (a joint whose + turns against the URDF's has direction -1). `static/vendor/three/` is three.js 0.187.0 from the npm
  package, served as the page's own files (the CSP takes scripts from the server only): never edited, except the two
  addons' `from 'three'` line, rewritten to `./three.module.js` (no import map: an inline script). A bump copies
  `build/three.module.js`, `build/three.core.js`, `examples/jsm/controls/OrbitControls.js` and
  `examples/jsm/loaders/STLLoader.js` (as `orbit_controls.js` / `stl_loader.js`: every name lowercase) and that line
  again; `tests/test_twin.py` checks it. The meshes go out at `/mesh/<name>` - only those the URDF names.
  The Twin also draws the motion-capture balls glued on the arm, each a grey sphere on its link (named when pointed at,
  hidden with the "tracker balls" box): `kinematics.load_markers` reads them from `cad/robot/markers.json`, beside
  the URDF (what each field means and how a ball is re-derived: `cad/robot/AGENTS.md` Tracker balls), and `/api/twin`
  sends each one's centre in its link's frame. A file that cannot be read leaves the arm drawn without them, the box
  disabled and its tooltip saying why; `tests/test_twin.py` checks every ball sits on a link of the URDF.
- The arm's saved settings (`settings.py`, `arm_settings.json` beside it, committed) are what every program that
  drives the arm uses: each joint's position limits, preset (where its homing ends, inside them) and home angle
  (the angle homing gives its switch), top and normal speed, board ramp, S-curve and board settings. The limits and
  the home angle are set on the real arm, by the user's choice: nothing comes from the CAD and nothing is set until
  it is saved - a side not saved is open, and with no home angle saved the switch is 0 (`config.JOINTS`' limits and
  home angles are the CAD's, kept for `cad/tests/test_robot.py`, used by no move). The preset, the home angle and the
  URDF mapping (`urdf_offset_deg`, `urdf_direction`: the arm's angle to the CAD's, for the Twin and any program that
  needs the CAD's angles) are optional entries, written once set. A home angle change renames every joint angle: the
  saved limits, preset and URDF offset move with it and keep their place on the arm (`Bench.set_home`). `Arm` loads the file by default and every move is
  checked against it; a caller's `JointLimits`
  narrow it, never widen it. The pendant writes it - Min / Max here at once once the joint has a reference, the rest
  with Save (the user's choice: trial values on the page until then) - in the checkout it runs from, so a session that
  runs the pendant from its worktree saves there. Like `config.py`, `settings.py` imports only the standard library
  and `config` (`tests/test_settings.py` checks), and a test never reads the real file for its values: it passes
  `settings.defaults()` or writes its own under `tmp_path`. `to_json` writes the file (one entry a line); a hand edit
  keeps that form (the test compares).
- The pendant (`pendant/`): `bus.py` is the only code there that touches the CAN bus, on its own thread (a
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
  It uses the standard library only (`http.server`, no web framework). `saved.py` holds the arm's settings file as
  the page changes it (`ArmSettingsFile`: written at once, `uncommitted` asks git; `--fake` writes nothing) and bench
  mode's speed limit and Speed per joint on this machine (`SavedJoints`, the machine's settings folder): only
  `server.main` opens the real ones, and a Bench or Rig given none keeps the arm's in memory (`settings.defaults()`)
  and bench mode's not at all - a test passes its own, never the real files. With a reference the limits are the
  saved ones (`Bench._saved_bounds`), without one the run's own in counts; homing clears the reference while it runs,
  and a centre homing that ends without finding home brings it back (`restore_reference`: only while
  `Bench._zero_epoch` - bumped by everything that moves, or may move, the encoder's zero - is unchanged); a homing
  that succeeds then goes to the joint's preset when the page asks (`routines._then_preset`, inside the routine, so
  Cancel and STOP stop it).
  Speed and smoothing are each joint's own (`Bench.speeds`, `Bench.profile`), by the user's choice: nothing carries
  over from one joint to another, so a setting the page shows is the active motor's, held on the server.
- The live angle stream (`pendant/share.py`, the user's choices, 2026-12-06): every `SHARE_S` the pendant sends one
  UDP datagram to 127.0.0.1:`--angles-port` (default `DEFAULT_PORT` 8766, always on; 0 none) - each joint's
  `Bench.share_view`: its angle, its URDF angle by the saved mapping, the encoder reading's receive time
  (`Readout.counts_ns`, python-can's timestamp, `time.time_ns()`'s clock) and homed. It is how another program (the
  EC518 viewer, or ROS's mirror: `software/ros/AGENTS.md`) watches the arm while the pendant holds the bus. Keep
  it one way: the pendant never reads that socket, nothing it carries can move, home, zero or change a setting,
  and it never touches the rig (`Rig.touch`), so the page-silence stop still fires (`tests/test_share.py` checks). A
  change to the datagram's fields bumps `share.VERSION` (and `software/ros`'s mirror, which reads it).
- `config.py` imports only the standard library: `cad/tests/test_robot.py` loads it by its path and checks `JOINTS`'
  ratios, limits and home angles against `cad/lib/params.py` (`tests/test_config.py` checks the imports). What the
  table must match - the joints, the reductions and which way round `gear_ratio` reads (output turns per motor
  turn), the home angles - is `cad/robot/AGENTS.md`. base_yaw's `sign` (-1) is measured, forearm_roll's,
  wrist_pitch's and wrist_roll's (-1) are the user's call on the arm (+ turned them the wrong way); the other two are
  unconfirmed
  (`cad/docs/open_issues.md`). A sign change renames every saved angle of that joint - home angle, limits, preset
  negated, the min and max swapped, and `urdf_direction` flipped (`urdf_offset_deg` stays) - so each keeps its place
  on the arm and the Twin draws it where it was. When the user says a joint is "flipped", ask what they see, in plain
  words - "you press + on <joint>: the real joint turns __, the drawing turns __?" - and, apart from that, which way +
  should turn the real joint: clockwise or counter-clockwise, seen from where (or let them watch + on
  `pendant --fake` from the branch before its pull request merges). Then: if the drawing turns against the real
  joint, flip `urdf_direction` alone; if + turns the real joint the wrong way, the drawing with it, flip `sign` (the
  rename above); if both, flip `sign` and keep `urdf_direction`'s old value. A wrong guess costs a restart and a full
  re-homing.
- Every MKS byte follows the manual V1.0.9, checked against it (never from memory); `tests/test_motor_driver.py`
  holds the manual's example frames. The boards run mixed firmware (V1.0.9, and V1.0.6 on shoulder_pitch and
  elbow_pitch: `cad/docs/open_issues.md`): a command or byte the version notes date goes in its docstring, and the
  driver takes either reply where the manual shows they differ.
- An experiment's limits are its own: `JointLimits` passed in by the caller. The arm's own limits are its saved
  settings; `config.JOINTS` holds only the CAD's numbers.
