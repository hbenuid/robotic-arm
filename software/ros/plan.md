# The ROS 2 port: plan and progress

The arm on ROS 2 (Lyrical, from RoboStack, through pixi): MoveIt plans its moves, RViz shows it live, MuJoCo
simulates it, and the rest of ROS (cameras, teleop, rosbag) can plug in. This file holds the choices the port is built
on - the user's, asked before any of it was built - and what is built so far. A branch that builds a step ticks its
boxes in its own pull request; a choice that changes is rewritten here in the branch that changes it. When the port
is done, what still matters moves into the docs it belongs to (`software/control/docs/architecture.md`, the READMEs,
the AGENTS.md files) and this file goes.

The setup was first tried in a sandbox repo, robostack-test (pixi + RoboStack's ROS 2 Lyrical on the Mac and Linux),
which stays a ROS sandbox; its activation script and its fixes came over in step 1. Running things: `README.md`; the
rules: `AGENTS.md`.

## The choices

### Tooling: `software/` on pixi
- **pixi for `software/`, uv for `cad/`.** ROS is C++ programs and libraries (MoveIt, RViz on Qt), which only conda
  packages carry: pixi installs those, and what conda-forge lacks from PyPI through its built-in uv. `cad/` stays on uv:
  the text-to-cad plugin pins its cad server as a uv tool.
- **One workspace, one lock**: `software/pixi.toml` and `software/pixi.lock`, over `control/` and `ros/`. A light
  default environment (the dashboard, the tests) and a `ros` environment, solved together (one solve-group): the
  dashboard and the ROS driver run the same Python and the same python-can.
- **Conda first**: every package conda-forge carries comes from it - python-can, pyserial, pytest, ruff and ty
  among them, at the same pins (the user's rule, once it was clear pixi takes conda's copy of anything conda has
  anyway: it replaced an earlier "Python packages from PyPI"). PyPI (`[pypi-dependencies]`, installed by pixi's uv)
  only for what it lacks: `robotic_arm` itself (editable, from `control/`) and MuJoCo (below).
- **pixi only**: `software/control/uv.lock` and pyproject's `[dependency-groups]` go; `[project]` stays, so other
  projects (EC518) still `uv add --editable` the package. `launch_dashboard.bat` goes (no Windows machine).
- **Commands**: `pixi run dashboard`; the tools' own names behind `pixi run` (`pixi run pytest`, `pixi run ruff check`,
  `pixi run ty check control`) and `pixi run check` for all three. ROS: `pixi run mirror`, `pixi run sliders`,
  `pixi run moveit-fake`, `pixi run sim`, `pixi run drive`.
- **Two levels of checks**: `pixi run check` stays control/'s (no ROS needed); `pixi run check-all` checks everything,
  the ROS code included, in the ros environment - its own name, as pixi refuses a `check` in both environments. The
  hooks and pre-commit pick the ros environment by themselves for files in `software/ros/`; CI runs both.
- **Two pins the ROS environment needs**, both on the conda side: `wrapt < 2` (python-can needs it; ROS pulls wrapt in,
  and unconstrained takes 2.x) and `setuptools < 80` (colcon's symlinked install of a Python package uses an option
  setuptools 80 removed).
- **ruff and ty keep today's versions** (ruff 0.17.6, ty 0.0.111) through the move; ty 1.x is its own later branch,
  in both projects together.
- **The rules** (`[tool.ruff]`, `[tool.ty]`) move up to `software/ruff.toml` and `software/ty.toml`, unchanged: one set
  for the dashboard and the ROS code, run where they run today (the Claude Code hooks, pre-commit, CI, VS Code).
- **A pixi environment per worktree**, like `cad/.venv` (pixi links its files from a shared cache: little disk, no
  download).
- **pixi's own version**: a minimum in `pixi.toml` (`requires-pixi`); `./cadtool setup` checks pixi is installed.
- **CI** installs pixi with its environments cached between runs (the user's choice; `cad/`'s jobs stay cold).
- **Machines**: the Mac and the Fedora PC (`osx-arm64`, `linux-64`).

### The ROS side: `software/ros/`
- A colcon workspace in `software/ros/src/`: `arm_description`, `arm_moveit_config`, `arm_driver`, `arm_bringup`.
- **The robot description stays `cad/robot`'s.** `arm_description` copies `arm.urdf`, `arm.srdf` and the meshes at
  build, rewriting the mesh paths to `package://`: nothing in `cad/` changes for ROS, and a CAD change reaches ROS at
  the next build.
- **The mirror** (step 1) draws every joint at its URDF angle from the dashboard's stream. A joint not homed, with no
  reading or offline is drawn anyway, named in a warning; with no angles arriving the last pose holds, with a
  warning, and before any arrive the arm stands at its home pose. Beside it, **the sliders**: RViz with a slider per
  joint (joint_state_publisher_gui, in the URDF's radians), bounded by the saved limits - the model on its own.
- **The goal: the stack the way robot companies build it** (the user's, 2026-12-15: to learn it, with best
  practices). Every arm - mock, sim, real - sits behind ros2_control and its stock joint trajectory controller, and
  each hardware is a C++ ros2_control plugin; no bridge to a Python node (PickNik's `topic_based_ros2_control` was
  weighed and dropped). Each step is built for the user and explained in plain words, with why industry does it that
  way. The steps: 4.1 to 4.5 under Progress.
- **One launch with a hardware switch** (step 4.1): `arm_bringup`'s `moveit.launch.py hardware:=mock|sim` (`real` joins
  at 4.5; step 4.2 added `echo`), the robot description in xacro - `arm_description`'s `arm.urdf.xacro` around the URDF
  built from the CAD, with the ros2_control block for the chosen hardware, as vendor repos do. Closing RViz ends the
  launch, as closing MuJoCo's window does. `pixi run moveit-fake` / `sim` stay as shortcuts, and the real arm gets its
  own task, `pixi run drive`, so it is never one mistyped argument away.
- **C++** (step 4.2, the user's choices: the tools robot makers build theirs with): C++23, strictly, built by CMake
  with Ninja, warnings as errors; clang-format in ROS 2's style, checked where ruff is (`check-all` and CI, the
  pre-commit hook, Claude Code's hook); clang-tidy (bugs, the Core Guidelines, speed, modern C++, reading; findings
  as errors) in `check-all` and CI; GoogleTest, run by `colcon test` inside `check-all`; AddressSanitizer and
  UndefinedBehaviorSanitizer on a second build's tests in `check-all` and CI - UndefinedBehaviorSanitizer alone on
  macOS, where conda-forge's LLVM 21 AddressSanitizer deadlocks as it starts (Linux, the Fedora PC and CI, catch the
  memory errors); clangd for editors (VS Code's clangd extension on the ros environment's clangd). The arm's plugins
  live in `arm_hardware` (the sim's gets a package of its own); the first, the echo hardware, is a third switch value
  (`hardware:=echo`, `pixi run moveit-echo`) the MoveIt test runs on.
- **The motors: a C++ CAN driver library and a thin ros2_control plugin on it** (steps 4.4, 4.5), the way UR
  (`ur_client_library` + `ur_robot_driver`) and Franka (`libfranka` + `franka_hardware`) build theirs: the library
  speaks the SERVO42D commands over the CANable with no ROS in it; the plugin's life maps onto the arm - configure:
  open CAN, check the adapter is free and the user's homing; activate: take over the joints; write: a target to each
  board 50 times a second (the CAN bus's budget: about a quarter of 500 kbit/s with every reply, about half at 100 -
  an estimate step 4.5 measures); deactivate: `F7` to every board. `robotic_arm` stays Python, the dashboard's driver
  (not rewritten in C++: the user's choice); a test gives both drivers the same commands and checks they put the same
  bytes on the bus. Every move still passes the user's homing and the saved limits.
  The library (step 4.4, the user's choices) is `mks_servo`: only what ROS drives the arm with - move to a position
  (`F5`), read the encoder (`0x31`), the status (`F1`), the enable (`0x3A`) and the version (`0x40`), enable (`F3`),
  the emergency stop (`F7`) and the heartbeat (`0x98`); no homing, zeroing, calibration or board settings, which stay
  the dashboard's. It speaks to the CANable on slcan over the serial port, the Mac and Linux alike (socketcan can join
  later behind the same bus interface), and its tests run on a stand-in bus and a pseudo-terminal. The same-bytes
  test is golden frames: at build a script asks `robotic_arm` for the frames of every command and reply the library
  handles, and a GoogleTest test has the C++ make the same and compares byte for byte.
- **Homing stays the user's**, in the dashboard: home there, close it, then start ROS (one program on the CANable).
  The check that the adapter is free is in `robotic_arm` and the C++ library alike (step 4.4): each takes the
  adapter's serial device with `flock` before it writes a byte, so the second program to start is refused, naming the
  device (EC518 has its own check, `lsof`; a program on a `robotic_arm` from before step 4.4 takes no lock).
- **Limits**: MoveIt plans within the saved limits (`arm_settings.json`, in URDF radians), not the URDF's CAD ones
  (base_yaw's saved range is wider than the URDF's, and wrist_roll's 0 maps past it).
- **Speed**: no ROS move is faster than each joint's saved normal speed (`speed_dps`); every move has the saved ramp.
  MoveIt plans with those: each joint's normal speed, and as its acceleration the saved board ramp's
  (`robotic_arm.settings.ramp_dps2`), so a plan ramps as the boards will. RViz's planning panel starts its scaling
  boxes at 1 - those speeds and ramps -, not MoveIt's default tenth of them.
- **Named poses**: the CAD's "home" (its zero) lies outside the saved limits, so the ROS SRDF leaves it out and adds
  "homed" - the arm where it stands homed, every joint's 0 through its saved mapping; the fake arm starts there.
- **Following a path**: the stock joint trajectory controller samples MoveIt's plan; the real arm's plugin passes
  each target on to its board (`F5`) 50 times a second. The follower once planned in `robotic_arm` is not needed for
  ROS; the dashboard's own S-curve (`dashboard/shaping.py`) stays as it is.
- **IK: pick_ik** (maintained by MoveIt's own team); TRAC-IK is the fallback, one line in `kinematics.yaml`.
- **Collisions**: each link's coarse convex pieces in `cad/robot/collision/` (CoACD at 0.1 - picked by eye over one
  hull per link, finer pieces and decimated meshes: within 8 mm of every link, holding all of it, the same shapes in
  MoveIt and MuJoCo; the visuals stay full detail); the SRDF skips only the pairs that cannot be checked - the
  neighbours, and any pair MoveIt Setup Assistant's sampler finds always touching (none, step 2) - and never the
  "never touching" ones: every other pair is checked on every plan, since samples cannot vouch for poses they missed;
  the scene is the table plane at the base's bottom face.
- **A headless MoveIt test** in `pixi run check-all` and CI, on every hardware the launch has: the arm plans a move
  and runs it, pick_ik finds a pose, the table is in the scene.
- **The gripper**: the MG996R has no firmware yet, so ROS shows the jaws fixed fully open (44 mm) - the widest shape
  for MoveIt to plan around - until it does.
- **The sim: MuJoCo**, from a committed `cad/robot/arm.xml` beside `arm.sdf`, checked against the frames and the CAD
  like the URDF and SDF (`derive.py --check`, `cad/tests/test_robot.py`). RoboStack builds `mujoco_ros2_control` for
  Linux only, so the sim is the arm's own: since step 4.3 a C++ ros2_control plugin, `arm_mujoco`'s `MuJoCoSystem` (the
  user's choices: their first plugin with physics, where a bug can't hurt hardware), behind the stock trajectory
  controller like every other arm, the same on the Mac, the Fedora PC and CI. It runs on conda-forge's `libmujoco`
  3.17 (conda first, the user's pick: it holds no ROS library back; `arm.xml` loads in it as in 4.1 - the same 9
  links, 8 joints, 231 meshes and 6.879 kg). The physics keeps real time with the controller's ticks (the user's
  pick: no ROS sim clock); stiff position servos with no torque limit (the URDF's efforts are estimates, at which the
  shoulder could not hold even the homed pose). MuJoCo's window is a small viewer node posed from `/joint_states`, on
  PyPI's `mujoco` 4.1 (the one exception to conda first: conda-forge's Python package lags a major version, and its
  dependencies held ROS's own libraries back). The Python sim node and its physics went in step 4.3, their physics
  checks ported to the plugin's GoogleTest tests (the user's choice); the MoveIt test runs on the sim as on the fake
  arm.
- **Stopping while ROS drives** (the dashboard is closed then), in layers, each without the one above: the
  controller aborts a move that falls too far behind its path; an always-on-top STOP window (a button, and Esc /
  Space while it is in front, as on the dashboard), Ctrl+C, an exception or exit deactivate the arm's plugin, which
  sends `F7` to every board (it owns the CAN adapter while ROS runs); and the boards' heartbeat, so a frozen computer
  or a pulled cable stops the arm. A wired stop below all of it is industry's: a hardware question for later.
  Built in step 4.5 and each checked on the fake CANable mid-move (`arm_bringup/test/test_stops.py`): the trajectory
  controller aborts at 0.15 rad (8.6 deg) behind the path - about twice the fake boards' worst lag behind MoveIt's
  plans at the saved speeds and ramps (forearm_roll's 4.5 deg); the real boards' lag is measured at the first guarded
  move -; the STOP window's request and Ctrl+C each reach every board as one `F7`; a control node frozen dead trips
  every board's heartbeat (250 ms, the user's pick); a board silent for as long (250 ms) stops the arm too.
- **The real arm's plugin** (step 4.5, the user's choices): `arm_hardware`'s `MksServoSystem` on `mks_servo`.
  **Python prepares, C++ drives**: as the launch starts, `arm_driver`'s `real_arm.py` turns the saved settings and
  the homing record into each joint's numbers in the plugin's ros2_control block (its board, the straight line from
  its URDF angle to board counts, the reading its homing expects, its top speed, its ramp) and refuses an arm the
  record does not cover; the plugin checks every encoder against the record before anything moves, and when ROS ends
  the readings it last saw go back into the record - the record's format and rules stay `robotic_arm`'s alone. It
  **reads every encoder each tick**, so ROS shows where the arm is and the path check sees a stalled joint. Its
  tests: GoogleTest on stand-in boards, and **a fake CANable** (`arm_driver`'s `fake_canable.py`: a pseudo-terminal
  speaking slcan with `robotic_arm`'s simulated boards behind it, as UR's URSim plays a robot) for the MoveIt test,
  the stop tests and `pixi run drive-fake`. **Only `drive-fake` for now**: `pixi run drive`, on the real CANable,
  comes with the first guarded move.

## Progress

### 0. `software/` on pixi (no ROS yet; the dashboard behaves as before)
- [x] `software/pixi.toml` + `pixi.lock`: the default environment, the PyPI packages, `requires-pixi`, `check`
- [x] `software/ruff.toml`, `software/ty.toml`: `control/pyproject.toml`'s rules, moved
- [x] `control/uv.lock`, the dev group and `launch_dashboard.bat` removed
- [x] the hooks (`.claude/hooks/ruff-check.sh`, `ty-check.sh`, `.githooks/pre-commit`) run `software/` through pixi
- [x] CI's motor-control job on pixi, cached
- [x] `./cadtool setup` checks pixi
- [x] docs and docstrings: `uv run …` becomes `pixi run …` (the AGENTS.md files, the READMEs)
- [x] checked: `pixi run check` green, `pixi run dashboard --fake` drives the simulated boards

### 1. A live RViz mirror (nothing in ROS moves the arm)
- [x] the `ros` environment: RoboStack's Lyrical, robostack-test's activation script, post-link setting and RViz fix
- [x] `arm_description`: the URDF, SRDF and meshes from `cad/robot`, the mesh paths rewritten, the saved limits
- [x] `arm_driver`'s mirror node: the dashboard's angle stream (UDP 8766: ROS takes the port) to `/joint_states`; a
      joint not homed or offline drawn anyway, with a warning naming it; the jaws at 44 mm
- [x] `arm_bringup`: `pixi run mirror` (robot_state_publisher + RViz) and `pixi run sliders`
- [x] tests on a simulated stream; a CI job for the `ros` environment; `pixi run check-all`
- [ ] done when, on the real arm, each joint jogged in the dashboard turns RViz and the Twin the same way to the same
      pose

### 2. MoveIt on the fake arm
- [x] the SRDF's disabled pairs: Setup Assistant's sampler (`collisions_updater --always`) found no pair always
      touching, so `cad/robot/arm.srdf` keeps its neighbour pairs only (no `cad/` branch needed)
- [x] `arm_moveit_config`: pick_ik, the saved limits, normal speeds and ramps, the table plane, the "homed" pose
- [x] mock hardware (ros2_control's mock components, a joint trajectory controller)
- [x] the headless MoveIt test in `pixi run check-all` and CI
- [x] `pixi run moveit-fake` by hand: drag the gripper in RViz, plan, execute (pick_ik did not struggle)

### 3. The MuJoCo sim
- [x] the collision pieces in `cad/robot/collision/` (a `cad/` branch): 222 coarse convex pieces, MoveIt plans on them
- [x] `cad/robot/arm.xml` and its check against the frames and the CAD (`derive.py --check`, `test_robot.py`)
- [x] arm_driver's sim node (physics in real time, `/joint_states`, the trajectory action, MuJoCo's viewer) and its
      physics tests; the headless MoveIt test on the sim
- [x] `pixi run sim` by hand: drag the gripper in RViz, plan, execute, and watch MuJoCo's arm follow to the end

### 4. The stack the way robot companies build it (the real arm at its end)

#### 4.1 One launch with a hardware switch
- [x] `arm_bringup`'s `moveit.launch.py hardware:=mock|sim` in place of `moveit_fake.launch.py` and
      `moveit_sim.launch.py`; `pixi run moveit-fake` / `sim` run it
- [x] `arm_description`'s `arm.urdf.xacro` and `arm.ros2_control.xacro`: the built URDF with the ros2_control block
      for the hardware (mock today), each joint starting at `initial_positions.yaml` (written at build: "homed", the
      jaws "open"); `arm_fake.urdf` gone
- [x] closing RViz ends the launch
- [x] tests: the xacro per hardware, the MoveIt test on both, the mock hardware is the block's, an unknown hardware
      refused

#### 4.2 A first C++ plugin
- [x] `arm_hardware` (the arm's plugins' package): `EchoSystem`, each command handed back as the joint's state, built
      by pixi's conda-forge compilers with warnings as errors
- [x] `hardware:=echo` / `pixi run moveit-echo`: MoveIt on it, the MoveIt test too
- [x] its gtest, run by `colcon test` in `pixi run check-all`
- [x] the C++ toolset: C++23, CMake with Ninja, warnings as errors, clang-format (ROS 2's style) and clang-tidy, the
      sanitizers (ASan + UBSan; UBSan alone on macOS), clangd - in `check-all`, CI and the hooks
- [ ] built on the Fedora PC (CI's Linux runner builds and tests it meanwhile)

#### 4.3 The sim as a C++ plugin
- [x] `arm_mujoco`'s `MuJoCoSystem` on conda-forge's `libmujoco` 3.17 (`arm.xml` checked to load in it), stepping
      MuJoCo in real time in the controller's loop; `hardware:=sim` names it in the description
- [x] MuJoCo's window: arm_driver's viewer, posed from `/joint_states`
- [x] its GoogleTest tests (the Python sim's physics checks, ported); the MoveIt test on it; the Python sim node and
      its physics retired
- [ ] `pixi run sim` by hand: plan, execute, and watch MuJoCo's window follow

#### 4.4 The CAN driver library
- [x] `mks_servo`: the SERVO42D commands ROS drives with over the CANable (slcan), no ROS; tests on a stand-in bus
      with the boards' replies written in, and on a pseudo-terminal for the CANable
- [x] the same-bytes test against `robotic_arm` (golden frames, made at build); the adapter-free check in both
- [ ] socketcan on Linux, behind the same bus interface (when wanted)

#### 4.5 The real arm's plugin
- [x] configure (CAN, the adapter free, the user's homing), activate, write at 50 a second, deactivate (`F7`) - on the
      fake CANable (`pixi run drive-fake`); its GoogleTest tests on stand-in boards; the MoveIt test on it
- [x] the controller aborts a move that falls behind its path; the STOP window; the boards' heartbeat - each checked
      on the fake CANable mid-move
- [ ] on the arm: `pixi run drive`; the homing check against the real boards; whether the shoulder's and the elbow's
      V1.0.6 boards take the heartbeat; the real boards' lag behind a plan (the path tolerance set from it); the first
      move a small guarded one, explained before it runs

### After the port
- [ ] the gripper's firmware and a ROS gripper action (the jaws' joint then moves)
- [ ] sensors: a camera, teleop, rosbag
- [ ] ty 1.x in both projects (its own branch)
