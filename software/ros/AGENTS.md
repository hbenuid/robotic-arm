# software/ros/ — the arm on ROS 2

Loads when you work in `software/ros/`. The repo-wide rules (git, pixi and uv, ruff, ty and the hooks, CI, docs) are
the root `AGENTS.md`; the package these nodes stand on is `software/control/AGENTS.md`; running things is `README.md`;
the port's choices - the user's - and its progress are `plan.md`: build from them, tick a step's boxes in the branch
that builds it, and rewrite a choice there when the user changes it.

## Running
- The ros environment of `software/pixi.toml` (ROS 2 Lyrical from RoboStack, MoveIt, ros2_control, solved together with
  the light default one). `pixi run check-all` (from anywhere under `software/`) builds, then runs ruff and ty over all
  of `software/` and every test - control/'s, these and the C++ ones; all clean, keep them clean. `pixi run check` is
  control/'s alone, in the light environment: the ROS code type-checks only where ROS is. CI's ROS job runs `check-all`.
- The Python tests run from the source (`pytest.ini`: `pixi run -e ros pytest` here), never through `colcon test`; only
  the MoveIt test (`arm_bringup/test/test_moveit.py`: `hardware:=mock`, `echo`, `sim`, then `real` on the fake
  CANable) and the stop tests (`test_stops.py`: the real arm's plugin on the fake CANable, a launch for each stop)
  launch the build (they wait for move_group, the joint states and the trajectory controller - on the sim the
  controller comes up last, once the plugin has loaded the meshes; its action server is there before it is active,
  and a goal sent then "succeeds" moving nothing - before they move), their shared helpers in `arm_bringup/test/
  conftest.py`; only they and the xacro's (`arm_description/test/test_description_xacro.py`) read it; all skip
  without one. The fake CANable's boards live in the test's process: a test reads what each received and how it
  moves. The C++ packages' tests (gtest,
  `ament_add_gtest` in their CMakeLists) are built with them and run by `colcon test`, the ROS way (the user's choice):
  `check-all`'s `_colcon_test` task (`scripts/cpp_tools.py test`), which prints colcon's output only on a failure. A
  test that starts ROS takes a domain of its own (60-99: not 0, which every other ROS program on the machine uses, and
  at most 101 - higher domains' ports can fall in Linux's ephemeral range), discovery on this machine only
  (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) and ports of its own, never 8766; it reads the repo's URDF / SRDF and
  `settings.defaults()`, never the arm's saved file (the MoveIt test reads the build, which is the saved file's - it
  checks only what holds for any). A launch it starts runs in a process group of its own (`start_new_session`: a job
  started with `&` in a script ignores SIGINT, and its nodes outlive it), writes to a file (a full pipe stalls it), and
  is stopped - SIGINT, then SIGTERM, then SIGKILL to the group - however the test ends. A failure prints
  `conftest.report` of that file: ros2_control's own lines first (the plugin's every line, the errors, the last
  warnings), where a plugin says why it left active, then the tail, mostly move_group's. A gtest takes its domain from
  `ament_add_gtest`'s `ENV` (a fixed one, `LOCALHOST`).
- C++ (the user's choices, step 4.2: the tools robot makers build theirs with): C++23, strictly (no GNU extensions),
  built by CMake with Ninja (`CMAKE_GENERATOR` in the ros environment, for a new build folder: `pixi run clean` once
  moves an older Makefiles one) with `-Wall -Wextra -Wpedantic -Werror` - a warning fails the build on both machines
  and CI. The compilers, CMake, Ninja and `clang-tools` (clang-format, clang-tidy, clangd, at the compilers' version,
  21) are conda-forge's. `scripts/cpp_tools.py` runs the C++ checks over `CPP_PACKAGES` (a new C++ package joins that
  list): clang-format in ROS 2's style (`.clang-format`): `pixi run format` rewrites, and `check-all`, the pre-commit
  hook and the Claude Code hook `.claude/hooks/clang-format-check.sh` check - fix a finding with `pixi run format`;
  clang-tidy (`.clang-tidy`: bugprone, the Core Guidelines, misc, modernize, performance, readability; findings are
  errors) in `pixi run tidy` and `check-all`, on the build's compile commands - `pixi run build` joins each package's
  into `build/compile_commands.json`, where clangd finds them too (the workspace points VS Code's clangd extension at
  the ros environment's clangd, clang-tidy on, ROS 2's format on save); the gtests by colcon test; and
  `pixi run sanitize` (in `check-all`): the C++ packages built again in `build-sanitize/` with AddressSanitizer and
  UndefinedBehaviorSanitizer on Linux, UndefinedBehaviorSanitizer alone on macOS - conda-forge's LLVM 21
  AddressSanitizer deadlocks as it starts there (in its scan of dyld's shared cache, before `main`) - and their tests
  run there. A clang-tidy finding is fixed in the code; a check ROS's own code cannot meet (its macros, its C-array
  names) is turned off in `.clang-tidy` with its reason, never on a line without one.
- `pixi run build` (colcon, `--symlink-install`; it never removes what a renamed or deleted file installed: `pixi run
  clean` first after one); `pixi run mirror` / `sliders` / `moveit-fake` / `moveit-echo` / `sim` / `drive-fake` build
  first and source the overlay themselves (a launch runs in bash). A headless run for a check: `rviz:=false` on the
  mirror's or MoveIt's launch, plus `viewer:=false` with `hardware:=sim`, `stop_window:=false` with `hardware:=real`; a by-hand launch beside the user's takes a `ROS_DOMAIN_ID` of its
  own (theirs is 0); a ros2 CLI call from a script takes `--no-daemon` (or `ros2 daemon stop` after: the daemon outlives
  the call). Stop only what you started.
- Never install anything with pip or into the environment by hand: a package goes in `software/pixi.toml`, from
  conda-forge whenever it carries it (the root `AGENTS.md` Toolchain: conda first). Two pins there are this workspace's:
  `wrapt < 2` (python-can needs it; ROS pulls wrapt in) and `setuptools < 80` (colcon's symlinked install of a Python
  package runs `setup.py develop --editable`, which setuptools 80 removed). MuJoCo comes twice: the sim's C++ plugin
  (`arm_mujoco`) runs on conda-forge's `libmujoco` (3.17, conda first: the user's pick for step 4.3), and its window
  (`arm_driver`'s viewer) on PyPI's `mujoco` (4.1, the user's one exception: conda-forge's Python package lagged a major
  version and its dependencies held ROS's own libraries back) - the viewer only poses the model, so the two need not
  match. The Python package's dependencies conda-forge carries (GLFW's and OpenGL's bindings, websockets) are conda's;
  its compiled bindings have no type stubs, which `software/ty.toml` reads as `Any` (`replace-imports-with-any`). On
  macOS its viewer runs only under its launcher, `mjpython`, which `arm_bringup`'s `moveit.launch.py` puts in front of
  the viewer node there.

## The packages (`src/`)
- **arm_description** (ament_cmake): the robot description for ROS, written at build from `cad/robot` - the one source;
  nothing writes back, and only the xacro (below) is written by hand. `scripts/make_urdf.py` turns
  `cad/robot/arm.urdf`'s mesh paths - the visuals' `meshes/...` and the collision pieces' `collision/...` - into
  `package://arm_description/...` and replaces each arm joint's limits by the arm's saved ones (`arm_settings.json`,
  through the joint's `urdf_offset_deg` / `urdf_direction`; a side with none saved keeps the CAD's);
  `scripts/make_srdf.py` leaves `cad/robot/arm.srdf`'s "home" (the CAD's zero, which the saved limits exclude) out and
  adds "homed" - the arm homed, every joint's 0 through its mapping (the user's choice). The CMakeLists runs each again
  whenever its CAD file, the settings or the script changed, and installs both with the meshes and the collision pieces
  (linked) - MoveIt and the MuJoCo sim collide the pieces - and `cad/robot/arm.xml` as committed, MuJoCo's model, beside
  them (the meshes it names are relative to it). A change to what ROS needs from the CAD goes in `cad/robot` by its own
  rules (`cad/robot/AGENTS.md`), never in a copy here - the SRDF's disabled collision pairs too: the neighbours only,
  every other pair checked (the user's choice: the sampler, `collisions_updater --always`, found no pair always
  touching, and "never touching" pairs are not skipped - samples cannot vouch for poses they missed).
  `urdf/arm.urdf.xacro` is what ROS reads (robot_state_publisher, MoveIt, ros2_control): the built `arm.urdf` with the
  ros2_control block of `urdf/arm.ros2_control.xacro` for the launch's `hardware` - the vendor-repo way, the user's
  choice (step 4.1): `mock` names ros2_control's mock hardware, `echo` arm_hardware's `EchoSystem`, `sim` arm_mujoco's
  `MuJoCoSystem`, given `arm.xml` and the table (`table_gap_m`: `scene.py`'s `TABLE_GAP_M`, a test checks) in the
  macro's `<hardware_params>` block, `real` arm_hardware's `MksServoSystem`, given its port, the heartbeat
  (`real_arm.HEARTBEAT_MS`) and the homing match (`homing.MATCH_COUNTS`) - a test checks both agree - and each arm
  joint's numbers as `<param>`s (the macro's `joint_params`, from the launch's numbers file), read and written 50 times
  a second (`rw_rate`; the others at the controller manager's 100). The block lists the joints by hand, as vendor repos do - the SRDF's "homed" and
  "open" poses' joints, the arm's commanded by position with position and velocity states, the jaws read only - each
  starting at `config/initial_positions.yaml` (`scripts/make_initial_positions.py`, at build: "homed", the jaws "open");
  `test_description_xacro.py` holds the block to the SRDF.
- **arm_driver** (ament_python): the nodes, on `robotic_arm` (from the pixi environment; no ROS package). Their logic
  sits in plain-Python modules the tests reach without ROS (`angles.py`); a node only receives and publishes. The mirror
  (`mirror.py`) only listens: the pendant's angle stream is one way (`robotic_arm.pendant.share`), nothing goes
  back, and it can move, home or zero nothing. Its behaviour is the user's choices (`angles.py`'s docstring, `plan.md`):
  every joint at its URDF angle, a doubtful one (not homed, no reading, offline) drawn anyway at its last angle and
  named in a warning when that changes, the last pose held with a warning when nothing arrives, the home pose before
  anything has, the jaws fully open (the SRDF's "open"). `angles.STREAM_VERSION` / `STREAM_PORT` follow `share.VERSION`
  / `DEFAULT_PORT` (a test checks). `scene.py` is MoveIt's planning scene - the table, a slab whose top is `TABLE_GAP_M`
  under base_link's bottom face (the user's choice: the table plane at the base) - applied once through move_group's
  /apply_planning_scene; other objects join it there. `viewer.py` is the sim's window (step 4.3, the user's choice):
  MuJoCo's passive viewer on `arm.xml` and that table, posed from `/joint_states` - it simulates nothing, the plugin
  does - each equality's follower (jaw_b) placed by its equality, the homed pose with the jaws open until a state
  arrives; closing it ends the launch. `test_viewer.py` checks its scene (the table where MoveIt's is, nothing driven),
  a pose, and the node in this process with a stand-in window. `real_arm.py` (plain Python) is the real arm's
  numbers from the saved settings and the homing record - its URDF-to-counts line checked against robotic_arm's own
  Joint by `test_real_arm.py` - and the plugin's last readings back into the record. `fake_canable.py` is the fake
  CANable: a pseudo-terminal speaking slcan with robotic_arm's simulated boards (moving in time) behind it, homed at the
  homed pose by a record of its own, and `drive_fake` (`pixi run drive-fake`) runs the real arm's launch on it.
  `stop.py` is the STOP window (Qt through ROS's python_qt_binding, as rqt is; `software/ty.toml` reads its modules as
  Any): always on top, its button and Esc / Space switching the arm's hardware off through the controller manager's
  set_hardware_component_state; `test_stop.py` checks its ROS half on a stand-in controller manager and its window
  off screen.
- **arm_hardware** (ament_cmake, C++): the arm's own ros2_control hardware plugins (the user's choice of home, step
  4.2; the MuJoCo plugin of step 4.3 gets a package of its own, as robot makers keep simulation apart), one shared
  library, each plugin a `SystemInterface` listed in `arm_hardware.xml` (`PLUGINLIB_EXPORT_CLASS` in its .cpp,
  `pluginlib_export_plugin_description_file` in the CMakeLists) and named by a description's block as
  `arm_hardware/<Class>`. Written to this ros2_control's (6.x) current API: `on_init(HardwareComponentInterfaceParams)`
  calls the base first, which makes every interface the block lists, each at its `initial_value`; the plugin then
  checks the block offers what it serves (ERROR, naming the joint, if not) and builds every interface's name once -
  `read()` / `write()` run in the control loop, so they allocate nothing, and use `get_command` / `set_state` by those
  names (not the deprecated `export_*_interfaces`); `on_activate` starts each command where its joint stands, so a
  controller taking over moves nothing. `EchoSystem` (step 4.2) hands each command back as its joint's position in
  `read()`, with the velocity that took, a joint with no command holding its start; `write()` has no device. Its
  gtest loads it as the controller manager does - a `hardware_interface::ResourceManager` on a description with its
  block (ros2_control_test_assets' robot), the plugin found by name - and drives `read()` by hand; the MoveIt test runs
  on it (`hardware:=echo`). `MksServoSystem` (step 4.5) is the real arm: its six boards on the CANable through
  `mks_servo`, as robot makers' plugins sit thin on their driver libraries. Its life is the arm's: configure opens the
  adapter (refused while another program holds it) and checks every encoder against the homing record's reading
  (`expect_counts`, within `match_counts`: robotic_arm's MATCH_COUNTS), refusing an arm whose homing no longer holds;
  activate turns the boards' heartbeat on (`heartbeat_ms`) and enables them, each command where its joint stands;
  read() asks all six encoders (sent together, then collected: a missed reply is no stop, a board silent for the
  heartbeat's window is); write() sends each new target once (`F5`) at the speed that reaches it by the next tick, no
  faster than `max_rpm` (the saved top speed), with the saved ramp, refusing one outside the URDF's limits (the saved
  ones) - frames to one board at least 1 ms apart (the arm's boards lose some sent closer: robotic_arm's
  pendant/bus.py); deactivate, an error, and a plugin dropped while live send `F7` to every board and turn the
  heartbeat off; cleanup writes the encoders' last readings to `last_counts_file` and lets the adapter go. It is read
  and written 50 times a second (`rw_rate` on its block). Its numbers come in its block's `<param>`s
  (arm_driver's real_arm.py); it reads no file of robotic_arm's. Its gtest drives it through the resource manager with
  stand-in boards on a pseudo-terminal. The library links mks_servo from its own install folder, so it is installed
  keeping its link paths (`CMAKE_INSTALL_RPATH_USE_LINK_PATH`: macOS's install_name_tool otherwise fails on colcon's
  symlinked install). A new plugin: its class, its line in `arm_hardware.xml`, its source in the CMakeLists'
  library, its gtest.
- **arm_mujoco** (ament_cmake, C++): the arm in MuJoCo as a ros2_control plugin, `MuJoCoSystem` (step 4.3, the user's
  choices: their first plugin with physics, on conda-forge's `libmujoco`; it replaced arm_driver's Python sim node and
  its physics). `on_init` builds the scene with MuJoCo's spec API - `arm.xml` (the block's `mjcf`), the options, the
  table's plane `table_gap_m` under base_link, a position servo on every joint but an equality's follower - and puts
  each joint at the block's start (its position's `initial_value`: the interfaces exist only after `on_init`, where
  `get_state` throws), each follower where its equality puts it; each servo is then a critically damped spring of
  `kServoHz` at the arm's inertia about its joint there, with no torque limit (the user's choice: the URDF's efforts
  are estimates, at which the shoulder could not hold even the homed pose - `cad/docs/open_issues.md`). Each tick,
  `read()` steps the 1 kHz physics on by the tick's length (at most `kMaxSteps`: a late tick skips the backlog), each
  servo's target moving from the last command to the newest with that speed fed forward, then reports the joints;
  `write()` takes the newest commands. Real time comes from the controller manager's clock. MuJoCo's arrays are read
  through `std::span`s (3.17 counts in `mjtSize`). Its gtests load it from the description the launch makes for
  `hardware:=sim` (xacro, at build) and tick it by hand - the homed pose held under gravity within 0.1 degree, the
  MoveIt test's move followed within 0.1 degree of its commands and ended there, a move stopped where its commands
  stop, the wrist halted over 3 degrees short of a pose through the table, and a commanded follower and an unreadable
  model refused - the Python sim's physics checks, ported.
- **mks_servo** (ament_cmake, C++, no ROS in it): the C++ driver for the SERVO42D boards (step 4.4, the user's
  choices), the library the real arm's plugin (step 4.5) stands on - as UR's `ur_client_library` and Franka's
  `libfranka` stand under theirs. Only what ROS drives the arm with (no homing, zeroing, calibration or board
  settings: the pendant's). `protocol.hpp`: plain functions - each command's frame byte for byte as `robotic_arm`'s
  `motor_driver.py` builds it (both check-byte kinds; an argument outside the manual's range refused, as
  `robotic_arm` refuses it), a reply checked by its id and check byte, the encoder's and the version's reading; a
  `Frame` holds its bytes in place (no allocation: the plugin builds them in the control loop). `Bus` (`bus.hpp`):
  frames out, frames in. `SlcanBus`: the CANable on slcan over POSIX serial (the Mac and Linux alike: "C", "S6", "O",
  then a `t<id><length><bytes>` line a frame); it takes the device with `flock` before a byte goes out - the lock
  `robotic_arm`'s `can_interface` takes - so the pendant and ROS never both hold the adapter. `Board`: one board's
  request and its reply, judged as `MotorDriver` judges it (a move counts at 1 or 2, the rest at 1; other boards'
  frames, other codes and wrong check bytes passed over). Its gtests: `test_protocol` against the golden frames
  `scripts/make_golden_frames.py` writes at build from `robotic_arm` (again whenever it or `motor_driver.py`
  changed) - a change to either driver's bytes fails it; `test_board` on a stand-in bus with the replies written in;
  `test_slcan_bus` on a pseudo-terminal for the CANable. A new command: `robotic_arm`'s first (the protocol's home),
  then its function in `protocol.hpp`, its cases in the golden script, `Board`'s method.
- **arm_moveit_config** (ament_cmake, written by hand - not the Setup Assistant's GUI): MoveIt for the arm group
  (`base_link` -> `tool0`). `config/kinematics.yaml` is pick_ik (the user's choice; TRAC-IK the fallback, one block),
  OMPL plans. `scripts/make_moveit_files.py` writes at build `joint_limits.yaml` - each joint's saved normal speed and
  the acceleration of its saved board ramp (`robotic_arm.settings.ramp_dps2`; acc 0 has none), the user's choices.
  MoveIt sends a plan to `arm_controller/follow_joint_trajectory`: ros2_control's joint trajectory controller on every
  hardware behind it (`config/ros2_controllers.yaml`) - keep that name. No launch lives here: `arm_bringup`'s starts
  MoveIt with these files.
- **arm_bringup** (ament_cmake): the launches and the RViz view (`rviz/arm.rviz`: the robot model on the topic, a grid,
  base_link fixed) - the industry layout, the user's choice (step 4.1). `moveit.launch.py` is MoveIt with one switch,
  `hardware` (`mock`, `echo`, `sim`, `real`; an unknown value is refused before anything starts): the description is
  arm_description's xacro made for it, and behind MoveIt stand ros2_control's controller manager and the spawner, on
  every hardware (the spawner takes the controllers' file as `--param-file`, as this ros2_control reads a controller's
  own parameters only from there) - and on the sim, MuJoCo's window (`viewer:=false`: none). An `OpaqueFunction` builds
  the nodes, as the description has to be made for the switch's value when the launch starts. Closing RViz (or the sim's
  window, or the real arm's STOP window) shuts the whole launch down (the user's choice). `hardware:=real` takes
  `port:=` (the CAN adapter's) and `homing_record:=` (default this machine's, the pendant's): as it starts,
  arm_driver's real_arm.py writes each joint's numbers into a folder of the run's for the xacro, refusing an arm the
  record does not cover; it adds the STOP window (`stop_window:=false`: none, tests only); and when ros2_control's node
  has ended, puts the plugin's last readings into the record. `pixi run drive-fake` (arm_driver's `drive_fake`) runs it
  on the fake CANable; the real arm's `pixi run drive` comes with the first guarded move (plan.md). `mirror` and
  `sliders` are the mirror's and the sliders'.
- **Homing stays the user's** (`software/control/AGENTS.md`): no node or plugin here homes or zeroes a board, ever;
  the real arm's plugin (step 4.5) refuses to configure until the user's homing holds, as `robotic_arm.Arm` does - its
  numbers checked against the record by real_arm.py, every encoder by the plugin. The fake CANable's record is its
  own, in the run's folder: nothing here writes this machine's record but the real arm's launch, with the readings
  of a plugin that held the adapter throughout.
