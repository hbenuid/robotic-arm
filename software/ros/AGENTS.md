# software/ros/ — the arm on ROS 2

Loads when you work in `software/ros/`. The repo-wide rules (git, pixi and uv, ruff, ty and the hooks, CI, docs) are
the root `AGENTS.md`; the package these nodes stand on is `software/control/AGENTS.md`; running things is `README.md`;
the port's choices - the user's - and its progress are `plan.md`: build from them, tick a step's boxes in the branch
that builds it, and rewrite a choice there when the user changes it.

## Running
- The ros environment of `software/pixi.toml` (ROS 2 Lyrical from RoboStack, solved together with the light default
  one). `pixi run check-all` (from anywhere under `software/`) runs ruff and ty over all of `software/` and every test
  - control/'s and these; all clean, keep them clean. `pixi run check` is control/'s alone, in the light environment:
  the ROS code type-checks only where ROS is. CI's ROS job runs `check-all` and the colcon build.
- The tests run from the source (`pytest.ini`: `pixi run -e ros pytest` here), never from colcon's build: no
  `colcon test`. A test that starts rclpy takes a ROS domain of its own (60-99: not 0, which every other ROS program
  on the machine uses, and at most 101 - higher domains' ports can fall in Linux's ephemeral range) and ports of its
  own, never 8766; it reads the repo's URDF / SRDF and `settings.defaults()`, never the arm's saved file.
- `pixi run build` (colcon, `--symlink-install`); `pixi run mirror` / `sliders` build first and source the overlay
  themselves (a launch runs in bash). A headless run for a check: `ros2 launch arm_bringup mirror.launch.py
  rviz:=false` in `pixi shell -e ros`; a ros2 CLI call from a script takes `--no-daemon` (or `ros2 daemon stop` after:
  the daemon outlives the call). Stop only what you started.
- Never install anything with pip or into the environment by hand: a package goes in `software/pixi.toml`, Python
  ones from PyPI, conda only for ROS and the compiled libraries ROS shares (the root `AGENTS.md` Toolchain). Two
  pins there are this workspace's: `wrapt < 2` (python-can needs it; ROS pulls wrapt in) and `setuptools < 80`
  (colcon's symlinked install of a Python package runs `setup.py develop --editable`, which setuptools 80 removed).

## The packages (`src/`)
- **arm_description** (ament_cmake): the robot description for ROS, written at build from `cad/robot` - the one
  source; nothing here is edited by hand and nothing writes back. `scripts/make_urdf.py` turns `cad/robot/arm.urdf`'s
  mesh paths into `package://arm_description/meshes/...` and replaces each arm joint's limits by the arm's saved ones
  (`arm_settings.json`, through the joint's `urdf_offset_deg` / `urdf_direction`; a side with none saved keeps the
  CAD's). The CMakeLists runs it again whenever the URDF, the settings or the script changed, and installs it with
  `cad/robot/arm.srdf` and the meshes (linked). A change to what ROS needs from the CAD goes in `cad/robot` by its
  own rules (`cad/robot/AGENTS.md`), never in a copy here.
- **arm_driver** (ament_python): the nodes, on `robotic_arm` (from the pixi environment; no ROS package). Their logic
  sits in plain-Python modules the tests reach without ROS (`angles.py`); a node only receives and publishes. The
  mirror (`mirror.py`) only listens: the dashboard's angle stream is one way (`robotic_arm.dashboard.share`), nothing
  goes back, and it can move, home or zero nothing. Its behaviour is the user's choices (`angles.py`'s docstring,
  `plan.md`): every joint at its URDF angle, a doubtful one (not homed, no reading, offline) drawn anyway at its last
  angle and named in a warning when that changes, the last pose held with a warning when nothing arrives, the home
  pose before anything has, the jaws fully open (the SRDF's "open"). `angles.STREAM_VERSION` / `STREAM_PORT` follow
  `share.VERSION` / `DEFAULT_PORT` (a test checks).
- **arm_bringup** (ament_cmake): the launches (`mirror`, `sliders`) and the RViz view (`rviz/arm.rviz`: the robot
  model on the topic, a grid, base_link fixed).
- **Homing stays the user's** (`software/control/AGENTS.md`): no node here homes or zeroes a board, ever; the driver
  of step 4 goes through `robotic_arm.Arm`, which refuses to move until the user's homing holds.
