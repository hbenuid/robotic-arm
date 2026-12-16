# software/ros — the arm on ROS 2

The arm's ROS 2 side (Lyrical, from RoboStack), a colcon workspace in `software/`'s pixi workspace, on the
`robotic_arm` package ([`../control`](../control/README.md)). The port's choices and progress:
[`plan.md`](plan.md). Today: a live mirror of the arm in RViz (step 1), MoveIt on a fake arm (step 2) and MoveIt on
the arm simulated in MuJoCo (step 3; a C++ ros2_control plugin since step 4.3) - nothing here moves the real arm.

## Setup

Once per checkout (pixi itself: [`../control/README.md`](../control/README.md) "Setup"):

```
cd software
pixi install -e ros        # ROS 2 Lyrical, RViz, MoveIt, colcon ... - a few GB, shared through pixi's cache
```

## Run

```
cd software
pixi run mirror            # RViz on the dashboard's live angles - run `pixi run dashboard` beside it
pixi run sliders           # RViz with a slider per joint: the model on its own, no dashboard, no arm
pixi run moveit-fake       # MoveIt on a fake arm: drag the gripper, Plan, Execute
pixi run moveit-echo       # the same on the arm's own first C++ plugin, arm_hardware's echo hardware
pixi run sim               # MoveIt on the arm in MuJoCo: the same, and the arm moves in MuJoCo's viewer
pixi run drive-fake        # MoveIt on the real arm's plugin with the STOP window - its CANable a fake, no arm
pixi run check-all         # build, then ruff, ty, every test, and the C++'s format, clang-tidy and sanitizers
pixi run format            # clang-format rewrites the C++ in src/ to ROS 2's style (.clang-format)
pixi run tidy              # clang-tidy over the C++ (.clang-tidy): a finding fails it
pixi run sanitize          # the C++ tests again under the sanitizers (ASan + UBSan; UBSan alone on macOS)
pixi run build | clean     # colcon build of src/ | remove build/, install/, log/
pixi shell -e ros          # a shell with ROS and the built packages: ros2 topic echo /joint_states, rqt ...
```

`mirror`, `sliders`, `moveit-fake`, `moveit-echo` and `sim` build first, so a change to the CAD's robot description,
to the arm's saved settings or to the C++ shows at the next start. `moveit-fake`, `moveit-echo` and `sim` are one
launch with a switch for the hardware behind MoveIt, `ros2 launch arm_bringup moveit.launch.py hardware:=mock`,
`hardware:=echo` or `hardware:=sim` (in `pixi shell -e ros`; add `rviz:=false`, and `viewer:=false` on the sim, for no
windows). Closing RViz ends any of them, with everything it started.

**The mirror** listens to the dashboard's angle stream (UDP 127.0.0.1:8766, one way: nothing goes back) and
publishes `/joint_states`; robot_state_publisher turns it into the arm's TF and RViz draws it. Each joint is drawn at
its URDF angle (the dashboard's angle through the saved `urdf_offset_deg` / `urdf_direction`), so RViz shows the arm
as the dashboard's Twin does. A joint that is not homed, has no reading or is offline is drawn anyway, at its last
angle, and named in a warning; with no angles arriving the last pose holds (a warning says so), and before any
arrive the arm stands at its home pose. The jaws are drawn fully open until the gripper has firmware. Only one
program can listen on the port: not beside EC518's viewer. A dashboard started with another `--angles-port`:
`ros2 launch arm_bringup mirror.launch.py port:=<n>` (in `pixi shell -e ros`).

**The sliders** are ROS's joint_state_publisher_gui: one per joint, in the URDF's angles (radians; metres for the
jaws), bounded by the arm's saved limits where saved.

**MoveIt on the fake arm** runs ros2_control's mock hardware, so a plan "executes" in software only: the robot
description's ros2_control block (`arm_description`'s `arm.urdf.xacro`, made for `hardware:=mock`) names it, and
ros2_control's joint trajectory controller follows each plan on it. The arm starts
where the real one stands after homing (the "homed" pose), plans within the saved limits at each joint's saved normal
speed and its saved ramp's acceleration, finds joints for a gripper pose with pick_ik, and keeps off the table it
stands on (a slab just under the base). In RViz's MotionPlanning panel: drag the gripper's marker (or pick "homed"
as the goal state), **Plan**, then **Execute**. Every pair of links is checked for collisions but the neighbours.
The panel's **Velocity Scaling** and **Accel. Scaling** (Planning tab, Options) start at 1: a plan runs at each
joint's saved normal speed and ramp, never faster; lower them for a gentler move.

**MoveIt on the echo hardware** is the fake arm on the arm's own first ros2_control plugin (`arm_hardware`'s
`EchoSystem`, C++): it does what the mock hardware does - each joint reports where its last command put it - in code
small enough to read whole, the pattern the sim's and the real arm's plugins follow. While it runs, `ros2 control
list_hardware_components` (in `pixi shell -e ros`) shows it loaded and active.

**C++ in an editor**: VS Code's clangd extension (the workspace recommends it) runs the ros environment's clangd -
completions, errors and clang-tidy's findings as you type, ROS 2's format on save - from `build/compile_commands.json`,
which `pixi run build` writes.

**MoveIt on the MuJoCo sim** is the same MoveIt, RViz and table, with the arm simulated: MuJoCo runs the CAD's arm
(`cad/robot/arm.xml`: its links' masses, inertias and collision pieces) under gravity on a table, in real time, inside
a C++ ros2_control plugin (`arm_mujoco`) behind the same trajectory controller as the fake arm, and MuJoCo's window
draws where it reports the arm. Each joint is a stiff position servo, as the boards hold their steps: gravity bends a
held joint by under a tenth of a degree. A plan from RViz runs on the simulated arm, which reports where it really is.
The servos have no torque limit, so an arm driven into the table or itself pushes on regardless - MoveIt never plans
that. The window only draws: the physics is the plugin's. Closing it, or RViz, ends everything. On macOS the window
runs under MuJoCo's own launcher, `mjpython`.

**The real arm's plugin on a fake CANable** (`pixi run drive-fake`) is what ROS will drive the arm with -
`arm_hardware`'s `MksServoSystem` on the C++ library `mks_servo` - with the CANable played by a pseudo-terminal and
the arm's six boards simulated behind it (the dashboard's `--fake` boards, moving in time), homed at the homed pose.
Nothing reaches the arm. Before it starts, your saved settings and the homing record become each joint's numbers;
the plugin checks every board's encoder against the record, turns the boards' heartbeat on, then sends each joint its
next target 50 times a second, no faster than your saved top speed. The STOP window (always on top: its button, Esc
or Space) switches the plugin off, which sends F7 to every board; so do Ctrl+C and closing the window, which also
ends everything. A move whose joint falls 0.15 rad behind its path is aborted, and a frozen computer stops the boards
by their own heartbeat. The real arm's `pixi run drive` comes with its first guarded move, when you are ready.

## Layout

```
src/
  arm_description/     the robot description for ROS, from cad/robot (the one source) at build
    scripts/make_urdf.py   arm.urdf with package:// mesh paths and the saved limits (in the URDF's angles)
    scripts/make_srdf.py   arm.srdf with the "homed" pose in place of the CAD's "home"
    scripts/make_initial_positions.py   where ros2_control starts each joint: "homed", the jaws "open"
    urdf/arm.urdf.xacro    arm.urdf with the ros2_control block for the launch's hardware (arm.ros2_control.xacro)
    CMakeLists.txt         runs them; installs them, cad/robot's meshes and collision pieces (linked) and arm.xml
  arm_driver/          the ROS nodes on robotic_arm
    arm_driver/angles.py   the angle stream as joint positions (plain Python)
    arm_driver/mirror.py   the mirror node
    arm_driver/scene.py    MoveIt's planning scene: the table (a one-shot node)
    arm_driver/viewer.py   the sim's window: MuJoCo's viewer posed from /joint_states
    arm_driver/real_arm.py the real arm's numbers from the saved settings and the homing record; the last readings back
    arm_driver/fake_canable.py   a fake CANable with the arm's boards simulated; drive_fake (pixi run drive-fake)
    arm_driver/stop.py     the STOP window
  arm_hardware/        the arm's own ros2_control plugins, in C++ (one library; arm_hardware.xml lists them)
    src/echo_system.cpp    the echo hardware: each command handed back as its joint's state
    src/mks_servo_system.cpp   the real arm: its boards on the CANable through mks_servo, the homing checked first
    test/                  its gtest tests, run by colcon test
  arm_mujoco/          the arm in MuJoCo as a C++ ros2_control plugin: hardware:=sim's physics
    src/mujoco_system.cpp  arm.xml on the table, a stiff servo per joint, stepped in real time each tick
    test/                  its gtest tests (the arm holds, follows, stops, meets the table), run by colcon test
  mks_servo/           the C++ driver for the SERVO42D boards, no ROS in it: the real arm's plugin (step 4.5) uses it
    include/mks_servo/     protocol.hpp (the frames), bus.hpp, slcan_bus.hpp (the CANable), board.hpp (a request)
    scripts/make_golden_frames.py   robotic_arm's frames for every command, at build, for the same-bytes test
    test/                  its gtest tests: the same bytes as robotic_arm, a board's replies, the CANable's text
  arm_moveit_config/   MoveIt's settings for the arm
    config/                pick_ik, the controllers, MoveIt's RViz view
    scripts/make_moveit_files.py   the joint limits (saved speeds, ramps), at build
  arm_bringup/         the launches and the RViz view
    launch/moveit.launch.py   MoveIt, the table, RViz and the hardware behind them: hardware:=mock, echo, sim or real
    test/                  the MoveIt test on each hardware; the stops on the real arm's plugin (test_stops.py)
    launch/mirror.launch.py, sliders.launch.py   the mirror; the sliders
scripts/activate.sh    sourced on activation: the built overlay, tab completion
scripts/cpp_tools.py   the C++ build and checks: build, format, check-format, tidy, compdb, test, sanitize
.clang-format          the C++ style: ROS 2's
.clang-tidy            the C++ static analysis: its checks, and why each one off is off
pytest.ini             the Python tests, from the source (the MoveIt one launches the build: mock, echo, sim)
plan.md                the port's choices and progress
```
