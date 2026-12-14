# software/ros — the arm on ROS 2

The arm's ROS 2 side (Lyrical, from RoboStack), a colcon workspace in `software/`'s pixi workspace, on the
`robotic_arm` package ([`../control`](../control/README.md)). The port's choices and progress:
[`plan.md`](plan.md). Today: step 1, a live mirror of the arm in RViz - nothing here moves the arm.

## Setup

Once per checkout (pixi itself: [`../control/README.md`](../control/README.md) "Setup"):

```
cd software
pixi install -e ros        # ROS 2 Lyrical, RViz, colcon ... - a few GB, shared through pixi's cache
```

## Run

```
cd software
pixi run mirror            # RViz on the dashboard's live angles - run `pixi run dashboard` beside it
pixi run sliders           # RViz with a slider per joint: the model on its own, no dashboard, no arm
pixi run check-all         # ruff, ty over all of software/, every test (control/'s and these)
pixi run build | clean     # colcon build of src/ | remove build/, install/, log/
pixi shell -e ros          # a shell with ROS and the built packages: ros2 topic echo /joint_states, rqt ...
```

`mirror` and `sliders` build first, so a change to the CAD's URDF or to the arm's saved settings shows at the next
start.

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

## Layout

```
src/
  arm_description/     the robot description for ROS, from cad/robot (the one source) at build
    scripts/make_urdf.py   arm.urdf with package:// mesh paths and the saved limits (in the URDF's angles)
    CMakeLists.txt         runs it; installs the URDF, cad/robot's SRDF and meshes (linked)
  arm_driver/          the ROS nodes on robotic_arm
    arm_driver/angles.py   the angle stream as joint positions (plain Python)
    arm_driver/mirror.py   the mirror node
  arm_bringup/         the launches (mirror, sliders) and the RViz view
scripts/activate.sh    sourced on activation: the built overlay, tab completion
pytest.ini             the tests, from the source: no build needed
plan.md                the port's choices and progress
```
