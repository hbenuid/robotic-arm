# robotic-arm

A six-joint desktop robot arm with a parallel gripper: its CAD, and the software that drives its MKS SERVO42D
stepper motors over CAN.

```
cad/                 the mechanical design: parametric build123d code, its own uv project; also the robot
                     description (URDF / SRDF / SDF)
software/            one pixi workspace (software/pixi.toml): pixi run dashboard, pixi run check
  control/           robotic_arm, the motor-control package and its dashboard (CAN via a CANable)
  ros/               the arm on ROS 2: a live RViz mirror, MoveIt on a fake arm and on the MuJoCo sim (ros/plan.md)
  firmware/          microcontroller firmware (none yet: the gripper's goes here)
```

The main work is the CAD. The software is the arm's motor control: its basic commands are in place, homing and
kinematics are planned, and other projects install it as a package. Both stay in one repo on purpose: the software
has to match the CAD's robot description (`cad/robot/arm.urdf`, the joints, the reductions, the home angles; a CAD
test checks it), and one repo keeps both sides in one commit.

## Getting started

- **CAD** — [`cad/README.md`](cad/README.md): setup, `./cadtool`, the layout.
- **Motor control** — [`software/control/README.md`](software/control/README.md): hardware, setup (macOS /
  Linux), configuring the boards, running the dashboard, using the package.
- **ROS 2** — [`software/ros/README.md`](software/ros/README.md): the live RViz mirror, the sliders, MoveIt on the
  fake arm and on the MuJoCo sim, the plan.
- **Firmware** — [`software/firmware/README.md`](software/firmware/README.md).

## Development

The working rules — branches (never `main`), commit messages, uv for `cad/` and pixi for `software/` (never
`pip install`), lint, the git and Claude Code hooks, when to run CI — are in [`AGENTS.md`](AGENTS.md). Claude Code
reads that file; the rules hold for people too.
Each part of the repo has its own guide next to its code (`cad/AGENTS.md` and its folders, `software/control/AGENTS.md`).
What is not settled yet — fits, estimates, unmodelled hardware, unconfirmed mappings: [`cad/docs/open_issues.md`](cad/docs/open_issues.md).
