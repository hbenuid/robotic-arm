# The motor-control software's layers

How `src/robotic_arm/` is built: what each layer does now, and the plan for the ones still to come. The layer design is
the BU Robotics Club Arctos software's (its `docs/ARCHITECTURE.md`). Its joint, arm and kinematics files were stubs,
so everything above the motor driver here is new, and its Arctos numbers (joint table, DH parameters) do not apply to
this arm.

```
  user interface        dashboard/ (every board on the bus, in the browser); another project's code
  kinematics            kinematics.py the arm's model from cad/robot/arm.urdf, forward kinematics (IK planned)
  arm (layer 4)         arm.py        every board on one bus: send all, collect, e-stop all, checked moves
  homing record         homing.py     the joints the user homed and the encoders' last readings: moves need it
  joint (layer 3)       joint.py      one joint: degrees <-> counts, the arm's limits and the caller's
  motor driver (2)      motor_driver.py  the MKS protocol for one board: frames, check bytes, replies
  CAN interface (1)     can_interface.py python-can: frames with receive timestamps
  config                config.py     the arm's constants: bus defaults, the joint table
  settings              settings.py   the arm's saved settings (arm_settings.json): limits, speeds, ramps, boards
  fake boards           fake.py       simulated boards on python-can's virtual bus, for tests
```

Each layer calls only the ones below it; nothing imports from outside the package except python-can and pyserial.

## The layers today

**1. CAN interface** (`CANInterface`, `Frame`). Opens one python-can bus. The interface is a parameter:
`slcan` (a CANable with slcan firmware: a serial port and a bitrate), `socketcan` (candleLight firmware on Linux:
a netdev like `can0`, with the bitrate set by `ip link`), or `virtual` (in-process, for tests). `receive()` returns a
`Frame(can_id, data, timestamp)` with python-can's receive timestamp. A frame one `receive()` passes over is kept
for a later one, so replies from several boards can be picked up in any order. One thread per instance.

**2. Motor driver** (`MotorDriver`, `Reply`, the `*_request` builders). One instance per board. It appends the
check byte, sends, checks and parses replies (`Reply(can_id, data, timestamp)`, `data[0]` the code), and wraps the
commands in methods (`docs/mks_can_protocol.md`). Every blocking method waits for its own reply. The non-blocking
pair is `send()` and `parse()`. No gear ratios or angles at this layer.

**3. Joint** (`Joint`, `JointLimits`, `LimitError`). Converts joint degrees to the board's encoder counts through
`gear_ratio` (output turns per motor turn), `sign`, and `zero_deg` (the joint angle at the encoder's zero:
the saved home angle once the board has homed, 0 with none saved). Converts deg/s to motor RPM. Checks a move
against the joint's saved settings (its position limits - open where none is saved - and top speed), narrowed by the
caller's `JointLimits` (angles, deg/s, ramp) before anything is sent; `config.JOINTS`' limits are the CAD's and cap
nothing. A move given no speed or ramp takes the saved
normal speed and board ramp (`move_params`).

**The arm's saved settings** (`settings.py`: `ArmSettings`, `JointSettings`, `SettingsError`). The values every
program that drives the arm uses, in `src/robotic_arm/arm_settings.json` beside it, in the repo: for each joint its
position limits (any angle, set on the arm; null = open), its preset (`preset_deg`: where the dashboard's
homing ends, inside them; written only once set), its home angle (`home_deg`: the angle homing gives its switch;
written only once set, 0 until then), how its angle maps to the CAD's (`urdf_offset_deg`, `urdf_direction`: the URDF
angle is offset + direction x the angle, measured on the arm; written only once set, 0 and +1 until then), its top
speed (`max_speed_dps`) and normal speed
(`speed_dps`), its board ramp (`acc`), the dashboard's S-curve (`smoothing`), and the settings its MKS board should
have (`board`). The dashboard writes the file - its Min / Max, preset and home angle at once, the rest with Save - and the change is
committed through a pull request like any other. `load()` checks every value against `config.JOINTS` and raises
`SettingsError` for a missing or broken file: nothing guesses a limit. `ramp_dps2` turns a joint's board ramp into
its acceleration (the MKS ramp through the gearing) for whatever plans a move ahead of the boards - MoveIt's limits
(`software/ros`), the planned path follower. Standard library only, like `config.py`.

**4. Arm** (`Arm`). The `config.JOINTS` joints on one bus, each checked against the arm's saved settings (`settings`:
by default `settings.load()`, the repo's file). A joint with `can_id=None` has no board and is skipped.
Every multi-board operation sends all its frames first and only then waits, so a silent board delays nobody:
`send_all` / `collect` / `request_all`, `emergency_stop` (`F7` to every mapped board), `read_positions` (angles with
timestamps), `move_joints` (all targets checked first: one bad target and nothing moves; a joint given no speed or ramp
takes its saved ones). **Homing is the user's** (the user's choices): an Arm moves nothing - `move_joints`, or a
motion code through `send_all` - until `check_homing` has passed: all six joints homed by the user in the dashboard,
and that homing still holding (the homing record below). It then counts each joint's angles from that homing. It
never sends homing, Set zero, calibration, restore defaults or restart (`USER_ONLY`: `HomingError`, whatever the
state). `save_homing`, or leaving a `with Arm(...) as arm:` block, writes the encoders' last readings back to the
record, so the dashboard started next keeps the homing.

**Homing record** (`homing.py`: `Homed`, `load`, `save`, `holds`). The joints the user homed in the dashboard, each one's
board and sign, where its switch sits on its encoder, and the encoders' last readings - `homing.json` in this machine's
settings folder. The dashboard keeps it current and writes the last readings when it closes; an Arm checks it and
writes its own last readings back. A joint's homing holds while its encoder reads within `MATCH_COUNTS` of the
record's last reading on the same board and sign: the boards stayed powered and nothing zeroed them (after a power cut
an encoder reads its own angle, anywhere in a motor turn). Standard library only.

**Kinematics** (`kinematics.py`: `load`, `forward`, `position`, `Model`). Reads `cad/robot/arm.urdf` - the links, the
joints (origin, axis, limits, the jaws' mimic) and each link's mesh - with the standard library's XML reader, and
places every link for a set of joint values: the URDF's angles, degrees for the revolute joints, mm for the prismatic
jaws. The arm's own angles map to them through each joint's saved `urdf_offset_deg` and `urdf_direction`
(`JointSettings.to_urdf`): the arm's 0 is where the user set it (every joint homed at its preset), not the CAD's
capture pose, and a joint whose `sign` is not yet the URDF's turns the other way. The file is the repo's, found
from the package's place in the checkout: an editable install has it, a copy of the package without the repo has no
model (`load` raises FileNotFoundError). It calls no other layer: a caller hands it angles - the dashboard's Twin
the boards' (`dashboard/twin.py`, which also serves the model and meshes to the page, where three.js draws them).

**Fake boards** (`FakeBoards`, `FakeBoard`). A thread on a virtual channel answering the driver's commands from a
small state model. It records every frame it saw. Tests and the dashboard's `--fake` use it; it is not the firmware.

## Using the package from another project

```
uv add --editable <path>/software/control        # imports as robotic_arm
```

```python
from robotic_arm import Arm, CANInterface, JointLimits, Cmd

with CANInterface("can0", "socketcan", bitrate=None) as can:          # or ("/dev/ttyACM0", "slcan")
    arm = Arm(can)                                                     # checks every move against arm_settings.json
    replies = arm.request_all(bytes([Cmd.READ_VERSION]), timeout=0.2)  # name -> Reply, each with .timestamp
    sent = arm.send_all(bytes([Cmd.READ_ENCODER]))                     # send now ...
    replies = arm.collect(Cmd.READ_ENCODER, sent, timeout=0.05)        # ... collect later
    arm.move_joints({"elbow_pitch": -30.0})                            # the joint's saved speed and ramp
    arm.move_joints({"elbow_pitch": -30.0}, speed_dps=10.0, acc=2,
                    limits={"elbow_pitch": JointLimits(min_deg=-41.0, max_deg=-20.0, max_speed_dps=15.0)})
    arm.emergency_stop()
```

The arm's own limits are its saved settings (`arm.settings`: set on the arm, open where none is saved); a caller's
`JointLimits` narrow them for its run and never widen them, and an experiment's numbers stay with the experiment. In
tests, run `FakeBoards(channel, ids)` and a `CANInterface(channel, "virtual", bitrate=None)` on the same channel name,
in one process, and give the `Arm` its own settings (`settings=settings.defaults()`): the repo's file changes as the
arm is tuned.

## Design rules

1. **Layers call down, never up.** A lower layer reports through return values, not imports.
2. **The arm's constants live in `config.py`**, which mirrors the CAD's numbers (`cad/tests/test_robot.py` checks).
   What is tuned on the arm - its limits and home angles (the CAD's cap nothing), speeds, ramps, board settings - lives in
   `arm_settings.json` (`settings.py`), written by the dashboard. The protocol's own constants (codes, ranges) live in
   `motor_driver.py`, beside the bytes they describe.
3. **The emergency stop works at every layer**: `MotorDriver.emergency_stop`, `Arm.emergency_stop`, the dashboard's
   STOP and Ctrl+C. It goes to every board before waiting for any reply.
4. **Check before sending.** Limits are checked before the first frame of a move goes out; a bad argument raises.
5. **Fail safe, never silently.** A missing or bad reply is `None` / `False`, never a guess; the dashboard reports
   it, and stops the motor when a stop did not take.
6. **Every layer has tests**, on the fake boards or python-can's virtual bus. Only hardware checks need the arm.

## The plan for what is not built yet

From the club's design, adapted to this arm:

- **Joint:** `start_move(deg)` / `wait_until_done()` (the second `F5` reply or `F1` polling), `is_moving()`.
- **Arm:** `enable_all()`, `wait_all()`, a configured heartbeat (`98`) so a crashed host stops the arm.
- **No homing here**: the club's design homed from the package (`start_home`, `home_all`). Here homing is the user's,
  started from the dashboard only (the user's choice, 2026-12-06); the package reads the homing record and refuses to
  home or zero a board (Arm, above).
- **Kinematics:** inverse kinematics on `kinematics.py`'s model (the forward kinematics is built). The IK has to be
  **numeric**: the elbow and the wrist carry offsets, so the last three axes do not meet (`cad/docs/open_issues.md`).
  The club's DH table is the Arctos's and does not apply. A planner here also keeps the poses the joint limits allow
  but the arm cannot reach: the gripper into the upper arm past `ELBOW_GRIPPER_FREE_DEG`, and the table under the
  base.
- **Trajectories:** the boards ramp each move themselves (`acc`), so single moves need no planner. Straight-line or
  multi-waypoint paths would add one between kinematics and the user interface. `F5` takes a new target mid-move.
- **Threading:** single-threaded today; `CANInterface`'s kept frames let one thread interleave boards. A background
  receive thread dispatching to per-board queues would fit under `CANInterface` without changing the layers above.
- **The gripper:** an MG996R hobby servo, not an MKS board. Its microcontroller firmware goes in
  `software/firmware/<board>/`.

## A move, top to bottom

0. Once, before any move: `arm.check_homing()` - the user homed all six joints in the dashboard and that homing holds;
   else `HomingError` and nothing moves.
1. The caller asks `arm.move_joints({"elbow_pitch": -30.0}, 10.0, 2, limits)`.
2. `Joint.check_move` checks −30° against the arm's −47..144, its saved limits and the caller's, then turns it into counts
   (`(−30 − zero_deg) × 1024` at 22.5:1) and 10 deg/s into 38 RPM.
3. `move_to_axis_request` builds `F5`, speed, acc, int24 position; `MotorDriver.send` adds the check byte.
4. `CANInterface.send` puts the frame on the bus; the board starts the move and replies `F5 01`.
5. `Arm.collect` picks up each board's reply with its timestamp; the board's second reply (`F5 02`) says it arrived.
