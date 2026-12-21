# software/control — the arm's motor control

`robotic_arm`, a Python package that drives the arm's MKS SERVO42D boards over CAN, plus its pendant. It works through
a CANable (slcan firmware: any OS; candleLight firmware: socketcan on Linux) or python-can's virtual bus for tests.
It runs in `software/`'s pixi workspace (`../pixi.toml`) and never depends on the CAD
([`cad/`](../../cad/README.md)). Other projects install it as a package (`uv add --editable <path>/software/control`;
[`docs/architecture.md`](docs/architecture.md)).

It grew out of the BU Robotics Club's Arctos control code. The layer design comes from there; the code is
rewritten for this arm and checked against the MKS manual V1.0.9 ([`docs/mks_can_protocol.md`](docs/mks_can_protocol.md)).

## Hardware

- Six MKS SERVO42D boards, one per joint: base_yaw, shoulder_pitch, elbow_pitch, forearm_roll, wrist_pitch,
  wrist_roll (the joints and the motor on each: [`cad/robot/AGENTS.md`](../../cad/robot/AGENTS.md)). The gripper's
  MG996R is not on the CAN bus.
- A CANable USB-to-CAN adapter.
- A 500 kbit/s CAN bus (the MKS factory default).

Not confirmed yet ([`cad/docs/open_issues.md`](../../cad/docs/open_issues.md)): which board carries which CAN id,
which way each joint's encoder counts (`sign`), and which MKS firmware the boards run.

## Setup

macOS or Linux. Install `pixi` (`curl -fsSL https://pixi.sh/install.sh | sh`, or `brew install pixi` on macOS), then:

```
git clone <repo-url>
cd robotic-arm/software
pixi install
```

`pixi install` creates `software/.pixi/` with Python, `python-can`, `pyserial`, the package (editable: an edit is
live at once) and the development tools, as `software/pixi.lock` pins them, and registers the `pendant` command.
`pixi run …` works from any folder under `software/`, and installs first if anything changed.

## Configure the boards and the joint table

Each board, once (on its menu or by command; the list: [`docs/mks_can_protocol.md`](docs/mks_can_protocol.md)
"Setting up a board"): Mode **SR_vFOC** (base_yaw and shoulder_pitch **SR_CLOSE**), CanRate 500K, current 1600 mA
(2000 on base_yaw and shoulder_pitch), stall protection on, and CanID its joint's row in `config.JOINTS`, 1 (base_yaw) to 6 (wrist_roll). Set the ids with
one new board on the bus at a time: they all ship as id 1.

[`src/robotic_arm/config.py`](src/robotic_arm/config.py):

- `JOINTS`: one `JointConfig` per joint, holding its CAN id, `gear_ratio`, `sign`, limits and home angle. The
  ratios, limits and home angles are the CAD's (`cad/lib/params.py`), and `cad/tests/test_robot.py` fails if they
  drift; the limits and home angles are only the CAD's record - the arm's own are its saved settings, set on the arm
  (below). `gear_ratio` is **output turns per motor turn**, the reciprocal of the CAD's reductions (`1 / 22.5` for
  the elbow). A joint with no board on the bus gets `can_id=None`. A joint's **+ is its motor turning clockwise seen
  from the motor's shaft end** (`cad/lib/params.py JOINT_DIRECTION`); `sign` says which way that board's encoder
  counts as it does: +1 up, -1 down. base_yaw's, forearm_roll's and wrist_roll's homes sit near their + ends
  (170.45, 162.5, 165), the others' near their - ends.
- `CAN_INTERFACE`, `CAN_BITRATE`: the pendant's defaults. It finds the CANable's serial port itself.
- `DEFAULT_ACC`, `REPLY_TIMEOUT_S`, `ENCODER_COUNTS_PER_REV`: usually left alone.

## Run: the pendant

Named after an industrial arm's teach pendant, the screen the arm is homed, jogged, set up and tested from. Planned
motion is ROS's ([`../ros/README.md`](../ros/README.md)), and one program holds the CANable at a time.

A page in your browser for driving and testing the boards on the bus, served from your own machine. It starts with
`--joint`'s board and adds every other board whose CAN id is a joint's in `config.JOINTS`, at the start and, as
each comes on later, within a couple of seconds (`--no-scan` skips both; the page's **Add a motor** card adds one by
hand, and a card you take off stays off until you add it again). Each motor is a card across the top: its position,
speed and state, its home sensor (lit while it sees the magnet), and a small jog. Click a card to make it the active one, which the panels below drive, graph and
test. The number row jogs each joint while held, − then +: **1 2** base_yaw, **3 4** shoulder_pitch, **5 6**
elbow_pitch, **7 8** forearm_roll, **9 0** wrist_pitch, **- =** wrist_roll. Hold several to jog several joints at
once, each at its own Speed and smoothing; the page stays on the motor it shows (with Cmd, Ctrl or Alt held the keys
stay the browser's; a browser extension that takes the digit keys, Vimium say, needs the page excluded; a keyboard
may not report more than a few keys held at once). **Move together** gives each motor a target and starts them in the same instant, timed to
arrive together, each with its own smoothing; if one move is refused, nothing moves. STOP stops them all.

```
cd software
pixi run pendant                                      # finds the CANable (slcan), opens http://127.0.0.1:8765/
pixi run pendant --joint elbow_pitch                # the joint to start on (the page can change it)
pixi run pendant --channel /dev/cu.usbmodem…        # a port of your choice (Linux /dev/ttyACM0)
pixi run pendant --interface socketcan --channel can0   # candleLight firmware (Linux; `ip link` sets the bitrate)
pixi run pendant --fake                             # simulated boards that move in time, no hardware
```

One program drives the CANable (slcan) at a time: the pendant takes it as it starts and lets it go when it ends. A
second program - ROS, another pendant - is refused with "the CAN adapter … is in use by another program", as the
pendant is while ROS has it. Close the one, then start the other.

The page's middle is the arm in 3D (**the Twin**, below). The **Motor** tab, the first on the right and the one the
page opens on, shows the active board's readouts live (position, speed, status, enable, stall, the home switch on
IN_1, voltage, current, angle error), with position and speed graphed; the Advanced tab logs every CAN frame. A link
opens the page on another tab (http://127.0.0.1:8765/#homing, `#tests` ...). From the pendant you can:

- home any joint and watch every joint's home sensor (the **Homing** tab). Each joint's − / + buttons centre-home
  it (below), turning toward that side to find its switch: the first click arms the button for 3 s, the second
  starts it, so a stray click alone never moves the arm. While a joint homes, its buttons become one **Cancel**: a
  click stops that joint at once (STOP's frames, to its board only) and the others go on homing - for a joint you see
  heading the wrong way. A centre homing starts with Set zero (no motion; the reference follows it), so a board whose
  target coordinate has drifted (below) homes all the same; a joint already marked off target waits for your Set zero
  first, and a drift that shows during the homing stops it with "press Set zero, then home again". A centre homing
  that is cancelled, stopped or fails brings back the reference the joint had before (it moves the encoder's zero only
  by that first Set zero), so its saved limits apply again. With **then go to preset** on (the
  default; the box is kept in this browser), a joint whose homing finishes moves on to its saved preset (below) at its
  saved Speed and board ramp - Cancel and STOP stop that move too; a joint with no preset stays at home. Several
  joints may home at once; STOP stops them all. One
  Find / Measure pair (10 / 4 °/s) serves every joint, held to each joint's own speed limit; a motor in bench mode
  goes to joint mode first. Each row shows the joint's homing as it runs, homed or not, or why it failed; its KY-003
  on its board's IN_1, lit while it sees the magnet (`magnet` / `IN_1 low`, else `clear` / `IN_1 high`); where the
  joint was when it last switched on and off, to within half a read's travel; and how many times it has switched
  since Clear counts - a count that climbs while the joint stands still points at a loose wire. IN_1 is read 10
  times a second on the active motor and 4 on the others. The angles are in the motor's own unit, and follow Set
  zero; homing or a power loss clears them;
- enable or disable the motor; step it with ← / → (or the Step buttons: one press, one step of the Step amount);
  jog it with Shift + ← / → (or the ◀ Jog ▶ buttons: it moves while held and stops when you let go); change the
  speed with ↑ / ↓, go to an angle, set the ramp;
- set limits: a min and a max, from where the motor is now (Here) or typed, and a switch to turn them off - once
  the joint has a reference they are the arm's saved limits, written to `arm_settings.json` at once (below) - and the
  joint's preset, where its homing ends (the Limits box's preset row: Here, typed, or × for none);
- keep the arm's settings (Setup → Arm settings): each joint's Speed limit, Speed, board ramp, S-curve and board
  settings, saved for every program that drives the arm (below);
- experiment with smoothness (Smoothing in the left panel, the Tuning tab): the board's own straight ramp, or an
  S-curve the pendant shapes by streaming speed updates to the board (curve linear / smoothstep / sine / quintic,
  ease time, updates per second, how hard the board follows), with Snappy / Balanced / Smooth presets; the board's
  work mode, microsteps, interpolation, current and holding current; its PID gains (firmware V1.0.8+); the graph's
  speed from the encoder or the board, the commanded speed over it, and 20 / 10 / 5 ms sampling;
- home it (Setup → Homing). **Centre of the switch**, the default: the pendant turns toward the switch (Find
  °/s; Toward starts at the end the joint's home is near), backs off, passes slowly through it one way and back (Measure °/s, IN_1 read every 10 ms) and sets the
  joint's home angle (its saved one, 0 until one is saved) at the middle of the four places it turned on and off, then
  moves there. Each edge alone shifts
  with the sensor's switching point, the gap, the magnet and the temperature, and lies a hysteresis apart each way
  (4.75° on wrist_pitch); their middle - where the magnet stands over the chip, what the home angle means - shifts with
  none of them. It needs the switch's whole zone inside the joint's travel, and joint mode; the encoder's zero
  stays. Either way the joint's reference is cleared while it runs and set again at its end, so the saved limits
  pause meanwhile: a switch past one is still found. **Edge**: the board's own homing (0x90 + 0x91) turns until the switch turns on and zeroes there,
  so the spot depends on the side it comes from (on wrist_pitch CW turns the joint up, away from its switch);
- set its zero, release a stall, calibrate it (bench mode only);
- run the tests: repeat moves between two angles, a step response, a speed sweep;
- run the bring-up checks: which CAN ids answer, the board's firmware, which way the encoder counts (the joint's
  `sign`), and where the home switch turns on and off. It lists what it measured as text for `config.py` or
  `open_issues.md`; it never edits files;
- read and write the board's settings (work mode, current, microsteps, stall protection, CAN id, heartbeat), send a
  raw command, and record the readouts to CSV.

It has two modes. **Joint mode** works in joint degrees through the joint's ratio and sign. With the joint's
reference (the joint angle at the encoder's zero: home the joint, or tell the page where it is) the angles are the
joint's; without it they count from the encoder's zero. **Bench mode** works in degrees and RPM of the motor's shaft.

**The arm's settings** are the values every program that drives the arm uses, kept in the repo:
[`src/robotic_arm/arm_settings.json`](src/robotic_arm/arm_settings.json) (`robotic_arm.settings` says what each field
means). For each joint: its position limits (any angle, set on the arm; a side not set is open - the CAD's limits in
`config.JOINTS` cap nothing), its preset (where it goes after homing, inside those limits; written only once set), its
home angle (the angle homing gives its switch: 0 until one is saved; written only once set), its Speed limit, its Speed (what a move given none goes at), its board ramp and S-curve, and the board settings its
board should have (work mode, working current, microsteps, holding current). The package's `Arm` checks every move
against them (`docs/architecture.md`), and the pendant starts each joint there. On the page:

- the limits save at once: home the joint (or set where it is), jog it to where a limit should be and press Here - or
  type an angle - and that side is written to the file. × clears a side (open), so a jog can run past the old one to
  set a wider one (or switch the limits off, jog to the arm's real end and press Here). Before a reference the saved
  limits have no place yet, and the Limits box says so ("this run"). The preset saves the same way (its row under
  max), and a limit that would leave it outside is refused until the preset moves. A refused limit says why under
  the Limits box;
- the home angle saves at once too: type it in the Limits box's home row (× clears it: the switch is 0), or put the
  homed joint where you know its angle and Set it (Setup → Sign & reference, "Joint is at") - the home angle follows.
  Either way every angle is renamed by the change: the saved limits and preset move with it, in the same place on
  the arm, and the joint's reading changes while it stays still;
- the Speed limit, the Speed, the board ramp and the S-curve are trial values: try anything inside the motor's
  ceiling. The Arm settings block (Setup) lists each beside its saved value and marks one that differs
  (a • there, beside the Speed and Smoothing heads, and on the motor's card); **Save** writes the joint's to the file,
  with the board settings read off its board at that moment (in a board's first 10 s after it comes on, the saved
  ones are kept);
- a board whose own settings differ from the saved ones is flagged (a notice, "board differs" on its card, the list in
  Arm settings), and **Write saved settings to the board** puts them on it - nothing is written to a board without
  that click. A board's settings are read 10 s after it comes on (first seen, or back after its power was off): just
  after power-on every board reads back a working current of 160 mA, its own only seconds later.

The file changes in the checkout the pendant runs from; the block then says "Saved, not committed yet" until the
change is committed, on a branch through a pull request like any other. `--fake` reads the file and writes nothing
(its Save keeps the values for that run). A missing or broken file stops the pendant with what is wrong: it does not
drive the arm without its limits.

**Speed limit** (the Setup tab), one per motor and mode. The page sets joint mode's up to the motor's 1000 RPM
through the joint's gearing (wrist roll 3000 °/s, elbow 266 °/s), and bench mode's up to 1000 RPM. 1000 RPM is the
ceiling of both because the MKS manual rules out stopping dead above it, and STOP always stops dead. Joint mode's
starts at the joint's saved one (the arm's settings, above); `--max-joint-speed` starts every joint's at the speed you
give. Bench mode is a motor alone, not the arm, so its speed limit and Speed (RPM) stay this machine's: saved as you
apply them (`~/.config/robotic-arm/pendant.json`, `%APPDATA%\robotic-arm\` on Windows; `--fake` keeps its own
`pendant-fake.json`), 60 RPM with none saved.

**Speed and smoothing are each joint's own**, and nothing carries over from one joint to another: the Speed box
(Motion; one per mode, never above the limit) and the smoothing (the board ramp, or the S-curve and its settings in
Tuning; a preset sets the active motor's only). The page shows the active motor's; a card's Jog moves its motor at
that motor's own.

**Limits** are on by default. With the joint's reference they are the arm's saved limits (above); without one they are
this run's own and start open: each side is what you set (Here, or typed), × or an empty box opens it again, and a
reference replaces them with the saved ones. Every move and jog is checked against them before anything is sent. This
run's follow the physical position through a change of mode or sign; Set zero shifts them with the zero; homing or a
power loss clears them. Switched off, nothing limits the position: only the speed cap and STOP remain - and the
board's own position range: a move, step or jog goes to a position, which the board takes only within 512 motor turns
of its zero (±8,388,607 counts; at 1000 RPM, 31 s of turning). At its end the page says so: Set zero there to go on
(the motor does not move), or, in bench mode, Run, which turns at a speed with no target.

**Set zero when a board comes on**: after power-up a board's targets count from where it switched on, while its
encoder reads the magnet's own angle, so every move would land that far off until Set zero or homing (base_yaw:
1551 counts). So when a board comes on - the pendant starts, or it answers again after a silence - the pendant
presses Set zero for it once it reports stopped, and refuses moves until then. A board just powered may answer it
late (the shoulder and elbow boards: 1.4-1.8 s), so the pendant keeps trying for up to 10 s, and a late answer
counts; if none comes, moves stay refused until you press Set zero. The Set zero button stays for any other time.

**Your homing is kept between programs**: the pendant keeps a homing record (`homing.json` in this machine's
settings folder: `~/.config/robotic-arm/`, `%APPDATA%\robotic-arm` on Windows) - the joints you homed, where each
switch sits on its encoder, and where each encoder was when the pendant closed. When the pendant starts again, a
joint whose encoder still reads where it was left (the boards stayed powered and nothing zeroed them) keeps your
homing instead of being zeroed, and the page says so; any other joint is zeroed as above and needs homing again.
Only a homing run counts (a reference typed in by hand does not), and only you start one, here. Another program
moves the arm only through `robotic_arm.Arm`, which refuses every move until all six joints are homed this way
(`Arm.check_homing`, below) and never sends homing, Set zero, calibration or a restart.

**Live joint angles for another program**: while the pendant runs, it sends every joint's angle 20 times a second
to UDP port 8766 on this computer (`--angles-port` picks another, 0 none) - for a program that watches the arm while
you drive it here, such as the EC518 project's OptiTrack viewer. Each message is JSON: each joint's angle as the page
shows it, that angle in the CAD's terms (mapped by `urdf_offset_deg` / `urdf_direction`), the time of the encoder
reading behind it (`time.time_ns()`'s clock) and whether the joint is homed; `pendant/share.py` has the format. It
only goes out: nothing comes back through it, so it cannot move anything, and it does not count as the page, so
closing the page still stops the arm.

**The Twin**, the page's middle, draws the arm in 3D, posed from every board's encoder ten times a second. It only
draws: it sends nothing. The model is the CAD's (`cad/robot/arm.urdf` and its meshes, read by `kinematics.py`),
loaded when the page opens. Drag to turn, right-drag to pan, scroll to zoom. Each link takes the colour of the joint
that turns it: grey live; amber not referenced (its angle counts from where the encoder was at power-on, as its card
says); orange within 5° of a limit; red at or past one; dark grey no reading (no board, offline, or in bench mode: its
last angle, else 0°). A faint blue arm shows where the moves under way are heading. Below it: the tip (the URDF's `tool0`,
between the jaw tips) in mm from the base's bottom face at the base_yaw axis, x forward, z up, and where it is heading.
Each joint is drawn at its angle mapped to the CAD's by `arm_settings.json`'s `urdf_offset_deg` (the CAD's angle where
the joint reads 0) and `urdf_direction` (-1 where the joint's + turns it against the CAD's +): with every joint at 0 -
homed and at its preset, or just powered on unreferenced - the twin shows the arm as it stands then, upper arm level
over the base's back, forearm and gripper straight up. A joint is drawn only as right as its reference and
that mapping (measured from photos and the user's account of each +; the rolls' directions are not known yet); the
jaws have no feedback (the MG996R is not on the bus), so they stay at 0, centred. The grey balls on the links are the
motion-capture (OptiTrack) balls glued on the arm, at their real sizes, from `cad/robot/markers.json`: point at one
for its name and link, and untick **tracker balls** to hide them.

**Safety**: STOP (the button, Esc, or Space outside a text box) sends F7 and an immediate F5 stop. These go ahead of
anything else queued. A jog stops when you let go: the page repeats it every 0.1 s, and the server stops the motor 0.4 s
after the last one. A jog aims at most 2 s of travel ahead (never past a limit), and its keep-alives move that target
on, so a crashed pendant leaves at most that much travel. Every ramped stop is checked: a board still running 0.5 s
after its ramp should have ended gets STOP (the arm's V1.0.6 elbow board sometimes answers a ramped stop and runs on
slowly), and an S-curve move or jog ends with the immediate stop, from its crawl. Any motion or test stops if the page
goes quiet for 2 s (tab closed, laptop asleep). The constant-speed run is bench mode's only, and it stops at a limit.
Every move to a position is checked where it comes to rest: more than 1° of the joint from its target means the
board's target coordinate has drifted from what it reads (the shoulder's V1.0.6 board: 8.37°, after jogs and STOPs;
wrist_pitch's V1.0.9 board: 9.9°, after a stall, STOP and release-stall), so every move - the limits too - would land
that far off. A landing off its target is measured again once the motor has stood still for 0.5 s (1.5 s after the
move at most): wrist_roll's shaft reads 1.6° past its target the moment its board says it arrived, and is back within
0.5° a quarter second later. The page warns, the card and the Homing tab say "off target", and that joint's moves, jogs and homing
wait for Set zero (it does not move the motor; the Homing tab's row has the button) or the board's own homing. A
drifted board may never say a move has ended (wrist_pitch's read "slowing down" at 0 RPM, with no reply, until a
stop): a move whose motor has stood still for 0.5 s while its board still reads it moving gets a ramped stop, which
put that board right, and is checked like any other.
A board that goes silent and comes back loses its reference and your limits, in case it lost power. The raw command
box refuses the commands that move the motor, and the factory reset: its button sits folded away under Danger on the
Advanced tab. Ctrl+C in the terminal, or killing the process (SIGTERM, SIGHUP), stops a moving motor and quits.
Disabling a motor frees its joint: support the arm first.
If the CAN adapter drops off (unplugged, a USB reset), the page says so (red under the board's name, and a notice),
nothing queued then goes out later, and the pendant reopens the adapter by itself every second until it is back.
Until then nothing reaches the boards, not even STOP: a moving motor finishes its move, a jog its 2 s lead, and a
speed run goes on until you cut the motor power.

## Layout

```
src/robotic_arm/
  config.py                    the joint table, CAN bus defaults, motion defaults
  can_interface.py             layer 1: python-can frames with timestamps
  motor_driver.py              layer 2: the MKS protocol, one board
  joint.py                     layer 3: degrees <-> counts, limits
  settings.py                  the arm's saved settings: arm_settings.json beside it (limits, speeds, ramps, boards)
  arm.py                       layer 4: every board - send all, collect, e-stop all, checked moves
  kinematics.py                the arm's model, read from cad/robot/arm.urdf; forward kinematics
  fake.py                      simulated boards on the virtual bus
  pendant/                     the pendant (`pendant`): every board on the bus, in the browser
    bus.py                       the one thread on the CAN bus: queue, polls, replies, log
    bench.py                     one motor: units, limits, the safety rules
    rig.py                       every motor on the page: the active one, STOP all, moves together
    routines.py                  the tests and bring-up checks
    saved.py                     the arm's settings file as the page changes it; bench mode's values on this machine
    shaping.py                   S-curve moves: the speed streamed to the board as F5 updates
    server.py                    the local HTTP server and the command; finds the CANable
    twin.py                      the Twin's model, meshes and tip
    static/                      the page (HTML, CSS, JS; twin.js the Twin, vendor/three/ three.js 0.187.0)
tests/                         pytest, on the virtual bus and the fake boards
docs/architecture.md           the layers, using the package, the plan for the next layers
docs/mks_can_protocol.md       the CAN commands, checked against the MKS manual V1.0.9
pyproject.toml                 the package's metadata (its tools: ../pixi.toml; their rules: ../ruff.toml, ../ty.toml)
```

## Development

`pixi run check` runs all three checks: ruff lints, ty checks the types, and pytest runs the tests (no hardware:
python-can's virtual bus). Each on its own: `pixi run pytest` here, `pixi run ruff check` and
`pixi run ty check control` from `software/`; `pixi run check-all` adds the ROS side
([`../ros/README.md`](../ros/README.md)). The working rules (branches, commit messages, pixi and uv, the hooks, CI)
are the root [`AGENTS.md`](../../AGENTS.md); this folder's rules are [`AGENTS.md`](AGENTS.md). The git pre-commit
hook (ruff on the staged files, ty on their project, both projects) is installed per machine by `cad/cadtool setup`,
which also checks the machine's pixi.
