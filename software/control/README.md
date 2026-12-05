# software/control — the arm's motor control

`robotic_arm`, a Python package that drives the arm's MKS SERVO42D boards over CAN, plus its dashboard. It works through
a CANable (slcan firmware: any OS; candleLight firmware: socketcan on Linux) or python-can's virtual bus for tests.
It is its own uv project and never depends on the CAD ([`cad/`](../../cad/README.md)). Other projects install it as
a package (`uv add --editable <path>/software/control`; [`docs/architecture.md`](docs/architecture.md)).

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

### Windows

1. Clone the repo.
2. Double-click `software\control\launch_dashboard.bat`. That's it.

The first run installs uv and the project's dependencies (~30 s); every run then opens the dashboard in your
browser.

### macOS / Linux

Install `uv` (macOS: `brew install uv`; Linux / macOS: `curl -LsSf https://astral.sh/uv/install.sh | sh`), then:

```
git clone <repo-url>
cd robotic-arm/software/control
uv sync
```

`uv sync` creates `software/control/.venv/`, installs `python-can`, `pyserial` and the package, and registers the
`dashboard` command.

## Configure the boards and the joint table

Each board, once (on its menu or by command; the list: [`docs/mks_can_protocol.md`](docs/mks_can_protocol.md)
"Setting up a board"): Mode **SR_vFOC** (base_yaw and shoulder_pitch **SR_CLOSE**), CanRate 500K, current 1600 mA
(2000 on base_yaw and shoulder_pitch), stall protection on, and CanID its joint's row in `config.JOINTS`, 1 (base_yaw) to 6 (wrist_roll). Set the ids with
one new board on the bus at a time: they all ship as id 1.

[`src/robotic_arm/config.py`](src/robotic_arm/config.py):

- `JOINTS`: one `JointConfig` per joint, holding its CAN id, `gear_ratio`, `sign`, hard limits and home angle. The
  ratios, limits and home angles are the CAD's (`cad/lib/params.py`), and `cad/tests/test_robot.py` fails if they
  drift. `gear_ratio` is **output turns per motor turn**, the reciprocal of the CAD's reductions (`1 / 22.5` for
  the elbow). A joint with no board on the bus gets `can_id=None`. A joint's **+ is its motor turning clockwise seen
  from the motor's shaft end** (`cad/lib/params.py JOINT_DIRECTION`); `sign` says which way that board's encoder
  counts as it does: +1 up, -1 down. base_yaw's, forearm_roll's and wrist_roll's homes sit near their + ends
  (170.45, 162.5, 165), the others' near their - ends.
- `CAN_INTERFACE`, `CAN_BITRATE`: the dashboard's defaults. It finds the CANable's serial port itself.
- `DEFAULT_ACC`, `REPLY_TIMEOUT_S`, `ENCODER_COUNTS_PER_REV`: usually left alone.

## Run: the dashboard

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
cd software/control
uv run dashboard                                    # finds the CANable (slcan), opens http://127.0.0.1:8765/
uv run dashboard --joint elbow_pitch                # the joint to start on (the page can change it)
uv run dashboard --channel /dev/cu.usbmodem…        # a port of your choice (Linux /dev/ttyACM0, Windows COM3)
uv run dashboard --interface socketcan --channel can0   # candleLight firmware (Linux; `ip link` sets the bitrate)
uv run dashboard --fake                             # simulated boards that move in time, no hardware
```

(On Windows, double-clicking `software\control\launch_dashboard.bat` runs `uv run dashboard`.)

It shows the board's readouts live (position, speed, status, enable, stall, the home switch on IN_1, voltage,
current, angle error), with position and speed graphed, and every CAN frame in a log. From it you can:

- home any joint and watch every joint's home sensor (the **Homing** tab). Each joint's − / + buttons centre-home
  it (below), turning toward that side to find its switch: the first click arms the button for 3 s, the second
  starts it, so a stray click alone never moves the arm. Several joints may home at once; STOP stops them all. One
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
- set limits: a min and a max, from where the motor is now (Here) or typed, and a switch to turn them off;
- experiment with smoothness (Smoothing in the left panel, the Tuning tab): the board's own straight ramp, or an
  S-curve the dashboard shapes by streaming speed updates to the board (curve linear / smoothstep / sine / quintic,
  ease time, updates per second, how hard the board follows), with Snappy / Balanced / Smooth presets; the board's
  work mode, microsteps, interpolation, current and holding current; its PID gains (firmware V1.0.8+); the graph's
  speed from the encoder or the board, the commanded speed over it, and 20 / 10 / 5 ms sampling;
- home it (Setup → Homing). **Centre of the switch**, the default: the dashboard turns toward the switch (Find
  °/s; Toward starts at the end the joint's home is near), backs off, passes slowly through it one way and back (Measure °/s, IN_1 read every 10 ms) and sets the
  joint's `home_deg` at the middle of the four places it turned on and off, then moves there. Each edge alone shifts
  with the sensor's switching point, the gap, the magnet and the temperature, and lies a hysteresis apart each way
  (4.75° on wrist_pitch); their middle - where the magnet stands over the chip, what `home_deg` means - shifts with
  none of them. It needs the switch's whole zone inside the joint's travel, and joint mode; the encoder's zero and
  your limits stay. **Edge**: the board's own homing (0x90 + 0x91) turns until the switch turns on and zeroes there,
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

**Speed limit** (the Setup tab), one per motor and mode. The page sets joint mode's up to the motor's 1000 RPM
through the joint's gearing (wrist roll 3000 °/s, elbow 266 °/s), and bench mode's up to 1000 RPM. 1000 RPM is the
ceiling of both because the MKS manual rules out stopping dead above it, and STOP always stops dead. Each joint's
limits are saved on this machine when you apply them (`~/.config/robotic-arm/dashboard.json`, `%APPDATA%\robotic-arm\`
on Windows; `--fake` keeps its own `dashboard-fake.json`): the next run, and a card given that joint, start there. A
joint with none saved starts at 50 °/s and 60 RPM; `--max-joint-speed` starts every joint's at the speed you give.

**Speed and smoothing are each joint's own**, and nothing carries over from one joint to another: the Speed box
(Motion; one per mode, never above the limit) and the smoothing (the board ramp, or the S-curve and its settings in
Tuning; a preset sets the active motor's only). The page shows the active motor's; a card's Jog moves its motor at
that motor's own. Each change is saved for the joint in the same file, so the next run brings it back; a joint with
none saved starts at 5 °/s (60 RPM in bench mode) and the board ramp at acc 2.

**Limits** are on by default and start open. Each side is what you set (Here, or typed); × or an empty box opens that
side again. Use arm range sets both to the arm's own from `config.JOINTS` once joint mode has a reference - a
reference never sets them by itself. Every move and jog is checked against them before anything is sent. They follow
the physical position through a change of mode, sign or reference. Set zero shifts them with the zero; homing or a
power loss clears them. Switched off, nothing limits the position: only the speed cap and STOP remain - and the
board's own position range: a move, step or jog goes to a position, which the board takes only within 512 motor turns
of its zero (±8,388,607 counts; at 1000 RPM, 31 s of turning). At its end the page says so: Set zero there to go on
(the motor does not move), or, in bench mode, Run, which turns at a speed with no target.

**Set zero when a board comes on**: after power-up a board's targets count from where it switched on, while its
encoder reads the magnet's own angle, so every move would land that far off until Set zero or homing (base_yaw:
1551 counts). So when a board comes on - the dashboard starts, or it answers again after a silence - the dashboard
presses Set zero for it once it reports stopped, and refuses moves until then. A board just powered may answer it
late (the shoulder and elbow boards: 1.4-1.8 s), so the dashboard keeps trying for up to 10 s, and a late answer
counts; if none comes, moves stay refused until you press Set zero. The Set zero button stays for any other time.

**Safety**: STOP (the button, Esc, or Space outside a text box) sends F7 and an immediate F5 stop. These go ahead of
anything else queued. A jog stops when you let go: the page repeats it every 0.1 s, and the server stops the motor 0.4 s
after the last one. A jog aims at most 2 s of travel ahead (never past a limit), and its keep-alives move that target
on, so a crashed dashboard leaves at most that much travel. Every ramped stop is checked: a board still running 0.5 s
after its ramp should have ended gets STOP (the arm's V1.0.6 elbow board sometimes answers a ramped stop and runs on
slowly), and an S-curve move or jog ends with the immediate stop, from its crawl. Any motion or test stops if the page
goes quiet for 2 s (tab closed, laptop asleep). The constant-speed run is bench mode's only, and it stops at a limit.
Every move to a position is checked where it comes to rest: more than 1° of the joint from its target means the
board's target coordinate has drifted from what it reads (the shoulder's V1.0.6 board: 8.37°, after jogs and STOPs),
so every move - the limits too - would land that far off. The page warns, the card and the Homing tab say "off
target", and that joint's moves, jogs and homing wait for Set zero (it does not move the motor; the Homing tab's row
has the button) or the board's own homing.
A board that goes silent and comes back loses its reference and your limits, in case it lost power. The raw command
box refuses the commands that move the motor, and the factory reset: its button sits folded away under Danger on the
Advanced tab. Ctrl+C in the terminal, or killing the process (SIGTERM, SIGHUP), stops a moving motor and quits.
Disabling a motor frees its joint: support the arm first.
If the CAN adapter drops off (unplugged, a USB reset), the page says so (red under the board's name, and a notice),
nothing queued then goes out later, and the dashboard reopens the adapter by itself every second until it is back.
Until then nothing reaches the boards, not even STOP: a moving motor finishes its move, a jog its 2 s lead, and a
speed run goes on until you cut the motor power.

## Layout

```
launch_dashboard.bat           Windows double-click: runs the dashboard
src/robotic_arm/
  config.py                    the joint table, CAN bus defaults, motion defaults
  can_interface.py             layer 1: python-can frames with timestamps
  motor_driver.py              layer 2: the MKS protocol, one board
  joint.py                     layer 3: degrees <-> counts, limits
  arm.py                       layer 4: every board - send all, collect, e-stop all, checked moves
  fake.py                      simulated boards on the virtual bus
  dashboard/                   the dashboard (`dashboard`): every board on the bus, in the browser
    bus.py                       the one thread on the CAN bus: queue, polls, replies, log
    bench.py                     one motor: units, limits, the safety rules
    rig.py                       every motor on the page: the active one, STOP all, moves together
    routines.py                  the tests and bring-up checks
    saved.py                     each joint's speed limits, Speed and smoothing, kept on this machine between runs
    shaping.py                   S-curve moves: the speed streamed to the board as F5 updates
    server.py                    the local HTTP server and the command; finds the CANable
    static/                      the page (HTML, CSS, JS)
tests/                         pytest, on the virtual bus and the fake boards
docs/architecture.md           the layers, using the package, the plan for the next layers
docs/mks_can_protocol.md       the CAN commands, checked against the MKS manual V1.0.9
pyproject.toml, uv.lock        uv-managed project metadata
```

## Development

`uv run pytest` runs the tests (no hardware: python-can's virtual bus), `uv run ruff check` lints and
`uv run ty check` checks the types. The working rules (branches, commit messages, uv only, the hooks, CI) are the
root [`AGENTS.md`](../../AGENTS.md); this folder's rules are [`AGENTS.md`](AGENTS.md). The git pre-commit hook (ruff
on the staged files, ty on their project, both projects) is installed per machine by `cad/cadtool setup`.
