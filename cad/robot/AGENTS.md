# robot/ — the robot description (URDF / SRDF / SDF / MJCF)

Loads when you work in `robot/`. After any change here: Recipe C steps 7–9 (`cad/AGENTS.md`).

```
robot/
├── frames.py          # THE kinematic decomposition: LINKS (which occurrences move together) + JOINTS
│                      # (axis point/direction, parent/child, limits from lib/params.py)
├── _links.py          # link_rows() / build_link(): one link's occurrences placed in the link frame (models, meshes, tests)
├── links/<link>.py    # a @step model per rigid link, in the link's own frame (./cadtool gen robot/links/shoulder_link.py)
├── meshes/<link>.stl  # per-link meshes in mm (committed) - tools/robot/export_link_meshes.py: the visuals
├── collision/<link>_<n>.stl  # each link's convex collision pieces in mm (committed) - tools/robot/export_collision_pieces.py
├── arm.urdf           # SOURCE OF TRUTH (hand-edited ledger + numbers from tools/robot/derive.py)
├── arm.srdf           # MoveIt2 semantics: chain base_link->tool0, gripper group, home/open/closed states
├── arm.sdf            # model-level SDF 1.12 derived from the URDF
├── arm.xml            # MuJoCo's model (MJCF) of the same links, joints, inertials, meshes and pieces
└── markers.json       # the motion-capture balls glued on the arm, each in its URDF link's frame (Tracker balls, below)
```

## Robot description
- `robot/arm.urdf` is the **source of truth** (hand-authored XML, ledger comment on top);
  `arm.srdf` pairs by colocation + robot name; `arm.sdf` and `arm.xml` (MuJoCo's) are derived from the same frames and
  CAD. Never build a Python generator for them - `tools/robot/derive.py --urdf-draft/--sdf-draft/--mjcf-draft` only
  prints scaffolding to copy numbers from, and `--check` (run by `tests/test_robot.py`) catches drift - of the joints
  in all three files, of the URDF's and `arm.xml`'s inertials (never the SDF's) and of `arm.xml`'s meshes and pieces
  (`cad/AGENTS.md` Recipe C step 7).
- `arm.xml` is the arm for MuJoCo (`software/ros`'s sim, the user's choice of simulator): `base_link` welded to the
  world, each link a body at its joint's frame, its inertial, its visual mesh (drawn, never colliding) and its
  collision pieces (MuJoCo collides convex shapes only), `tool0` a site; the jaws' slides keep their travel and
  `jaw_b` follows `jaw_a` by an equality (the URDF's mimic); the joined neighbours never collide (a contact exclude
  each, the SRDF's disabled pairs - MuJoCo skips a child and its parent by itself, but not under a body welded to
  the world). The revolute joints have no range: the arm's limits are its saved ones, which the software keeps, and
  the parts' own contacts are its hard stops. No actuators, options or table: the sim adds those
  (`software/ros/AGENTS.md`).
- `robot/frames.py` is the kinematic SSOT: `LINKS` (occurrence keys per rigid link; a designed-module
  key may carry a `:<body>` suffix — `cycloidal_drive#1:stator` / `:rotor` from
  `assemblies/cycloidal_drive.py BODIES`, expanded by `_occurrences.world_rows`) and `JOINTS` (axis
  point/direction in the SolidWorks capture frame — the points beyond a link the design changed moved with it,
  `lib/placements.py SHIFTS` via `P.shifted()` — limits from `lib/params.py`). Frames are REP-103 (`base_link` on
  the base's bottom face at the base_yaw axis, Z up, X forward). Joint frame: Z on the axis, X along the child link
  (`forearm_roll`: X = N, its child lies along the axis); child link frame = joint frame at capture, so **all joints
  are 0 at the capture pose**, mesh origins are identity and the URDF at zero reproduces `assemblies/arm.py` (emitted
  in the same `base_link` frame — `assemblies/AGENTS.md`). The capture pose is the design's: the SHIFTS applied, the
  base turned to meet `j1_coupler` flat to flat (`lib/datum.py BASE_TURN_DEG`, `base_link`'s frame with it: the pitch
  axes parallel to its Y at zero) and the forearm turned half a turn about its roll axis (`lib/placements.py TURNS`),
  so the directions beyond the roll
  (`WRIST_PITCH_AXIS` = the capture's −N, `WRIST_ROLL_AXIS`, `JAW_TRAVEL`) are turned with it and at zero the gripper
  is rolled `FOREARM_ROLL_TURN_DEG` from the SolidWorks capture. Moving an occurrence between links or changing an axis =
  edit `frames.py` (a moved occurrence also in `assemblies/arm.py GROUPS`, which mirrors `LINKS` - `test_assembly.py`;
  a mounted one's `Mount.link` in `lib/mounts.py`; a capture record in the `lib/placements.py SHIFTS` lists -
  `test_placements.py`), re-export the meshes, re-derive the affected `<origin>` / `<inertial>` values from the
  drafts (the checked-in XML stays canonical), re-check.
- `robot/links/<link>.py` are `@step` models of each rigid link (`robot/_links.build_link`, in the link
  frame; `robot/links/<link>.step` git-ignored). Meshes: `tools/robot/export_link_meshes.py` (mm STL per
  link via build123d's `export_stl`, `scale 0.001` in the XML); never hand-edit. They are the visuals only.
  Inertials come from OCP `BRepGProp` (printed parts at `PETG_DENSITY`, COTS at `MASS_G`).
- **Collision is each link's convex pieces**, `collision/<link>_<n>.stl` (the user's choice of CoACD's coarse pieces
  over one hull per link, finer pieces or decimated meshes): `tools/robot/export_collision_pieces.py` decomposes the
  link's committed mesh (`THRESHOLD`, a fixed `SEED`), and every link's `<collision>` elements in `arm.urdf` and
  `arm.sdf` are exactly its pieces, in order - copied from the tool's `--urdf` / `--sdf` -, and so are its collision
  meshes and geoms in `arm.xml` (copied from `derive.py --mjcf-draft`). MoveIt checks plans against
  them and MuJoCo collides them (it takes convex shapes only), so `tests/test_robot.py` holds every piece convex and
  every corner of the link's mesh inside its pieces: a link change that re-exports the mesh re-exports its pieces too
  (Recipe C step 8), never hand-edited.
- Validate (`--strict`) and snapshot after every edit; hand `.urdf` files to the viewer (`./cadtool viewer robot/arm.urdf`) —
  Commands below.
- What is still an estimate or unconfirmed here - the `[ESTIMATE]` limits (`BASE_YAW_LIMIT_DEG`, the shoulder's lower
  one), efforts / velocities and jaw travel (`lib/params.py`), the axis signs (`robot/frames.py`), the link-membership
  assumptions the URDF ledger lists, which CAN id drives which joint: `docs/open_issues.md`. The six revolute joints
  are `software/control/src/robotic_arm/config.py`'s `JOINTS`; the jaws (the MG996R) are not on the CAN bus.
- The software reads `arm.urdf` and `meshes/*.stl` as committed, at run time: `software/control`'s `kinematics.py`
  and the dashboard's Twin, which draws the arm from them (its `tests/test_twin.py` checks the URDF's joints
  against `config.JOINTS` and that every mesh it names is there). A change here shows in the Twin at its next start.
  ROS reads them too, through copies written at build: `software/ros`'s `arm_description` turns `arm.urdf` into the
  ROS description (package:// mesh and piece paths, the saved limits) and `arm.srdf` into ROS's (its "home" out, the
  arm's "homed" in), and installs both with the meshes, the collision pieces and `arm.xml` as committed
  (`software/ros/AGENTS.md`) - a change here reaches RViz, MoveIt and the MuJoCo sim at their next start; nothing
  there is edited. MoveIt checks every pair of links
  but the SRDF's disabled ones, so a pair added there is a pair MoveIt stops checking.
  The arm's angles are not the URDF's: each joint's `urdf_offset_deg` and `urdf_direction` in
  `software/control/src/robotic_arm/arm_settings.json` map them (measured on the arm), so a change to a joint's
  frame or zero here moves the Twin's drawing until that joint's offset is measured again.
- **The reductions the software must match** (`lib/params.py`): `BASE_YAW_RATIO` (base_yaw: the 120T, the
  motor's 20T and the belt), `CYCLOIDAL_RATIO` (shoulder_pitch: the drive's shell
  turns, the same way as its motor - the port's hub turned against it), `ELBOW_RATIO` (elbow_pitch: two stages, the
  motor's planetary gearbox - `EG17_G5.ratio`, its output turning the same way as the motor (the sun drives, the ring
  held, the carrier out) - then the 20T on its shaft to the 90T), `GT2_RATIO` (wrist_pitch: the 90T on the motor's 20T),
  `FOREARM_ROLL_RATIO` (forearm_roll), `WRIST_ROLL_RATIO` (wrist_roll). They are motor revolutions per output revolution, while
  `software/control/src/robotic_arm/config.py`'s `gear_ratio` is output revolutions per motor revolution — the
  software's value is the reciprocal (`1 / CYCLOIDAL_RATIO`, …), and its code reads it that way (`joint.py`: a joint
  degree is `1 / gear_ratio` motor degrees). `tests/test_robot.py` checks every joint's ratio, limits and home angle
  in that table against these.
- **Which way is +** (the software's `sign` reads against it): each joint's + is its motor turning clockwise seen from
  the motor's shaft end (`lib/params.py JOINT_DIRECTION`, the user's choice). Every drive turns its output the way its
  motor turns, so where the motor's shaft points along the joint's design axis - base_yaw's (up), forearm_roll's
  (toward the wrist), wrist_roll's (toward the tool) - the joint turns about -axis_w: `robot/frames.py`
  `Joint.direction` -1, the URDF's and SDF's axis `0 0 -1` (the joint frame stays on the design's axis, so no link
  frame, mesh or inertial moves), and their home angles are the design's (the magnet's and chip's angles in their
  modules) negated. `tests/test_robot.py` checks each motor's shaft against its joint's + axis.
- **The home angles the software must match** (`lib/params.py`, `config.py`'s `home_deg`): `BASE_YAW_HOME_DEG` - base_yaw's home sensor (a
  KY-003 under the 120T, its magnet in the 120T's face: `lib/base/params.py YawHomeParams` - modelled, not placed while
  the base is printed in two parts) reads the magnet over its
  chip there, in the middle of the switch's zone, which runs on past the travel's + end. Homing turns base_yaw toward
  + until the switch turns on (if it is on already, out toward - first): that edge is the home; the 120T's 6:1 puts a
  motor turn at 60° of the joint, so the motor's own encoder can take it from there to an exact angle.
  `SHOULDER_PITCH_HOME_DEG` - shoulder_pitch's (a KY-003 on a tray in j1_coupler's pocket under the drive's turning
  shell, its magnet glued on a pillar of the shell: `lib/yaw_coupler/params.py HomeTrayParams`), likewise: the zone runs
  on past the lower end, homing turns toward − until the switch turns on; the drive's 21:1 puts a motor turn at 17° of the
  joint. `ELBOW_PITCH_HOME_DEG` - elbow_pitch's (a KY-003 on a clip over the upper arm's slab end, under the elbow 90T's
  outer face, its magnet glued on that face: `lib/upper_arm/params.py ElbowHomeParams`), likewise: the zone runs on past
  the lower end (the forearm lifted back), homing turns toward − until the switch turns on; `ELBOW_RATIO`'s 22.5:1 puts a
  motor turn at 16° of the joint. `WRIST_PITCH_HOME_DEG` - wrist_pitch's (a KY-003 on a clip round the forearm's wrist
  boss end, under the wrist 90T's outer face, its magnet glued on that face: `lib/forearm/params.py WristHomeParams`),
  likewise: the zone runs on past the lower end, homing turns toward − until the switch turns on; `GT2_RATIO`'s 4.5:1
  puts a motor turn at 80° of the joint. `FOREARM_ROLL_HOME_DEG` - forearm_roll's (a KY-003 on a carrier behind the roll
  shaft, in the roll frame's bay under the back panel, its magnet pressed into the shaft's rear face:
  `lib/forearm/params.py RollHomeParams`), likewise but the other way: the zone runs on past the upper end, homing turns
  toward + until the switch turns on; `FOREARM_ROLL_RATIO`'s 4.5:1 puts a motor turn at 80° of the joint. `WRIST_ROLL_HOME_DEG` -
  wrist_roll's (a KY-003 upright on a fin glued beside the roll pulley's face, its magnet glued on the face's rim:
  `lib/wrist/params.py WristRollHomeParams`), likewise but the other way: the zone runs on past the upper end, homing
  turns toward + until the switch turns on; `WRIST_ROLL_RATIO`'s 2:1 puts a motor turn at 180° of the joint.

## Tracker balls (`markers.json`)
- The OptiTrack balls the user glued on the arm, one line each: `name`, the URDF `link` it is glued to, `diameter_mm`,
  `point_mm` (where on the link's surface) and `normal` (which way that surface faces), both in that link's frame at
  the capture pose, millimetres; `placed` says how the spot was found (a face the user picked in the CAD Viewer and
  its middle, or a place read from photos, checked by eye in the viewer), `occurrence` / `face` the part and the
  viewer's face ref. The ball's centre is `point_mm` + (`glue_mm` + half the diameter) x `normal`; `glue_mm` is a
  guess (`glue_measured` false). The spots and the glue are estimates to confirm with Motive (`docs/open_issues.md`).
- Who reads it: the dashboard's Twin draws the balls on their links (`software/control` `kinematics.load_markers`;
  `tests/test_twin.py` checks every ball is on a link of `arm.urdf`), and the course project (EC518-Final-Project)
  reads it through its robotic-arm submodule. It is the arm's data, keyed by link and ball name: which Motive body is
  on which link is the course project's (its own config), not this file's.
- A change to a link's frame (a joint's origin or axis, a re-derived frame in `frames.py`) moves every ball on that
  link and its children: re-derive their `point_mm` / `normal` from the parts they sit on, in the same commit.
  Re-deriving a ball means finding the point on its face and turning it into the link's frame - URDF origins at
  zero, `assemblies/arm.step` being `base_link`'s frame at the capture pose.

## Joints and links
`base_link → base_yaw → shoulder_link → shoulder_pitch → upper_arm_link → elbow_pitch → elbow_link →
forearm_roll → forearm_link → wrist_pitch → wrist_pitch_link → wrist_roll → wrist_roll_link → jaw_a / jaw_b
(prismatic, jaw_b mimics jaw_a) + tool0` (frame-only) — six revolute joints with an elbow and a wrist offset: the
last three are NOT concurrent (`forearm_roll`'s axis runs along the forearm through `WRIST_CENTRE` on the `wrist_pitch`
axis, `docs/forearm_roll.md`; `wrist_roll`'s runs `WRIST_ROLL_OFFSET` across it, `docs/wrist_roll.md`) - an inverse
kinematics must be numeric. The drives ARE joints: each one's stator stays in the parent link, its rotor moves with the child (`BODIES` in
`assemblies/cycloidal_drive.py` / `forearm_roll_drive.py` / `wrist_roll_drive.py`; the URDF ledger, `docs/cycloidal_drive.md` §10). The belt
joints' motors are mounted occurrences (`lib/mounts.py`, `assemblies/AGENTS.md`); the drives' motors are module rows.

| joint | type | parent → child | actuator | notes |
|---|---|---|---|---|
| `base_yaw` | revolute, world up | `base_link → shoulder_link` | GT2 120T belt (`BASE_YAW_RATIO`), NEMA 17 x 48 + MKS SERVO42D (`nema17_48mm#1` + `mks_servo42d#1` under the plate of the base's bolt-on motor mount - on a pad under it, held by `yaw_motor_screws#1` -, `BASE_MOTOR_TABLE_CLEAR` above the base's bottom face) | the holder `j1_coupler` turns on the base, standing on the thrust bearing in its groove, held down by the pulley bolted to its stub's end under the lower bearing |
| `shoulder_pitch` | revolute, `N` | `shoulder_link → upper_arm_link` | the cycloidal drive (`CYCLOIDAL_RATIO`), its own NEMA 17 | stator (the held carrier + motor) in the holder's fork, rotor (the turning shell) with `j1_link` |
| `elbow_pitch` | revolute, `N` | `upper_arm_link → elbow_link` | 5:1 planetary + GT2 90T belt (`ELBOW_RATIO`), NEMA 17 x 40 + MKS SERVO42D (`nema17_40mm#2` + `mks_servo42d#2` on `eg17_g5_gearbox#1`, the gearbox on the web across `j1_link`'s motor hole, on the arm's +N side, `ELBOW_MOTOR_CENTRES` from the elbow) | the pulley carries the roll drive's frame through the elbow flange under it (`elbow_flange`, where `j3_coupler#1` was: retired) |
| `forearm_roll` | revolute, along the forearm, across the `wrist_pitch` axis `WEB_DROP` from the wrist centre, `ELBOW_ROLL_OFFSET` across the elbow axis (an elbow offset: the axes do not cross) | `elbow_link → forearm_link` | GT2 90T ring integral to the roll pulley (the output), NEMA 17 x 40 + MKS SERVO42D on the elbow axis, in the roll frame's pocket on its plate (`assemblies/forearm_roll_drive.py`) | `j2_link`'s wall bolts onto the pulley's ring, its faces `FOREARM_WALL_X` along the roll axis from the elbow axis' station; no printed hard stop: ±`FOREARM_ROLL_LIMIT_DEG` is the software's; specs `docs/forearm_roll.md` §0 |
| `wrist_pitch` | revolute, `WRIST_PITCH_AXIS` (the capture's −N) | `forearm_link → wrist_pitch_link` | GT2 90T belt, NEMA 17 x 40 + MKS SERVO42D (`nema17_40mm#3` + `mks_servo42d#3` on `j2_link`'s web slots) | the pulley carries `wrist_link` through the wrist flange on its plate (`wrist_flange`, where `j3_coupler#2` was: retired) |
| `wrist_roll` | revolute, `WRIST_ROLL_AXIS` (the capture's `F`, turned), `WRIST_ROLL_OFFSET` across the `wrist_pitch` axis (a wrist offset) | `wrist_pitch_link → wrist_roll_link` | GT2 belt (`WRIST_ROLL_RATIO`), the NEMA17 pancake + MKS SERVO42D ON the `wrist_pitch` axis, in `wrist_link`'s pocket, the board in the frame's rear window (`assemblies/wrist_roll_drive.py`) | the gripper's connector bolts to the roll pulley's face; no printed hard stop: ±`WRIST_ROLL_LIMIT_DEG` is the software's; specs `docs/wrist_roll.md` §0 |
| `jaw_a`, `jaw_b` (mimic, −1) | prismatic | `wrist_roll_link → jaw_*_link` | the MG996R's pinion on both racks (`assemblies/gripper.py`) | ±`JAW_TRAVEL_MM` from the racks centred; `open` / `closed` SRDF states |
| `tool0_joint` | fixed | `wrist_roll_link → tool0` | — | fingertip midpoint, Z = approach |

| link | occurrences (`robot/frames.py LINKS`) |
|---|---|
| `base_link` | `base` + `base_tower#1` (its tower over the plate, printed apart) + its M4 bolts + nuts (`base_tower_bolts#1`, `base_tower_nuts#1`) + `bearing_6806#1`, `#2` (the base_yaw pair in the tower's bore) + `washer_as6590#1`, `bearing_axk6590#1` (the thrust bearing's lower washer and cage in its groove) + `base_motor_mount#1` (the base's other half, bolted to its end) + its M4 screws + nuts (`base_motor_mount_screws#1`, `base_motor_mount_nuts#1`) + `nema17_48mm#1`, `mks_servo42d#1` (the base_yaw 48 mm motor + board under the mount's plate) + `yaw_motor_screws#1` (its 4x M3, down through the plate from flush counterbores) + `gt2_pulley_20t#3`, `yaw_belt#1` (its 20T and the belt to the 120T) + `gt2_idler_20t#2`, `yaw_idler_spacer#1`, `yaw_idler_screw#1`, `yaw_idler_nut#1` (the belt's tensioner on the mount's plate); the base_yaw home sensor is modelled, not placed (`YawHomeParams`) |
| `shoulder_link` | `j1_coupler` + `j1_coupler_plate#1` (the plate under its cut: the stub, the recess over the thrust bearing) + its M4 screws + nuts (`coupler_plate_screws#1`, `coupler_plate_nuts#1`) + `j1_motor_leg#1` (its motor-side leg, a ring round the drive's motor sleeve, bolted to its disc and to the sleeve) + `washer_as6590#2` (the thrust bearing's upper washer, under its plate's seat) + `gt2_pulley_120t#1` (the base_yaw 120T on the plate's stub's end, inside the base) + its M4 screws + nuts (`yaw_pulley_screws#1`, `yaw_pulley_nuts#1`) + the fork's M4 screws + nuts that hold the drive's hub and sleeve in it (`fork_hub_screws#1`, `fork_hub_nuts#1`, `fork_foot_screws#1`, `fork_foot_nuts#1`, `fork_sleeve_screws#1`, `fork_sleeve_nuts#1`) + the drive's **stator** (`cycloidal_drive#1:stator`: the held carrier - motor plate, output hub + its pins + the 625 - NEMA 17 + its MKS board, the gear train) |
| `upper_arm_link` | the drive's **rotor** (`cycloidal_drive#1:rotor`: the shell ring, ring pins, housing bolts/nuts, both 6814s) + `j1_link` (the arm rising off the shell, printed with the shell's body) + `bearing_6806#3`, `#4` (the elbow pair in its bore) + `eg17_g5_gearbox#1`, `elbow_gearbox_screws#1`, `nema17_40mm#2`, `mks_servo42d#2`, `elbow_motor_screws#1`, `gt2_pulley_20t_8mm#1`, `elbow_belt#1` (the elbow_pitch motor's 5:1 gearbox on the web across `j1_link`'s motor hole by its 4x M4 up through the web, the motor + board on the gearbox by its 4x M3, the Ø8-bore 20T on the gearbox's shaft, the belt to the elbow 90T) + `gt2_idler_20t#1`, `elbow_idler_spacer#1`, `elbow_idler_screw#1`, `elbow_idler_nut#1` (the belt's tensioner under the slab) |
| `elbow_link` | `gt2_pulley_90t#3` (re-seated, `lib/mounts.py`) + its M4 screws + nuts (`elbow_pulley_screws#1`, `elbow_pulley_nuts#1`) + the roll drive's **stator** (`forearm_roll_drive#1:stator`: the roll frame — one body round the motor — and the elbow flange under it (`elbow_flange`, where `j3_coupler#1` was: retired), its back panel + magnets (`forearm_roll_back_panel`, `roll_back_magnets`), 2× 6806, its NEMA 17 x 40 + MKS board on the elbow axis and its 4x M3 (`roll_motor_screws`), the 20T, the roll belt and its tensioner) |
| `forearm_link` | the roll drive's **rotor** (`forearm_roll_drive#1:rotor`: the pulley - its 90T ring the output, its flat front face on the wall - and the shaft, clamped with the forearm's wall by the 4x M4 + nuts through all three, `roll_clamp_screws`, `roll_clamp_nuts`) + `j2_link` + `j2_wall_bracket#1` (its wall, the gussets and the tongue lapped onto the web, printed apart) + its M3 screws + nuts (`wall_bracket_screws#1`, `wall_bracket_nuts#1`) + `bearing_6806#5`, `#6` (the wrist pair in its boss) + `nema17_40mm#3`, `mks_servo42d#3`, `gt2_pulley_20t#4`, `wrist_motor_screws#1`, `wrist_belt#1` (the wrist_pitch motor + board on the web, its 20T, the motor's 4x M3 up through the web, the belt) + `gt2_idler_20t#3`, `wrist_idler_spacer#1`, `wrist_idler_screw#1`, `wrist_idler_nut#1` (the belt's tensioner under the web) |
| `wrist_pitch_link` | `wrist_link` (the wrist roll drive's frame) + `wrist_flange#1` (the wrist_pitch output flange on its plate, its own part; `j3_coupler#2` retired) + `gt2_pulley_90t_wrist#1` (the wrist's own 90T, re-seated) + its M4 screws + nuts (`wrist_pulley_screws#1`, `wrist_pulley_nuts#1`) + the wrist roll drive's **stator** (`wrist_roll_drive#1:stator`: the pancake + its MKS board on the pitch axis, its 4x M3 into the plate (`wrist_roll_motor_screws`), its 20T, the belt, 2× 6806, the frame's back panel + magnets (`wrist_back_panel`, `wrist_back_magnets`), the home sensor - its fin, the KY-003, its M2s + nuts) |
| `wrist_roll_link` | the wrist roll drive's **rotor** (`wrist_roll_drive#1:rotor`: the pulley - its 40T band, the face the connector sits on, the home magnet on its rim -, the shaft, and the 4x M4 + nuts that hold them and the connector together, `wrist_roll_clamp_screws`, `wrist_roll_clamp_nuts`) + the gripper's **base** body (`gripper#1:base`: the connector, the cage, the MG996R, the base, the pinion, and what holds them - the tab screws + nuts, the cage's screws + nuts onto the connector, the horn screw: `gripper_{tab,cage}_{screws,nuts}`, `gripper_horn_screw`) |
| `jaw_a_link` / `jaw_b_link` | `gripper#1:jaw_a` / `:jaw_b`: a rack and its jaw, and the rack's screws + nuts that clamp them (`gripper_rack_screws`, `gripper_rack_nuts`; `assemblies/gripper.py BODIES`, by role) |

## Commands
```bash
./cadtool python tools/robot/derive.py                 # joint origins + link inertials (m, kg, rad)
./cadtool python tools/robot/derive.py --check robot/arm.urdf robot/arm.sdf robot/arm.xml   # files vs CAD (tests run this)
./cadtool python tools/robot/export_link_meshes.py --links <link> ...   # the meshes of the links a change touched (Recipe C step 8)
./cadtool python tools/robot/export_collision_pieces.py --links <link> ...   # then their collision pieces (a minute or so a link)
./cadtool python tools/robot/export_collision_pieces.py --urdf --links <link> ...   # the <collision> elements to copy (--sdf alike)
./cadtool validate robot/arm.urdf --strict             # also .srdf (arm.sdf: cad has no SDF reader, --check above is its check)
./cadtool snapshot robot/arm.urdf snapshots/arm_urdf.png --pose '{"shoulder_pitch": 45}'   # posed stills
./cadtool viewer robot/arm.urdf                        # meshes + joint sliders (base_yaw, shoulder_pitch, elbow_pitch, forearm_roll, wrist_pitch, wrist_roll, jaw_a)
```

The `shoulder_pitch` slider turns the drive's rotor (the turning shell) with `j1_link` while its stator (the held
carrier + motor) stays with `j1_coupler`; the `forearm_roll` slider turns the forearm, wrist and gripper about the
forearm while the roll frame stays with the elbow pulley; the `wrist_roll` slider turns the gripper about the axis
beside the pancake. The drives on their own:
`./cadtool viewer assemblies/cycloidal_drive.step` (see `docs/cycloidal_drive.md`, "Viewing the drive"),
`assemblies/forearm_roll_drive.step` (`docs/forearm_roll.md`) and `assemblies/wrist_roll_drive.step`
(`docs/wrist_roll.md`; its frame is `wrist_link`).

## A posable preview
A design preview of something that moves with the arm (`cad/AGENTS.md` Design choices) is a scratch copy of
`arm.urdf` + `arm.srdf` (nothing in the repo) with the proposed parts added:
- Open the copy's **`.srdf`** (`./cadtool viewer`): it gives the joint sliders and the SRDF's named states
  (`home`, `open`, `closed`); a bare `.urdf` lists no states.
- The SRDF pairs with its URDF by the robot's name in the same folder: **one URDF named `arm` per folder** - a second
  one there fails as `ambiguous_paired_urdf`.
- Each added group goes on **a link of its own, on a fixed joint** to the link it rides on: the user can then hide the
  arm's links in the viewer and still see the additions. A `<material>`'s `<color rgba>` is drawn, its alpha ignored -
  nothing is see-through.
- To show a cut in the arm's own parts (a pocket, a bracket's seat), re-export the touched links' meshes from
  `robot._links.build_link(link)` with the children cut by their labels - never rebuild the arm STEP's compound tree
  around the cut parts: a module's leaves are module-local (`cad.step.read` gives each node in its parent's
  frame, so a leaf needs its parents' locations composed), and that rebuild displaced the drive modules and the gripper.
