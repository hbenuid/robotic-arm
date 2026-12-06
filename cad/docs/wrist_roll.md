# The wrist roll drive — the pancake on the wrist-pitch axis

**Purpose:** spec and attachment of the belt-driven wrist roll (`wrist_roll`, between `wrist_pitch` and the gripper),
the forearm roll drive's pattern (`forearm_roll.md`) one joint further out. Code: `lib/wrist/` (`params.py
WristRollParams` + `ConnectorParams`, `layout.py stack_positions`, `roll.py`, `connector.py`, `link.py` - the frame on
`wrist_link`'s plate), `assemblies/wrist_roll_drive.py`, `parts/wrist/wrist_roll_*.py`, `parts/wrist/gripper_j3_connector.py`;
tests `tests/wrist/`. Numbers below name the constants; the values live in `lib/wrist/params.py`.

## 0. Specifications at a glance
| item | value | where |
|---|---|---|
| joint | `wrist_roll`, revolute, `wrist_pitch_link → wrist_roll_link`; axis R′ parallel to the SolidWorks roll axis, `WRIST_ROLL_OFFSET` (the belt's centre distance) across the `wrist_pitch` axis in the wrist's swing plane and `WRIST_ROLL_AXIS_H` over the plate's coupler face - **a wrist offset: the last three axes are not concurrent** | `robot/frames.py WRIST_ROLL_ORIGIN`, `lib/placements.py SHIFTS` |
| range | ±`WRIST_ROLL_LIMIT_DEG`, in software only: no printed hard stop, the shaft turns free all the way round, as the forearm roll's | `lib/params.py`, `tests/test_sweeps.py` |
| drive | the NEMA 17 pancake **on the `wrist_pitch` axis** (centred on it along R′) with its **MKS SERVO42D** on its rear face (a CAN id of its own), its 20T on the shaft, the 40T band **integral to the pulley - the output**, **2 : 1** (`WRIST_ROLL_RATIO`), the stock 2GT × 6 mm belt `WRIST_ROLL_BELT_LENGTH` at its centre distance with the pancake at its slots' middle - **no idler yet** (`open_issues.md`) | `WristRollParams`, `lib/belts.py` |
| bearings | 2× 6806-2RS back to back on a 2 mm lip in the frame's tower, bearing 2 right under the band (the forearm roll's and the belt joints' bearing, `lib/bearings.py`) | `WristRollParams bearing_*` |
| pulley (rotor, PETG - the output) | its hub a journal through bearing 2 to the lip's middle, the Ø33 shoulder on bearing 2's inner ring, the 40T band (two flanges) on a core inside its root, the face `gripper_j3_connector` sits flat on (`face_t`: the home magnet's seat on its rim); the rotor's 4× M4 through it all | `wrist_roll_pulley` |
| shaft (rotor, PETG) | its hub through bearing 1 to the pulley's, the Ø33 shoulder on bearing 1's inner ring running on to its rear face (a `collar_od` flange only where there is room: `roll.py shaft_collar`), the rotor's 4 M4 heads flush in counterbores in that face; the cable bore through both pieces and the connector | `wrist_roll_shaft` |
| rotor M4s | 4× M4 × `clamp_screw_len` on `clamp_circle_dia` inside the band's core, from behind - the heads in the shaft's rear end, the back panel off - through both hubs and the pulley into nuts pressed into the connector's gripper face (`wrist_roll_clamp_screws`, `wrist_roll_clamp_nuts`): the shaft, both inner rings, the pulley and the connector one block, the gripper bolted on with them (the forearm roll's through M4s). An M4's head and nut are wider than the wall between the cable bore and the band's core: their counterbores and pockets open into the bore | `WristRollParams clamp_*`, `ConnectorParams nut_*` |
| frame (stator, PETG) | `wrist_link` itself, laid out as the forearm roll's frame (`forearm_roll.md`): its plate - its wall on the forearm's side, nothing of it past the frame (on the pitch axis it carries the **wrist_pitch output flange**, its own part - next row -: on the plate's coupler face, FACE_GAP (2) off `j2_link`'s boss (`PITCH_INSET`: the wrist that much nearer the forearm than the capture, the boss trimmed flush with its bearing, `BOSS_TRIM`), only a small octagonal **key** inside the bolt circle (`key_af`, `key_h`) and, under the face, the **foot** that carries the flange's front flat on down into the front facet's foot - an octagon with its corners on the post's Ø40, no arc: `wrist_link` keeps nothing round about the pitch axis but the M4 holes; the wrist 90T's 4 M4 into nuts in the plate, `nut_seat_z` 1 under its face, in hex channels open into the pancake's pocket) and on the plate's underside - the side away from the forearm - one body: seen along the pitch axis an **octagon** about it (`end_r`: just past the pancake's pocket and the wrist 90T) hulled to the **tower** round R′ (`roll.py side_profile`; seen along R′ the tower the octagon about it, `tower_section`), from the plate to the **closed far face** - the coupler face mirrored about R′ (`layout.py far_face_x`), its wall the plate's thickness (`side_t`): the frame symmetric about the centre plane R′ and the motor's axis share, the tower's octagon cut by both faces alike -, its rear one slanted plane from the tower's far rear corner down to `rear_low` (`rear_line`, past the back panel's edge), the front face's long edges **faceted** (`front_facet`) - the outline chamfered on both side faces (`docs/design_language.md`); the pancake's **pocket** centred on the pitch axis (its floor the plate) open down through the **bottom** - the frame's end beyond the motor, away from R′: the pancake slides in from there, its plug out there (`motor_spin_deg`: the pancake and its MKS board turned together, the board's motor plug beside the pancake's) -, no wall behind it: the board's **window** - its housing square + the tension travel + `board_clear` - open at the rear and the bottom, a **notch** in each wall's rear edge for the board's side plug facing it (`board_plug_notches`: `plug_clear` round the header's outline, out through the rear, `plug_skin` of the wall left outside - the cable bent straight back at the plug, so its straight room, `side_plug_room`, is short of `MKS_PLUG_ROOM`; on the plate's side the wrist flange's foot is kept off it too); its front wall the **motor plate** the pancake bolts to (`pad_t`; slotted along Y: the belt's tension, the shaft's slit on down out through the bottom); the tower: the 6806 seats, the lip, bearing 2's seat open through the front face, the shaft's **bay** behind bearing 1 bored on through the rear (the shaft goes in from behind), the stop's **post** in it, closed by the back panel | `lib/wrist/roll.py build_frame`, `lib/wrist/link.py` |
| wrist flange (stator, PETG) | the wrist_pitch output flange (`FlangeParams`, the elbow's design, `j3_coupler#2` retired), **its own part** so its round faces print as circles (printed on the stub's end; on `wrist_link`, printed with its bearing seats upright, they lay on their side): the Ø40 post - 1.3 long, cut flat on the frame's front face and rear, its foot toward the bearing chamfered -, the Ø33 shoulder, the Ø30 stub (9 long, as the elbow's) into `j2_link`'s 6806 pair; the pin bore, blind from the stub's end; the 90T's 4 M4 clearance through it; the octagonal recess in its foot over the frame's key (`key_fit` a side). The wrist 90T - its own print, `gt2_pulley_90t_wrist`, its counterbores `GT2_PULLEY_90T_WRIST_HEAD_SEAT` deep (the heads proud of its face: the nuts in the plate sit nearer it than the elbow's), turned `pulley_bolt_deg`, as the elbow's - bolts through it into the plate's nuts with 4 M4 × `pulley_screw_len` (the elbow's screw, uncut; the tips 2 pitches past the nuts, 0.65 over the pancake): the 90T, the flange and `wrist_link` one clamp; placed on `wrist_link#1` as it stands (`lib/mounts.py FLANGE_MOUNTS`) | `wrist_flange` |
| back panel (stator, PETG) | **removable**, the forearm roll frame's one joint further out: a plate standing `proud` out of the frame's slanted rear over a step (`t` deep) over the tower, from its far side to `gap` short of the board's window, `side_clear` off the plate's free face: a plate `t` thick lifted off the step's floor, the room behind it closed by a skirt (`skirt_w`), its outline the frame's, its outer outline chamfered at 45° as tall as it stands so the frame's outline chamfer runs on out in one face (`docs/design_language.md`); one outer plane (it prints flat, outer face down); held by 4 magnet pairs (`wrist_back_magnets`, small discs - `magnet_dia` -, `magnet_points`, mirrored about R′ as the frame is: one in a pocket in the step's floor, one in a post under the plate) and set by the plate's free face - no locating rim; it keeps the wrist-pitch motor's MKS board 1 mm off at the wrist's upper limit (`lib/params.py WRIST_PITCH_LIMITS_DEG`, `tests/test_sweeps.py`); a **keyhole** lets the cables out of the rotor's bore (`roll.py cable_keyhole`, `notch_w` wide - the bore, and the three middle slots with their ribs -, its round end on R′, out through its edge toward the motor, a groove under its outer end across the step's floor into the window): the gripper servo's cable comes straight back out of the bore and lies in it from the edge; it is cut clear of any MKS board plug room that reaches under it (`roll.py _notches`: none, with the board turned as it is); a **grill** through it (`roll.py back_grill`, `docs/design_language.md`): straight slots along y (`grill_w` at `grill_pitch`, one on R′) over the bay, clipped to an octagon about R′ with its corners `grill_inset` inside the bay's bore and its edge toward the motor `grill_edge` from R′, `grill_clear` short of the keyhole, cut along R′ as the keyhole is; the turning shaft shows through it | `wrist_back_panel`, `WristBackPanelParams` |
| home sensor | a KY-003 hall module upright on a printed **fin** beside the pulley's face, on the far face's side (+X): its chip faces the face's rim, where an N52 disc (`magnet_dia` x `magnet_t`, the elbow's) is glued, its south pole out, - over the chip at `WRIST_ROLL_HOME_DEG`. The fin's back is on the tower octagon's far flat (`frame_r`, `layout.py home_fin_back`), 3 mm past the far face: the chip's place is set by the pulley face's rim, and the far face mirrors the coupler face; its top cut `cage_clear` under the gripper's cage, which passes over it as the wrist rolls (`layout.py home_fin_top`); its foot (a shoe over the front facet) sits on the facet - its plane carried on past the far face - and the front face, its inner end just outside bearing 2's seat (`shoe_x0`), `gap` off each: glued on, nothing on the arm changes. The board on 2× M2 from its component side into nuts in hex pockets in the fin's back. The bay behind the shaft (the forearm roll's place) is too small for the board; the belt takes the motor's side, the forearm sweeps the plate's | `WristRollHomeParams`, `lib/wrist/home.py`, `wrist_roll_home_fin`, `wrist_roll_home_magnet`, `tests/wrist/test_roll_home.py` |
| gripper interface | `gripper_j3_connector` (converted): one plate, `plate_t` thick, flat on the pulley's face - the cage's 4 M3 heads flush in counterbores in its pulley side (the servo sits over those screws, so the cage goes on at the bench), the rotor's M4 nuts in pockets in its gripper face under the cage, the cable bore; the gripper module on its gripper face (`z_gripper`), turned with its plate (`lib/wrist/layout.py gripper_frame_in_module`: `connector_turn_deg`) | `ConnectorParams` |
| clearances held by tests | the bearings' presses on the journals (0.9–1.0 × the nominal press: the shaft's `journal_add`, the pulley's `pulley_journal_dia`), every other pair in the module and against `wrist_link` < 1 mm³, the rotor `run_gap` off the frame, the pancake's and its board's way in from the bottom (`motor_drop` back, the slit, the window) and their slots' travel (the board `board_clear` off the window), the board's screws through the pancake's own (`KIT_OVERLAP`), its plugs' room at every pose (`MKS_PLUG_ROOM`; the side plugs' bent room, `side_plug_room`, in the walls' notches), the rotor's walls round the clamp and the bore, the gripper 1 mm off the wrist and the forearm while it rolls, the wrist-pitch limits | `tests/wrist/test_roll_drive.py`, `tests/test_sweeps.py` |
| link masses (URDF) | `wrist_pitch_link` carries `wrist_link` (the frame) and the stator (the pancake + its board, its 20T, the belt, both bearings), `wrist_roll_link` the rotor + the gripper | `robot/arm.urdf` |
| purchased per drive | what to order, with quantities: `./cadtool python tools/bom.py --module wrist_roll_drive` (its BUY list; every fastener of the drive is a part, so it has no `tools/bom.py EXTRAS` row) | `tools/bom.py` |
| printed per drive | the pulley, the shaft, the back panel; the frame is `wrist_link`, its flange `wrist_flange` (both the arm's) | `print/` |

## 1. Why, and where
The SolidWorks wrist hung the pancake and `gripper_clamp_bracket` on the roll axis past `wrist_link`'s tower, the gripper
beyond them, all cantilevered off the pitch axis. The elbow already showed the other way: the forearm roll's motor sits ON
the elbow axis, belted to a roll axis beside it. Done the same at the wrist, the pancake centres on the pitch axis, on
the plate's free face (the forearm's boss and the plate's flange fill the other side), and belts to R′ beside it; the gripper
rolls on R′, `WRIST_ROLL_OFFSET` across the pitch axis and `WRIST_ROLL_AXIS_H` off the plate. The gripper comes nearer the
pitch axis and the wrist side's centre of mass with it, so the wrist-pitch motor carries less (the commit that made it
quotes the numbers); in exchange the wrist is not spherical - the wrist roll axis misses the pitch axis and the
forearm roll's - and an inverse kinematics in `software/control` must be numeric (`open_issues.md`).

**Which side.** R′ sits on `wrist_link`'s −Y (`WristRollParams.side`): the outer side, away from the upper arm when the
elbow folds (the forearm turned), so the wrist pitch's long range bends the gripper down. The frame is the other side's
mirror image; the rotor and every bought part are placed, not mirrored. Bending up, the frame's tower soon meets the
wrist-pitch motor on the forearm; bent far down, the gripper reaches back toward the elbow - the forearm roll's frame
there, and the upper arm once the elbow folds - so `WRIST_PITCH_LIMITS_DEG` keeps the gripper off those at the elbow's
zero, and folded further its clearance is the planner's (`ELBOW_GRIPPER_FREE_DEG`, `tests/test_sweeps.py`,
`open_issues.md`). The first build had R′ on +Y, the inner side: its long range bent the gripper up.

## 2. Layout (module frame)
Module frame (`lib/wrist/layout.py module_frame_in_host`, `lib/mounts.py MODULE_MOUNTS` on `wrist_link#1`, turned with
it): origin on R′ at the pitch axis' station; **+Z along R′ toward the gripper** (wrist_link's +X); **+X away from the
plate** (the open face, wrist_link's −Z); **+Y = wrist_link's +Y** (R′ `side` of the pancake: −Y); the pitch axis runs
along X at `y_motor`.
Every station: `stack_positions()`.

| station | what | fixed by |
|---|---|---|
| `z_board_back` … `z_motor_rear` | the MKS board on the pancake's rear face, turned with it (its motor plug beside the pancake's at the open bottom end, its side plugs toward the walls' notches), in `board_window()` - from the frame's rear `z_rear` (the tower's) to `board_clear` in front of that face | `board_stack`, `board_clear` |
| `z_motor_rear` … `z_motor_face` | the pancake, centred on the pitch axis' station, its plug spun to +Y (the open bottom end) | the pitch axis |
| `z_motor_face` … `z_front` | the motor plate: the 4 bolt slots and the pilot slot (±`pad_slot_len`/2 along Y), the shaft's slit | `pad_t` |
| `z_pad_seat` … `z_front` | a counterbore round each bolt slot in the plate's front face (a slot: the head travels with the motor), the pancake's screw heads (`wrist_roll_motor_screws`) on its floor and flush with the face - the plate thickened forward to take them, so nothing stands proud of the face the frame prints on (the motor moved back instead would block the wrist 90T's two front nuts' way in from the pocket) | `pad_t`, `pad_cbore_depth`, `pad_cbore_dia` |
| `z_20t` … | the 20T, its hub `pulley_seat` over the pilot, its band at `z_ring_mid` | `t20` |
| `z_ring` … `z_ring_end` | the 40T band between its flanges, level with the 20T's | the 20T |
| `z_ring_end` … `z_face` | the pulley's face | `face_t` |
| `z_connector` … `z_gripper` | the connector, flat on the face: the M4 nuts' seat `z_clamp_nut` (`nut_floor` over the face), their tips `z_clamp_tip` just under its gripper face | `plate_t` |
| `z_boss` | bearing 2's front face, `run_gap` under the band's flange - just under `z_front`, its seat open through the face | the band |
| `z_bearing_2`, `z_lip`, `z_bearing_1` | the seats and the lip; the hubs meet at `z_meet` | the bearings |
| `z_shaft_end` … `z_bearing_1` | the shaft's shoulder; the M4 heads' counterbores, their floor `z_clamp_head` | the M4s' tips less `clamp_screw_len` |
| `z_bay` … `z_bearing_1` | the bay, bored on through the rear under the back panel - its floor `bay_depth` behind bearing 1, held where the former M3 clamp's longer shaft put it (the frame unchanged) | bearing 1 through it (`bay_r`) |
| `z_rear`, `rear_low` | the frame's rear: at the tower's far side, then slanting down to `rear_low` past the back panel's edge (`rear_line`) | the frame clear to wrist pitch +38°; the back panel standing proud sets the upper limit below that (`lib/params.py WRIST_PITCH_LIMITS_DEG`, `tests/test_sweeps.py`) |
| `x_coupler`, `x_free` | the plate's coupler face, its free face (the pocket's floor) | `axis_h` |

## 3. Fits and printing
PETG, the forearm roll's rules: the seats the bearing OD + `seat_add`, the shaft's journal `journal_add` - the 0.20 press -,
the pulley's `pulley_journal_dia` - the 0.16 press (print the fit gauges first, `tools/export_gauges.py`). `wrist_link` prints front face down, as the forearm roll's frame: the
face is flat - nothing stands proud of it (the pancake's screw heads in counterbores, bearing 2's seat open through it,
no bearing boss) -, the seats print as vertical bores and the facets rise at 45°, and nothing round about the pitch axis
is left on it (the flange its own part). The printability check passes front face down (`parts/AGENTS.md`). The wrist flange prints on the stub's end
(the stub, the shoulder and the post vertical circles; the shoulder and the post step out over the stub as short
overhangs, the key's recess open up). The back panel prints outer face down (one
plane), its skirt, magnet posts and pockets up, the room behind the plate open to the top, the grill's slots plain walls up from the bed; the pulley face down; the shaft rear face down (its head counterbores open to the bed); the connector pulley side down (its counterbores on the bed, the nut pockets open up).

## 4. Assembly sequence
1. The wrist 90T's four M4 nuts (`wrist_pulley_nuts`) into the plate's hex channels from the pancake's pocket, pressed
   down onto their seats, before the pancake goes in. Later, through `j2_link`'s 6806 pair: the wrist flange's stub into
   the upper bearing, `wrist_link` onto the flange (its key in the flange's recess), the 90T from below, and its 4 M4 × 33
   (M4 × 35 cut 2 mm) up through the 90T and the flange into the nuts.
2. Bearing 2 onto the pulley's hub, bearing 1 onto the shaft's. The pulley + bearing 2 into the tower from the front, the
   shaft + bearing 1 into the tower from behind (the back panel off), through the bay's bore in the frame's rear and
   along R′ into its seat. The rotor is held together once the gripper is on (step 5).
3. On the bench, the gripper - the servo, the base and the jaws in its cage: the servo's plug through the connector's
   bore, the 4 M4 nuts (`wrist_roll_clamp_nuts`) pressed into the pockets in the connector's gripper face, then the cage
   onto that face, its 4× M3 × `cage_len` (`gripper_cage_screws`) from the connector's pulley side - heads flush in their
   counterbores - into the nuts in the cage's back plate (the servo sits right over those screws: they go in from the
   connector's side only). The cage's back plate covers the nuts.
4. The MKS board onto the pancake's rear face - its screws in place of the motor's own rear four (their length on a
   pancake: `open_issues.md`) - and its motor cable into the pancake's connector; the pancake into its pocket from the
   bottom (the frame's end beyond the motor) toward R′, `motor_drop` back - its pilot behind the motor plate, its shaft
   up the slit, its plug and the board's motor plug trailing out at the bottom, the board through the window behind -
   then forward into the pilot
   slot; 4× M3 × `pad_screw_len` (`wrist_roll_motor_screws`) into the counterbores in the motor plate's front face. The 20T on its shaft, its hub on a `pulley_seat` shim on the pilot; the
   belt round it and the 40T; slide the pancake along its slots until the belt is tight, tighten. The board's two side
   plugs in, each cable bent straight back at its plug and out through its wall's notch.
5. The gripper onto the pulley's face, its servo's cable down the rotor's bore and out of the bay; 4× M4 ×
   `clamp_screw_len` (`wrist_roll_clamp_screws`) from behind through the bay - a hex key along R′ - through both hubs and
   the pulley into the connector's nuts, the heads flush in the shaft's rear end: the rotor and the gripper turn, whole.
   The cable straight out of the bore through the back panel's keyhole and along its groove into the board's window, with the pancake's cables. The back panel: its 4 magnets glued
   into the pockets in its posts and 4 into the step's floor (`wrist_back_magnets`; mark the poles first, so each
   pair attracts), each pressed to its pocket's bottom; then the panel onto the step over the cable, against the
   plate's free face - the magnets pull it home.
6. The home sensor: the KY-003 onto its fin - 2 M2 nuts into the hex pockets in the fin's back, 2× M2 ×
   `board_screw_len` from the board's component side into them; trim the header's pin tails flush with the fin's back.
   Glue the fin on the far face's front corner, its back 3 mm past the far face, its shoe down on the facet and the
   front face, its inner end just outside bearing 2's seat - nothing on the flat face locates it along the face: mark
   its place there first (a paper template off the seat). With
   the gripper in its zero pose, mark the magnet's place on the pulley face's rim `lib/wrist/layout.py
   home_magnet_deg()` round from the chip (a paper template off the connector's flats) and glue it there, south
   pole out (the module's LED lights), the glue kept off the face the connector sits on.

## 5. Attachment to the arm (`robot/`)
`wrist_pitch_link` = `wrist_link#1` (the frame, its plate the wrist coupler) + `gt2_pulley_90t_wrist#1` and its bolts +
`wrist_roll_drive#1:stator`; `wrist_roll_link` = `wrist_roll_drive#1:rotor` + the gripper's base body
(`gripper#1:base`: the connector, the cage, the MG996R, the base, the pinion and their fasteners). `Joint("wrist_roll")` keeps its direction
(the capture's roll axis, turned with the forearm); its origin is the capture's on that axis carried by the drive's shift
onto R′ (`robot/frames.py WRIST_ROLL_ORIGIN`, on the retired `gt2_pulley_20t#1`). `nema17_pancake#1` and
`gt2_pulley_20t#1` are retired (`lib/placements.py RETIRED`), `gripper_clamp_bracket` and the SolidWorks gripper dropped
(`lib/reference.py SKIPPED_PRODUCTS`); the gripper is a mounted module on `wrist_link#1` at the connector's plate
(`lib/mounts.py MODULE_MOUNTS` "gripper#1"). `wrist_link#1` and all it carries sit `PITCH_INSET` along the pitch axis
toward the forearm from the capture (`lib/placements.py SHIFTS` "wrist_flange"; the wrist 90T and its bolts stay in
the forearm's bearings): with the elbow's `ELBOW_INSET` (`forearm_roll.md` §1) R′ lies in the plane of the base_yaw axis
at home.

## 6. Not modelled / to confirm
`open_issues.md`: the belt's tensioner (none yet: the pancake's slots tension it), the frame's flex under the gripper's
load and the belt's pull, the 6806 fits in PETG, the cable's route through the rotor, the home switch's zone and its wiring,
the pancake's mass, the board's screw length on it, the wrist offset in a future IK.
