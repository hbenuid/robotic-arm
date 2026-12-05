# lib/ — shared dimensions and geometry code

Loads when you work in `lib/`. `lib/` is the left end of the layering (`cad/AGENTS.md` "Layering"): it never imports
`parts/`, `assemblies/`, `robot/`, `tools/` or `tests/`. The rules for the modules that describe the assembly rather
than geometry live with their users: `mounts.py` (Recipe B) and `placements.py` (retired / skipped / shifted / turned
occurrences) in `assemblies/AGENTS.md`; the `reference.py` registries (`CUSTOM`, `COTS`, `DESIGNED`, `NATIVE`, …) in
`parts/AGENTS.md` and `reference/AGENTS.md`.

## What is where
```
params.py     # single source of truth for shared dimensions (tagged provenance)
units.py      # IN, NUDGE - a leaf module (lib/cycloidal/ imports it; params.py re-exports it)
motors.py     # the arm's motors (NEMA 17 interface, pancake, the 40 mm kit motor + MKS board, MOTOR_40, the NEMA 23 + SERVO57D finished motor MKS_SERVO57D_*) - a leaf, re-exported by params.py
belts.py      # GT2: the groove's tooth form (flank_offset()), pulley_od(), closed_belt_length() / centre_distance(), stock belt lengths (STANDARD_2GT_LENGTHS: what the belts are bought as), the belt's section, a loop's exact path round pulleys + a back-side idler (belt_runs() / belt_wraps() / belt_length(), idler_on_run()), the 90T's hub faces + bolt circle (pulley_90t_bolt_points()), the purchased toothless idler (GT2_IDLER_*) - a leaf
bearings.py   # the belt joints' 6806-2RS pair: bore / OD / width, the inner-ring shoulder, the mass, a journal's measured press at 0.16 and 0.20 (BEARING_6806_JOURNAL_FINE, BEARING_6806_JOURNAL); the base_yaw thrust bearing (AXK / AS 6590, THRUST_*) - a leaf
fasteners.py  # the arm's screws + nuts: M4_SHCS / M4_NUT / M4_PITCH, M3_SHCS / M3_NUT / M3_PITCH, M5_SHCS / M5_NUT / M5_PITCH, M2_SHCS / M2_NUT, M3_PAN (the gripper's horn screw, a pan head), the M2-M5 clearance holes, the measured fits (at 0.20 M4_NUT_SIDE_PRESS_AF / M4_NUT_UPRIGHT_PRESS_AF, M4_CLEAR_UPRIGHT; at 0.16 M4_CLEAR_FINE / M4_HEAD_BORE_FINE), shcs() / pan_screw() / hex_nut() (the plain geometry of the arm's screw / nut parts - the drive's patterns are its own) - a leaf
sensors.py    # the joints' endstop / home sensor: the KY-003 hall module (the A3144 chip, the board, the header), ky003_hall_point(); the home magnets (HOME_MAGNET_*) and their field at the chip - disc_magnet_bz(), switch_half_width() against the A3144's operate point (A3144_OPERATE_MT) - a leaf
style.py      # the design language's shared values (docs/design_language.md): the four colours - BODY / ACCENT on the printed parts (two of FILAMENTS, the colours of the filament the arm is printed in - SUNLU PETG 2.0 -, each stored as its viewer_hex()), BOUGHT, BELT (assemblies/_occurrences.py colour() picks one per part) -, the faceted ends' SIDES, the outline's EDGE_CHAMFER, a belt cover's COVER_WALL / COVER_CLEAR, a back panel's grill GRILL_SLOT / GRILL_PITCH - a leaf
cots.py       # hybrid(): the body of every purchased part (vendor STEP, else the envelope); pattern() for the multi-body ones
geom.py       # the arm's small build123d helpers: align_min(), cylinder(), through() (NUDGE overshoot), teardrop() (a hole printed on its side), single_solid(), hex_prism(), hull_faces() / hull_solid() (a few points' convex hull, planar faces); proud_prism() (a plate standing proud of a face, its outline chamfered with planar faces - no tapered extrude), inset_face(), section_face(), room_outline() / post_bridges() (the room behind a lifted plate, a skirt round it, posts joined to it: the back panels); the design language's faceted_end() and chamfer_outline() (lib/style.py); the belt drives' box(), slot_y(), nut_slot(), nut_pocket() (a nut's closed hex pocket, a flat toward the axis: flat_toward_axis()) - a leaf
base/         # the base and its bolt-on motor mount (BaseConfig: LEGACY = the SolidWorks base, DEFAULT = what is built - the +X lobe cut off at JointParams, the motor in a bolt-on mount - the base's D carried on to a faceted end, its foot round it (MountParams) - on round holes at YAW_MOTOR_X (MotorParams.holes: MotorHoleParams, its screws' counterbores in the plate's top, pad_t: the pad under the plate), short of the stock belt's centre distance, the belt's tensioner on its plate (YawIdlerParams: its slot and the nut's rails; build_yaw_idler_spacer() its printed spacer), the base printed in two parts - the tower over the plate bolted on by 7 M4 into nuts in the band under it, the frame round the window between each part's joint posts (TowerSplitParams; build_base_tower()) -, the base_yaw home sensor's bracket under the base's plate (modelled, not placed with the split; YawHomeParams: the KY-003 on a pad on it, up in the plate's opening, its relief slots, the board's M2 nuts' hex pockets in its underside, its M3s' holes and their nuts' hex pockets in the plate's top; build_yaw_home_bracket()), the walls j1_coupler's cone carried on down (ShellParams.draft; faceted: ShellParams.sides; BASE_R / BASE_DRAFT live here, the coupler imports them) onto a foot - a D flange, a straight chamfer, screw holes (FootParams) -, a band of slits through both parts' walls (SlitParams), a tapered key on each of the base's joint posts in a pocket in the mount's, which line the two up (KeyParams; layout.py joint_key_sections, body.py _joint_key))
coupler/      # the retired SolidWorks J3 coupler's numbers (CouplerParams: LEGACY = the SolidWorks part, DEFAULT = its shoulder and longer stub), which the elbow and wrist flanges repeat (elbow_flange, wrist_flange) - no part builds it
yaw_coupler/  # the base_yaw coupler, the drive's yoke (YawCouplerConfig: LEGACY = the SolidWorks j1_coupler, DEFAULT = what is built - the fork round the turning-shell drive, DiscParams.sides: the disc the base's octagon carried on up, ForkParams: the two legs alike - a faceted top on a post as wide, its outline chamfered, growing out of the disc in planar facets (the convex hull of the post's section and the disc's corners: lib/geom.py hull_solid) -, the motor-side leg its own part bolted to the disc and to the motor plate's sleeve - centred on the base_yaw axis with the drive's discs; SplitParams: printed in two parts cut at the pocket's floor, the plate under it (the stub, the recess) its own part held on by 4 M4; the 120T's frame under it, yaw_pulley_frame(), and where its home magnet stands, yaw_magnet_deg(); the shoulder_pitch home sensor's tray in the pocket over the hub (HomeTrayParams: the KY-003 on it under a magnet glued on a pillar of the drive's shell - home_sensor_frame(), home_magnet_frame() in j1_link's frame; build_home_tray()))
wrist/        # the wrist body (WristConfig: LEGACY = the SolidWorks wrist_link, DEFAULT = what is built - the wrist roll drive's frame, its wall the plate, no plate past it, its foot and key under the wrist_pitch flange - its own part, link.py build_wrist_flange: FlangeParams), the wrist roll drive (WristRollParams, stack_positions, the frame / pulley / shaft builders: roll.py), its home sensor (WristRollHomeParams: the KY-003 upright on a fin glued beside the pulley's face, its magnet glued on the face's rim - home_sensor_frame(), home_magnet_frame() in the module frame; home.py build_home_fin()) and the gripper's connector to it (ConnectorParams, connector.py)
gripper/      # the rack & pinion gripper (PapaBravo's, Printables, CC BY 4.0; assemblies/gripper.py): GripperConfig - BaseParams, RackParams, JawParams, PinionParams (every number measured on its export), ServoParams (the MG996R's vendor model), CageParams (the bracket designed here), LayoutParams, FastenerParams (its screws and nuts, in the parts' own holes and pockets); body.py: build_base() / build_rack() / build_jaw() / build_pinion() (its outline: pinion_outline(), a fitted 14.5 deg involute) / build_cage(); layout.py: the module's rows (frames as data), x0(), stations() (the fasteners' too), connector_holes(), the fasteners' patterns (rack_ / tab_ / cage_screw_points(), cage_nut_turns()), tool0()
pulley/       # the 90T pulley (PulleyParams: LEGACY = the SolidWorks gt2_pulley_90t, DEFAULT = what is built (the elbow's), WRIST = DEFAULT with its counterbores GT2_PULLEY_90T_WRIST_HEAD_SEAT deep - gt2_pulley_90t_wrist, the wrist's own print -, YAW = DEFAULT with 120 teeth and no plain hub between its ring and web, YAW_HUB_CUT - gt2_pulley_120t, the base_yaw home magnet glued onto its outer face at YAW_MAGNET_* (nothing cut for it); the base's belt plane, motor plate and bottom face follow it, lib/base/params.py YAW_BELT_Y); teeth.py: the GT2 groove (arcs solved from lib/belts.py's tooth form) and gt2_ring() (the toothed ring: the pulleys' rims, the roll pulleys' rings), and belt.py: closed_belt(), a belt's smooth band round its loop (lib/belts.py)
upper_arm/    # the upper arm (UpperArmConfig: LEGACY = the SolidWorks j1_link, DEFAULT = no cap sockets, the arm - one flat slab, as deep as the elbow's bearing stack end to end, narrower than the old plate and tapering onto a narrower faceted end past the idler's slots (ArmParams width / end_r), its outline chamfered - rising off the drive's turning shell, flush with its hub end (the face the part prints on), and printed with its body (ArmParams), the elbow motor out along the link at ELBOW_MOTOR_CENTRES, on the arm's +N side down a square hole through the slab onto a web across it, flush with the slab's underside (no pad), the elbow belt's tensioner in the stepped slot's place (ElbowIdlerParams: its slots, across both strands; build_idler_spacer() its printed spacer), the elbow block's clearance; the elbow_pitch home sensor's clip over the slab's end (ElbowHomeParams: the KY-003 on it under a magnet glued on the elbow 90T's outer face - home_sensor_frame(), home_clip_frame() in j1_link's frame, home_magnet_frame() in the 90T's; home.py build_home_clip()))
forearm/      # the forearm (ForearmConfig: LEGACY = the SolidWorks j2_link, DEFAULT = the roll end (a faceted flange, the web growing out of it through its lower facets carried on along it: RollEndParams.facet_len), a straight web as wide as its belt cover's end, faceted at the wrist, the wrist boss as wide as it, no cap sockets, the forearm elbow_offset across the elbow axis, the wrist-pitch motor on round holes at WRIST_MOTOR_CENTRES (MotorHoleParams: its screws' counterbores; the base_yaw motor's seat takes it too), the wrist belt's tensioner under the web (IdlerParams: its printed spacer, slot and nut channel), printed in two parts (WallSplitParams: the wall bracket - the wall, its gussets, a tongue over the web's end - lapped onto the web by 3 M3; link.py build_link, build_wall_bracket, _build_whole), the wrist_pitch home sensor's clip round the wrist boss's end (WristHomeParams: the KY-003 on it under a magnet glued on the wrist 90T's outer face - home_sensor_frame(), home_clip_frame() in j2_link's frame, home_magnet_frame() in the 90T's; home.py build_home_clip())) and the roll drive (RollDriveParams - its motor on round holes, motor_holes: MotorHoleParams too -, stack_positions, the frame / pulley / shaft builders; the pulley's 90T ring is lib/pulley/teeth.py gt2_ring())
datum.py      # capture frame W -> base_link frame B: frame(), base_frame() (arm.py arm_from_w(), robot/frames.py) - B turned BASE_TURN_DEG with the base (lib/placements.py TURNS); frames as data: IDENTITY, to_location()
mounts.py     # what the SolidWorks capture never placed right, as frames-as-data: MOUNTS (part occurrences) and MODULE_MOUNTS (the code-driven modules' poses)
reference.py  # naming maps (SolidWorks custom/COTS, designed cycloidal parts, native and measured parts, the parts designed here with no reference - NO_REFERENCE -, modules), loaders, path_of(), matches_reference()
manifest.py   # reference/manifest.json: read() / write() / entry() - shared by the import tools (import_solidworks, import_cadquery, import_native) and the tests
placements.py # reference/placements.json -> build123d Location; the design's changes to capture records (RETIRED, SHIFTS, TURNS)
models.py     # model_of() / raw() / geometry() / building(): the @step model of a module, its body, a child for an assembly
assembly.py   # assembly(name, children): the native labelled Compound node; label_shape / label_text (`name:detail`)
cycloidal/    # the cycloidal drive: DriveConfig (params.py), layout.py, profiles.py, housing.py, disc.py, motor.py (THE NEMA 17 pilot + shaft, every kit motor's)
gauges/       # the fit gauges - test prints of every fit where a bought part meets a printed one: fits.py GAUGES (each fit's sizes read from the constants the parts' builders use - a new fit adds its Use there), coupons.py (sweep(), the coupon builders, build(gauge); the label font in font/, SIL OFL), layout.py pack() (the bed's plates); tools/export_gauges.py writes them
```

## Shared dimensions (DRY)
`lib/params.py` is the single source of truth: mm and grams, every constant tagged
`[MEASURE] / [DATASHEET] / [DESIGN] / [REFERENCE] / [ESTIMATE]` (one tag may head a block) or derived from tagged ones,
with a derivation comment. It re-exports the leaves below it (`lib/units.py`, `lib/motors.py`, `lib/belts.py`,
`lib/bearings.py`, `lib/fasteners.py`, `lib/sensors.py`: What is where) unchanged; every `lib/` package - the ones it
re-exports from and the others alike - takes its globals from those leaves and its geometry helpers from `lib/geom.py`,
never from `lib.params` — and no leaf imports `lib.params` either (`tests/test_layering.py LEAF_PACKAGES` /
`LEAF_MODULES`). Datum: the SolidWorks capture
frame is **Y up** (J1 axis); the URDF base frame (REP-103) is `lib/datum.py base_frame()` (with `frame()`,
`U`, `BASE_FORWARD`; `robot/frames.py` re-exports them and builds the kinematics on top) — and
`assemblies/arm.py` emits the arm in it (`arm_from_w()`, see `assemblies/AGENTS.md`), so `arm.step` is **Z up**.
The cycloidal drive's own dimensions are `lib/cycloidal/params.py` (`DriveConfig`, frozen
dataclasses, variants via `dataclasses.replace`); `lib/params.py` re-exports the interface values
(`CYCLOIDAL_*`, masses) from it - never retype a drive number.

Changing a shared dimension — touchpoints in order:

| # | Edit | What |
|---|---|---|
| 1 | `lib/params.py`, or the leaf / `lib/<pkg>/params.py` it re-exports | the value where it is defined (keep tag + derivation) |
| 2 | `tests/test_params_invariants.py` (a package's own: `tests/<pkg>/`) | the lock; `./cadtool pytest -m "not slow"` |
| 3 | Recipe C (`cad/AGENTS.md`) | regenerate, hash-gate, the full suite, the robot, the snapshots |

## Kernel gotchas (all verified)
- `Compound.volume` skips nested sub-assemblies (build123d 0.10 to 0.13) — use `lib.reference.solid_volume()`.
- A ruled `bd.loft` between two polygon sections makes its side faces B-splines, and their volume integrates
  differently per machine: the faceted base read 2.2 mm³ apart on the Mac and CI's x86_64 runner, past every 0.5
  lock. Draw a frustum as the section extruded with a taper (`bd.extrude(face, amount=h, taper=deg)`): every flat a
  plane, one volume everywhere (`lib/base/body.py _cone`).
- `is_valid` is a **property**; `Location.to_tuple()` is gone (build123d 0.12): `tuple(loc)` → two Vectors,
  `loc.position` / `loc.orientation`.
- `Face.center()` on a cylindrical face is the SURFACE midpoint (a half-cylinder reports axis ± r), not the axis:
  measure axes with `BRepAdaptor_Surface(face.wrapped).Cylinder().Axis()` (`tools/reference/split_mks_motor.py
  cylinders()`) or `Face.axis_of_rotation`, and bolt patterns from those, never from face centres.
- Cycloidal discs: chamfer the lobe edges BEFORE cutting holes (the end face must carry only the
  spline edge); the profile is a periodic *interpolating* spline (`Edge.make_spline(periodic=True)`,
  never `make_spline_approx`); OCCT's analytic volume is ~0.3 % off on that face (both ours and the
  reference; the adaptive integration of the `wrist_link` bullet is worse here) - compare tessellations/face sets, not
  `.volume`. A boolean between the two discs takes minutes: probe points instead.
- `wrist_link`'s fillet (`lib/wrist/link.py` `_tower()`, LEGACY only: DEFAULT has none): OCCT's default `.volume` (the
  integration `derive.py`'s inertials use) reads the trimmed fillet face ~0.06 % low, and the error jumps with unrelated
  construction changes (the fillet core's height); the adaptive integration
  `BRepGProp.VolumeProperties_s(shape.wrapped, props, 1e-7, False)` is stable and agrees with the reference - measure a
  change to that fillet with it (or cell-by-cell commons), not `.volume`.
  The fillet itself is made on a core carried over the tower's top: on the part the slope's edge with the bore ends in a
  point at the top, which `fillet()` cannot run through.
