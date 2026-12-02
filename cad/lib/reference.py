"""SolidWorks reference geometry: the naming map, loaders and the reference-match check.

The originals (SolidWorks 2026 AP214 exports of 2026-08-27) are not in the repo and have no fixed place: the tools
that read them take their path (--src / --monolith). `tools/reference/import_solidworks.py` copies the per-part exports into
reference/solidworks/<clean_name>.step (immutable inputs) and vendor/<clean_name>.step (purchased
parts); `tools/reference/extract_placements.py` extracts the assembly placements from the
full-assembly STEP into reference/placements.json (and the motor mounts declared in lib/mounts.py,
tools/reference/mount_placements.py). The cycloidal drive's references are CadQuery exports in
reference/cycloidal/ (tools/cycloidal/import_cadquery.py); the parts designed in this repo (NATIVE) keep
their accepted build in reference/native/ (tools/reference/import_native.py); path_of() resolves the
origin. A measured conversion (MEASURED) keeps no reference at all: its export was measured once, its own tests hold
the numbers - and neither does a part in NO_REFERENCE, designed here and locked by its own tests. The third producer of vendor files is tools/reference/split_mks_motor.py: it splits the "NEMA 17
x 40 + MKS SERVO42D" kit export (MKS_EXPORT_NAME) into vendor/nema17_40mm.step and
vendor/mks_servo42d.step, which import_solidworks.py then mirrors into reference/solidworks/; the fourth,
tools/reference/trim_mks_servo57d.py, trims MKS's 57D finished-motor export (MKS57_EXPORT_NAME) into
vendor/mks_servo57d_76mm.step, mirrored the same way (import_solidworks.py --only, which needs no export tree).

`lib/` never imports `parts/`.
"""
from __future__ import annotations

import hashlib
import pathlib
import unicodedata

import build123d as bd
from cad import step

CAD_DIR = pathlib.Path(__file__).resolve().parent.parent
REF_DIR = CAD_DIR / "reference"              # manifest.json, placements.json + the two origin dirs
REF_SOLIDWORKS_DIR = REF_DIR / "solidworks"  # the SolidWorks per-part exports (CUSTOM + the SolidWorks COTS)
REF_CYCLOIDAL_DIR = REF_DIR / "cycloidal"    # the CadQuery exports of the drive (DESIGNED | CYCLOIDAL_COTS)
REF_NATIVE_DIR = REF_DIR / "native"          # accepted builds of the parts designed HERE (NATIVE | NATIVE_COTS)
VENDOR_DIR = CAD_DIR / "vendor"

# The raw exports, by their path inside the SolidWorks export tree (the tools take the tree or the file as an argument).
MONOLITH_NAME = "final Arm Assembly Fully Movable.STEP"   # 13 MB, inch units, the full positioned assembly
MKS_EXPORT_NAME = "mks/nema17x40_with_mks.step"           # 0.5 MB, mm, SolidWorks 2026 export of the NEMA 17 x 40 + MKS SERVO42D kit
#   (sha256 4e51a159...; tools/reference/split_mks_motor.py splits it into vendor/nema17_40mm.step + vendor/mks_servo42d.step)
MKS48_EXPORT_NAME = "mks/nema17x48_with_mks.step"         # 3.3 MB, cm, the same kit with a 48 mm motor (a 17HS19-2004S1: 24 mm shaft, 15 mm D-cut)
#   (sha256 c1958e60...; the same tool composes vendor/nema17_48mm.step from its body + the x40's shaft trimmed to 22)
# Not part of the export tree: MKS's own model, published in github.com/makerbase-motor/MKS-SERVO42D-57D at b2797df
# under "3D model/3D Model of 57D (57-76mm) Finished Motor/".
MKS57_EXPORT_NAME = "3D Model of 57D (57-76mm) Finished Motor.STEP"   # 14.5 MB, mm, SolidWorks 2016 AP203: the 76 mm
#   NEMA 23 + MKS SERVO57D finished motor, every board component modelled (sha256 6baf1198...;
#   tools/reference/trim_mks_servo57d.py trims and re-frames it into vendor/mks_servo57d_76mm.step)

# Custom / printed parts: clean name -> (SolidWorks product name, export path inside the export tree).
# Each gets parts/<group>/<name>.py (an import wrapper until converted) + reference/solidworks/<name>.step.
CUSTOM: dict[str, tuple[str, str]] = {
    "base":                  ("base of robot arm 62126",                 "step/base of robot arm 62126.STEP"),
    "j1_coupler":            ("Base couple updated 62126 _J1 coupler",   "step/Base couple updated 62126 _J1 coupler.STEP"),
    "j1_link":               ("first joint edit 62126",                  "step/first joint edit 62126.STEP"),
    "j2_link":               ("Joint 2 change 8126",                     "step/Joint 2 change 8126.STEP"),
    "gt2_pulley_90t":        ("GT2 Pulley - 90 teeth - J1 - 62226_GT2 Pulley - Parametric",
                              "step/GT2 Pulley - 90 teeth - J1 - 62226_GT2 Pulley - Parametric.STEP"),
    "wrist_link":            ("final component arm qwrist movement",     "step/final component arm qwrist movement.STEP"),
    "gripper_j3_connector":  ("Gripper to J3 connector 7726_Gripper to J3 connector",
                              "step/Gripper to J3 connector 7726_Gripper to J3 connector.STEP"),
}

# SolidWorks products whose part is gone but whose records stay in placements.json (lib/placements.py RETIRED: robot/
# frames.py takes the elbow's and the wrist's pitch origins from them, lib/mounts.py hosts on them): no part module, no
# reference file, no manifest entry - the name only keeps tools/reference/extract_placements.py naming the records.
# clean name -> SolidWorks product name.
RETIRED_PRODUCTS: dict[str, str] = {
    "j3_coupler": "Joint 2 coupler 62226_J3 Coupler",   # the elbow's and the wrist's coupler (#1 / #2)
}

# Purchased (COTS) parts: clean name -> (product name, export path, or None when extracted
# from the full assembly). Each gets parts/<group>/<name>.py (COTS = True) + vendor/<name>.step.
COTS: dict[str, tuple[str, str | None]] = {
    "gt2_pulley_20t":   ("GT2_20T_Конфигурация1",                                    "step/GT2_20T_Конфигурация1.STEP"),
    "mg996r_servo":     ("Servo Motor MG996R 3D Model_Servo Motor MG996R 3D Model",  "step/Servo Motor MG996R 3D Model_Servo Motor MG996R 3D Model.STEP"),
    "nema17_pancake":   ("nema17_pancake", None),   # 7-part sub-assembly, flattened by tools/reference/extract_placements.py
    # The NEMA 17 x 40 + MKS SERVO42D kit export (MKS_EXPORT_NAME), split by tools/reference/split_mks_motor.py:
    "nema17_40mm":      ("nema17x40_with_mks: motor body + D-shaft (shaft trimmed to the drive motor's 22 mm)", None),
    "mks_servo42d":     ("nema17x40_with_mks: Servo42D_Assem (PCB + cover) + 4 standoffs + 4 M3x30", None),
    # MKS's 57D finished-motor export (MKS57_EXPORT_NAME), trimmed by tools/reference/trim_mks_servo57d.py:
    "mks_servo57d_76mm": (("57D (57-76mm) Finished Motor: motor + rear plate + cover + PCB and the board's 8 parts "
                           "that show through the cover"), None),
}

# Sub-assemblies kept as modules under assemblies/: clean name -> product name.
MODULES: dict[str, str] = {}   # none since 2026-11-07: the SolidWorks gripper went (SKIPPED_PRODUCTS)

# Designed (parametric build123d) parts ported from the cycloidal_drive repo. Their reference
# is NOT a SolidWorks export but the CadQuery builder's own STEP export at CYCLOIDAL_REV
# (reference/cycloidal/<name>.step, manifest kind "designed"; tools/cycloidal/export_cadquery.py +
# tools/cycloidal/import_cadquery.py). Values: the builder label the exporter uses.
CYCLOIDAL_REV = "2f1f67d"
DESIGNED: dict[str, str] = {
    "cycloidal_disc_1":          "src/cycloidal_disc.py:build_cycloidal_disc()",
    "cycloidal_disc_2":          "src/cycloidal_disc.py:build_cycloidal_disc(phase_offset_deg=disc2_phase)",
    "cycloidal_eccentric_shaft": "src/eccentric_shaft.py:build_eccentric_shaft()",
    "cycloidal_motor_plate":     "src/motor_plate.py:build_motor_plate()",
    "cycloidal_output_hub":      "src/output_hub.py:build_output_hub()",
}

# Purchased parts of the cycloidal drive: clean name -> CadQuery builder of the simplified model
# (its export is reference/cycloidal/<name>.step; a step.parts model may live in vendor/<name>.step).
CYCLOIDAL_COTS: dict[str, str] = {
    "bearing_6003":                "src/purchased_parts.py:build_bearing_6003()",
    "bearing_6814":                "src/purchased_parts.py:build_bearing_6814()",
    "bearing_625":                 "src/purchased_parts.py:build_bearing_625()",
    "nema17_48mm":                 "src/purchased_parts.py:build_nema17_motor()",
    "cycloidal_ring_pins":         "src/purchased_parts.py:build_ring_pins()",
    "cycloidal_output_pins":       "src/purchased_parts.py:build_output_pins()",
    "cycloidal_shaft_support_pin": "src/purchased_parts.py:build_shaft_support_pin()",
    "cycloidal_motor_bolts":       "src/purchased_parts.py:build_motor_bolts()",
    "cycloidal_housing_bolts":     "src/purchased_parts.py:build_housing_bolts()",
    "cycloidal_housing_nuts":      "src/purchased_parts.py:build_housing_nuts()",
}
COTS.update({name: (f"cycloidal_drive {builder}", None) for name, builder in CYCLOIDAL_COTS.items()})
CYCLOIDAL_PARTS: set[str] = set(DESIGNED) | set(CYCLOIDAL_COTS)

# Native parts: designed in this repo in build123d, with no SolidWorks or CadQuery origin. Their reference
# is their own ACCEPTED build - reference/native/<name>.step, written once by
# tools/reference/import_native.py (manifest kind "native"; re-run it to accept a changed design) - so
# tests/test_reference_match.py locks their geometry like every other part's. Values: the builder label.
NATIVE: dict[str, str] = {
    "forearm_roll_block":    "lib/forearm/roll.py:build_block(DEFAULT)",
    "forearm_roll_shaft":    "lib/forearm/roll.py:build_shaft(DEFAULT)",
    "base_motor_mount":      "lib/base/body.py:build_motor_mount(DEFAULT)",
}

# Purchased parts with neither a SolidWorks export nor a catalog model (their envelope IS the geometry):
# clean name -> builder label. The same tool writes their reference (kind "cots") from the envelope.
NATIVE_COTS: dict[str, str] = {
    "bearing_6806": "parts/joints/bearing_6806.py:_envelope()",
    "gt2_idler_20t": "parts/joints/gt2_idler_20t.py:_envelope()",
    "bearing_axk6590": "parts/base/bearing_axk6590.py:_envelope()",
    "washer_as6590": "parts/base/washer_as6590.py:_envelope()",
    "elbow_pulley_screws": "parts/joints/elbow_pulley_screws.py:_envelope()",
    "elbow_pulley_nuts": "parts/joints/elbow_pulley_nuts.py:_envelope()",
    "wrist_pulley_screws": "parts/joints/wrist_pulley_screws.py:_envelope()",
    "wrist_pulley_nuts": "parts/joints/wrist_pulley_nuts.py:_envelope()",
    "base_motor_mount_screws": "parts/base/base_motor_mount_screws.py:_envelope()",
    "base_motor_mount_nuts": "parts/base/base_motor_mount_nuts.py:_envelope()",
    "ky003_hall_sensor": "parts/joints/ky003_hall_sensor.py:_envelope()",
}
COTS.update({name: (f"native {builder}", None) for name, builder in NATIVE_COTS.items()})
NATIVE_PARTS: set[str] = set(NATIVE) | set(NATIVE_COTS)

# Parts designed here that keep NO reference - the direction for new ones (the CAD stands on its code, not on reference
# files): a printed part built by code of this repo (REFERENCE = None), or a purchased one with no vendor model and no
# export whose envelope IS the geometry; the part's own test locks its numbers (volume, bbox, pieces - as MEASURED does
# an export's). Neither in NATIVE nor in COTS: no reference file, no manifest entry, so the import tools and the
# reference checks never see them. clean name -> builder label.
NO_REFERENCE: dict[str, str] = {
    "cycloidal_shell_ring": "parts/cycloidal/cycloidal_shell_ring.py:build(DEFAULT_CONFIG)",
    "gripper_cage": "lib/gripper/body.py:build_cage(DEFAULT)",
    "gripper_rack_screws": "parts/gripper/gripper_rack_screws.py:_envelope()",
    "gripper_rack_nuts": "parts/gripper/gripper_rack_nuts.py:_envelope()",
    "gripper_tab_screws": "parts/gripper/gripper_tab_screws.py:_envelope()",
    "gripper_tab_nuts": "parts/gripper/gripper_tab_nuts.py:_envelope()",
    "gripper_cage_screws": "parts/gripper/gripper_cage_screws.py:_envelope()",
    "gripper_cage_nuts": "parts/gripper/gripper_cage_nuts.py:_envelope()",
    "gripper_horn_screw": "parts/gripper/gripper_horn_screw.py:_envelope()",
    "gt2_pulley_120t": "lib/pulley/body.py:build_pulley(YAW)",
    "gt2_pulley_90t_wrist": "lib/pulley/body.py:build_pulley(WRIST)",
    "j1_motor_leg": "lib/yaw_coupler/body.py:build_motor_leg(DEFAULT)",
    "j1_coupler_plate": "lib/yaw_coupler/body.py:build_coupler_plate(DEFAULT)",
    "coupler_plate_screws": "parts/base/coupler_plate_screws.py:_envelope()",
    "coupler_plate_nuts": "parts/base/coupler_plate_nuts.py:_envelope()",
    "yaw_pulley_screws": "parts/base/yaw_pulley_screws.py:_envelope()",
    "yaw_pulley_nuts": "parts/base/yaw_pulley_nuts.py:_envelope()",
    "fork_hub_screws": "parts/base/fork_hub_screws.py:_envelope()",
    "fork_hub_nuts": "parts/base/fork_hub_nuts.py:_envelope()",
    "fork_foot_screws": "parts/base/fork_foot_screws.py:_envelope()",
    "fork_foot_nuts": "parts/base/fork_foot_nuts.py:_envelope()",
    "fork_sleeve_screws": "parts/base/fork_sleeve_screws.py:_envelope()",
    "fork_sleeve_nuts": "parts/base/fork_sleeve_nuts.py:_envelope()",
    "elbow_motor_screws": "parts/joints/elbow_motor_screws.py:_envelope()",
    "elbow_gearbox_screws": "parts/joints/elbow_gearbox_screws.py:_envelope()",
    "eg17_g5_gearbox": "parts/joints/eg17_g5_gearbox.py:_envelope()",
    "gt2_pulley_20t_8mm": "parts/joints/gt2_pulley_20t_8mm.py:_envelope()",
    "wrist_motor_screws": "parts/joints/wrist_motor_screws.py:_envelope()",
    "roll_motor_screws": "parts/joints/roll_motor_screws.py:_envelope()",
    "yaw_motor_screws": "parts/base/yaw_motor_screws.py:_envelope()",
    "forearm_roll_pulley": "lib/forearm/roll.py:build_pulley(DEFAULT)",
    "elbow_flange": "lib/forearm/roll.py:build_elbow_flange(DEFAULT)",
    "wrist_flange": "lib/wrist/link.py:build_wrist_flange(DEFAULT)",
    "wrist_idler_spacer": "lib/forearm/link.py:build_idler_spacer(DEFAULT)",
    "wrist_idler_screw": "parts/joints/wrist_idler_screw.py:_envelope()",
    "wrist_idler_nut": "parts/joints/wrist_idler_nut.py:_envelope()",
    "j2_wall_bracket": "lib/forearm/link.py:build_wall_bracket(DEFAULT)",
    "wall_bracket_screws": "parts/joints/wall_bracket_screws.py:_envelope()",
    "wall_bracket_nuts": "parts/joints/wall_bracket_nuts.py:_envelope()",
    "roll_idler_screw": "parts/joints/roll_idler_screw.py:_envelope()",
    "roll_idler_nut": "parts/joints/roll_idler_nut.py:_envelope()",
    "roll_idler_spacer": "lib/forearm/roll.py:build_idler_spacer(DEFAULT)",
    "roll_clamp_screws": "parts/joints/roll_clamp_screws.py:_envelope()",
    "roll_clamp_nuts": "parts/joints/roll_clamp_nuts.py:_envelope()",
    "wrist_roll_motor_screws": "parts/wrist/wrist_roll_motor_screws.py:_envelope()",
    "wrist_roll_clamp_screws": "parts/wrist/wrist_roll_clamp_screws.py:_envelope()",
    "wrist_roll_clamp_nuts": "parts/wrist/wrist_roll_clamp_nuts.py:_envelope()",
    "forearm_roll_back_panel": "lib/forearm/roll.py:build_back_panel(DEFAULT)",
    "roll_back_magnets": "parts/joints/roll_back_magnets.py:_envelope()",
    "elbow_idler_spacer": "lib/upper_arm/link.py:build_idler_spacer(J1_IDLER_SPACER_H, DEFAULT)",
    "elbow_idler_screw": "parts/joints/elbow_idler_screw.py:_envelope()",
    "elbow_idler_nut": "parts/joints/elbow_idler_nut.py:_envelope()",
    "yaw_idler_spacer": "lib/base/body.py:build_yaw_idler_spacer(DEFAULT)",
    "yaw_idler_screw": "parts/base/yaw_idler_screw.py:_envelope()",
    "yaw_idler_nut": "parts/base/yaw_idler_nut.py:_envelope()",
    "base_tower": "lib/base/body.py:build_base_tower(DEFAULT)",
    "base_tower_bolts": "parts/base/base_tower_bolts.py:_envelope()",
    "base_tower_nuts": "parts/base/base_tower_nuts.py:_envelope()",
    "yaw_home_bracket":"lib/base/body.py:build_yaw_home_bracket(DEFAULT)",
    "yaw_home_magnet": "parts/base/yaw_home_magnet.py:_envelope()",
    "yaw_home_screws": "parts/base/yaw_home_screws.py:_envelope()",
    "yaw_home_nuts": "parts/base/yaw_home_nuts.py:_envelope()",
    "yaw_home_board_screws": "parts/base/yaw_home_board_screws.py:_envelope()",
    "yaw_home_board_nuts": "parts/base/yaw_home_board_nuts.py:_envelope()",
    "shoulder_home_tray": "lib/yaw_coupler/body.py:build_home_tray(DEFAULT)",
    "shoulder_home_magnet": "parts/base/shoulder_home_magnet.py:_envelope()",
    "shoulder_home_board_screws": "parts/base/shoulder_home_board_screws.py:_envelope()",
    "shoulder_home_board_nuts": "parts/base/shoulder_home_board_nuts.py:_envelope()",
    "elbow_home_clip": "lib/upper_arm/home.py:build_home_clip(DEFAULT)",
    "elbow_home_magnet": "parts/joints/elbow_home_magnet.py:_envelope()",
    "elbow_home_board_screws": "parts/joints/elbow_home_board_screws.py:_envelope()",
    "elbow_home_board_nuts": "parts/joints/elbow_home_board_nuts.py:_envelope()",
    "wrist_home_clip": "lib/forearm/home.py:build_home_clip(DEFAULT)",
    "wrist_home_magnet": "parts/joints/wrist_home_magnet.py:_envelope()",
    "wrist_home_board_screws": "parts/joints/wrist_home_board_screws.py:_envelope()",
    "wrist_home_board_nuts": "parts/joints/wrist_home_board_nuts.py:_envelope()",
    "roll_home_carrier": "lib/forearm/roll_home.py:build_home_carrier(DEFAULT)",
    "roll_home_magnet": "parts/joints/roll_home_magnet.py:_envelope()",
    "roll_home_board_screws": "parts/joints/roll_home_board_screws.py:_envelope()",
    "roll_home_board_nuts": "parts/joints/roll_home_board_nuts.py:_envelope()",
    "wrist_roll_home_fin": "lib/wrist/home.py:build_home_fin(DEFAULT)",
    "wrist_roll_home_magnet": "parts/wrist/wrist_roll_home_magnet.py:_envelope()",
    "wrist_roll_home_board_screws": "parts/wrist/wrist_roll_home_board_screws.py:_envelope()",
    "wrist_roll_home_board_nuts": "parts/wrist/wrist_roll_home_board_nuts.py:_envelope()",
    "yaw_belt": "parts/base/yaw_belt.py:_envelope()",
    "elbow_belt": "parts/joints/elbow_belt.py:_envelope()",
    "forearm_roll_belt": "parts/joints/forearm_roll_belt.py:_envelope()",
    "wrist_belt": "parts/joints/wrist_belt.py:_envelope()",
    "wrist_roll_pulley": "lib/wrist/roll.py:build_pulley(DEFAULT)",
    "wrist_roll_shaft": "lib/wrist/roll.py:build_shaft(DEFAULT)",
    "wrist_roll_belt": "parts/wrist/wrist_roll_belt.py:_envelope()",
    "wrist_back_panel": "lib/wrist/roll.py:build_back_panel(DEFAULT)",
    "wrist_back_magnets": "parts/wrist/wrist_back_magnets.py:_envelope()",
}

# Measured conversions: printed parts converted from a SolidWorks export that was measured once and is NOT committed -
# no reference file, no manifest entry, so the import tools and tests/test_reference_match.py never see them; the
# part's own tests lock its build to the export's numbers. clean name -> (SolidWorks product, the export's file name as
# SolidWorks wrote it (its STEP header's FILE_NAME), the export's sha256 - what was measured).
MEASURED: dict[str, tuple[str, str, str]] = {
    # PapaBravo's "Rack & Pinion Robotic Gripper Jaw" (Printables, CC BY 4.0): Fusion 360 exports, each a member of
    # rack-pinion-robotic-gripper-jaw-model_files.zip (the member's name differs only for the pinion: 'SpurGear-14 teeth.step')
    "gripper_base": ("Base", "Base.step", "79647804864c1e2b8a6878b3325086f74b1a7fcb349ea8f98b5c79d20e984bed"),
    "gripper_rack": ("Rack", "Rack.step", "e16f934aecf412fba874e93d8f65aeaeb822736fdcd61b607be1c7e8979d73a3"),
    "gripper_jaw": ("Jaw", "Jaw.step", "1034eae0e46b857ee372751fa27b5da8d29c844458b19e7682eac1d52589cafd"),
    "gripper_pinion": ("Spur Gear (14 teeth) (1)", "Spur Gear (14 teeth) (1).step",
                       "3a192054d9250bc5e3a5de2f71ebea606df6847b2ed671b821887b1fa5930828"),
}

# Sub-assemblies whose contents are code-driven (assemblies/<name>.py places its parts from a lib/ stack):
# clean name -> product name of the SolidWorks node that places it, or a description when the pose is
# declared in lib/mounts.py MODULE_MOUNTS instead (tools/reference/mount_placements.py writes the record).
DESIGNED_MODULES: dict[str, str] = {
    "cycloidal_drive": "New cyloidal assembly",   # sic - the SolidWorks node is misspelled
    "forearm_roll_drive": "forearm roll drive (no SolidWorks node: lib/mounts.py MODULE_MOUNTS places it on j2_link#1)",
    "wrist_roll_drive": "wrist roll drive (no SolidWorks node: lib/mounts.py MODULE_MOUNTS places it on wrist_link#1)",
    "gripper": "rack & pinion gripper (no SolidWorks node: lib/mounts.py MODULE_MOUNTS places it on wrist_link#1)",
}

# Full-assembly nodes deliberately not modelled here (whole subtree skipped; a top-level one lands in placements.json
# `skipped` with its pose - tools/reference/extract_placements.py, or mount_placements.py's merge mode for a record
# that was an occurrence before).
SKIPPED_PRODUCTS: dict[str, str] = {
    "nema17_pancake(2)":        "pancake internals are flattened into vendor/nema17_pancake.step",
    "cap 1 joint 2 8726":       "j2_cap_1, the lid over j2_link's motor side - the link caps were removed 2026-09-25",
    "cap of joint 2 piece 2 8526": "j2_cap_2, the belt tray under j2_link - the link caps were removed 2026-09-25",
    "first joint cap 8726":     "j1_cap, the tray under j1_link - the link caps were removed 2026-09-25",
    "brack for hand cmap":      "gripper_clamp_bracket, the pancake's holder on wrist_link's end face - dropped 2026-10-14: "
                                "the pancake sits on the wrist-pitch axis in the wrist roll drive's frame",
    "Gripper Mechanism_Gripper Mechanism": "the SolidWorks gripper (an MG996R crank linkage on two 6 mm rails) - replaced "
                                "2026-11-07 by the rack & pinion gripper (assemblies/gripper.py): its connector and its "
                                "MG996R carry on in it",
}

PRODUCT_TO_PART: dict[str, str] = {
    prod: name for name, (prod, _) in {**CUSTOM, **COTS}.items() if name not in CYCLOIDAL_PARTS | NATIVE_PARTS
} | {prod: name for name, prod in RETIRED_PRODUCTS.items()}


def clean_label(product_name: str) -> str:
    """Mangle a STEP product name the way build123d.import_step() labels nodes
    (control characters stripped, ' .()' -> '_'), so node labels map back to products."""
    text = "".join(ch for ch in product_name if unicodedata.category(ch)[0] != "C")
    return text.translate(str.maketrans(" .()", "____"))


LABEL_TO_PART: dict[str, str] = {clean_label(p): n for p, n in PRODUCT_TO_PART.items()}
LABEL_TO_MODULE: dict[str, str] = {clean_label(p): n for n, p in MODULES.items()}
SKIPPED_LABELS: dict[str, str] = {clean_label(p): why for p, why in SKIPPED_PRODUCTS.items()}
LABEL_TO_DESIGNED_MODULE: dict[str, str] = {clean_label(p): n for n, p in DESIGNED_MODULES.items()}


def reference_dir(name: str) -> pathlib.Path:
    """Origin directory of reference/<origin>/<name>.step."""
    if name in CYCLOIDAL_PARTS:
        return REF_CYCLOIDAL_DIR
    return REF_NATIVE_DIR if name in NATIVE_PARTS else REF_SOLIDWORKS_DIR


def path_of(name: str) -> pathlib.Path:
    return reference_dir(name) / f"{name}.step"


def sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def step_units(path: pathlib.Path) -> str:
    data = path.read_bytes()
    return "inch" if (b"CONVERSION_BASED_UNIT" in data and b"'INCH'" in data) else "mm"


def describe(path: pathlib.Path) -> dict:
    """solids / solid_volume / bbox of a STEP file - the manifest.json geometry facts."""
    shape = bd.import_step(str(path))
    bb = shape.bounding_box()
    return {
        "solids": len(shape.solids()),
        "solid_volume": round(solid_volume(shape), 3),
        "bbox_min": [round(v, 3) for v in (bb.min.X, bb.min.Y, bb.min.Z)],
        "bbox_size": [round(v, 3) for v in (bb.size.X, bb.size.Y, bb.size.Z)],
    }


def load(name: str, *, label: str | None = None) -> bd.Shape:
    """Fresh read of reference/<origin>/<name>.step in its part-file frame (cad.step.read:
    inside a build the file is an input of the model, so an updated reference rebuilds it).
    A Solid for one-body parts, a flat Compound for multi-body ones."""
    path = path_of(name)
    if not path.exists():
        raise FileNotFoundError(f"missing reference STEP {path} - run tools/reference/import_solidworks.py "
                                f"(tools/cycloidal/import_cadquery.py for the drive, tools/reference/import_native.py for a native part)")
    shape = step.read(path)          # cad: an input of the model that calls it  # ty: ignore[missing-attribute]
    shape.label = label or name
    return shape


def solid_volume(shape: bd.Shape) -> float:
    """Sum of solid volumes. Never use Compound.volume: in build123d 0.10 it skips nested
    sub-assembly compounds."""
    return sum(s.volume for s in shape.solids())


def bbox_size(shape: bd.Shape) -> tuple[float, float, float]:
    bb = shape.bounding_box()
    return (bb.size.X, bb.size.Y, bb.size.Z)


def bbox_min(shape: bd.Shape) -> tuple[float, float, float]:
    bb = shape.bounding_box()
    return (bb.min.X, bb.min.Y, bb.min.Z)


def matches_reference(
    shape: bd.Shape,
    name: str,
    *,
    local_from_ref: bd.Location | None = None,
    vol_tol: float = 0.005,
    bbox_tol: float = 0.2,
    check_position: bool = True,
) -> tuple[bool, dict]:
    """Compare `shape` (in its part-local frame) with reference/<origin>/<name>.step moved by
    `local_from_ref`. Volume must agree within `vol_tol` (relative); bounding-box size and,
    if `check_position`, bounding-box min within `bbox_tol` mm. Returns (ok, report)."""
    ref = load(name).moved(local_from_ref or bd.Location())
    vol, ref_vol = solid_volume(shape), solid_volume(ref)
    size, ref_size = bbox_size(shape), bbox_size(ref)
    lo, ref_lo = bbox_min(shape), bbox_min(ref)
    report = {
        "volume": (vol, ref_vol),
        "bbox_size": (size, ref_size),
        "bbox_min": (lo, ref_lo),
        "solids": (len(shape.solids()), len(ref.solids())),
    }
    ok = abs(vol - ref_vol) <= vol_tol * ref_vol
    ok = ok and all(abs(a - b) <= bbox_tol for a, b in zip(size, ref_size, strict=True))
    if check_position:
        ok = ok and all(abs(a - b) <= bbox_tol for a, b in zip(lo, ref_lo, strict=True))
    return ok, report
