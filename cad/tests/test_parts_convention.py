"""The `@step` model convention, enforced automatically for every parts/<group>/<name>.py.

Auto-discovers parts exactly like the assemblies do (parts.names(): every module under a group
package that does not start with '_') and checks each honours the cad `@step` contract: importable
with no side effects, ONE `@step(out="<name>.step") def <name>()` model named after the file whose one output
is the sibling STEP, whose body (parts.build(name) - never the model itself, that would start a
build) returns a valid, non-empty, labelled shape, plus the wrapper / designed / native / measured / no-reference / COTS
metadata this repo adds. New parts are covered the moment they land.
"""
import pytest

import parts
from lib import manifest as M
from lib import reference as R
from lib.datum import IDENTITY
from tests import built
from tests.source_checks import runs_its_model

PART_NAMES = parts.names()

# Parts that are DELIBERATELY several disjoint solids (multi-body SolidWorks parts / vendor
# files): name -> expected solid count. Everything else must be exactly one solid.
MULTI_BODY = {
    "gt2_pulley_20t": 3,
    "mg996r_servo": 4,
    "nema17_pancake": 11,
    "nema17_40mm": 2,       # body + D-shaft (the kit export split by tools/reference/split_mks_motor.py)
    "mks_servo42d": 13,     # PCB (4) + cover + 4 standoffs + 4 M3x30 - the kit's board half, one piece per occurrence
    "nema17_48mm": 7,       # the drive motor: front plate, housing, back plate, 2 bearings, connector, rotor + shaft (composed by the same tool)
    "mks_servo57d_76mm": 16,   # motor + rear plate + cover + PCB and the board's parts that show (tools/reference/trim_mks_servo57d.py)
    # cycloidal drive fastener / pin patterns (one compound per pattern)
    "cycloidal_ring_pins": 21,
    "cycloidal_output_pins": 4,
    "cycloidal_motor_bolts": 4,
    "cycloidal_housing_bolts": 6,
    "cycloidal_housing_nuts": 6,
    # the 90T pulley bolts of the elbow and the wrist (lib/mounts.py FASTENER_MOUNTS)
    "elbow_pulley_screws": 4,
    "elbow_pulley_nuts": 4,
    "wrist_pulley_screws": 4,
    "wrist_pulley_nuts": 4,
    # ... and of the base_yaw joint
    "yaw_pulley_screws": 4,
    "yaw_pulley_nuts": 4,
    # the screws + nuts that hold the drive in j1_coupler's fork (lib/mounts.py FORK_MOUNTS)
    "fork_hub_screws": 4,
    "fork_hub_nuts": 4,
    "fork_foot_screws": 2,
    "fork_foot_nuts": 2,
    "fork_sleeve_screws": 3,
    "fork_sleeve_nuts": 3,
    # the screws + nuts that hold j1_coupler on its plate (lib/mounts.py SPLIT_MOUNTS)
    "coupler_plate_screws": 4,
    "coupler_plate_nuts": 4,
    "wall_bracket_screws": 3,
    "wall_bracket_nuts": 3,
    # the base motor mount's M4 screws + nuts (lib/mounts.py BASE_MOUNTS)
    "base_motor_mount_screws": 4,
    "base_motor_mount_nuts": 4,
    # the base's tower's M4 bolts + nuts (lib/mounts.py BASE_TOWER_MOUNTS)
    "base_tower_bolts": 7,
    "base_tower_nuts": 7,
    # the elbow, wrist and base_yaw motors' M3 screws (lib/mounts.py MOTOR_SCREW_MOUNTS), the roll motor's (its drive's row)
    "elbow_motor_screws": 4,
    "elbow_gearbox_screws": 4,
    "gt2_pulley_20t_8mm": 3,
    "wrist_motor_screws": 4,
    "roll_motor_screws": 4,
    "yaw_motor_screws": 4,
    # the forearm roll rotor's clamp, through the forearm wall: its M4 screws + nuts (its drive's rows)
    "roll_clamp_screws": 4,
    "roll_clamp_nuts": 4,
    # the wrist roll's: the pancake's M3 and the rotor's M4 screws + nuts (its drive's rows)
    "wrist_roll_motor_screws": 4,
    "wrist_roll_clamp_screws": 4,
    "wrist_roll_clamp_nuts": 4,
    # the gripper's: a rack's M3 screws + nuts (one set per jaw), the tab screws' and the cage's + nuts (its module's rows)
    "gripper_rack_screws": 2,
    "gripper_rack_nuts": 2,
    "gripper_tab_screws": 4,
    "gripper_tab_nuts": 4,
    "gripper_cage_screws": 4,
    "gripper_cage_nuts": 4,
    # the roll frame's back panel's magnets: a pair at each of its 4 points (its drive's row)
    "roll_back_magnets": 8,
    # the wrist frame's back panel's magnets, likewise (its drive's row)
    "wrist_back_magnets": 8,
    # the KY-003 hall module: the board, the chip (body + leads), the header (housing + pins) - one piece to buy
    "ky003_hall_sensor": 3,
    # the base_yaw home sensor's bracket's fasteners (modelled, not placed): its M3s and their nuts, the board's M2s
    "yaw_home_screws": 2,
    "yaw_home_nuts": 2,
    "yaw_home_board_screws": 2,
    "yaw_home_board_nuts": 2,
    # the shoulder_pitch home sensor's board's M2s and their nuts (lib/mounts.py SHOULDER_HOME_MOUNTS)
    "shoulder_home_board_screws": 2,
    "shoulder_home_board_nuts": 2,
    # the elbow_pitch home sensor's board's M2s and their nuts (lib/mounts.py ELBOW_HOME_MOUNTS)
    "elbow_home_board_screws": 2,
    "elbow_home_board_nuts": 2,
    # the wrist_pitch home sensor's board's M2s and their nuts (lib/mounts.py WRIST_HOME_MOUNTS)
    "wrist_home_board_screws": 2,
    "wrist_home_board_nuts": 2,
    "roll_home_board_screws": 2,
    "roll_home_board_nuts": 2,
    "wrist_roll_home_board_screws": 2,
    "wrist_roll_home_board_nuts": 2,
}


def test_some_parts_were_discovered():
    assert PART_NAMES, "no parts discovered under parts/"


def test_naming_map_matches_part_files():
    expected = set(R.CUSTOM) | set(R.COTS) | set(R.NO_REFERENCE) | set(R.DESIGNED) | set(R.NATIVE) | set(R.MEASURED)
    kept = set(R.CUSTOM) | set(R.COTS) | set(R.DESIGNED) | set(R.NATIVE) | set(R.MEASURED)
    assert not set(R.NO_REFERENCE) & kept, "a part keeps a reference (or a measured export) or none (NO_REFERENCE), not both"
    assert set(PART_NAMES) == expected, (
        f"parts/ and lib/reference.py disagree: only in parts/: {set(PART_NAMES) - expected}; "
        f"only in the map: {expected - set(PART_NAMES)}"
    )


def test_cycloidal_group_is_the_drive():
    """parts/cycloidal/ holds exactly the drive's parts: the port's (their references live in reference/cycloidal/) and
    the ones designed here since, which keep no reference (lib/reference.py NO_REFERENCE)."""
    since = {n for n in R.NO_REFERENCE if n.startswith("cycloidal_")}
    assert since == {"cycloidal_shell_ring"}
    assert {n for n, g in parts.GROUPS.items() if g == "cycloidal"} == R.CYCLOIDAL_PARTS | since
    assert set(parts.GROUPS.values()) == {"base", "joints", "wrist", "gripper", "cycloidal"}


@pytest.mark.parametrize("name", PART_NAMES)
def test_part_declares_its_contract(name):
    """Fast: metadata only, no geometry."""
    mod = parts.load(name)
    assert not hasattr(mod, "gen_step"), f"parts.{name}: gen_step() is the pre-0.5 convention - decorate `def {name}()` with @step"
    m = parts.model(name)   # raises unless a model `def <name>()` exists
    assert m.__name__ == name
    assert [(o.kind, o.out) for o in m.outputs] == [("step", f"{name}.step")], (
        f"parts.{name}: one output, `@step(out=\"{name}.step\")` - the sibling parts/<group>/{name}.step")
    assert runs_its_model(parts.source_of(name), name), (
        f"parts.{name}: the file must end with `if __name__ == \"__main__\": {name}()` - without it `./cadtool gen` builds nothing")
    unplaced = getattr(mod, "UNPLACED", None)
    assert unplaced is None or (isinstance(unplaced, str) and unplaced.strip()), (
        f"{name}.UNPLACED must say why no assembly places it yet (parts/AGENTS.md \"Modelled, not placed yet\")")
    if name in R.NO_REFERENCE:
        # designed here, no reference: its own tests hold its numbers (parts/AGENTS.md Part states); a purchased one's
        # envelope is its geometry - no vendor file either
        assert name not in M.read()["parts"] and not R.path_of(name).exists(), (
            f"{name} keeps no reference - no reference file and no manifest entry")
        assert not hasattr(mod, "REFERENCE_BUILD"), f"{name} keeps no reference - nothing to match a LEGACY build to"
        if getattr(mod, "COTS", False):
            assert not hasattr(mod, "REFERENCE") and not mod.VENDOR_STEP.exists(), f"{name}: an envelope, no vendor file"
        else:
            assert getattr(mod, "REFERENCE", "unset") is None and getattr(mod, "CONVERTED", None) is True, (
                f"{name} keeps no reference - REFERENCE = None, CONVERTED = True")
    if getattr(mod, "COTS", False):
        assert name in R.COTS or name in R.NO_REFERENCE, f"{name} declares COTS but is not in lib.reference.COTS / NO_REFERENCE"
        mass = getattr(mod, "MASS_G", None)
        assert isinstance(mass, (int, float)) and mass > 0, f"COTS part {name} must set MASS_G > 0"
        assert mod.VENDOR_STEP == R.VENDOR_DIR / f"{name}.step", f"{name}.VENDOR_STEP must be vendor/{name}.step"
        spec, qty = getattr(mod, "PURCHASE_SPEC", None), getattr(mod, "PURCHASE_QTY", None)
        assert isinstance(spec, str) and spec.strip(), f"COTS part {name} must set PURCHASE_SPEC (what to order - tools/bom.py)"
        assert isinstance(qty, int) and qty >= 1, f"COTS part {name} must set PURCHASE_QTY (pieces per occurrence)"
        assert isinstance(getattr(mod, "PURCHASE_NOTE", ""), str)
        if name in MULTI_BODY and (name.startswith("cycloidal_") or name.endswith(("_screws", "_nuts"))):
            # a fastener / pin pattern: one piece per solid (not a multi-body vendor motor)
            assert qty == MULTI_BODY[name], f"{name}.PURCHASE_QTY {qty} != its {MULTI_BODY[name]} solids"
    else:
        assert not any(hasattr(mod, a) for a in ("PURCHASE_SPEC", "PURCHASE_QTY", "PURCHASE_NOTE")), (
            f"{name} is printed (no COTS = True) but declares PURCHASE_* - it would never reach the buy list")
        assert name in R.CUSTOM or name in R.DESIGNED or name in R.NATIVE or name in R.MEASURED or name in R.NO_REFERENCE, (
            f"{name} is not in lib.reference.CUSTOM / DESIGNED / NATIVE / MEASURED / NO_REFERENCE (and not COTS)")
        if name in R.NO_REFERENCE:
            pass   # checked above
        elif name in R.MEASURED:
            # a measured conversion keeps no reference: its own tests hold the export's numbers (parts/AGENTS.md)
            assert getattr(mod, "REFERENCE", "unset") is None, f"{name} is a measured conversion - REFERENCE must be None"
            assert getattr(mod, "CONVERTED", None) is True, f"{name} is a measured conversion - CONVERTED must be True"
            assert not hasattr(mod, "REFERENCE_BUILD"), f"{name} is a measured conversion - nothing to match a LEGACY build to"
            assert name not in M.read()["parts"] and not R.path_of(name).exists(), (
                f"{name} is a measured conversion - no reference file and no manifest entry")
        else:
            assert getattr(mod, "REFERENCE", None) == name, f"{name}.REFERENCE must name reference/<origin>/{name}.step"
            assert isinstance(getattr(mod, "CONVERTED", None), bool), f"{name} must declare CONVERTED = True/False"
            if name in R.NATIVE:
                assert mod.CONVERTED is True, f"{name} is native build123d - CONVERTED must be True"
            assert R.path_of(mod.REFERENCE).exists(), (
                f"missing {R.path_of(name)} (run tools/reference/import_solidworks.py, tools/cycloidal/import_cadquery.py "
                f"or, for a native part, tools/reference/import_native.py)")
            if hasattr(mod, "REFERENCE_BUILD"):
                assert mod.CONVERTED is True and callable(mod.REFERENCE_BUILD), f"{name}.REFERENCE_BUILD is for a converted part's LEGACY build"


@pytest.mark.slow
@pytest.mark.parametrize("name", PART_NAMES)
def test_part_builds_valid_labelled_geometry(name):
    shape = built.part(name)
    assert shape is not None, f"{name}() returned None"
    assert shape.label == name, f"{name} must label its result with its own name, got {shape.label!r}"
    assert shape.is_valid, f"{name} built an invalid shape"
    assert R.solid_volume(shape) > 0, f"{name} built an empty/zero-volume shape"
    got, expected = len(shape.solids()), MULTI_BODY.get(name, 1)
    assert got == expected, (
        f"{name} built {got} disjoint solids, expected {expected}. A stray solid usually means a "
        f"cutter helper leaked geometry into the active BuildPart; if this part is intentionally "
        f"multi-body, register it in MULTI_BODY."
    )


@pytest.mark.slow
@pytest.mark.parametrize("name", PART_NAMES)
def test_part_survives_a_bintools_round_trip(name):
    """cad keeps every part as BinTools BREP bytes (format VERSION_4: its document cache, and the wire its STEP
    reader hands a build) and reads them back. OCCT 7.8.1's reader mis-framed those streams for 11 of our parts
    (the reason this project left OCP 7.8) - this locks that the kernel in use round-trips every part."""
    import io

    import build123d as bd
    from OCP.BinTools import BinTools, BinTools_FormatVersion
    from OCP.TopoDS import TopoDS_Shape

    shape = built.part(name)
    stream = io.BytesIO()
    BinTools.Write_s(shape.wrapped, stream, False, False, BinTools_FormatVersion.BinTools_FormatVersion_VERSION_4)
    topo = TopoDS_Shape()
    BinTools.Read_s(topo, io.BytesIO(stream.getvalue()))
    back = bd.Compound(topo)
    assert not topo.IsNull() and back.is_valid and len(back.solids()) == len(shape.solids())
    assert abs(R.solid_volume(back) - R.solid_volume(shape)) < 1e-6 * max(1.0, R.solid_volume(shape))


COTS_PARTS = [n for n in PART_NAMES if n in R.COTS]


@pytest.mark.parametrize("name", COTS_PARTS)
def test_cots_envelope_tracks_reference_bbox(name):
    """The fallback envelope must occupy the vendor geometry's bounding box (same frame) - the REFERENCE_BUILD's,
    for a part that has left its reference (the drive's housing fasteners: the port's pattern)."""
    mod = parts.load(name)
    entry = M.read()["parts"][name]
    env = getattr(mod, "REFERENCE_BUILD", mod._envelope)()
    assert env.is_valid
    for got, exp in ((R.bbox_min(env), entry["bbox_min"]), (R.bbox_size(env), entry["bbox_size"])):
        assert all(abs(g - e) <= 0.05 for g, e in zip(got, exp, strict=True)), f"{name} envelope {got} vs reference {exp}"


COTS_FRAME_TOL_MM = 1.5   # catalog models differ slightly from the SolidWorks re-exports


def _vendor_differs(name: str) -> bool:
    """A vendor file the frame check can tell from the reference: one that is not the reference file itself
    (manifest same_as_reference), or one moved by VENDOR_TO_REF. With no vendor file the envelope is the geometry
    (test_cots_envelope_tracks_reference_bbox)."""
    vendor = M.read()["parts"][name].get("vendor")
    return vendor is not None and (not vendor["same_as_reference"] or parts.load(name).VENDOR_TO_REF != IDENTITY)


VENDOR_PARTS = [n for n in COTS_PARTS if _vendor_differs(n)]


@pytest.mark.slow
@pytest.mark.parametrize("name", VENDOR_PARTS)
def test_cots_vendor_matches_reference_frame(name):
    """The vendor geometry (after VENDOR_TO_REF) must occupy the SolidWorks reference's bounding
    box - guards the re-orientation of a swapped-in step.parts model."""
    shape = built.part(name)
    ref = R.load(name)
    for got, exp, what in (
        (R.bbox_min(shape), R.bbox_min(ref), "bbox min"),
        (R.bbox_size(shape), R.bbox_size(ref), "bbox size"),
    ):
        assert all(abs(g - e) <= COTS_FRAME_TOL_MM for g, e in zip(got, exp, strict=True)), (
            f"{name} vendor geometry {what} {got} vs reference {exp} (tol {COTS_FRAME_TOL_MM} mm) - "
            f"set VENDOR_TO_REF in parts/{name}.py"
        )
