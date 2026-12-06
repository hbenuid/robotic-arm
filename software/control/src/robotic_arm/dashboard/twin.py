"""The Twin tab's server side: the arm's model and meshes for the page, and the tip from the motors' angles.

The page (static/twin.js) draws the arm from `page_model()` and the motor cards' `twin` angles (Bench.twin_view); the
tip it shows is `tip()`, worked out here by `kinematics.forward`. The model is read once, at the first call, from the
repo's cad/robot/arm.urdf: a dashboard installed without the repo has no Twin, and says why.
"""

from __future__ import annotations

from functools import cache
from pathlib import Path
from typing import Any

from robotic_arm import kinematics

TIP_LINK = "tool0"   # the URDF's tool frame: between the jaws, at their tips


@cache
def _load() -> kinematics.Model | str:
    """The model, or why there is none."""
    try:
        return kinematics.load()
    except (OSError, ValueError) as e:
        return f"no model of the arm: {e}"


def model() -> kinematics.Model | None:
    m = _load()
    return m if isinstance(m, kinematics.Model) else None


def page_model() -> dict[str, Any]:
    """What /api/twin sends: the model (metres, radians; each mesh by its file name, served at /mesh/<name>), or why
    there is none."""
    m = _load()
    if isinstance(m, str):
        return {"ok": False, "error": m}
    return {"ok": True, "tip_link": TIP_LINK, **m.to_json()}


def mesh_file(name: str) -> Path | None:
    """The mesh file the page asks for by name: only a mesh the model names, else None."""
    m = model()
    return None if m is None else m.meshes().get(name)


def angles(cards: list[dict[str, Any]], *, target: bool = False) -> dict[str, float]:
    """Each joint's angle from the motor cards (the first card of a joint that has one): the measured angle, or with
    `target` the move under way's target where there is one. A joint with no card or no angle is left out (0)."""
    out: dict[str, float] = {}
    for card in cards:
        t = card.get("twin") or {}
        deg = t.get("target_deg") if target and t.get("target_deg") is not None else t.get("deg")
        if deg is not None and card["joint"] not in out:
            out[card["joint"]] = deg
    return out


def tip(cards: list[dict[str, Any]]) -> dict[str, Any] | None:
    """The tool frame's place in the base's frame (on its bottom face, at the base_yaw axis), mm: `tip_mm` at the
    measured angles, `target_tip_mm` at the targets of the moves under way (None while none is). None without a
    model."""
    m = model()
    if m is None:
        return None
    def mm(values: dict[str, float]) -> list[float]:
        return [round(v * 1000.0, 1) for v in kinematics.position(m, values, TIP_LINK)]

    now, goal = angles(cards), angles(cards, target=True)
    return {"tip_mm": mm(now), "target_tip_mm": None if goal == now else mm(goal)}
