"""build123d builder of the forearm_roll home sensor's carrier (lib/forearm/params.py RollHomeParams;
parts/joints/roll_home_carrier), in the module frame of forearm_roll_drive: the KY-003's plate behind the roll shaft, a
leg back and down inside the bay's bore to its foot, which stands on the bore's floor. Imported explicitly by the part,
so importing lib.forearm never pulls in OCCT."""
from __future__ import annotations

import build123d as bd

from lib.datum import to_location
from lib.forearm.params import DEFAULT, ForearmConfig
from lib.forearm.roll import FAR, back_point, home_board_points, home_sensor_frame, home_strip_x, teardrop_along
from lib.geom import box, cylinder, hull_solid, single_solid
from lib.units import NUDGE


def knee_points(cfg: ForearmConfig = DEFAULT) -> list[tuple[float, float, float]]:
    """The leg's foot's top, as module points: the leg's x span (home_strip_x) over knee_s along the rear face, plate_t
    thick up to knee_depth in from it (roll.py back_point) - inside the bay's bore."""
    h = cfg.drive.home
    return [back_point(x, s, dd, cfg) for x in home_strip_x(cfg) for s in h.knee_s for dd in (h.knee_depth - h.plate_t, h.knee_depth)]


def build_home_carrier(cfg: ForearmConfig = DEFAULT):
    """The carrier, one solid in the module frame (RollHomeParams): the board's plate under the KY-003's sensor end
    (the leg's x span - plate_x with the chip at strip_deg -, plate_w, plate_t) with its 2 M2 teardrop holes (peaks toward
    +X: up as it prints on its -X side) and the slot under the chip's leads' tails, a pocket under each M2's head; the
    leg - the hull of the plate's lower edge and the foot's top (knee_points) -; the foot, straight down from it to the
    bay's bore - the leg and the foot both kept inside the bore, so the foot's underside is the bore's own curve (it
    stands on the floor). Every part of it spans the leg's x (home_strip_x): one flat -X side to print on."""
    d, h = cfg.drive, cfg.drive.home
    frame = home_sensor_frame(cfg)
    sensor = to_location(frame)
    x0, x1 = home_strip_x(cfg)
    px = (x0 - frame[0][0], x1 - frame[0][0])   # the plate along the KY-003's x: the leg's span, plate_x itself while
    #                                             home_deg is strip_deg
    plate = sensor * box(px, (-h.plate_w / 2.0, h.plate_w / 2.0), (-h.plate_t, 0.0))
    edge = [sensor * bd.Location((x, y, z)) for x in px for y in (-h.plate_w / 2.0, -h.plate_w / 2.0 + h.plate_t)
            for z in (-h.plate_t, 0.0)]
    knee = knee_points(cfg)
    bay = cylinder(d.bay_r, 2.0 * FAR, z0=-FAR)                  # the bay's bore: the leg and the foot inside it, on its floor
    leg = hull_solid([(p.position.X, p.position.Y, p.position.Z) for p in edge] + knee) & bay
    foot = hull_solid(knee + [(x, -d.bay_r - 1.0, z) for x, _y, z in knee]) & bay
    body = plate + leg + foot
    rx0, rx1, rlen, rdepth = h.lead_relief
    body = body - sensor * box((rx0, rx1), (-rlen / 2.0, rlen / 2.0), (-rdepth, NUDGE))
    head_r, head_h = h.board_screw.head_dia / 2.0 + h.head_clear, h.board_screw.head_h + h.head_clear
    for x, y in home_board_points(cfg):
        body = body - sensor * cylinder(head_r, head_h + h.head_seat, (x, y), z0=-h.plate_t - head_h)
        start = (sensor * bd.Location((x, y, -h.plate_t - 1.0))).position
        body = body - teardrop_along((start.X, start.Y, start.Z), (0.0, 0.0, 1.0), h.board_hole_dia / 2.0, h.plate_t + 2.0, (1.0, 0.0, 0.0))
    return single_solid(body)
