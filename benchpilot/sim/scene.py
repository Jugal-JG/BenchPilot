"""Builds the MuJoCo model of the bench. ALL SIZES ARE SIMULATION NUMBERS (see layout.py).

Starts from MuJoCo Menagerie's SO-101 scene (arm + floor + light), unmodified on
disk, and adds: the OT-2 (open-front enclosure, deck with all 12 slots outlined,
corner clips around slot 1), the plate hotel, the plate reader with a sliding
tray, and the 96-well plate itself (a free body with 96 well markers).

Collision groups (MuJoCo contype/conaffinity bits):
  bit 1: the arm.   bit 2: the plate.   the bench collides with both.
  The arm and the plate do NOT collide with each other: the plate is carried by
  a weld constraint ("weld carry"), not by friction between the jaws.
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from . import layout as L

ROOT = Path(__file__).resolve().parents[2]
SO101_SCENE = ROOT / "sim" / "menagerie" / "robotstudio_so101" / "scene.xml"

ARM, PLATE, BENCH = 1, 2, 3  # collision bits

GREY = [0.75, 0.76, 0.78, 1]
DARK = [0.25, 0.27, 0.30, 1]
OT2_FRAME = [0.85, 0.86, 0.88, 0.35]  # see-through so the deck is visible
DECK = [0.55, 0.57, 0.60, 1]
CLIP = [0.20, 0.45, 0.85, 1]
PLATE_RGBA = [0.92, 0.93, 0.95, 1]
WELL_EMPTY = [0.80, 0.82, 0.85, 1]


def _quat_yaw(yaw: float) -> list[float]:
    return [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]


def _box(body, name, center, half, rgba, bits=BENCH, quat=None):
    g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, name=name, pos=list(center), size=list(half), rgba=list(rgba))
    g.contype = g.conaffinity = bits
    if quat is not None:
        g.quat = quat
    return g


def _clips(body, prefix, cx, cy, seat_z, yaw, rgba=CLIP):
    """Four L-shaped corner clips around a 128 x 86 mm nest, rotated by yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = L.NEST_X / 2 + L.CLIP_GAP, L.NEST_Y / 2 + L.CLIP_GAP
    t, l = L.CLIP_T / 2, L.CLIP_L / 2
    z = seat_z + L.CLIP_H / 2
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        # in nest frame: one bar along x, one along y, just outside the nest
        for j, (lx, ly, half) in enumerate([
            (sx * (hx - l), sy * (hy + t), (l, t, L.CLIP_H / 2)),
            (sx * (hx + t), sy * (hy - l), (t, l, L.CLIP_H / 2)),
        ]):
            wx, wy = cx + c * lx - s * ly, cy + s * lx + c * ly
            _box(body, f"{prefix}_clip{i}{j}", (wx, wy, z), half, rgba, quat=_quat_yaw(yaw))


def build_spec() -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(SO101_SCENE))
    spec.modelname = "benchpilot_bench"
    spec.visual.global_.offwidth = 1280  # room for off-screen snapshots
    spec.visual.global_.offheight = 960
    wb = spec.worldbody
    spec.geom("floor").contype = BENCH
    spec.geom("floor").conaffinity = BENCH
    spec.body("base").pos = [0, 0, L.ARM_BASE_Z]
    ped = wb.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name="arm_pedestal", pos=[0, 0, L.ARM_BASE_Z / 2 - 0.0005],
                      size=[0.04, L.ARM_BASE_Z / 2 - 0.0005, 0], rgba=DARK)  # a round post under the arm
    ped.contype = ped.conaffinity = BENCH

    # --- OT-2 -----------------------------------------------------------------
    ot2 = wb.add_body(name="ot2")
    (ex0, ex1), (ey0, ey1) = L.ENCLOSURE_DECK_X, L.ENCLOSURE_DECK_Y
    # deck x maps to world -y, deck y to world +x
    wx0, wy1 = L.deck_to_world(ex0, ey0)  # front-left corner (world: smallest x, largest y)
    wx1, wy0 = L.deck_to_world(ex1, ey1)  # back-right corner
    cxe, cye = (wx0 + wx1) / 2, (wy0 + wy1) / 2
    hx, hy, W = (wx1 - wx0) / 2, (wy1 - wy0) / 2, L.WALL_T / 2
    _box(ot2, "ot2_base", (cxe, cye, L.DECK_Z / 2), (hx, hy, L.DECK_Z / 2), DECK)
    _box(ot2, "ot2_wall_left", (cxe, wy1 - W, L.ENCLOSURE_H / 2), (hx, W, L.ENCLOSURE_H / 2), OT2_FRAME)
    _box(ot2, "ot2_wall_right", (cxe, wy0 + W, L.ENCLOSURE_H / 2), (hx, W, L.ENCLOSURE_H / 2), OT2_FRAME)
    _box(ot2, "ot2_wall_back", (wx1 - W, cye, L.ENCLOSURE_H / 2), (W, hy, L.ENCLOSURE_H / 2), OT2_FRAME)
    _box(ot2, "ot2_roof", (cxe, cye, L.ENCLOSURE_H - W), (hx, hy, W), OT2_FRAME)
    _box(ot2, "ot2_gantry", (wx0 + 0.25, cye, 0.42), (0.02, hy - 2 * W, 0.02), DARK, bits=0)
    _box(ot2, "ot2_pipette", (wx0 + 0.25, cye + 0.10, 0.34), (0.025, 0.02, 0.06), DARK, bits=0)
    # every deck slot outlined (visual only), slot labels from Opentrons' deck definition
    for sid, (x0, y0, w, d) in L.ot2_slots().items():
        sx, sy = L.deck_to_world(x0 + w / 2, y0 + d / 2)
        g = _box(ot2, f"deck_slot_{sid}", (sx, sy, L.DECK_Z + 0.0004), (d * L.MM / 2, w * L.MM / 2, 0.0004),
                 [0.45, 0.47, 0.50, 1] if sid != "1" else [0.35, 0.55, 0.80, 1], bits=0)
    slot1 = L.nests()["ot2_slot_1"]
    _clips(ot2, "slot1", slot1.x, slot1.y, L.DECK_Z, slot1.yaw)

    # --- plate hotel: a tower of shelves; the arm uses the open top nest ------------
    hotel = wb.add_body(name="hotel")
    h = L.nests()["hotel"]
    for k, z in enumerate((0.0, 0.020, 0.040)):  # lower shelves, each with a stored plate (visual)
        _box(hotel, f"hotel_shelf{k}", (h.x, h.y, z + 0.002), (0.075, 0.050, 0.002), GREY)
    for k, z in enumerate((0.004, 0.024)):
        _box(hotel, f"hotel_stored_plate{k}", (h.x, h.y, z + 0.007), (L.PLATE_X / 2, L.PLATE_Y / 2, 0.007),
             [0.85, 0.86, 0.9, 1], bits=0)
    for k, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        _box(hotel, f"hotel_post{k}", (h.x + sx * 0.073, h.y + sy * 0.048, h.seat_z / 2), (0.003, 0.003, h.seat_z / 2), DARK)
    _box(hotel, "hotel_top", (h.x, h.y, h.seat_z - 0.002), (0.075, 0.050, 0.002), GREY)
    _clips(hotel, "hotel", h.x, h.y, h.seat_z, h.yaw)

    # --- plate reader: housing + a tray that slides along y -------------------------
    r = L.nests()["reader_tray"]
    reader = wb.add_body(name="reader")
    hx_r, hy_r, hz_r = 0.09, 0.10, 0.065
    housing_cy = r.y - L.READER_TRAY_TRAVEL - 0.03
    _box(reader, "reader_housing", (r.x, housing_cy, hz_r), (hx_r, hy_r, hz_r), [0.20, 0.35, 0.30, 1], bits=0)
    _box(reader, "reader_stand", (r.x, r.y, (r.seat_z - 0.006) / 2), (0.07, 0.05, (r.seat_z - 0.006) / 2), DARK)
    tray = wb.add_body(name="reader_tray", pos=[r.x, r.y, 0])
    j = tray.add_joint(name="reader_tray_slide", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                       range=[-L.READER_TRAY_TRAVEL, 0])
    j.damping = [5.0, 0.0, 0.0]  # MuJoCo 4.x stores damping as a 3-vector; first entry is the linear damping
    tp = _box(tray, "reader_tray_plate", (0, 0, r.seat_z - 0.002), (0.068, 0.047, 0.002), [0.3, 0.3, 0.32, 1])
    tp.mass = 0.5  # [approx] a tray with its slide carriage
    _clips(tray, "tray", 0.0, 0.0, r.seat_z, r.yaw)
    act = spec.add_actuator(name="reader_tray", target="reader_tray_slide", trntype=mujoco.mjtTrn.mjTRN_JOINT)
    act.set_to_position(kp=400, kv=40)
    act.ctrlrange = [-L.READER_TRAY_TRAVEL, 0]

    # --- the plate --------------------------------------------------------------
    plate = wb.add_body(name="plate", pos=[h.x, h.y, h.plate_center_z + 0.0005], quat=_quat_yaw(h.yaw))
    plate.add_freejoint(name="plate_free")
    g = _box(plate, "plate_body", (0, 0, 0), (L.PLATE_X / 2, L.PLATE_Y / 2, L.PLATE_Z / 2), PLATE_RGBA, bits=PLATE)
    g.mass = L.PLATE_MASS
    g.friction = [0.8, 0.005, 0.0001]
    for name, (wx, wy, dia) in L.plate_wells().items():
        wg = plate.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name=f"well_{name}", pos=[wx, wy, L.PLATE_Z / 2],
                            size=[dia / 2, 0.0004, 0], rgba=WELL_EMPTY)
        wg.contype = wg.conaffinity = 0
        wg.mass = 0
    plate.add_site(name="plate_center", pos=[0, 0, 0])

    # arm geoms collide only with the bench, not the plate
    for geom in spec.geoms:
        if geom.name.startswith(("plate", "well_")) or geom.contype == 0:
            continue
        body = geom.parent.name
        if body in {"world", "ot2", "hotel", "reader", "reader_tray"}:
            continue
        geom.contype = geom.conaffinity = ARM

    # weld carry: holds the plate rigidly to the gripper while switched on
    eq = spec.add_equality(name="carry", type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                           name1="gripper", name2="plate")
    eq.active = False
    eq.solref = [0.004, 1]

    # cameras for snapshots
    wb.add_camera(name="overview", pos=[-0.55, -0.55, 0.55], xyaxes=[0.707, -0.707, 0, 0.35, 0.35, 0.87])
    wb.add_camera(name="front", pos=[-0.60, 0.0, 0.32], xyaxes=[0, -1, 0, 0.45, 0, 0.89])
    return spec


def build_model() -> mujoco.MjModel:
    return build_spec().compile()


def write_xml(path: Path) -> None:
    """Save the assembled bench as one MJCF file (for inspection; the code builds it fresh each time)."""
    path.write_text(build_spec().to_xml(), encoding="utf-8")
