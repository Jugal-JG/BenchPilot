"""Builds the MuJoCo model of the bench. ALL SIZES ARE SIMULATION NUMBERS (see layout.py).

Starts from MuJoCo Menagerie's SO-101 scene (arm + floor + light), unmodified on
disk, and adds: the OT-2 (open-front enclosure, deck with all 12 slots outlined,
corner clips around slot 1), the plate hotel, the plate reader with a sliding
tray, and the 96-well plate itself (a free body with 96 well markers).

Collision groups (MuJoCo contype/conaffinity bits):
  bit 1: the arm.   bit 2: the plate.   the bench collides with both.
  The arm and the plate collide too (milestone 5 review): the jaws close until they
  touch the plate's sides, so the drawn jaws no longer sink into the plate.

Milestone 12: the plate is carried by friction alone (no weld). What that took:
  * finger pads: the SO-101's jaws, opened to the plate's 85 mm, met only the top
    1-2 mm of its sides, and squeezing harder pushed a jaw up over the plate's edge.
    Each jaw gets a flat rubber pad (a "longer finger") that reaches down the plate's
    side, from 3.5 to 12 mm above the surface it sits on, square to the side when the
    jaws close on the plate's short side (across its 85 mm);
  * a grip force limit on the gripper motor (GRIP_TORQUE), like a servo's current
    limit: the jaws close past the plate and stop on it with a set force;
  * the plate's friction decides every contact it makes (geom priority), so the
    plate's friction setting (PLATE_FRICTION) is what a slip test changes.

Every part that would be solid in reality is collidable. Parts that stay drawn-only
(contype 0), each with its reason:
  * deck_slot_*: the slot outlines painted on the OT-2 deck, not raised parts
  * well_*: the 96 well markers on top of the plate; the plate's box is its solid shape
  * the arm's drawn meshes (group 2): the arm collides with its own simpler shapes
    (boxes, spheres and two convex jaw meshes), as in MuJoCo Menagerie's model.
    The overlap tests (benchpilot/sim/clearance.py) check the drawn meshes as well.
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
# [layout] contact stiffness for the plate and the jaws: MuJoCo's default (0.02 s) lets a jaw
# pushing at the gripper's full force sink ~1.5 mm into the plate; 0.01 s (the stiffest that stays
# stable at the 5 ms physics step) keeps that under 0.5 mm.
CONTACT_SOLREF = [0.01, 1.0]
# [layout] milestone 12 friction grip, all simulation numbers:
PLATE_FRICTION = 0.8  # [approx] sliding friction, plate against rubber pads and the bench (polystyrene)
GRIP_TORQUE = 0.35  # N*m: the gripper motor's force limit; ~5 N of squeeze at the pads (sim)
PAD_HALF = (0.008, 0.002, 0.00425)  # half sizes (m): 16 mm along the plate's side, 4 mm thick, 8.5 mm tall
# Each pad in its jaw's own frame: (position, quaternion). Found once with the arm at the hotel's
# grasp pose and the jaws at the plate: square to the plate's side, 3.5-12 mm above the surface the
# plate sits on, and standing 1 mm proud of the jaw's own parts, so only the pads touch the plate.
# (Without that 1 mm, the curved moving jaw still met the plate's top edge at a slant and wedged it
# up: the plate stayed held with almost no friction, so a slipping plate could not be tested.)
FIXED_PAD = ([-0.00598, -0.00053, -0.10751], [0.69659, 0.11667, -0.13076, -0.69574])
MOVING_PAD = ([-0.01446, -0.07652, 0.01891], [-0.31499, 0.63911, 0.31818, 0.62536])
PAD_RGBA = [0.15, 0.15, 0.17, 1]

# Centrifuge setup (layout.py): joint names and the rotor's physics [approx], simulation numbers
RAIL_JOINT = "arm_rail"
ROTOR_JOINT = "centrifuge_spin"
LID_JOINT = "centrifuge_lid"
CENTRIFUGE_TORQUE = 1.5  # N*m: the rotor motor's torque limit
ROTOR_DAMPING = 2e-4  # N*m per rad/s: air drag and bearing loss
ROTOR_FRICTION = 0.04  # N*m: bearing friction; with the drag, a cut motor coasts down from 1000 rpm in ~15 s
# every body that is part of the bench (not the arm, not the plate)
BENCH_BODIES = frozenset({"world", "ot2", "hotel", "reader", "reader_tray",
                          "centrifuge", "centrifuge_rotor", "centrifuge_lid"})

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


def build_spec(setup: str = "standard") -> mujoco.MjSpec:
    """The bench model. setup "standard": milestones 4-12. setup "centrifuge": the same bench,
    plus the arm's rail and the centrifuge (layout.py says why the rail)."""
    L.check_setup(setup)
    spec = mujoco.MjSpec.from_file(str(SO101_SCENE))
    spec.modelname = "benchpilot_bench" if setup == "standard" else f"benchpilot_bench_{setup}"
    spec.visual.global_.offwidth = 1280  # room for off-screen snapshots
    spec.visual.global_.offheight = 960
    wb = spec.worldbody
    spec.geom("floor").contype = BENCH
    spec.geom("floor").conaffinity = BENCH
    spec.body("base").pos = [0, 0, L.ARM_BASE_Z]
    # a round post under the arm; its top stops just under the arm base's mesh, which reaches
    # 2.4 mm below the base's own origin
    ped_top = L.ARM_BASE_Z - 0.0025
    if setup == "standard":
        ped = wb.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name="arm_pedestal", pos=[0, 0, ped_top / 2],
                          size=[0.04, ped_top / 2, 0], rgba=DARK)
        ped.contype = ped.conaffinity = BENCH
    else:
        _add_rail(spec, ped_top)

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
    _box(ot2, "ot2_gantry", (wx0 + 0.25, cye, 0.42), (0.02, hy - 2 * W, 0.02), DARK)
    _box(ot2, "ot2_pipette", (wx0 + 0.25, cye + 0.10, 0.34), (0.025, 0.02, 0.06), DARK)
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
    for k, z in enumerate((0.0, 0.020, 0.040)):  # lower shelves, each with a stored plate
        _box(hotel, f"hotel_shelf{k}", (h.x, h.y, z + 0.002), (0.075, 0.050, 0.002), GREY)
    for k, z in enumerate((0.004, 0.024)):
        _box(hotel, f"hotel_stored_plate{k}", (h.x, h.y, z + 0.007), (L.PLATE_X / 2, L.PLATE_Y / 2, 0.007),
             [0.85, 0.86, 0.9, 1])
    for k, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        _box(hotel, f"hotel_post{k}", (h.x + sx * 0.073, h.y + sy * 0.048, h.seat_z / 2), (0.003, 0.003, h.seat_z / 2), DARK)
    _box(hotel, "hotel_top", (h.x, h.y, h.seat_z - 0.002), (0.075, 0.050, 0.002), GREY)
    _clips(hotel, "hotel", h.x, h.y, h.seat_z, h.yaw)

    # --- plate reader: a hollow housing with a front slot + a tray that slides along -y into it --
    r = L.nests()["reader_tray"]
    reader = wb.add_body(name="reader")
    green = [0.20, 0.35, 0.30, 1]
    y0, y1 = L.READER_FRONT_Y - L.READER_DEPTH, L.READER_FRONT_Y  # back face, front face
    yb = y0 + L.READER_BACK_T  # inner face of the back wall
    z0, z1 = L.READER_SLOT_Z
    hx, sx = L.READER_HALF_X, L.READER_SLOT_HALF_X

    def part(name, xa, xb, ya, yb_, za, zb):
        _box(reader, name, (r.x + (xa + xb) / 2, (ya + yb_) / 2, (za + zb) / 2),
             ((xb - xa) / 2, (yb_ - ya) / 2, (zb - za) / 2), green)

    part("reader_housing_base", -hx, hx, y0, y1, 0.0, z0)  # below the slot
    part("reader_housing_top", -hx, hx, y0, y1, z1, L.READER_H)  # above the slot
    part("reader_housing_left", sx, hx, yb, y1, z0, z1)  # beside the slot (+x side)
    part("reader_housing_right", -hx, -sx, yb, y1, z0, z1)  # beside the slot (-x side)
    part("reader_housing_back", -hx, hx, y0, yb, z0, z1)  # behind the slot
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
    g.conaffinity = PLATE | ARM  # the plate also touches the arm (the jaws)
    g.solref = CONTACT_SOLREF
    g.mass = L.PLATE_MASS
    g.friction = [PLATE_FRICTION, 0.005, 0.0001]
    g.priority = 1  # the plate's friction is used for every contact it makes (jaw pads included)
    for name, (wx, wy, dia) in L.plate_wells().items():
        wg = plate.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name=f"well_{name}", pos=[wx, wy, L.PLATE_Z / 2],
                            size=[dia / 2, 0.0004, 0], rgba=WELL_EMPTY)
        wg.contype = wg.conaffinity = 0
        wg.mass = 0
    plate.add_site(name="plate_center", pos=[0, 0, 0])

    # the tray runs on its slide joint; its parts never need to push on the housing
    spec.add_exclude(bodyname1="reader", bodyname2="reader_tray")
    if setup == "centrifuge":
        _add_centrifuge(spec)

    # the arm's collision shapes collide with the bench and with the plate
    for geom in spec.geoms:
        if geom.name.startswith(("plate", "well_")) or geom.contype == 0:
            continue
        body = geom.parent.name
        if body in BENCH_BODIES:
            continue
        geom.contype = geom.conaffinity = ARM
        if body in {"gripper", "moving_jaw_so101_v1"}:
            geom.solref = CONTACT_SOLREF

    # milestone 12: finger pads ("longer fingers") and the gripper's force limit
    for body, name, (pos, quat) in (("gripper", "fixed_pad", FIXED_PAD), ("moving_jaw_so101_v1", "moving_pad", MOVING_PAD)):
        pad = spec.body(body).add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, name=name, pos=pos, quat=quat,
                                       size=list(PAD_HALF), rgba=PAD_RGBA)
        pad.contype = pad.conaffinity = ARM
        pad.solref = CONTACT_SOLREF
        pad.condim = 4  # sliding plus twisting friction, like a rubber pad's patch of contact
        pad.mass = 0.002
    grip = spec.actuator("gripper")
    grip.forcelimited = 1
    grip.forcerange = [-GRIP_TORQUE, GRIP_TORQUE]

    # cameras for snapshots
    wb.add_camera(name="overview", pos=[-0.55, -0.55, 0.55], xyaxes=[0.707, -0.707, 0, 0.35, 0.35, 0.87])
    wb.add_camera(name="front", pos=[-0.60, 0.0, 0.32], xyaxes=[0, -1, 0, 0.45, 0, 0.89])
    return spec


def _add_rail(spec: mujoco.MjSpec, ped_top: float) -> None:
    """Centrifuge setup: the arm's post rides a carriage on a rail along x. At the rail's front
    stop (0) the arm stands exactly where it does in the standard setup."""
    wb = spec.worldbody
    x0, x1 = -L.RAIL_TRAVEL - 0.06, 0.06
    _box(wb, "arm_rail", ((x0 + x1) / 2, 0, L.RAIL_TOP / 2), ((x1 - x0) / 2, 0.03, L.RAIL_TOP / 2), GREY)
    base = spec.body("base")
    j = base.add_joint(name=RAIL_JOINT, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                       range=[-L.RAIL_TRAVEL, 0])
    j.damping = [20.0, 0.0, 0.0]
    j.armature = 0.0
    j.frictionloss = 0.0
    bottom = L.RAIL_TOP + 0.002  # the carriage rides 2 mm clear of the rail
    h = (ped_top - bottom) / 2
    ped = base.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name="arm_pedestal",
                        pos=[0, 0, bottom + h - L.ARM_BASE_Z], size=[0.04, h, 0], rgba=DARK)
    ped.contype = ped.conaffinity = BENCH  # set to the arm's bits with the other moving arm parts below
    ped.group = 0
    act = spec.add_actuator(name=RAIL_JOINT, target=RAIL_JOINT, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    act.set_to_position(kp=3000, kv=300)
    act.ctrlrange = [-L.RAIL_TRAVEL, 0]


def _add_centrifuge(spec: mujoco.MjSpec) -> None:
    """A compact benchtop plate centrifuge: a bowl, a two-carrier rotor on a motor, a lid.

    Physics: the rotor is a rigid body on a hinge, turned by a motor with a torque limit
    (CENTRIFUGE_TORQUE); bench.py runs its speed and indexing control. The lid is a rigid
    body on a hinge with a position servo. Every part is collidable. The balance plate opposite
    the loading carrier is part of the rotor (the plan's counterbalance). The liquid in the
    wells is not simulated (MuJoCo has no fluids)."""
    wb = spec.worldbody
    cx, cy = L.ROTOR_CENTER
    seat = L.CENTRIFUGE_SEAT_Z
    housing = wb.add_body(name="centrifuge", pos=[cx, cy, 0])
    body_rgba, rim_rgba = [0.88, 0.89, 0.92, 1], [0.55, 0.58, 0.62, 1]
    outer = L.BOWL_R + L.BOWL_T
    floor_top = 0.030  # the bowl's floor; the rotor's hub stands on it
    _cyl(housing, "centrifuge_base", (0, 0, floor_top / 2), outer, floor_top / 2, body_rgba)
    n = 24  # the round wall as 24 flat panels
    for k in range(n):
        a = 2 * math.pi * k / n
        r = L.BOWL_R + L.BOWL_T / 2
        half_w = (L.BOWL_R + L.BOWL_T) * math.tan(math.pi / n) + 0.0005
        _box(housing, f"centrifuge_wall{k}", (r * math.cos(a), r * math.sin(a), (floor_top + L.BOWL_TOP) / 2),
             (L.BOWL_T / 2, half_w, (L.BOWL_TOP - floor_top) / 2), rim_rgba, quat=_quat_yaw(a))
    # the rotor: a hub on a spindle, a bar, two flat plate carriers with corner clips
    rotor = housing.add_body(name="centrifuge_rotor", pos=[0, 0, 0])
    spin = rotor.add_joint(name=ROTOR_JOINT, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1])
    spin.damping = [ROTOR_DAMPING, 0.0, 0.0]
    spin.frictionloss = ROTOR_FRICTION
    spin.armature = 0.0
    hub = _cyl(rotor, "centrifuge_hub", (0, 0, (floor_top + seat - 0.008) / 2 + 0.001), 0.02,
               (seat - 0.008 - floor_top) / 2 - 0.001, DARK)
    hub.mass = 0.3
    bar = _box(rotor, "centrifuge_rotor_bar", (0, 0, seat - 0.006), (0.012, L.ROTOR_R + 0.03, 0.002), DARK)
    bar.mass = 0.2
    for k, sy in enumerate((-1, 1)):  # carrier 0 faces the arm at the loading angle (rotor angle 0)
        c = _box(rotor, f"centrifuge_carrier{k}", (0, sy * L.ROTOR_R, seat - 0.002), (0.069, 0.048, 0.002),
                 [0.30, 0.30, 0.33, 1])
        c.mass = 0.1
        _clips(rotor, f"centrifuge_carrier{k}", 0.0, sy * L.ROTOR_R, seat, 0.0)
    bal = _box(rotor, "centrifuge_balance_plate", (0, L.ROTOR_R, seat + L.PLATE_Z / 2),
               (L.PLATE_X / 2, L.PLATE_Y / 2, L.PLATE_Z / 2), [0.80, 0.70, 0.45, 1])
    bal.mass = L.PLATE_MASS
    motor = spec.add_actuator(name=ROTOR_JOINT, target=ROTOR_JOINT, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    motor.ctrlrange = [-CENTRIFUGE_TORQUE, CENTRIFUGE_TORQUE]  # a plain motor: bench.py sets its torque
    # the lid: a disc hinged at the far side of the rim (away from the arm), opening up and back
    lid = housing.add_body(name="centrifuge_lid", pos=[0, outer, L.BOWL_TOP])
    hinge = lid.add_joint(name=LID_JOINT, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0],
                          range=[L.LID_OPEN - 0.05, 0])
    hinge.damping = [0.05, 0.0, 0.0]
    d = _cyl(lid, "centrifuge_lid_disc", (0, -outer, 0.004), outer, 0.004, [0.45, 0.65, 0.85, 0.55])
    d.mass = 0.3
    _box(lid, "centrifuge_lid_handle", (0, -2 * outer + 0.012, 0.014), (0.03, 0.006, 0.006), DARK)
    servo = spec.add_actuator(name=LID_JOINT, target=LID_JOINT, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    servo.set_to_position(kp=8, kv=0.8)
    servo.ctrlrange = [L.LID_OPEN, 0]
    for a, b in (("centrifuge", "centrifuge_rotor"), ("centrifuge", "centrifuge_lid"),
                 ("centrifuge_rotor", "centrifuge_lid")):
        spec.add_exclude(bodyname1=a, bodyname2=b)


def _cyl(body, name, center, radius, half_h, rgba, bits=BENCH):
    g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, name=name, pos=list(center), size=[radius, half_h, 0],
                      rgba=list(rgba))
    g.contype = g.conaffinity = bits
    return g


def build_model(setup: str = "standard") -> mujoco.MjModel:
    return build_spec(setup).compile()


def write_xml(path: Path, setup: str = "standard") -> None:
    """Save the assembled bench as one MJCF file (for inspection; the code builds it fresh each time)."""
    path.write_text(build_spec(setup).to_xml(), encoding="utf-8")
