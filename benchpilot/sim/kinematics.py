"""Arm geometry helpers and "teaching" the arm its poses.

On a real robot, a person *teaches* poses: they jog the arm to each place
(above the hotel, at the hotel, ...) and save the joint angles. Here a solver
does the jogging: inverse kinematics (IK) finds joint angles that put the
gripper where we want, pointing straight down, with the jaws lined up across
the plate. The result is saved in sim/taught_poses.yaml and replayed by bench.py.

How the jaws meet the plate (milestone 5 review). The fixed jaw is put just outside
the plate's side (JAW_CLEAR), then the moving jaw closes until it touches the
other side and squeezes a little further (GRIP_SQUEEZE). Both are found with the
plate sitting exactly in its nest, from the jaws' real shapes (clearance.py), for
each location separately. Before this, the jaws were closed to the plate's nominal
width at the jaw tips, and the thicker part of the curved moving jaw ended up
3.7 mm inside the plate (nothing stopped it: the arm and the plate did not collide).

Milestone 12: the plate is held by friction, so the jaws must really squeeze it. They
now carry finger pads (scene.py), the fixed jaw's pad is the part put JAW_CLEAR from the
plate, and the moving jaw is aimed GRIP_SQUEEZE past touch; its motor's force limit
sets how hard it squeezes.

Re-teach after changing the bench layout:  python -m benchpilot.sim teach
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

from . import layout as L
from .clearance import signed_distance
from .scene import ARM, ROOT, build_model

POSES_FILE = ROOT / "sim" / "taught_poses.yaml"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
GRIPPER = "gripper"
FIXED_TIP, MOVING_TIP = "fixed_jaw_sph_tip1", "moving_jaw_sph_tip1"

GRASP_HEIGHT = 0.010  # [layout] grasp point this far above the surface the plate sits on (lowest jaw part clears it by ~3 mm)
ABOVE_HEIGHT = 0.070  # [layout] approach / lift height above the grasp height
# [layout] "tucked" arm shape (shoulder_lift, elbow_flex, wrist_flex) used for every turn between
# places: the arm, and a carried plate, stay within ~0.22 m of the base, clear of the OT-2's walls.
# Found by a grid search over arm shapes (the most compact shape that does not fold into itself and keeps the gripper within ~7 degrees of straight down).
TUCK = [-0.1, 0.994, 1.15]
OPEN_EXTRA = 0.025  # [layout] open the jaws this much wider than the plate before approaching
JAW_CLEAR = 0.0004  # [layout] the fixed jaw's closest point is this far from the plate's side
# [layout] the moving jaw is told to close this far past first touch. Milestone 12: the gripper motor
# has a force limit (scene.GRIP_TORQUE), so the jaw stops on the plate with that force instead of
# reaching this target; the target only has to lie past the plate (it was 0.2 mm with the weld carry).
GRIP_SQUEEZE = 0.0015
# [layout] milestone 12: the finger pads reach down beside the plate, so the arm comes down with
# the fixed jaw this far out from the plate's side ("beside" pose) and then slides in to JAW_CLEAR.
# Straight down to the grasp pose, the joint-space path swings ~1 mm sideways and the fixed pad
# would catch the plate's top edge.
APPROACH_CLEAR = 0.003
HOME = [0.0, *TUCK, 0.0]  # [layout] resting pose: tucked, facing the OT-2


class ArmKinematics:
    def __init__(self, model: mujoco.MjModel | None = None) -> None:
        self.m = model or build_model()
        self.d = mujoco.MjData(self.m)
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM_JOINTS]
        self.gadr = self.m.joint(GRIPPER).qposadr[0]
        self.lo = np.array([self.m.joint(j).range[0] for j in ARM_JOINTS])
        self.hi = np.array([self.m.joint(j).range[1] for j in ARM_JOINTS])
        self.plate_adr = self.m.joint("plate_free").qposadr[0]
        self.plate_geom = self.m.geom("plate_body").id
        self.plate_body = self.m.body("plate").id
        jaw_body = self.m.body("moving_jaw_so101_v1").id
        arm_bodies = {self.m.body(n).id for n in ("base", "shoulder", "upper_arm", "lower_arm", "wrist",
                                                   "gripper", "camera_mount", "moving_jaw_so101_v1")}
        arm = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in arm_bodies]
        # every arm part, drawn or collision shape: the moving jaw, and everything else ("fixed side")
        self.moving_jaw_geoms = [g for g in arm if self.m.geom_bodyid[g] == jaw_body]
        self.fixed_side_geoms = [g for g in arm if self.m.geom_bodyid[g] != jaw_body]

    # --- forward kinematics -------------------------------------------------------

    def fk(self, q, gripper: float) -> dict[str, np.ndarray]:
        d = self.d
        d.qpos[self.qadr] = q
        d.qpos[self.gadr] = gripper
        mujoco.mj_kinematics(self.m, d)
        tf, tm = d.geom(FIXED_TIP).xpos.copy(), d.geom(MOVING_TIP).xpos.copy()
        wrist = d.body("gripper").xpos.copy()
        tcp = (tf + tm) / 2
        return {"tcp": tcp, "approach": (tcp - wrist) / np.linalg.norm(tcp - wrist), "closing": tm - tf,
                "wrist": wrist}

    def pose_with_plate(self, q, gripper: float, nest: L.Nest) -> None:
        """Arm at q, jaws at `gripper`, and the plate sitting exactly in `nest` (kinematics only)."""
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[self.qadr] = q
        d.qpos[self.gadr] = gripper
        a = self.plate_adr
        d.qpos[a:a + 3] = [nest.x, nest.y, nest.plate_center_z]
        d.qpos[a + 3:a + 7] = [math.cos(nest.yaw / 2), 0, 0, math.sin(nest.yaw / 2)]
        mujoco.mj_kinematics(self.m, d)

    def clearance_to_plate(self, geoms) -> float:
        """Smallest signed distance (m) from these arm parts to the plate, in the current pose."""
        return min(signed_distance(self.m, self.d, g, self.plate_geom) for g in geoms)

    def grip_for_squeeze(self, q, nest: L.Nest, squeeze: float, open_g: float) -> float:
        """Gripper angle at which the moving jaw's closest part is `squeeze` m past the plate's
        side (0 = just touching), with the arm at q and the plate in its nest (bisection)."""
        lo, hi = float(self.m.joint(GRIPPER).range[0]), open_g
        for _ in range(50):
            mid = (lo + hi) / 2
            self.pose_with_plate(q, mid, nest)
            if self.clearance_to_plate(self.moving_jaw_geoms) < -squeeze:
                lo = mid  # too far closed
            else:
                hi = mid
        return (lo + hi) / 2

    def jaw_gap(self, gripper: float) -> float:
        return float(np.linalg.norm(self.fk(np.zeros(5), gripper)["closing"]))

    def gripper_for_gap(self, gap: float) -> float:
        """Gripper joint angle at which the jaw tips are `gap` metres apart (bisection)."""
        lo, hi = self.m.joint(GRIPPER).range
        if gap > self.jaw_gap(hi):
            raise ValueError(f"gripper cannot open to {gap * 1000:.1f} mm (max {self.jaw_gap(hi) * 1000:.1f} mm)")
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if self.jaw_gap(mid) < gap else (lo, mid)
        return (lo + hi) / 2

    # --- inverse kinematics -------------------------------------------------------

    def residual(self, q, gripper, target, short_axis) -> np.ndarray:
        f = self.fk(q, gripper)
        c = f["closing"][:2] / (np.linalg.norm(f["closing"][:2]) + 1e-12)
        yaw_err = c[0] * short_axis[1] - c[1] * short_axis[0]  # sin of angle between jaw line and plate's short side
        w = 0.05  # metres per radian: 1 degree of tilt counts like ~0.9 mm of position
        # milestone 12: the jaws' line across the plate weighs 4x more. A friction grip keeps the turn
        # the plate was picked with; at 0.05 the hotel and reader poses were ~0.45 degrees off in turn
        # (opposite ways), which carried a plate onto the reader tray's corner clip. Now ~0.03 degrees,
        # for ~0.16 degrees more tilt.
        w_yaw = 0.2
        return np.concatenate([f["tcp"] - target, w * f["approach"][:2], [w_yaw * yaw_err]])

    def solve(self, target, short_axis, gripper, seeds=40, rng=None, start=None) -> tuple[np.ndarray, float]:
        """Damped least squares from many starting guesses (or just `start`); returns (joints, residual norm)."""
        rng = rng or np.random.default_rng(0)
        target, short_axis = np.asarray(target, float), np.asarray(short_axis, float)
        best_q, best_r = None, math.inf
        if start is not None:
            starts = [np.asarray(start, float)]
        else:
            starts = [np.array(HOME)] + [rng.uniform(self.lo, self.hi) for _ in range(seeds)]
        for q in starts:
            for _ in range(200):
                r = self.residual(q, gripper, target, short_axis)
                if np.linalg.norm(r) < 1e-7:
                    break
                J = np.zeros((len(r), 5))
                for k in range(5):
                    dq = np.zeros(5)
                    dq[k] = 1e-6
                    J[:, k] = (self.residual(q + dq, gripper, target, short_axis) - r) / 1e-6
                lam = 1e-4
                step = np.linalg.solve(J.T @ J + lam * np.eye(5), -J.T @ r)
                q = np.clip(q + step, self.lo, self.hi)
            rn = float(np.linalg.norm(self.residual(q, gripper, target, short_axis)))
            f = self.fk(q, gripper)
            if f["approach"][2] > -0.9:  # must point down
                continue
            if rn < best_r - 1e-9 and not self.arm_hits_bench(q, gripper):
                best_q, best_r = q.copy(), rn
        if best_q is None:
            raise RuntimeError(f"no collision-free IK solution for target {target}")
        return best_q, best_r

    def arm_hits_bench(self, q, gripper) -> list[str]:
        """Names of bench parts the arm would touch in this pose ("self" if it would hit itself).
        The plate is left out: touching it is the point of a grasp (checked separately in teach)."""
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[self.qadr] = q
        d.qpos[self.gadr] = gripper
        mujoco.mj_forward(self.m, d)
        hits = []
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            a1, a2 = self.m.geom_contype[g1] == ARM, self.m.geom_contype[g2] == ARM
            if c.dist >= 0 or not (a1 or a2):
                continue
            if self.plate_body in (self.m.geom_bodyid[g1], self.m.geom_bodyid[g2]):
                continue
            if a1 and a2:
                hits.append("self")
            else:
                hits.append(self.m.geom(g2 if a1 else g1).name)
        return hits


def _place_fixed_jaw(kin: ArmKinematics, nest: L.Nest, ref_g: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Solve the grasp pose, then slide it sideways (across the plate) until the fixed jaw's
    closest part is JAW_CLEAR from the plate's side. Returns (joints, grasp point target,
    unit vector pointing from the plate out past the fixed jaw)."""
    target = np.array([nest.x, nest.y, nest.seat_z + GRASP_HEIGHT])
    q, _ = kin.solve(target, nest.short_axis, ref_g)
    across = np.array([*nest.short_axis, 0.0])
    for _ in range(8):
        kin.pose_with_plate(q, ref_g, nest)
        gap = kin.clearance_to_plate(kin.fixed_side_geoms)
        if abs(gap - JAW_CLEAR) < 2e-5:
            break
        # which way is "away from the fixed jaw"? the fixed jaw's tip, seen from the plate centre
        side = np.sign(np.dot(kin.d.geom(FIXED_TIP).xpos - target, across))
        target = target + side * (JAW_CLEAR - gap) * across  # move the arm (and fixed jaw) outwards
        q, _ = kin.solve(target, nest.short_axis, ref_g, start=q)
    else:
        raise RuntimeError(f"could not place the fixed jaw {JAW_CLEAR * 1000} mm from the plate at {nest.name}")
    kin.pose_with_plate(q, ref_g, nest)
    out = np.sign(np.dot(kin.d.geom(FIXED_TIP).xpos - target, across)) * across
    return q, target, out


def teach(path: Path = POSES_FILE) -> dict:
    """Solve and save every taught pose. Returns the saved data."""
    kin = ArmKinematics()
    ref_g = kin.gripper_for_gap(L.PLATE_Y)  # poses are solved with the jaw tips at the plate's width
    open_g = kin.gripper_for_gap(L.PLATE_Y + OPEN_EXTRA)
    out: dict = {
        "note": "SIMULATION NUMBERS. Joint angles in radians, solved by IK (python -m benchpilot.sim teach).",
        "joints": ARM_JOINTS,
        "gripper": {"open": round(float(open_g), 5), "reference": round(float(ref_g), 5),
                    "open_gap_mm": round(kin.jaw_gap(open_g) * 1000, 2),
                    "reference_gap_mm": round(kin.jaw_gap(ref_g) * 1000, 2)},
        "home": HOME,
        "locations": {},
    }
    for name, nest in L.nests().items():
        q_grasp, t_grasp, out_dir = _place_fixed_jaw(kin, nest, ref_g)
        targets = {"grasp": t_grasp, "beside": t_grasp + APPROACH_CLEAR * out_dir,
                   "above": t_grasp + np.array([0.0, 0.0, ABOVE_HEIGHT])}
        poses = {}
        for kind, t in targets.items():
            q, r = (q_grasp, 0.0) if kind == "grasp" else kin.solve(t, nest.short_axis, ref_g, start=q_grasp)
            f = kin.fk(q, ref_g)
            c = f["closing"][:2] / np.linalg.norm(f["closing"][:2])
            yaw_err = math.degrees(math.asin(max(-1, min(1, c[0] * nest.short_axis[1] - c[1] * nest.short_axis[0]))))
            tilt = math.degrees(math.acos(max(-1, min(1, -f["approach"][2]))))
            poses[kind] = {
                "q": [round(float(v), 6) for v in q],
                "target_m": [round(float(v), 5) for v in t],
                "position_error_mm": round(float(np.linalg.norm(f["tcp"] - np.array(t))) * 1000, 3),
                "tilt_deg": round(tilt, 3),
                "jaw_yaw_error_deg": round(yaw_err, 3),
            }
        a = poses["above"]["q"]
        poses["tuck"] = {"q": [a[0], *TUCK, a[4]]}  # same turn and wrist roll as "above", arm folded in
        g = poses["grasp"]["q"]
        touch = kin.grip_for_squeeze(g, nest, 0.0, open_g)
        grip = kin.grip_for_squeeze(g, nest, GRIP_SQUEEZE, open_g)
        kin.pose_with_plate(g, open_g, nest)
        open_clear = kin.clearance_to_plate(kin.moving_jaw_geoms)
        kin.pose_with_plate(g, grip, nest)
        poses["grip"] = {
            "q": round(float(grip), 6),
            "touch_q": round(float(touch), 6),
            "fixed_jaw_clearance_mm": round(kin.clearance_to_plate(kin.fixed_side_geoms) * 1000, 3),
            "moving_jaw_squeeze_mm": round(-kin.clearance_to_plate(kin.moving_jaw_geoms) * 1000, 3),
            "moving_jaw_clearance_open_mm": round(open_clear * 1000, 2),
        }
        out["locations"][name] = poses
    # the most-closed grip, for checking paths with the jaws closed
    out["gripper"]["grasp"] = min(p["grip"]["q"] for p in out["locations"].values())
    out["paths_checked"] = check_paths(kin, out)
    out["approach_min_clearance_mm"] = round(check_approach(kin, out) * 1000, 2)
    path.write_text("# Taught poses for the simulated SO-101. Generated; do not edit by hand.\n"
                    + yaml.safe_dump(out, sort_keys=False), encoding="utf-8")
    return out


def path_segments(poses: dict) -> list[tuple[str, list[float], list[float]]]:
    """Every straight joint-space move the bench makes (see bench.py)."""
    locs = poses["locations"]
    segs = []
    for name, p in locs.items():
        segs.append((f"home -> {name} tuck", poses["home"], p["tuck"]["q"]))
        segs.append((f"{name} tuck -> above", p["tuck"]["q"], p["above"]["q"]))
        segs.append((f"{name} above -> grasp", p["above"]["q"], p["grasp"]["q"]))
        segs.append((f"{name} above -> beside", p["above"]["q"], p["beside"]["q"]))
        segs.append((f"{name} beside -> grasp", p["beside"]["q"], p["grasp"]["q"]))
        segs.append((f"{name} tuck -> home", p["tuck"]["q"], poses["home"]))
        for other, p2 in locs.items():
            if other != name:
                segs.append((f"{name} tuck -> {other} tuck", p["tuck"]["q"], p2["tuck"]["q"]))
    return segs


def check_paths(kin: ArmKinematics, poses: dict, samples: int = 61) -> int:
    """Sample every move with the jaws open and closed; raise if the arm would touch the bench."""
    g = poses["gripper"]
    for label, a, b in path_segments(poses):
        a, b = np.asarray(a), np.asarray(b)
        for gr in (g["open"], g["grasp"]):
            for s in np.linspace(0, 1, samples):
                hits = kin.arm_hits_bench(a + s * (b - a), gr)
                if hits:
                    raise RuntimeError(f"path {label} would hit {sorted(set(hits))} at {s:.0%} of the way")
    return len(path_segments(poses))


def check_approach(kin: ArmKinematics, poses: dict, samples: int = 41) -> float:
    """Coming down to an unheld plate in its nest (above -> beside -> grasp, jaws open), and
    leaving it (the same, backwards): the nearest any arm part gets to the plate (m).
    Raises if an arm part would touch the plate on the way (milestone 12: the finger pads
    reach down beside it)."""
    worst = math.inf
    g = poses["gripper"]["open"]
    for name, nest in L.nests().items():
        p = poses["locations"][name]
        for a, b in ((p["above"]["q"], p["beside"]["q"]), (p["beside"]["q"], p["grasp"]["q"])):
            a, b = np.asarray(a), np.asarray(b)
            for s in np.linspace(0, 1, samples):
                kin.pose_with_plate(a + s * (b - a), g, nest)
                gap = min(kin.clearance_to_plate(kin.fixed_side_geoms), kin.clearance_to_plate(kin.moving_jaw_geoms))
                if gap <= 0:
                    raise RuntimeError(f"{name}: the arm would touch the plate coming down ({gap * 1000:.2f} mm)")
                worst = min(worst, gap)
    return worst


def load_poses(path: Path = POSES_FILE) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing: run  python -m benchpilot.sim teach")
    return yaml.safe_load(path.read_text(encoding="utf-8"))
