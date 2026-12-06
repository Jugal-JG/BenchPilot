"""Arm geometry helpers and "teaching" the arm its poses.

On a real robot, a person *teaches* poses: they jog the arm to each place
(above the hotel, at the hotel, ...) and save the joint angles. Here a solver
does the jogging: inverse kinematics (IK) finds joint angles that put the
gripper where we want, pointing straight down, with the jaws lined up across
the plate. The result is saved in sim/taught_poses.yaml and replayed by bench.py.

Re-teach after changing the bench layout:  python -m benchpilot.sim teach
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

from . import layout as L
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
HOME = [0.0, *TUCK, 0.0]  # [layout] resting pose: tucked, facing the OT-2


class ArmKinematics:
    def __init__(self, model: mujoco.MjModel | None = None) -> None:
        self.m = model or build_model()
        self.d = mujoco.MjData(self.m)
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM_JOINTS]
        self.gadr = self.m.joint(GRIPPER).qposadr[0]
        self.lo = np.array([self.m.joint(j).range[0] for j in ARM_JOINTS])
        self.hi = np.array([self.m.joint(j).range[1] for j in ARM_JOINTS])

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
        return np.concatenate([f["tcp"] - target, w * f["approach"][:2], [w * yaw_err]])

    def solve(self, target, short_axis, gripper, seeds=40, rng=None) -> tuple[np.ndarray, float]:
        """Damped least squares from many starting guesses; returns (joints, residual norm)."""
        rng = rng or np.random.default_rng(0)
        target, short_axis = np.asarray(target, float), np.asarray(short_axis, float)
        best_q, best_r = None, math.inf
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
        """Names of bench parts the arm would touch in this pose ("self" if it would hit itself)."""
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
            if a1 and a2:
                hits.append("self")
            else:
                hits.append(self.m.geom(g2 if a1 else g1).name)
        return hits


def teach(path: Path = POSES_FILE) -> dict:
    """Solve and save every taught pose. Returns the saved data."""
    kin = ArmKinematics()
    grasp_g = kin.gripper_for_gap(L.PLATE_Y)
    open_g = kin.gripper_for_gap(L.PLATE_Y + OPEN_EXTRA)
    out: dict = {
        "note": "SIMULATION NUMBERS. Joint angles in radians, solved by IK (python -m benchpilot.sim teach).",
        "joints": ARM_JOINTS,
        "gripper": {"open": round(float(open_g), 5), "grasp": round(float(grasp_g), 5),
                    "open_gap_mm": round(kin.jaw_gap(open_g) * 1000, 2),
                    "grasp_gap_mm": round(kin.jaw_gap(grasp_g) * 1000, 2)},
        "home": HOME,
        "locations": {},
    }
    for name, nest in L.nests().items():
        tz = nest.seat_z + GRASP_HEIGHT
        targets = {
            "grasp": (nest.x, nest.y, tz),
            "above": (nest.x, nest.y, tz + ABOVE_HEIGHT),
        }
        poses = {}
        for kind, t in targets.items():
            q, r = kin.solve(t, nest.short_axis, grasp_g)
            f = kin.fk(q, grasp_g)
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
        out["locations"][name] = poses
    out["paths_checked"] = check_paths(kin, out)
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


def load_poses(path: Path = POSES_FILE) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing: run  python -m benchpilot.sim teach")
    return yaml.safe_load(path.read_text(encoding="utf-8"))
