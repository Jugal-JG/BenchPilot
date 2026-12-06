"""The simulated bench: the SO-101 moving the plate around, in MuJoCo physics.

ALL NUMBERS HERE ARE SIMULATION NUMBERS. Times are simulated seconds; errors are
measured inside the physics model, not on a real robot.

How a move works (the same for every location):
  tuck -> above -> grasp height -> close jaws -> grasp check -> weld on ->
  above -> tuck -> (turn, arm folded in) -> tuck at the next place -> above ->
  place -> weld off -> open jaws -> above -> tuck
"Tuck" is the arm folded in close to its base; every turn between places happens
folded, which keeps the arm and the plate clear of the OT-2's walls.

"Weld carry": once the jaws are closed around the plate, a weld constraint locks
the plate to the gripper. This is a simplification: real fingers hold a plate by
friction, which is hard to simulate reliably. The grasp check (is the plate
really between the jaws?) runs BEFORE the weld is switched on, so the weld can
never pick up a plate that is not there.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

import mujoco
import numpy as np

from ..drivers import world as W
from . import layout as L
from .kinematics import ARM_JOINTS, GRIPPER, load_poses
from .scene import ARM, build_model

# --- motion settings [layout] ---------------------------------------------------------
MOVE_S = 1.2  # simulated seconds for an ordinary move
CARRY_TURN_S = 2.0  # slower when swinging a plate between places
FINE_S = 0.8  # the last few centimetres down to a nest, and back up
GRIP_S = 0.5  # opening or closing the jaws
SETTLE_MAX_S = 1.5  # wait at most this long for the joints to arrive
SETTLE_TOL = 0.004  # rad: "arrived" when every joint is this close to its target
TRAY_S = 1.5  # the reader tray sliding in or out

# --- checks [layout] -------------------------------------------------------------------
GRASP_TOL_XY = 0.006  # m: plate centre must be this close to the gripper's centre line
GRASP_TOL_Z = 0.008  # m: and this close in height
LOCATION_TOL_XY = 0.015  # m: a plate this close to a nest centre counts as "in" it
LOCATION_TOL_Z = 0.004
PENETRATION_REPORT = 0.0005  # m: overlaps smaller than this are ignored as contact noise


class BenchError(RuntimeError):
    """Something went wrong on the bench (grasp check failed, plate not where expected)."""


@dataclass
class Placement:
    """Where the plate ended up compared with where it should be (simulation numbers)."""

    nest: str
    dx_mm: float  # in Opentrons deck directions for the OT-2 slot, else world x
    dy_mm: float
    dz_mm: float
    dist_mm: float  # horizontal distance between plate centre and nest centre
    yaw_deg: float

    def as_dict(self) -> dict:
        return {k: round(v, 3) if isinstance(v, float) else v for k, v in self.__dict__.items()}


@dataclass
class CycleReport:
    legs: list[dict] = field(default_factory=list)
    placements: list[Placement] = field(default_factory=list)
    arm_hits: dict[str, float] = field(default_factory=dict)  # bench part -> deepest overlap (mm)
    plate_hits: dict[str, float] = field(default_factory=dict)  # while carried between places
    landing_hits: dict[str, float] = field(default_factory=dict)  # while being set down into a nest (expected)
    sim_seconds: float = 0.0
    wall_seconds: float = 0.0
    final_location: str = ""


def _yaw_of(quat: np.ndarray) -> float:
    w, x, y, z = quat
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _wrap_half_turn(a: float) -> float:
    """A plate looks the same turned 180 degrees round; fold an angle into (-90, 90]."""
    a = (a + math.pi / 2) % math.pi - math.pi / 2
    return a


class Bench:
    def __init__(self, poses: dict | None = None, on_step: Callable[[], None] | None = None,
                 realtime: bool = False) -> None:
        self.m = build_model()
        self.d = mujoco.MjData(self.m)
        self.poses = poses or load_poses()
        self.on_step = on_step
        self.realtime = realtime
        self.dt = self.m.opt.timestep
        self.arm_act = [self.m.actuator(j).id for j in ARM_JOINTS]
        self.grip_act = self.m.actuator(GRIPPER).id
        self.tray_act = self.m.actuator("reader_tray").id
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM_JOINTS]
        self.vadr = [self.m.joint(j).dofadr[0] for j in ARM_JOINTS]
        self.gadr = self.m.joint(GRIPPER).qposadr[0]
        self.carry = self.m.equality("carry").id
        self.gripper_body = self.m.body("gripper").id
        self.plate_body = self.m.body("plate").id
        self.tray_body = self.m.body("reader_tray").id
        self.tip_a, self.tip_b = self.m.geom("fixed_jaw_sph_tip1").id, self.m.geom("moving_jaw_sph_tip1").id
        self.is_arm = self.m.geom_contype == ARM
        self.report = CycleReport()
        self._landing = False
        self.nests = L.nests()
        self.reset()

    # --- basics -------------------------------------------------------------------------

    def reset(self) -> None:
        mujoco.mj_resetData(self.m, self.d)
        home = self.poses["home"]
        self.d.qpos[self.qadr] = home
        self.d.ctrl[self.arm_act] = home
        g = self.poses["gripper"]["open"]
        self.d.qpos[self.gadr] = g
        self.d.ctrl[self.grip_act] = g
        self.d.eq_active[self.carry] = 0
        mujoco.mj_forward(self.m, self.d)
        self.report = CycleReport()
        self._run(0.5)  # let the plate settle into the hotel

    def _run(self, seconds: float) -> None:
        for _ in range(max(1, round(seconds / self.dt))):
            t0 = time.perf_counter()
            mujoco.mj_step(self.m, self.d)
            self._watch_contacts()
            if self.on_step:
                self.on_step()
            if self.realtime:
                left = self.dt - (time.perf_counter() - t0)
                if left > 0:
                    time.sleep(left)

    def _watch_contacts(self) -> None:
        """Record any overlap between the arm and the bench, and between a carried plate and the bench."""
        m, d = self.m, self.d
        carrying = bool(d.eq_active[self.carry])
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > -PENETRATION_REPORT:
                continue
            g1, g2 = c.geom1, c.geom2
            a1, a2 = self.is_arm[g1], self.is_arm[g2]
            if a1 != a2:
                other = m.geom(g2 if a1 else g1).name or "?"
                self.report.arm_hits[other] = max(self.report.arm_hits.get(other, 0.0), -c.dist * 1000)
            elif carrying and self.plate_body in (m.geom_bodyid[g1], m.geom_bodyid[g2]):
                other = m.geom(g2 if m.geom_bodyid[g1] == self.plate_body else g1).name or "?"
                hits = self.report.landing_hits if self._landing else self.report.plate_hits
                hits[other] = max(hits.get(other, 0.0), -c.dist * 1000)

    # --- motion -------------------------------------------------------------------------

    def move_to(self, q, gripper: float | None = None, duration: float = MOVE_S) -> None:
        """Glide the joint targets to q (smooth start and stop), then wait for the arm to arrive."""
        q = np.asarray(q, float)
        q0 = self.d.ctrl[self.arm_act].copy()
        g0 = float(self.d.ctrl[self.grip_act])
        g1 = g0 if gripper is None else gripper
        n = max(1, round(duration / self.dt))
        for k in range(1, n + 1):
            s = 0.5 - 0.5 * math.cos(math.pi * k / n)
            self.d.ctrl[self.arm_act] = q0 + s * (q - q0)
            self.d.ctrl[self.grip_act] = g0 + s * (g1 - g0)
            self._run(self.dt)
        self._settle(q)

    def _settle(self, q) -> None:
        for _ in range(round(SETTLE_MAX_S / self.dt)):
            if np.max(np.abs(self.d.qpos[self.qadr] - q)) < SETTLE_TOL and np.max(np.abs(self.d.qvel[self.vadr])) < 0.02:
                return
            self._run(self.dt)

    def pose(self, location: str, kind: str) -> list[float]:
        return self.poses["locations"][location][kind]["q"]

    def set_gripper(self, angle: float, duration: float = GRIP_S) -> None:
        self.move_to(self.d.ctrl[self.arm_act].copy(), gripper=angle, duration=duration)

    def set_tray(self, closed: bool) -> None:
        """Slide the reader tray in (closed) or out (open), smoothly, like a motorised tray."""
        a = float(self.d.ctrl[self.tray_act])
        b = -L.READER_TRAY_TRAVEL if closed else 0.0
        n = max(1, round(TRAY_S / self.dt))
        for k in range(1, n + 1):
            self.d.ctrl[self.tray_act] = a + (0.5 - 0.5 * math.cos(math.pi * k / n)) * (b - a)
            self._run(self.dt)
        self._run(0.3)

    # --- gripper ----------------------------------------------------------------------------

    def tcp(self) -> np.ndarray:
        return (self.d.geom_xpos[self.tip_a] + self.d.geom_xpos[self.tip_b]) / 2

    def grasp_check(self) -> None:
        """Is the plate really between the jaws? Raise BenchError if not."""
        p = self.d.xpos[self.plate_body]
        off = p - self.tcp()
        if np.hypot(off[0], off[1]) > GRASP_TOL_XY or abs(off[2]) > GRASP_TOL_Z:
            raise BenchError(f"grasp check failed: plate centre is {np.hypot(off[0], off[1]) * 1000:.1f} mm "
                             f"sideways and {off[2] * 1000:.1f} mm up/down from the jaws (simulation numbers)")

    def weld_on(self) -> None:
        """Lock the plate to the gripper exactly where it is now (no jump)."""
        d, m = self.d, self.m
        p1, p2 = d.xpos[self.gripper_body], d.xpos[self.plate_body]
        q1, q2 = d.xquat[self.gripper_body], d.xquat[self.plate_body]
        q1_inv = np.zeros(4)
        mujoco.mju_negQuat(q1_inv, q1)
        rel_pos = np.zeros(3)
        mujoco.mju_rotVecQuat(rel_pos, p2 - p1, q1_inv)
        rel_quat = np.zeros(4)
        mujoco.mju_mulQuat(rel_quat, q1_inv, q2)
        # weld data layout: anchor (3), relative position (3), relative quaternion (4), torque scale (1)
        m.eq_data[self.carry, 0:3] = 0
        m.eq_data[self.carry, 3:6] = rel_pos
        m.eq_data[self.carry, 6:10] = rel_quat
        m.eq_data[self.carry, 10] = 1
        d.eq_active[self.carry] = 1

    def weld_off(self) -> None:
        self.d.eq_active[self.carry] = 0

    # --- where is the plate? ----------------------------------------------------------------

    def nest_now(self, name: str) -> L.Nest:
        """A nest's current position (the reader tray moves when it slides in)."""
        n = self.nests[name]
        if name == W.READER_TRAY:
            ty = self.d.xpos[self.tray_body][1]
            return L.Nest(n.name, n.x, ty, n.seat_z, n.yaw)
        return n

    def plate_location(self) -> str:
        """The plate's location by the orchestrator's names (world.py), read from the physics."""
        if self.d.eq_active[self.carry]:
            return W.GRIPPER
        p = self.d.xpos[self.plate_body]
        for name in self.nests:
            n = self.nest_now(name)
            if math.hypot(p[0] - n.x, p[1] - n.y) < LOCATION_TOL_XY and abs(p[2] - n.plate_center_z) < LOCATION_TOL_Z:
                return name
        if p[2] < L.PLATE_Z:  # lying on the floor
            return W.FLOOR
        return "unknown"

    def placement(self, name: str) -> Placement:
        n = self.nest_now(name)
        p = self.d.xpos[self.plate_body]
        dx, dy = p[0] - n.x, p[1] - n.y
        if name == W.OT2_SLOT_1:
            dx, dy = -dy, dx  # report in Opentrons deck directions: deck x = world -y, deck y = world x
        yaw = _wrap_half_turn(_yaw_of(self.d.xquat[self.plate_body]) - n.yaw)
        return Placement(name, dx * 1000, dy * 1000, (p[2] - n.plate_center_z) * 1000,
                         math.hypot(dx, dy) * 1000, math.degrees(yaw))

    # --- one plate move ------------------------------------------------------------------------

    def pick(self, src: str) -> None:
        g = self.poses["gripper"]
        self.move_to(self.pose(src, "tuck"), gripper=g["open"])
        self.move_to(self.pose(src, "above"), gripper=g["open"])
        self.move_to(self.pose(src, "grasp"), duration=FINE_S)
        self.set_gripper(g["grasp"])
        self.grasp_check()
        self.weld_on()
        self.move_to(self.pose(src, "above"), duration=FINE_S)
        if self.plate_location() != W.GRIPPER:
            raise BenchError("plate did not come up with the gripper")
        self.move_to(self.pose(src, "tuck"))

    def place(self, dst: str) -> Placement:
        g = self.poses["gripper"]
        self.move_to(self.pose(dst, "tuck"), duration=CARRY_TURN_S)
        self.move_to(self.pose(dst, "above"))
        self._landing = True
        self.move_to(self.pose(dst, "grasp"), duration=FINE_S)
        self.weld_off()
        self._landing = False
        self.set_gripper(g["open"])
        self._run(0.5)  # let the plate settle into the clips
        result = self.placement(dst)
        self.move_to(self.pose(dst, "above"), duration=FINE_S)
        self.move_to(self.pose(dst, "tuck"))
        where = self.plate_location()
        if where != dst:
            raise BenchError(f"plate should be at {dst} but is at {where}")
        return result

    def move_plate(self, src: str, dst: str) -> Placement:
        where = self.plate_location()
        if where != src:
            raise BenchError(f"plate should be at {src} but is at {where}")
        t0 = self.d.time
        self.pick(src)
        result = self.place(dst)
        self.report.placements.append(result)
        self.report.legs.append({"from": src, "to": dst, "location_after": self.plate_location(),
                                 "sim_seconds": round(self.d.time - t0, 2)})
        return result

    def go_home(self) -> None:
        self.move_to(self.poses["home"])

    # --- the milestone-4 cycle -------------------------------------------------------------------

    def run_cycle(self, on_stop: Callable[[str], None] | None = None) -> CycleReport:
        """hotel -> OT-2 slot 1 -> reader (tray in, tray out) -> hotel."""
        w0, t0 = time.perf_counter(), self.d.time
        stop = on_stop or (lambda _label: None)
        stop("start")
        self.move_plate(W.HOTEL, W.OT2_SLOT_1)
        stop("ot2_slot_1")
        self.move_plate(W.OT2_SLOT_1, W.READER_TRAY)
        self.go_home()
        self.set_tray(closed=True)  # the reader would measure here
        if self.plate_location() != W.READER_TRAY:
            raise BenchError("plate did not ride into the reader on its tray")
        stop("reader_closed")
        self.set_tray(closed=False)
        self.move_plate(W.READER_TRAY, W.HOTEL)
        self.go_home()
        stop("hotel")
        self.report.sim_seconds = self.d.time - t0
        self.report.wall_seconds = time.perf_counter() - w0
        self.report.final_location = self.plate_location()
        return self.report
