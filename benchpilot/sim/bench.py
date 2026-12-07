"""The simulated bench: the SO-101 moving the plate around, in MuJoCo physics.

ALL NUMBERS HERE ARE SIMULATION NUMBERS. Times are simulated seconds; errors are
measured inside the physics model, not on a real robot.

How a move works (the same for every location):
  tuck -> above -> beside -> grasp height -> close jaws -> grasp check -> (holding) ->
  above -> tuck -> (turn, arm folded in) -> tuck at the next place -> above ->
  place -> (let go) -> open jaws -> beside -> above -> tuck
"Beside" (milestone 12) is the grasp pose with the fixed jaw 3 mm further out from the
plate: the finger pads come down beside the plate, then slide in.
"Tuck" is the arm folded in close to its base; every turn between places happens
folded, which keeps the arm and the plate clear of the OT-2's walls.

Milestone 5 adds what the arm driver (benchpilot/drivers/mujoco_arm.py) needs:
  * stopping mid-move when abort() is called (`should_stop`),
  * watching the OT-2's working space: every physics step records whether any
    part of the arm is inside it, and whether the arm held the zone lock then,
  * "park": the arm's resting place outside the OT-2 (the hotel's tucked pose),
  * tinting each well by the volume of liquid in it,
  * running at a chosen multiple of real time for the viewer (`speed`).

Milestone 12, friction grip: the plate is held only by the jaws' squeeze and
friction, as a real gripper holds it (until milestone 11 a weld constraint locked it
to the gripper). The jaws have finger pads and the gripper motor a force limit
(scene.py). The grasp check now runs all through a carry:
  * when the jaws close: is the plate really between them?
  * every physics step while holding: has the plate moved in the jaws since they
    closed on it? More than SLIP_TOL and the plate is slipping: the arm stops where
    it is (a safe stop: no further motion), the plate is left to come to rest, and
    the move fails with PLATE_SLIPPED, saying where the plate ended up.
How far the plate creeps in the jaws on a good carry is kept in report.grip_slip_mm.

Milestone 5 review fixes (what was wrong in the viewer):
  * The jaws now touch the plate instead of sinking 3.7 mm into it: the arm and
    the plate collide, the fixed jaw stops 0.4 mm short of the plate's side, and the
    moving jaw is told to close 0.2 mm past touching (kinematics.py). Right after the
    jaws close, the deepest arm-plate overlap is measured (report.grip_overlap_mm).
  * The plate reader's housing is solid and moved back, so the arm no longer reaches
    into it (layout.py, scene.py). `check_clearance=True` measures, every physics step,
    how deep any part of the arm (drawn or collision shape) is inside any bench part,
    collidable or not (clearance.py), into report.clearance_mm.
What is still simplified: the squeeze is the motor's force limit, not a measured grip
force; friction is MuJoCo's soft-contact model with one assumed coefficient; the arm's
own collision shapes are MuJoCo Menagerie's simple stand-ins for the drawn parts.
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
from .clearance import geom_label, overlaps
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
DROP_FALL_S = 1.5  # simulated seconds to let a dropped plate come to rest
GRIP_SETTLE_MAX_S = 0.6  # after closing, wait at most this long for the jaws to stop on the plate
SLIP_TOL = 0.003  # m: the plate moving this far in the jaws since they closed counts as slipping

# --- well tint [layout] -----------------------------------------------------------------
TINT_FULL_UL = 150.0  # a well with this much liquid (or more) is drawn in the full dye colour
WELL_EMPTY_RGBA = np.array([0.80, 0.82, 0.85, 1.0])  # same as scene.WELL_EMPTY
WELL_DYE_RGBA = np.array([0.10, 0.30, 0.90, 1.0])

PARK_LOCATION = W.HOTEL  # the arm rests at the hotel's tucked pose: clear of the OT-2


class BenchError(RuntimeError):
    """Something went wrong on the bench (grasp check failed, plate not where expected).
    `code` is a short machine-readable reason, used as the arm driver's error code."""

    def __init__(self, message: str, code: str = "BENCH_ERROR") -> None:
        super().__init__(message)
        self.code = code


class BenchAborted(RuntimeError):
    """Raised inside a move when `should_stop()` says stop (the driver's abort()).
    The arm stays where it is, jaws still closed; a carried plate stays in them."""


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
    # OT-2 zone watch (only when Bench(watch_zone=True)): physics steps with part of the arm
    # inside the OT-2's working space, and how many of those happened WITHOUT the arm holding the lock.
    zone_steps_inside: int = 0
    zone_violations: int = 0
    # deepest overlap (mm) between any part of the arm and the plate right after the jaws close,
    # per place the plate was picked from
    grip_overlap_mm: dict[str, float] = field(default_factory=dict)
    # milestone 12: how far (mm) the plate moved in the jaws while held, per place it was picked from
    grip_slip_mm: dict[str, float] = field(default_factory=dict)
    # only with Bench(check_clearance=True): deepest overlap (mm) of any arm part with each bench
    # part (collidable or drawn-only) over the whole run, and with the plate at any time
    clearance_mm: dict[str, float] = field(default_factory=dict)
    plate_overlap_mm: float = 0.0
    clearance_checked: bool = False


def _yaw_of(quat: np.ndarray) -> float:
    w, x, y, z = quat
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _wrap_half_turn(a: float) -> float:
    """A plate looks the same turned 180 degrees round; fold an angle into (-90, 90]."""
    a = (a + math.pi / 2) % math.pi - math.pi / 2
    return a


class Bench:
    def __init__(self, poses: dict | None = None, on_step: Callable[[], None] | None = None,
                 realtime: bool = False, *, speed: float | None = None, start: str = "home",
                 should_stop: Callable[[], bool] | None = None,
                 zone_holder: Callable[[], str | None] | None = None, zone_owner: str = "arm",
                 check_clearance: bool = False, plate_friction: float | None = None) -> None:
        """realtime/speed: run at `speed` x real time (realtime=True means speed 1); otherwise
        as fast as the computer can. start: "home" (facing the OT-2, milestone 4) or "park".
        should_stop: checked every physics step; True raises BenchAborted.
        zone_holder: if given, every step checks whether the arm is inside the OT-2's working
        space and whether `zone_holder()` was `zone_owner` at that moment.
        check_clearance: measure arm-vs-bench and arm-vs-plate overlaps every step (slower).
        plate_friction: the plate's sliding friction, if not scene.PLATE_FRICTION (milestone 12:
        set it low, a wet or oily plate, to watch the grip check catch the plate slipping)."""
        self.m = build_model()
        if plate_friction is not None:
            self.m.geom_friction[self.m.geom("plate_body").id][0] = plate_friction
        self.d = mujoco.MjData(self.m)
        self.poses = poses or load_poses()
        self.on_step = on_step
        self.speed = speed if speed is not None else (1.0 if realtime else None)
        self.start = start
        self.should_stop = should_stop
        self.zone_holder = zone_holder
        self.zone_owner = zone_owner
        self.check_clearance = check_clearance
        self._pace: tuple[float, float] | None = None  # (wall time, sim time) reference for real-time pacing
        self.dt = self.m.opt.timestep
        self.arm_act = [self.m.actuator(j).id for j in ARM_JOINTS]
        self.grip_act = self.m.actuator(GRIPPER).id
        self.tray_act = self.m.actuator("reader_tray").id
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM_JOINTS]
        self.vadr = [self.m.joint(j).dofadr[0] for j in ARM_JOINTS]
        self.gadr = self.m.joint(GRIPPER).qposadr[0]
        self.holding = False  # the jaws are closed on the plate (it moves with the gripper)
        self._held_at: np.ndarray | None = None  # plate centre in the gripper's frame when the jaws closed
        self._held_from = ""
        self.gripper_body = self.m.body("gripper").id
        self.plate_body = self.m.body("plate").id
        self.tray_body = self.m.body("reader_tray").id
        self.tip_a, self.tip_b = self.m.geom("fixed_jaw_sph_tip1").id, self.m.geom("moving_jaw_sph_tip1").id
        self.is_arm = self.m.geom_contype == ARM
        self.arm_geoms = np.flatnonzero(self.is_arm)
        self.arm_and_plate_geoms = np.append(self.arm_geoms, self.m.geom("plate_body").id)
        self._scratch = mujoco.MjData(self.m)  # for checking paths without moving anything
        self.zone_lo, self.zone_hi = (np.array(c) for c in L.ot2_zone())
        self.floor_geom = self.m.geom("floor").id
        arm_bodies = {self.m.body(n).id for n in ("base", "shoulder", "upper_arm", "lower_arm", "wrist",
                                                   "gripper", "camera_mount", "moving_jaw_so101_v1")}
        bench_bodies = {self.m.body(n).id for n in ("world", "ot2", "hotel", "reader", "reader_tray")}
        body = self.m.geom_bodyid
        self.all_arm_geoms = [g for g in range(self.m.ngeom) if body[g] in arm_bodies]  # drawn ones too
        base = self.m.body("base").id  # bolted to the post: checked once at the start, not every step
        self.moving_arm_geoms = [g for g in self.all_arm_geoms if body[g] != base]
        self.bench_geoms = [g for g in range(self.m.ngeom) if body[g] in bench_bodies]
        self.plate_geom = self.m.geom("plate_body").id
        self.well_geoms = {name[5:]: i for i in range(self.m.ngeom)
                           if (name := self.m.geom(i).name).startswith("well_")}
        self.report = CycleReport()
        self._landing = False
        self.nests = L.nests()
        self.reset()

    # --- basics -------------------------------------------------------------------------

    def reset(self) -> None:
        mujoco.mj_resetData(self.m, self.d)
        home = self.poses["home"] if self.start == "home" else self.pose(PARK_LOCATION, "tuck")
        self.d.qpos[self.qadr] = home
        self.d.ctrl[self.arm_act] = home
        g = self.poses["gripper"]["open"]
        self.d.qpos[self.gadr] = g
        self.d.ctrl[self.grip_act] = g
        self.holding, self._held_at = False, None
        mujoco.mj_forward(self.m, self.d)
        self.report = CycleReport(clearance_checked=self.check_clearance)
        if self.check_clearance:
            self._watch_clearance(self.all_arm_geoms)  # includes the arm's base, which never moves
        self._run(0.5)  # let the plate settle into the hotel

    def _run(self, seconds: float) -> None:
        for _ in range(max(1, round(seconds / self.dt))):
            if self.should_stop is not None and self.should_stop():
                self.freeze()
                raise BenchAborted("stopped mid-move")
            mujoco.mj_step(self.m, self.d)
            if self.holding:
                self._watch_grip()
            self._watch_contacts()
            if self.check_clearance:
                self._watch_clearance()
            if self.zone_holder is not None:
                self._watch_zone()
            if self.on_step:
                self.on_step()
            if self.speed:
                self._keep_pace()

    def _keep_pace(self) -> None:
        """Sleep so simulated time runs at `speed` x real time (for the viewer)."""
        now = time.perf_counter()
        if self._pace is None:
            self._pace = (now, self.d.time)
        wall0, sim0 = self._pace
        ahead = wall0 + (self.d.time - sim0) / self.speed - now
        if ahead > 0.001:
            time.sleep(ahead)
        elif ahead < -0.1:  # fell behind (or the arm sat idle between moves): start counting afresh
            self._pace = (now, self.d.time)

    def freeze(self) -> None:
        """Hold the arm where it is now (motors told to stay put). Jaws closed on a plate keep
        squeezing it (milestone 12: told to stay where they are, they would let go of the plate)."""
        self.d.ctrl[self.arm_act] = self.d.qpos[self.qadr]
        if not self.holding:
            self.d.ctrl[self.grip_act] = self.d.qpos[self.gadr]

    def arm_in_zone(self, data: mujoco.MjData | None = None) -> bool:
        """Is any part of the arm, or a plate it is carrying, inside the OT-2's working space?
        Each collision shape's bounding box is tested, so this errs on the side of "inside"."""
        d = self.d if data is None else data
        g = self.arm_geoms
        if data is None and self.holding:
            g = self.arm_and_plate_geoms
        box = self.m.geom_aabb[g]
        rot = d.geom_xmat[g].reshape(-1, 3, 3)
        centre = d.geom_xpos[g] + np.einsum("nij,nj->ni", rot, box[:, :3])
        half = np.einsum("nij,nj->ni", np.abs(rot), box[:, 3:])
        return bool(np.any(np.all((centre + half > self.zone_lo) & (centre - half < self.zone_hi), axis=1)))

    def path_enters_zone(self, waypoints: list, samples: int = 25) -> bool:
        """Would the arm pass through the OT-2's working space going through these joint
        poses in order (straight lines in joint space, as move_to does)? Checked on a
        scratch copy of the model, so nothing moves."""
        d = self._scratch
        qs = [np.asarray(q, float) for q in waypoints]
        for a, b in zip(qs, qs[1:]):
            for s in np.linspace(0.0, 1.0, samples):
                d.qpos[self.qadr] = a + s * (b - a)
                mujoco.mj_kinematics(self.m, d)
                if self.arm_in_zone(d):
                    return True
        return False

    def move_path(self, src: str, dst: str) -> list:
        """The joint poses a move_plate src -> dst goes through (the arm driver parks after slot 1)."""
        path = [self.d.qpos[self.qadr].copy()]
        path += [self.pose(src, "tuck"), self.pose(src, "above"), self.pose(src, "beside"),
                 self.pose(src, "grasp"), self.pose(src, "above"), self.pose(src, "tuck")]
        path += [self.pose(dst, "tuck"), self.pose(dst, "above"), self.pose(dst, "grasp"),
                 self.pose(dst, "beside"), self.pose(dst, "above"), self.pose(dst, "tuck")]
        if dst == W.OT2_SLOT_1:
            path.append(self.pose(PARK_LOCATION, "tuck"))
        return path

    def _watch_zone(self) -> None:
        if self.arm_in_zone():
            self.report.zone_steps_inside += 1
            if self.zone_holder() != self.zone_owner:
                self.report.zone_violations += 1

    def arm_plate_overlap(self) -> float:
        """Deepest overlap (m) between any part of the arm, drawn or collision shape, and the plate."""
        hits = overlaps(self.m, self.d, self.all_arm_geoms, [self.plate_geom])
        return hits[0][0] if hits else 0.0

    def _watch_clearance(self, geoms: list[int] | None = None) -> None:
        r = self.report
        for depth, _a, b in overlaps(self.m, self.d, geoms or self.moving_arm_geoms, self.bench_geoms):
            name = geom_label(self.m, b)
            r.clearance_mm[name] = max(r.clearance_mm.get(name, 0.0), depth * 1000)
        r.plate_overlap_mm = max(r.plate_overlap_mm, self.arm_plate_overlap() * 1000)

    def _watch_contacts(self) -> None:
        """Record any overlap between the arm and the bench, and between a carried plate and the bench."""
        m, d = self.m, self.d
        carrying = self.holding
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > -PENETRATION_REPORT:
                continue
            g1, g2 = c.geom1, c.geom2
            a1, a2 = self.is_arm[g1], self.is_arm[g2]
            if a1 != a2:
                if self.plate_body in (m.geom_bodyid[g1], m.geom_bodyid[g2]):
                    continue  # the jaws touching the plate: that is the grip (see grip_overlap_mm)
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

    def grip(self, location: str) -> float:
        """The gripper angle that closes the jaws on a plate at this location (taught per place)."""
        return self.poses["locations"][location]["grip"]["q"]

    def set_gripper(self, angle: float, duration: float = GRIP_S) -> None:
        self.move_to(self.d.ctrl[self.arm_act].copy(), gripper=angle, duration=duration)

    def _settle_gripper(self) -> None:
        gv = self.m.joint(GRIPPER).dofadr[0]
        for _ in range(round(GRIP_SETTLE_MAX_S / self.dt)):
            self._run(self.dt)
            if abs(self.d.qvel[gv]) < 0.005:
                return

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
                             f"sideways and {off[2] * 1000:.1f} mm up/down from the jaws (simulation numbers)",
                             code="GRASP_FAILED")

    def plate_in_gripper_frame(self) -> np.ndarray:
        """The plate's centre in the gripper's own frame (m)."""
        d = self.d
        rot = d.xmat[self.gripper_body].reshape(3, 3)
        return rot.T @ (d.xpos[self.plate_body] - d.xpos[self.gripper_body])

    def hold(self, place: str = "") -> None:
        """The jaws are closed on the plate: from now on it should move with the gripper.
        Remember where it sits in the jaws, to tell if it slips."""
        self.holding, self._held_at, self._held_from = True, self.plate_in_gripper_frame(), place
        self.report.grip_slip_mm.setdefault(place, 0.0)

    def let_go(self) -> None:
        """Stop holding (the jaws are about to open, or the plate is gone)."""
        self.holding, self._held_at = False, None

    def grip_slip(self) -> float:
        """How far (m) the plate has moved in the jaws since they closed on it."""
        if self._held_at is None:
            return 0.0
        return float(np.linalg.norm(self.plate_in_gripper_frame() - self._held_at))

    def _watch_grip(self) -> None:
        """The grasp check during a carry (every physics step): still where the jaws closed on it?"""
        slip = self.grip_slip()
        r = self.report
        r.grip_slip_mm[self._held_from] = max(r.grip_slip_mm.get(self._held_from, 0.0), round(slip * 1000, 3))
        if slip > SLIP_TOL:
            self._slipped(slip)

    def _slipped(self, slip: float) -> None:
        """Safe stop: the arm holds still where it is, the plate is left to come to rest, then the move fails."""
        self.freeze()  # jaws keep squeezing: if part of the plate is still between them, don't let it go
        self.let_go()
        for _ in range(round(DROP_FALL_S / self.dt)):
            mujoco.mj_step(self.m, self.d)
            if self.on_step:
                self.on_step()
        where = self.plate_location()
        raise BenchError(f"grasp check failed while carrying: the plate slipped {slip * 1000:.1f} mm in the jaws "
                         f"(limit {SLIP_TOL * 1000:.0f} mm); the arm stopped where it was and the plate came to "
                         f"rest at: {where} (simulation numbers)", code="PLATE_SLIPPED")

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
        if self.holding:
            return W.GRIPPER
        p = self.d.xpos[self.plate_body]
        for name in self.nests:
            n = self.nest_now(name)
            if math.hypot(p[0] - n.x, p[1] - n.y) < LOCATION_TOL_XY and abs(p[2] - n.plate_center_z) < LOCATION_TOL_Z:
                return name
        if p[2] < L.PLATE_Z or self._plate_touches(self.floor_geom):  # lying on, or tipped onto, the floor
            return W.FLOOR
        return W.UNKNOWN

    def _plate_touches(self, geom: int) -> bool:
        d, m = self.d, self.m
        for i in range(d.ncon):
            c = d.contact[i]
            bodies = (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])
            if self.plate_body in bodies and geom in (c.geom1, c.geom2):
                return True
        return False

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
        self.move_to(self.pose(src, "beside"), duration=FINE_S)
        self.move_to(self.pose(src, "grasp"), duration=GRIP_S)
        self.set_gripper(self.grip(src))
        self._settle_gripper()  # the moving jaw pushes the plate onto the fixed pad, then stops on it
        self.report.grip_overlap_mm[src] = round(self.arm_plate_overlap() * 1000, 3)
        self.grasp_check()
        self.hold(src)
        self.move_to(self.pose(src, "above"), duration=FINE_S)  # a slip on the way up stops it here
        if self.plate_location() != W.GRIPPER:
            raise BenchError("plate did not come up with the gripper", code="GRASP_FAILED")
        self.move_to(self.pose(src, "tuck"))

    def place(self, dst: str) -> Placement:
        g = self.poses["gripper"]
        self.move_to(self.pose(dst, "tuck"), duration=CARRY_TURN_S)
        self.move_to(self.pose(dst, "above"))
        self._landing = True
        self.move_to(self.pose(dst, "grasp"), duration=FINE_S)
        self.let_go()
        self._landing = False
        self.set_gripper(g["open"])
        self._run(0.5)  # let the plate settle into the clips
        result = self.placement(dst)
        self.move_to(self.pose(dst, "beside"), duration=GRIP_S)
        self.move_to(self.pose(dst, "above"), duration=FINE_S)
        self.move_to(self.pose(dst, "tuck"))
        where = self.plate_location()
        if where != dst:
            raise BenchError(f"plate should be at {dst} but is at {where}", code="PLACE_FAILED")
        return result

    def move_plate(self, src: str, dst: str) -> Placement:
        where = self.plate_location()
        if where != src:
            raise BenchError(f"plate should be at {src} but is at {where}", code="PLATE_NOT_AT_SOURCE")
        t0 = self.d.time
        self.pick(src)
        result = self.place(dst)
        self.report.placements.append(result)
        self.report.legs.append({"from": src, "to": dst, "location_after": self.plate_location(),
                                 "sim_seconds": round(self.d.time - t0, 2)})
        return result

    def go_home(self) -> None:
        self.move_to(self.poses["home"])

    def park(self) -> None:
        """Fold up at the hotel's tucked pose, clear of the OT-2 (the arm driver's "home")."""
        self.move_to(self.pose(PARK_LOCATION, "tuck"), duration=CARRY_TURN_S)

    def carry_partway(self, src: str, dst: str, fraction: float = 0.5) -> None:
        """With the plate picked up at src, swing `fraction` of the way towards dst (folded,
        along the same path a full move takes). Used to put faults mid-carry."""
        q0, q1 = np.array(self.pose(src, "tuck")), np.array(self.pose(dst, "tuck"))
        self.move_to(q0 + fraction * (q1 - q0), duration=CARRY_TURN_S * fraction)

    def drop(self) -> str:
        """Let go of a carried plate (jaws snap open), let it fall and settle;
        return where it ended up."""
        self.let_go()
        self.d.ctrl[self.grip_act] = self.poses["gripper"]["open"]
        self._run(DROP_FALL_S)
        return self.plate_location()

    # --- the plate's wells ---------------------------------------------------------------------

    def tint_wells(self, volumes_ul: dict[str, float], full_ul: float = TINT_FULL_UL) -> None:
        """Colour each well by how much liquid is in it: empty grey -> dye blue at `full_ul`."""
        for name, gid in self.well_geoms.items():
            f = min(1.0, max(0.0, float(volumes_ul.get(name, 0.0)) / full_ul))
            self.m.geom_rgba[gid] = WELL_EMPTY_RGBA + f * (WELL_DYE_RGBA - WELL_EMPTY_RGBA)

    def well_fill(self, name: str) -> float:
        """How far a well's colour has moved from empty (0) to full dye (1); for tests."""
        rgba = self.m.geom_rgba[self.well_geoms[name]]
        return float((rgba[0] - WELL_EMPTY_RGBA[0]) / (WELL_DYE_RGBA[0] - WELL_EMPTY_RGBA[0]))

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
