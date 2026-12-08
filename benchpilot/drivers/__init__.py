from pathlib import Path

from ..faults import Fault, FaultInjector
from .base import Command, Driver, DriverState, DriverStatus, Result
from .centrifuge import MockCentrifuge
from .fake import FakeArm, FakeDriver, FakeOT2, FakePlateReader, measure_plate
from .ot2_sim import SimOT2
from .world import FakeWorld, PlateState


def make_fake_drivers(
    *, time_scale: float = 1.0, faults: FaultInjector | list[Fault] | None = None, world: FakeWorld | None = None
) -> dict[str, Driver]:
    """Build the fake machines, keyed by the names the plan uses: the three stand-ins
    and the mock centrifuge (milestone 11; a plan that doesn't name it never uses it).

    They share one FaultInjector and one FakeWorld (the bench they stand on).
    """
    if not isinstance(faults, FaultInjector):
        faults = FaultInjector(faults or [])
    world = world or FakeWorld()
    kwargs = dict(time_scale=time_scale, faults=faults, world=world)
    return {
        "arm": FakeArm("arm", **kwargs),
        "ot2": FakeOT2("ot2", **kwargs),
        "reader": FakePlateReader("reader", **kwargs),
        "centrifuge": MockCentrifuge("centrifuge", **kwargs),
    }


def setup_for(plan_machines, setup: str = "auto") -> str:
    """Pick the bench for a run: "auto" means the centrifuge bench when the plan uses the
    centrifuge, the standard bench otherwise; "standard" or "centrifuge" are taken as given."""
    from ..sim.layout import check_setup

    if setup == "auto":
        return "centrifuge" if "centrifuge" in set(plan_machines) else "standard"
    return check_setup(setup)


def make_drivers(*, ot2: str = "sim", arm: str = "mujoco", base_dir: str | Path = ".", time_scale: float = 1.0,
                 faults: FaultInjector | list[Fault] | None = None, arm_speed: float | None = None,
                 ot2_python: str | None = None, setup: str = "standard") -> dict[str, Driver]:
    """The machines for a normal run, all standing on one shared bench (FakeWorld).

    ot2="sim": Opentrons' simulator runs the protocol; ot2="fake": instant stand-in.
    arm="mujoco": the SO-101 in MuJoCo physics, and the reader's tray slides in the same physics
    (its measurement stays a mock); arm="fake": the 1-second stand-in (and the mock reader).
    arm_speed: None = MuJoCo runs as fast as it can; 1.0 = real time (for the viewer).
    ot2_python: the Python that runs Opentrons' simulator (default: $BENCHPILOT_OT2_PYTHON or this one).
    setup: the MuJoCo bench (sim/layout.py). "standard": hotel, OT-2 and reader, with the
    centrifuge (if a plan names it) a mock beside it. "centrifuge": the same bench plus a
    centrifuge in the physics (rotor, lid, carrier), with the arm on a rail to reach it; this
    needs arm="mujoco". The fake arm ignores setup (it has no bench to change).
    """
    from ..sim.layout import check_setup

    setup = check_setup(setup)
    if not isinstance(faults, FaultInjector):
        faults = FaultInjector(faults or [])
    drivers = make_fake_drivers(time_scale=time_scale, faults=faults)
    world = drivers["arm"].world
    if ot2 == "sim":
        drivers["ot2"] = SimOT2("ot2", world=world, base_dir=base_dir, python=ot2_python)
    elif ot2 != "fake":
        raise ValueError(f"unknown OT-2 driver '{ot2}' (choose sim or fake)")
    if arm == "mujoco":
        from .mujoco_arm import MujocoArm  # loads MuJoCo only when it is used

        from .mujoco_reader import MujocoPlateReader

        drivers["arm"] = MujocoArm("arm", world=world, faults=faults, speed=arm_speed, setup=setup)
        drivers["reader"] = MujocoPlateReader("reader", arm=drivers["arm"], faults=faults)
        if setup == "centrifuge":
            from .mujoco_centrifuge import MujocoCentrifuge

            drivers["centrifuge"] = MujocoCentrifuge("centrifuge", arm=drivers["arm"], faults=faults)
    elif arm != "fake":
        raise ValueError(f"unknown arm driver '{arm}' (choose mujoco or fake)")
    return drivers


__all__ = [
    "Command",
    "Driver",
    "DriverState",
    "DriverStatus",
    "Result",
    "FakeArm",
    "FakeDriver",
    "FakeOT2",
    "FakePlateReader",
    "FakeWorld",
    "MockCentrifuge",
    "PlateState",
    "SimOT2",
    "make_drivers",
    "make_fake_drivers",
    "setup_for",
    "measure_plate",
]
