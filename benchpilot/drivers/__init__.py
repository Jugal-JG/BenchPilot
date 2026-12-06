from pathlib import Path

from ..faults import Fault, FaultInjector
from .base import Command, Driver, DriverState, DriverStatus, Result
from .fake import FakeArm, FakeDriver, FakeOT2, FakePlateReader, measure_plate
from .ot2_sim import SimOT2
from .world import FakeWorld, PlateState


def make_fake_drivers(
    *, time_scale: float = 1.0, faults: FaultInjector | list[Fault] | None = None, world: FakeWorld | None = None
) -> dict[str, Driver]:
    """Build the three fake machines, keyed by the names the plan uses.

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
    }


def make_drivers(*, ot2: str = "sim", base_dir: str | Path = ".", time_scale: float = 1.0,
                 faults: FaultInjector | list[Fault] | None = None) -> dict[str, Driver]:
    """The machines for a normal run. ot2="sim" uses Opentrons' simulator;
    ot2="fake" uses the fast stand-in. The arm is still a fake (MuJoCo comes in milestone 5)."""
    drivers = make_fake_drivers(time_scale=time_scale, faults=faults)
    if ot2 == "sim":
        drivers["ot2"] = SimOT2("ot2", world=drivers["arm"].world, base_dir=base_dir)
    elif ot2 != "fake":
        raise ValueError(f"unknown OT-2 driver '{ot2}' (choose sim or fake)")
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
    "PlateState",
    "SimOT2",
    "make_drivers",
    "make_fake_drivers",
    "measure_plate",
]
