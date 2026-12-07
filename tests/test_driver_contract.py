"""Milestone 11: the rules every machine driver must follow, checked on every driver.

A new machine gets these tests by adding one Case to CASES (see drivers/template.py).
The rules come from drivers/base.py:

  * status() is quick, never blocks and never raises, also before connect and mid-action
  * execute() before connect raises ConnectionError; an unknown action is refused (ok=False)
  * every action a plan may use is declared; retry-safe actions are a subset of them
  * abort() stops a running action at once, and is safe when idle and when called twice
  * a "hang" fault blocks until abort(); the machine can connect again after an abort
  * validate() (preflight) accepts the commands the machine really runs

Every number here is a simulation number.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Callable

import pytest

from benchpilot.drivers import Command, Driver, DriverState, DriverStatus, FakeArm, FakeOT2, FakePlateReader
from benchpilot.drivers import world as W
from benchpilot.drivers.centrifuge import PLACE as ROTOR
from benchpilot.drivers.centrifuge import MockCentrifuge
from benchpilot.drivers.template import PLACE as SEALER
from benchpilot.drivers.template import TemplateMachine
from benchpilot.faults import Fault, FaultInjector, FaultKind

STATUS_MAX_S = 0.1  # status() must answer within this, even while the machine is busy (a blocked one takes seconds)
ABORT_MAX_S = 2.0  # execute() must return this soon after abort()


@dataclass
class Case:
    id: str
    #: build the driver on a fresh bench set up for `steps`; slow=True makes `steps[long]`
    #: take long enough (a second or more) to be caught mid-action
    make: Callable[[FaultInjector, bool], Driver]
    #: a sequence the machine runs from a fresh connect, every command ok
    steps: list[Command]
    #: the index of a command in `steps` that takes a while (for the mid-action tests)
    long: int
    marks: list = field(default_factory=list)


def cmd(step_id: str, action: str, **params) -> Command:
    return Command(step_id=step_id, action=action, params=params)


def bench(plate_at: str) -> W.FakeWorld:
    world = W.FakeWorld()
    world.plate_location = plate_at
    return world


def _mujoco(faults: FaultInjector, slow: bool) -> Driver:
    from benchpilot.drivers.mujoco_arm import MujocoArm

    return MujocoArm("arm", world=bench(W.HOTEL), faults=faults, speed=1.0 if slow else None)


CASES = [
    Case("fake_arm", lambda f, slow: FakeArm("arm", faults=f, world=bench(W.HOTEL), time_scale=1.0 if slow else 0.01),
         [cmd("a1", "home"), cmd("a2", "move_plate", source=W.HOTEL, destination=W.OT2_SLOT_1)], long=1),
    Case("fake_ot2", lambda f, slow: FakeOT2("ot2", faults=f, world=bench(W.OT2_SLOT_1), time_scale=1.0 if slow else 0.01),
         [cmd("o1", "home"), cmd("o2", "run_protocol", protocol="protocols/water_transfer.py")], long=1),
    Case("fake_reader", lambda f, slow: FakePlateReader("reader", faults=f, world=bench(W.READER_TRAY),
                                                        time_scale=2.0 if slow else 0.01),
         [cmd("r1", "open_tray"), cmd("r2", "read", expected_volume_ul=0, tolerance_pct=5)], long=1),
    Case("template_sealer", lambda f, slow: TemplateMachine("sealer", faults=f, world=bench(SEALER),
                                                            time_scale=1.0 if slow else 0.01),
         [cmd("s1", "close_door"), cmd("s2", "seal", temperature_c=165), cmd("s3", "open_door")], long=1),
    Case("centrifuge", lambda f, slow: MockCentrifuge("centrifuge", faults=f, world=bench(ROTOR),
                                                      time_scale=1.0 if slow else 0.01),
         [cmd("c1", "open_lid"), cmd("c2", "close_lid"),
          cmd("c3", "spin", rpm=1000, duration_s=60, counterbalance=True), cmd("c4", "open_lid")], long=2),
    Case("mujoco_arm", _mujoco,
         [cmd("m1", "move_plate", source=W.HOTEL, destination=W.OT2_SLOT_1)], long=0),
]


def cases():
    return [pytest.param(c, id=c.id, marks=c.marks) for c in CASES]


def connected(case: Case, faults: list[Fault] = (), slow: bool = False) -> Driver:
    d = case.make(FaultInjector(faults), slow)
    d.connect()
    return d


def run_until_long(case: Case, d: Driver) -> Command:
    for c in case.steps[:case.long]:
        r = d.execute(c, 30)
        assert r.ok, (c, r)
    return case.steps[case.long]


def in_thread(d: Driver, c: Command) -> tuple[threading.Thread, dict]:
    box: dict = {}

    def work():
        box["result"] = d.execute(c, 60)

    t = threading.Thread(target=work, daemon=True)
    t.start()
    return t, box


def wait_busy(d: Driver, t: threading.Thread, timeout: float = 5.0) -> None:
    end = time.monotonic() + timeout
    while d.status().state != DriverState.BUSY:
        assert t.is_alive() and time.monotonic() < end, "the long command never showed BUSY"
        time.sleep(0.005)


@pytest.mark.parametrize("case", cases())
def test_status_before_connect(case):
    d = case.make(FaultInjector(), False)
    s = d.status()
    assert isinstance(s, DriverStatus) and s.name == d.name and s.state == DriverState.DISCONNECTED
    with pytest.raises(ConnectionError):
        d.execute(case.steps[0], 5)


@pytest.mark.parametrize("case", cases())
def test_actions_are_declared(case):
    d = case.make(FaultInjector(), False)
    assert d.supported_actions, "a driver must say which actions it knows"
    assert d.retry_safe_actions <= d.supported_actions
    assert {c.action for c in case.steps} <= d.supported_actions
    assert "move_plate" not in d.retry_safe_actions  # moving a plate is never blindly repeated


@pytest.mark.parametrize("case", cases())
def test_validate_accepts_the_commands_it_runs(case):
    d = case.make(FaultInjector(), False)
    for c in case.steps:
        r = d.validate(c)
        assert r.ok, (c, r)


@pytest.mark.parametrize("case", cases())
def test_unknown_action_is_refused(case):
    d = connected(case)
    r = d.execute(cmd("x", "launch_rocket"), 5)
    assert r.ok is False and r.error_code == "UNKNOWN_ACTION"
    assert d.status().state != DriverState.BUSY


@pytest.mark.parametrize("case", cases())
def test_happy_sequence_ends_idle(case):
    d = connected(case)
    assert d.status().state == DriverState.IDLE
    for c in case.steps:
        r = d.execute(c, 60)
        assert r.ok, (c, r)
        assert d.status().state == DriverState.IDLE
    assert d.status().holding_plate is False


@pytest.mark.parametrize("case", cases())
def test_status_is_quick_while_busy_and_abort_stops_it(case):
    d = connected(case, slow=True)
    c = run_until_long(case, d)
    t, box = in_thread(d, c)
    wait_busy(d, t)
    for _ in range(20):
        t0 = time.perf_counter()
        s = d.status()
        assert time.perf_counter() - t0 < STATUS_MAX_S
        assert s.state == DriverState.BUSY
    t0 = time.monotonic()
    d.abort()
    t.join(ABORT_MAX_S)
    assert not t.is_alive(), "execute() kept going after abort()"
    assert time.monotonic() - t0 < ABORT_MAX_S
    assert box["result"].ok is False
    assert d.status().state == DriverState.ABORTED
    d.abort()  # a second abort is harmless
    assert d.status().state == DriverState.ABORTED


@pytest.mark.parametrize("case", cases())
def test_abort_when_idle_is_safe_and_it_connects_again(case):
    d = connected(case)
    d.abort()
    d.abort()
    assert d.status().state == DriverState.ABORTED
    d.connect()
    assert d.status().state == DriverState.IDLE
    r = d.execute(case.steps[0], 60)
    assert r.ok, r


@pytest.mark.parametrize("case", cases())
def test_hang_fault_blocks_until_abort(case):
    c = case.steps[case.long]
    d = connected(case, faults=[Fault(c.step_id, FaultKind.HANG)])
    run_until_long(case, d)
    t, box = in_thread(d, c)
    time.sleep(0.3)
    assert t.is_alive(), "a hung machine must not answer by itself"
    assert d.status().state == DriverState.BUSY
    d.abort()
    t.join(ABORT_MAX_S)
    assert not t.is_alive() and box["result"].ok is False


@pytest.mark.parametrize("case", cases())
def test_disconnect_fault_raises_connection_error(case):
    c = case.steps[case.long]
    d = connected(case, faults=[Fault(c.step_id, FaultKind.DISCONNECT)])
    run_until_long(case, d)
    with pytest.raises(ConnectionError):
        d.execute(c, 60)
    assert d.status().state == DriverState.DISCONNECTED


@pytest.mark.parametrize("case", cases())
def test_transient_fault_says_try_again(case):
    c = case.steps[case.long]
    d = connected(case, faults=[Fault(c.step_id, FaultKind.TRANSIENT)])
    run_until_long(case, d)
    r = d.execute(c, 60)
    assert r.ok is False and r.retryable is True


@pytest.mark.parametrize("case", cases())
def test_connect_fail_fault(case):
    d = case.make(FaultInjector([Fault(case.make(FaultInjector(), False).name, FaultKind.CONNECT_FAIL)]), False)
    with pytest.raises(ConnectionError):
        d.connect()
    assert d.status().state == DriverState.DISCONNECTED
