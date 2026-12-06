"""RosZoneLock: BenchPilot's zone lock, held by the C++ zone_lock_server instead of in memory.

It has the same three things as benchpilot.drivers.world.ZoneLock (acquire,
release, holder), so the arm and OT-2 drivers use it without any change:
the workcell node just puts it in place of `world.zone`.

  acquire(owner) / release(owner)  ->  service /benchpilot/zone_lock (a real ROS call each time)
  holder                           ->  the last answer, kept up to date from the latched topic
                                       /benchpilot/zone_state. The MuJoCo bench reads it on every
                                       physics step (to count steps spent in the zone without the
                                       lock), so it must not be a service call.

Fail safe: if the zone service can't be reached, acquire() says no, so the arm
never reaches into the OT-2 without the lock.
"""

from __future__ import annotations

import threading

from benchpilot_interfaces.msg import ZoneState
from benchpilot_interfaces.srv import ZoneLock
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from ._spin import LATCHED, wait_future

SERVICE = "/benchpilot/zone_lock"
TOPIC = "/benchpilot/zone_state"


class RosZoneLock:
    def __init__(self, node: Node, name: str = "ot2_zone", timeout_s: float = 2.0) -> None:
        self.name = name
        self.timeout_s = timeout_s
        self._node = node
        group = ReentrantCallbackGroup()
        self._client = node.create_client(ZoneLock, SERVICE, callback_group=group)
        self._sub = node.create_subscription(ZoneState, TOPIC, self._on_state, LATCHED, callback_group=group)
        self._mu = threading.Lock()
        self._holder: str | None = None
        self._seq = -1
        self.calls = 0  # how many service calls went out (tests look at it)
        self.refusals = 0

    # --- the ZoneLock interface ---------------------------------------------------

    @property
    def holder(self) -> str | None:
        return self._holder

    def acquire(self, owner: str) -> bool:
        answer = self._call(owner, ZoneLock.Request.ACQUIRE)
        if answer is None:
            self._node.get_logger().error(f"zone lock service unreachable: {owner} may not enter {self.name}")
            return False
        if not answer.granted:
            self.refusals += 1
        return bool(answer.granted)

    def release(self, owner: str) -> None:
        if self._call(owner, ZoneLock.Request.RELEASE) is None:
            self._node.get_logger().error(f"zone lock service unreachable: {owner} could not give back {self.name}")

    def query(self) -> str | None:
        answer = self._call("", ZoneLock.Request.QUERY)
        return None if answer is None else (answer.holder or None)

    # --- plumbing ----------------------------------------------------------------------

    def _call(self, owner: str, op: int):
        if not self._client.wait_for_service(timeout_sec=self.timeout_s):
            return None
        req = ZoneLock.Request(zone=self.name, owner=owner, op=op)
        self.calls += 1
        try:
            answer = wait_future(self._client.call_async(req), self.timeout_s)
        except TimeoutError:
            return None
        self._update(answer.holder, answer.seq)
        return answer

    def _on_state(self, msg: ZoneState) -> None:
        if msg.zone == self.name:
            self._update(msg.holder, msg.seq)

    def _update(self, holder: str, seq: int) -> None:
        # Answers and topic messages travel separately, so an older one can arrive
        # after a newer one: keep whichever has the higher change counter.
        with self._mu:
            if seq >= self._seq:
                self._seq = seq
                self._holder = holder or None
