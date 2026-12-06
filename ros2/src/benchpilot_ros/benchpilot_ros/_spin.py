"""Small helpers shared by the BenchPilot ROS 2 nodes."""

from __future__ import annotations

import builtins
import json
import threading
from typing import Any

from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

#: For topics whose last message a late subscriber must still get (who holds the zone, the run state).
LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Spinner:
    """Spins a node in a background thread, so plain (non-ROS) code in other
    threads can call services and actions on it and wait for the answers."""

    def __init__(self, node: Node, threads: int = 4) -> None:
        self.node = node
        self.executor = MultiThreadedExecutor(num_threads=threads)
        self.executor.add_node(node)
        self._thread = threading.Thread(target=self._spin, name=f"spin-{node.get_name()}", daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # shutdown while spinning
            pass

    def shutdown(self) -> None:
        self.executor.shutdown(timeout_sec=1.0)


def wait_future(future, timeout_s: float | None):
    """Wait for an rclpy future from a thread that is not spinning. Returns its
    result, or raises TimeoutError. The node must be spun by a Spinner."""
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout_s):
        raise TimeoutError(f"no answer within {timeout_s:g} s")
    return future.result()


def to_json(value: Any) -> str:
    return json.dumps(value, default=str)


def exception_from(type_name: str, message: str) -> Exception:
    """Rebuild an exception the remote driver raised. Built-in types come back as
    themselves (so a ConnectionError is still a ConnectionError for the orchestrator);
    anything else becomes a RuntimeError that names the original type."""
    cls = getattr(builtins, type_name, None)
    if isinstance(cls, type) and issubclass(cls, Exception):
        return cls(message)
    return RuntimeError(f"{type_name}: {message}")
