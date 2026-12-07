"""Start BenchPilot's simulated workcell over ROS 2 with the REST API and dashboard.

    ros2 launch benchpilot_ros api.launch.py
    then open http://localhost:8000 (the dashboard) or http://localhost:8000/docs (the API)

Three nodes, one command:
  zone_lock_server  (C++)     the OT-2 zone lock: service /benchpilot/zone_lock
  workcell          (Python)  the arm (MuJoCo), OT-2 (Opentrons' simulator) and reader, one action each
  api               (Python)  the REST API + dashboard; runs plans over ROS 2, one at a time

Unlike workcell.launch.py there is no plan argument: you pick the plan, the machines
and any faults per run, in the dashboard or with curl. Ctrl+C stops everything
(a run that is still going is aborted first).

Arguments: port (default 8000), host (default 127.0.0.1), arm / ot2 (the machines the
workcell starts with; each run sets its own), runs_dir (default: runs/ in the BenchPilot
folder), ot2_python (default: $BENCHPILOT_OT2_PYTHON).
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ot2_python = get("ot2_python") or os.environ.get("BENCHPILOT_OT2_PYTHON", "")
    zone = Node(package="benchpilot_zone_lock", executable="zone_lock_server", name="zone_lock_server",
                output="screen")
    workcell = Node(package="benchpilot_ros", executable="workcell", name="workcell", output="screen",
                    parameters=[{"arm": get("arm"), "ot2": get("ot2"), "faults": "", "base_dir": "",
                                 "ot2_python": ot2_python, "speed": 1.0}])
    # (no --root: the nodes find the BenchPilot folder themselves, through .venv-ros)
    args = ["--host", get("host"), "--port", get("port")]
    if get("runs_dir"):
        args += ["--runs-dir", str(Path(get("runs_dir")).expanduser().resolve())]
    api = Node(package="benchpilot_ros", executable="api", name="benchpilot_api", output="screen",
               arguments=args, emulate_tty=True)
    return [zone, workcell, api, RegisterEventHandler(OnProcessExit(
        target_action=api, on_exit=[EmitEvent(event=Shutdown(reason="API stopped"))]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8000"),
        DeclareLaunchArgument("host", default_value="127.0.0.1",
                              description="127.0.0.1 = this computer only (Windows reaches it as localhost)"),
        DeclareLaunchArgument("arm", default_value="mujoco", choices=["mujoco", "fake"]),
        DeclareLaunchArgument("ot2", default_value="sim", choices=["sim", "fake"]),
        DeclareLaunchArgument("runs_dir", default_value=""),
        DeclareLaunchArgument("ot2_python", default_value="",
                              description="Python 3.11 with opentrons 8.8.2 (default: $BENCHPILOT_OT2_PYTHON)"),
        OpaqueFunction(function=_nodes),
    ])
