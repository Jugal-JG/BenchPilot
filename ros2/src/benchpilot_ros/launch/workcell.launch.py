"""Start BenchPilot's simulated workcell over ROS 2 and run one plan.

    ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml
    ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml faults:=arm_ot2_to_reader:drop_plate

Three nodes:
  zone_lock_server  (C++)     owns the OT-2 zone lock: service /benchpilot/zone_lock
  workcell          (Python)  the arm (MuJoCo), OT-2 (Opentrons' simulator) and reader, one action each
  scheduler         (Python)  runs the plan as an action client; when it ends, everything shuts down

Arguments: plan (required), arm (mujoco|fake), ot2 (sim|fake), faults ("STEP:KIND[,...]"),
runs_dir (default: runs, relative to where you start it), ot2_python (default: $BENCHPILOT_OT2_PYTHON),
speed (fake machines only), step_timeout / abort_timeout (seconds; short ones make fault tests quick),
quiet, run_scheduler (false = start only the workcell and the zone lock),
wait_listeners (wait for that many /benchpilot/run_events listeners before the run starts).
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
    plan = Path(get("plan")).expanduser().resolve()
    if not plan.is_file():
        raise RuntimeError(f"plan file not found: {plan} (give a full path, e.g. plan:=$PWD/plans/water_run.yaml)")
    ot2_python = get("ot2_python") or os.environ.get("BENCHPILOT_OT2_PYTHON", "")
    zone = Node(package="benchpilot_zone_lock", executable="zone_lock_server", name="zone_lock_server",
                output="screen")
    workcell = Node(package="benchpilot_ros", executable="workcell", name="workcell", output="screen",
                    parameters=[{"arm": get("arm"), "ot2": get("ot2"), "faults": get("faults"),
                                 "base_dir": str(plan.parent.parent),  # same rule as `python -m benchpilot run`
                                 "ot2_python": ot2_python, "speed": float(get("speed"))}])
    actions = [zone, workcell]
    if get("run_scheduler").lower() in ("true", "1", "yes"):
        args = [str(plan), "--runs-dir", get("runs_dir")]
        if get("quiet").lower() in ("true", "1", "yes"):
            args.append("--quiet")
        if get("step_timeout"):
            args += ["--step-timeout", get("step_timeout")]
        if get("abort_timeout"):
            args += ["--abort-timeout", get("abort_timeout")]
        if get("wait_listeners") not in ("", "0"):
            args += ["--wait-listeners", get("wait_listeners")]
        scheduler = Node(package="benchpilot_ros", executable="scheduler", name="benchpilot_scheduler",
                         output="screen", arguments=args, emulate_tty=True)
        actions += [scheduler, RegisterEventHandler(OnProcessExit(
            target_action=scheduler, on_exit=[EmitEvent(event=Shutdown(reason="plan finished"))]))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("plan", description="full path to a plan YAML, e.g. $PWD/plans/water_run.yaml"),
        DeclareLaunchArgument("arm", default_value="mujoco", choices=["mujoco", "fake"]),
        DeclareLaunchArgument("ot2", default_value="sim", choices=["sim", "fake"]),
        DeclareLaunchArgument("faults", default_value="", description="e.g. arm_ot2_to_reader:drop_plate"),
        DeclareLaunchArgument("runs_dir", default_value="runs"),
        DeclareLaunchArgument("ot2_python", default_value="",
                              description="Python 3.11 with opentrons 8.8.2 (default: $BENCHPILOT_OT2_PYTHON)"),
        DeclareLaunchArgument("speed", default_value="1.0", description="speed of the fake machines"),
        DeclareLaunchArgument("quiet", default_value="false"),
        DeclareLaunchArgument("step_timeout", default_value="",
                              description="replace every step's timeout, seconds (e.g. 3 for fault tests)"),
        DeclareLaunchArgument("abort_timeout", default_value="", description="seconds (default 5)"),
        DeclareLaunchArgument("run_scheduler", default_value="true"),
        DeclareLaunchArgument("wait_listeners", default_value="0",
                              description="wait for this many /benchpilot/run_events listeners before starting"),
        OpaqueFunction(function=_nodes),
    ])
