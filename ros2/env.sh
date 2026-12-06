# Source this in every new Ubuntu terminal, from the BenchPilot folder:
#     source ros2/env.sh
# It turns on ROS 2 Lyrical, .venv-ros, the built BenchPilot ROS packages (if
# built) and tells BenchPilot which Python runs Opentrons' simulator.
_bp_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash
source "$_bp_root/.venv-ros/bin/activate"
if [ -f "$_bp_root/ros2/install/setup.bash" ]; then
  source "$_bp_root/ros2/install/setup.bash"
fi
export BENCHPILOT_OT2_PYTHON="$_bp_root/.venv-ot2/bin/python"
unset _bp_root
