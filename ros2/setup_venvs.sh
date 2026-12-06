#!/usr/bin/env bash
# Makes the two Python environments the ROS 2 version needs. Run it once, in
# Ubuntu, from the BenchPilot folder, after ROS 2 Lyrical is installed:
#
#     bash ros2/setup_venvs.sh
#
#   .venv-ros  Ubuntu's Python 3.14 (the one ROS 2 Lyrical uses) + MuJoCo, pydantic, ...
#              and BenchPilot itself. The ROS nodes run in it.
#   .venv-ot2  Python 3.11 + opentrons 8.8.2, only for Opentrons' OT-2 simulator,
#              which crashes on Python 3.14. BenchPilot starts it as a separate
#              process (it always did), so nothing else needs Python 3.11.
#
# Nothing here uses sudo or changes anything outside this folder, except that uv
# keeps its downloaded Python 3.11 in ~/.local/share/uv.
set -euo pipefail
cd "$(dirname "$0")/.."

echo "== .venv-ros (Python $(python3 -c 'import sys; print(sys.version.split()[0])'))"
python3 -m venv --system-site-packages .venv-ros
.venv-ros/bin/python -m pip install --quiet --upgrade pip
.venv-ros/bin/python -m pip install --quiet -r ros2/requirements-ros.txt
# "import benchpilot" works in .venv-ros from any folder: point it at this folder.
.venv-ros/bin/python - <<'PY'
import pathlib, site
pth = pathlib.Path(site.getsitepackages()[0]) / "benchpilot.pth"
pth.write_text(str(pathlib.Path.cwd()) + "\n")
print(f"   wrote {pth}")
PY

echo "== .venv-ot2 (Python 3.11 for Opentrons' simulator)"
.venv-ros/bin/uv venv --quiet --python 3.11 .venv-ot2
.venv-ros/bin/uv pip install --quiet --python .venv-ot2/bin/python "opentrons==8.8.2"

echo "== check"
.venv-ros/bin/python -c "import benchpilot, mujoco, pydantic, yaml, sys; print('   .venv-ros: Python', sys.version.split()[0], '| mujoco', mujoco.__version__)"
.venv-ot2/bin/python -c "import opentrons, sys; print('   .venv-ot2: Python', sys.version.split()[0], '| opentrons', opentrons.__version__)"
echo "done. Next: source ros2/env.sh, then build (see ros2/README.md)"
