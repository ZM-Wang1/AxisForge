#!/bin/bash
# Keep ROS console entry points on the Python that owns the project dependencies.
set -eo pipefail

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-$PROJECT_DIR/.venv/bin/python}"
if [[ ! -x "$PYTHON_BIN" ]]; then
    echo "Project Python not found: $PYTHON_BIN. See README.md for .venv setup." >&2
    exit 1
fi

# Humble by default (Docker/README); a sourced distro such as Jazzy is kept.
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
cd -- "$PROJECT_DIR"
# Run colcon with the project Python: a system colcon keeps its system-Python shebang
# even in a venv. A colcon installed into .venv (user-level installs) is used if present.
COLCON_BIN="$(command -v colcon || echo /usr/bin/colcon)"
exec "$PYTHON_BIN" "$COLCON_BIN" build --base-paths src "$@"
