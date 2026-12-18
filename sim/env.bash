# Source in every AxisForge terminal on a native ROS 2 Jazzy host (no Docker):
#   source sim/env.bash
# Layers: system ROS 2, the user dependency workspace (control_msgs, xacro, ur_description),
# the project .venv and this workspace's install/ overlay.
_axisforge_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [[ -f "${AXISFORGE_DEPS_WS:-$HOME/ros2_deps_ws}/install/setup.bash" ]]; then
    source "${AXISFORGE_DEPS_WS:-$HOME/ros2_deps_ws}/install/setup.bash"
fi
source "$_axisforge_root/.venv/bin/activate"
if [[ -f "$_axisforge_root/install/setup.bash" ]]; then
    source "$_axisforge_root/install/setup.bash"
fi
unset _axisforge_root
