# Simulated print cell (Isaac Sim)

Run an AxisForge print job on a simulated UR16e in NVIDIA Isaac Sim and watch the bead
being deposited. AxisForge itself is unchanged: `gcode_interpreter` runs with
`dry_run:=false` exactly as it does with the real robot, and a small ROS 2 node stands in
for the UR driver and the Portenta extruder. The setup runs natively on Ubuntu 24.04 with
ROS 2 Jazzy, without Docker, and installs nothing system-wide.

```text
gcode_interpreter (AxisForge, dry_run:=false, ur_master_sim.yaml)
   │ FollowJointTrajectory action                ▲ /joint_states (wall-clock stamps)
   │ /stepper/speed, /stepper/move               │
   ▼                                             │
ur_sim_driver ── /joint_command (500 Hz) ──► Isaac Sim print_cell.py
 (cubic Hermite interpolation of the       (sets the UR16e joints, draws the bead
  action, virtual extruder)                  while /stepper/speed > 0)
```

| Path | Purpose |
| --- | --- |
| [`isaac/print_cell.py`](isaac/print_cell.py) | Isaac Sim scene: table, UR16e, print bed, extruder; follows `/joint_command`, publishes `/joint_states`, draws the bead |
| [`isaac/deposition.py`](isaac/deposition.py) | Reads the deposited toolpath of a G-code file for `--preprint` (no Isaac dependency) |
| [`../src/axisforge_sim/`](../src/axisforge_sim) | `ur_sim_driver`: serves `/scaled_joint_trajectory_controller/follow_joint_trajectory` and subscribes to the extruder topics |
| [`../src/axisforge_bringup/config/ur_master_sim.yaml`](../src/axisforge_bringup/config/ur_master_sim.yaml) | Copy of `ur_master.yaml` with a flat bed and 5× print speed; the scene is built from it |
| [`../tools/gcode/atomslicer_to_axisforge.py`](../tools/gcode/atomslicer_to_axisforge.py) | Converts AtomSlicer 3-axis G-code into a file AxisForge accepts |
| [`env.bash`](env.bash) | Sources ROS 2, the dependency workspace, `.venv` and `install/` in one step |

## Setup (user-level, no sudo)

Prerequisites: Ubuntu 24.04 with ROS 2 Jazzy in `/opt/ros/jazzy`, an NVIDIA RTX GPU with
a recent driver, and about 30 GB of free disk space. Each step below writes only to the
home directory; deleting the directory undoes it.

### 1. Project virtual environment

```bash
cd ~/AxisForge
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt colcon-common-extensions \
  roboticstoolbox-python==1.1.1 spatialmath-python==1.1.9 spatialgeometry==1.1.0
```

colcon is installed into the venv, so `scripts/build.sh` finds it there. The Robotics
Toolbox pins are required: newer releases (1.4.x) fail the URDF check in
`install_ur_models.sh`.

### 2. ROS dependency workspace

`control_msgs`, `xacro` and `ur_description` are not part of a base Jazzy install. Build
them from source at the versions the Jazzy rosdistro lists:

```bash
mkdir -p ~/ros2_deps_ws/src && cd ~/ros2_deps_ws/src
git clone -b 5.11.0 --depth 1 https://github.com/ros-controls/control_msgs.git
git clone -b 2.2.0 --depth 1 https://github.com/ros/xacro.git
git clone -b 3.6.1 --depth 1 \
  https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git ur_description
cd ~/ros2_deps_ws
source /opt/ros/jazzy/setup.bash
source ~/AxisForge/.venv/bin/activate
colcon build --cmake-args -DBUILD_TESTING=OFF
```

`sim/env.bash` looks for this workspace in `~/ros2_deps_ws`; set `AXISFORGE_DEPS_WS` to use
another path.

### 3. AxisForge workspace

```bash
cd ~/AxisForge
source sim/env.bash
./scripts/install_ur_models.sh    # ends with "SUCCESS: Both UR16e models load ..."
./scripts/build.sh
source install/setup.bash
```

Both scripts use the sourced ROS distribution (Humble remains the default when none is
sourced).

### 4. Isaac Sim

Isaac Sim gets its own venv. It needs numpy 2.x, while AxisForge pins numpy 1.26.4.

```bash
/usr/bin/python3 -m venv ~/isaacsim-env    # Python 3.12
~/isaacsim-env/bin/pip install --upgrade pip
~/isaacsim-env/bin/pip install "isaacsim[all,extscache]==6.2.0.0" \
  --extra-index-url https://pypi.nvidia.com
```

The first start asks you to accept the NVIDIA Omniverse license agreement. For headless or
unattended runs, set `OMNI_KIT_ACCEPT_EULA=YES` once you have accepted it. `print_cell.py`
uses the system Jazzy `rclpy`, which also works with the Isaac Sim numpy. On first start it
downloads the UR16e asset from NVIDIA's asset server; when offline, pass a local copy with
`--robot-usd`.

## Preparing an AtomSlicer job

AtomSlicer's 3-axis G-code contains printer-specific start and end code that AxisForge
rejects or cannot reach: Klipper `BED_MESH_PROFILE`, `T0`, a purge line, `G28` and park moves
beyond the bed. The converter keeps only the toolpath, recentres the part on the 235 mm
bed, marks each layer with `;LAYER:n`, and fails if the part leaves the bed:

```bash
source sim/env.bash
SRC=~/AtomSlicer/data/gcodes/naca2412_upper_half_s05.gcode
python tools/gcode/atomslicer_to_axisforge.py "$SRC" src/print_control/gcode/naca2412_s05.gcode
python tools/gcode/atomslicer_to_axisforge.py "$SRC" src/print_control/gcode/naca2412_s05_L0.gcode --layers 0
```

Use `--layers A-B` to select a range of layers and `--bed W D` for another bed size.

AtomSlicer paths consist of short segments (about 0.3 mm), and nearly every vertex bends
slightly. AxisForge's look-ahead treats each vertex as a corner. It caps the speed there
and samples it with extra points, so a whole layer exceeds `max_continuous_points` and
fails preflight. The converter therefore merges consecutive printing moves with
Douglas–Peucker (`--simplify`, default 0.02 mm, well below `path_tolerance_mm` = 0.2). The
merged E value is the exact sum of the original moves. For the NACA 2412 example this
reduces 237,541 moves to 31,440.

## Running

Use three terminals, all with the same `ROS_DOMAIN_ID`.

```bash
# Terminal 1: Isaac Sim. Wait for "[print_cell] ready".
cd ~/AxisForge
source /opt/ros/jazzy/setup.bash
~/isaacsim-env/bin/python sim/isaac/print_cell.py \
  --config "$PWD/src/axisforge_bringup/config/ur_master_sim.yaml"    # --camera bed for a close-up

# Terminal 2: simulated UR controller and extruder
cd ~/AxisForge && source sim/env.bash
ros2 run axisforge_sim ur_sim_driver

# Terminal 3: AxisForge, unchanged launch file
cd ~/AxisForge && source sim/env.bash
ros2 launch axisforge_bringup ur_master.launch.py \
  config:="$PWD/src/axisforge_bringup/config/ur_master_sim.yaml" \
  file:="$PWD/src/print_control/gcode/naca2412_s05_L0.gcode" dry_run:=false
```

Start with the single-layer file `_L0`. Replace it with `naca2412_s05.gcode` to print the
whole part.

The scene has two cameras, `/World/cameras/overview` (the whole cell) and
`/World/cameras/bed` (a close-up of the bed). `--camera` chooses the camera shown at
start-up. In the window, switch between them with the camera menu at the top left of the
viewport. Moving the view with the mouse moves the selected camera. To stop Isaac Sim,
press Ctrl+C in Terminal 1 or close the window.

### Watching only the last layers

To watch the last layers without waiting for the earlier ones, run AxisForge on a file with
only those layers and let Isaac draw the earlier layers as already printed. For the
13-layer NACA example (layers 0–12):

```bash
# Once: a job with layers 10-12. Subsets keep the whole part's placement and layer numbers.
source sim/env.bash
python tools/gcode/atomslicer_to_axisforge.py ~/AtomSlicer/data/gcodes/naca2412_upper_half_s05.gcode \
  src/print_control/gcode/naca2412_s05_L10-12.gcode --layers 10-12

# Terminal 1: add the already printed layers 0-9 from the whole-part file
~/isaacsim-env/bin/python sim/isaac/print_cell.py \
  --config "$PWD/src/axisforge_bringup/config/ur_master_sim.yaml" \
  --preprint "$PWD/src/print_control/gcode/naca2412_s05.gcode" --preprint-layers 0-9

# Terminal 3: file:="$PWD/src/print_control/gcode/naca2412_s05_L10-12.gcode"
```

The preprinted layers are drawn from the G-code with AxisForge's own bed transform
([`isaac/deposition.py`](isaac/deposition.py)), in the same bead style and colours as the
live bead, so the new layers land exactly on them. They are only a picture: AxisForge
does not know about them, and nothing checks for collisions. The `--preprint-layers` range
must end just before the first layer of the job, or layers are missing or drawn twice.

Other modes:

- `print_cell.py --check --screenshot cell.png`: builds the scene headless, compares the
  nozzle tip in Isaac with the AxisForge DH model, draws a test bead (or the `--preprint`
  layers), prints `CHECK PASS` or `FAIL` and exits.
- `print_cell.py --headless --snapshot out.png --snapshot-period 10`: runs without a window
  and saves the viewport periodically.
- `ur_sim_driver --mock --config <yaml>`: publishes `/joint_states` itself, starting from
  `dry_run_seed_deg`, for end-to-end tests without Isaac Sim.

## How it works and what it does not model

- **Frames.** The Isaac world frame is the UR `base_link` frame, with the robot at the
  origin and the table top at z = 0. AxisForge's DH `base` frame is `base_link` rotated π
  about Z. The bed is placed from `x_offset`, `y_offset`, `z_offset`, `origin_at_center` and
  `bed_size_mm` with the same rule AxisForge uses. The extruder hangs from `wrist_3_link`
  (tool0), with the nozzle tip at `tcp_offset_mm`. At start-up the script prints the
  nozzle-tip position from both Isaac and the DH model; they agree to about 0.001 mm.
- **Kinematic only.** The driver interpolates each action with the same cubic Hermite
  function AxisForge uses for planning (`print_control.motion_planner.cubic_joint_state`).
  Isaac sets the joint positions directly every frame, with gravity disabled. The
  simulation therefore checks reachability, joint paths, timing, bed geometry and the
  action and extruder protocol. It does not model controller tracking, dynamics, contacts
  or material flow.
- **Bead.** While `/stepper/speed` is positive, Isaac computes the nozzle tip from every
  `/joint_command` message (500 Hz) and adds a point every `--sample-mm`. The bead is drawn
  as 0.6 mm curves coloured by height, independent of the render frame rate. The driver
  integrates the stepper topics and logs the filament length delivered after each action.
- **Real time.** AxisForge executes on the wall clock, and `/joint_states` must carry
  wall-clock stamps (AxisForge drops messages more than 1 s old), so the simulation cannot
  run faster than real time. With the real robot's limits from `ur_master.yaml`, layer 0
  of the NACA example takes about 13 min of motion after 2–3 min of preflight. The whole
  part needs about 41 min of preflight (2.6 GB RAM) and 3.1 h of motion (11,099 s
  nominal). AxisForge stretches each continuous action uniformly whenever one
  tight turn exceeds the path or joint acceleration limits. A layer therefore runs at the
  speed allowed by its tightest turn, and `print_speed_multiplier` cannot shorten it below
  that. Raising `max_path_acceleration_mm_s2` to 500 shortens layer 0 to 513 s (from 795 s).
  Raising the joint limits as well, to 60°/s and 240°/s², shortens it to 451 s. Change
  these only in the simulation config.

## Troubleshooting

- **Window opens but stays empty or black.** Kit logs are in
  `~/isaacsim-env/lib/python3.12/site-packages/isaacsim/kit/logs/Kit/Isaac-Sim Python/6.2/`.
  If they show `NVML_ERROR_LIB_RM_VERSION_MISMATCH` or `No device could be created`, and
  `nvidia-smi` prints `Driver/library version mismatch`, the NVIDIA driver was upgraded
  (for example by unattended-upgrades) but the old kernel module is still loaded. Reboot
  the machine. Headless runs fail the same way.
