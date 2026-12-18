"""Isaac Sim print cell: a UR16e and a print bed on a table, driven by AxisForge over ROS 2.

The robot follows /joint_command (from `ros2 run axisforge_sim ur_sim_driver`) kinematically
and publishes /joint_states with wall-clock stamps, as AxisForge requires. While AxisForge
streams a positive /stepper/speed, the nozzle tip is traced as a deposited bead.

Cell geometry comes from the same AxisForge parameter YAML the interpreter uses: bed size
and offsets, TCP offset and the start pose (dry_run_seed_deg). The world frame is the UR
ROS `base_link` frame; AxisForge (DH) `base` coordinates map to it by a pi rotation about Z.

Run with the Isaac Sim venv after sourcing ROS 2 Jazzy:
    source /opt/ros/jazzy/setup.bash
    ~/isaacsim-env/bin/python sim/isaac/print_cell.py \
        --config src/axisforge_bringup/config/ur_master_sim.yaml
Use --check to verify the scene and kinematics headless, print the result and exit.
To watch only the last layers, draw the earlier ones as already printed and run AxisForge
on a file with the remaining layers (atomslicer_to_axisforge.py --layers 10-12):
    --preprint src/print_control/gcode/naca2412_s05.gcode --preprint-layers 0-9
"""

import argparse
import math
import os
import signal
import threading
import time

import numpy as np
import yaml

from deposition import gcode_offset_mm, parse_layer_range, read_deposition

parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
parser.add_argument('--config', required=True, help='AxisForge parameter YAML (ur_master_sim.yaml)')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--check', action='store_true',
                    help='Build the scene, compare nozzle kinematics with the DH model and exit')
parser.add_argument('--screenshot', help='With --check: save a viewport PNG here')
parser.add_argument('--camera', choices=('overview', 'bed'), default='overview',
                    help='Initial viewpoint: whole cell or a close-up of the bed (both are '
                         'cameras under /World/cameras, selectable in the viewport camera menu)')
parser.add_argument('--snapshot', help='While running: overwrite this PNG every --snapshot-period')
parser.add_argument('--snapshot-period', type=float, default=30.0, help='Seconds [30]')
parser.add_argument('--robot-usd', help='Local UR16e USD instead of the Isaac asset root')
parser.add_argument('--table-height', type=float, default=0.75, help='Table top height [m]')
parser.add_argument('--sample-mm', type=float, default=0.3, help='Bead sampling distance [mm]')
parser.add_argument('--bead-width-mm', type=float, default=0.6)
parser.add_argument('--layer-height-mm', type=float, default=0.3)
parser.add_argument('--color-range-mm', type=float, default=4.0,
                    help='Bead colour spans this height above the bed [mm]')
parser.add_argument('--preprint', metavar='GCODE',
                    help='Draw layers of this AxisForge G-code (e.g. the whole converted part) '
                         'as already printed, so a job of the remaining layers continues on them')
parser.add_argument('--preprint-layers', metavar='N|A-B',
                    help='Layers of --preprint to draw, by ;LAYER:n number [all]')
args, _ = parser.parse_known_args()
if args.preprint_layers and not args.preprint:
    parser.error('--preprint-layers needs --preprint')
try:  # fail before the minute-long Kit start-up
    preprint_layers = parse_layer_range(args.preprint_layers) if args.preprint_layers else None
except ValueError as error:
    parser.error(f'--preprint-layers: {error}')
if args.preprint and not os.path.isfile(args.preprint):
    parser.error(f'--preprint: no such file {args.preprint}')

from isaacsim import SimulationApp  # noqa: E402  (Kit must start before other omni imports)

simulation_app = SimulationApp({'headless': args.headless or args.check})

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import omni.kit.app  # noqa: E402
from isaacsim.core.experimental.objects import (  # noqa: E402
    Cone, Cube, Cylinder, DistantLight, DomeLight, GroundPlane,
)
from isaacsim.core.experimental.prims import Articulation, XformPrim  # noqa: E402
from isaacsim.core.rendering_manager import ViewportManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.storage.native import get_assets_root_path, path_join  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: E402

# System ROS 2 Jazzy rclpy (Python 3.12, same as Isaac Sim 6.2).
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float32, Float32MultiArray  # noqa: E402

ROBOT = '/World/ur16e'
TOOL0 = ROBOT + '/wrist_3_link'  # tool0 coincides with wrist_3_link in ur_description
CAMERAS = '/World/cameras'
JOINT_NAMES = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
# AxisForge's DH model (models/ur16e/DH/UR16e.py), used for the kinematic self-check.
DH_A = (0.0, -0.4784, -0.36, 0.0, 0.0, 0.0)
DH_D = (0.1807, 0.0, 0.0, 0.17415, 0.11985, 0.11655)
DH_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)
BASE_TO_LINK = np.diag([-1.0, -1.0, 1.0])  # DH base -> ROS base_link (pi about Z)


def dh_tool0(q):
    """UR16e tool0 pose (4x4) in the DH base frame."""
    pose = np.eye(4)
    for theta, d, a, alpha in zip(q, DH_D, DH_A, DH_ALPHA):
        ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
        pose = pose @ np.array([[ct, -st * ca, st * sa, a * ct],
                                [st, ct * ca, -ct * sa, a * st],
                                [0.0, sa, ca, d],
                                [0.0, 0.0, 0.0, 1.0]])
    return pose


def quat_to_matrix(wxyz):
    w, x, y, z = wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def turbo(t):
    """Polynomial approximation of the turbo colormap for t in [0, 1]."""
    t = min(max(t, 0.0), 1.0)
    r = 0.13572138 + t * (4.61539260 + t * (-42.66032258 + t * (
        132.13108234 + t * (-152.94239396 + t * 59.28637943))))
    g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (
        -14.18503333 + t * (4.27729857 + t * 2.82956604))))
    b = 0.10667330 + t * (12.64194608 + t * (-60.58204836 + t * (
        110.36276771 + t * (-89.90310912 + t * 27.34824973))))
    return (min(max(r, 0.0), 1.0), min(max(g, 0.0), 1.0), min(max(b, 0.0), 1.0))


class CellGeometry:
    """Cell layout in the world (= base_link) frame, from the AxisForge YAML."""

    def __init__(self, path):
        with open(path) as source:
            params = yaml.safe_load(source)['gcode_interpreter']['ros__parameters']
        bed = np.asarray(params['bed_size_mm'], dtype=float)
        self.gcode_offset = gcode_offset_mm(params)  # the bed spans G-code [0, bed]
        self.bed_size = bed / 1000.0
        self.bed_center = self.gcode_to_world(np.r_[bed / 2, 0.0])  # top surface centre
        self.tcp = np.asarray(params['tcp_offset_mm'], dtype=float) / 1000.0
        self.seed = np.deg2rad(params['dry_run_seed_deg'])

    def gcode_to_world(self, points_mm):
        """G-code mm -> world m: GCodeConfig.transform (flat bed), then DH base -> base_link."""
        return (np.asarray(points_mm, dtype=float) + self.gcode_offset) @ BASE_TO_LINK.T / 1000.0


def nozzle_tip(q, tcp):
    """Nozzle tip in the world (base_link) frame from AxisForge's DH model."""
    pose = dh_tool0(q)
    return BASE_TO_LINK @ (pose[:3, 3] + pose[:3, :3] @ tcp)


class RosInterface(Node):
    """/joint_command in, /joint_states out, /stepper/* for the deposition trace.

    The bead is sampled from the setpoint stream (500 Hz from ur_sim_driver), not per
    rendered frame, so its resolution does not depend on the frame rate. With kinematic
    tracking the setpoint is the simulated pose (checked against Isaac at startup).
    """

    def __init__(self, tcp):
        super().__init__('isaac_print_cell')
        self.lock = threading.Lock()
        self.tcp = tcp
        self.command = None
        self.extruder_speed = 0.0
        self.extruding = False
        self.pending = []  # nozzle tips while extruding; None ends a strand
        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(JointState, '/joint_command', self.on_command, 100)
        self.create_subscription(Float32, '/stepper/speed', self.on_speed, 10)
        self.create_subscription(Float32MultiArray, '/stepper/move', lambda _: None, 10)

    def on_command(self, msg):
        mapping = dict(zip(msg.name, msg.position))
        if not all(name in mapping for name in JOINT_NAMES):
            return
        command = np.array([mapping[name] for name in JOINT_NAMES])
        with self.lock:
            self.command = command
            if self.extruder_speed > 0:
                self.pending.append(nozzle_tip(command, self.tcp))
                self.extruding = True
            elif self.extruding:
                self.pending.append(None)
                self.extruding = False

    def on_speed(self, msg):
        with self.lock:
            self.extruder_speed = float(msg.data)

    def latest(self):
        with self.lock:
            return None if self.command is None else self.command.copy()

    def drain(self):
        with self.lock:
            pending, self.pending = self.pending, []
        return pending

    def publish_state(self, names, positions, velocities):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()  # wall clock: AxisForge checks age
        msg.name = list(names)
        msg.position = [float(v) for v in positions]
        msg.velocity = [float(v) for v in velocities]
        self.state_pub.publish(msg)


def hex_rgb(text):
    return tuple(int(text[i:i + 2], 16) / 255.0 for i in (1, 3, 5))


def preview_material(stage, path, color=None, roughness=0.5, metallic=0.0):
    """UsdPreviewSurface; color=None reads the displayColor primvar (per-vertex colours)."""
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + '/surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    diffuse = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
    if color is None:
        reader = UsdShade.Shader.Define(stage, path + '/display_color')
        reader.CreateIdAttr('UsdPrimvarReader_float3')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('displayColor')
        diffuse.ConnectToSource(reader.ConnectableAPI(), 'result')
        reader.CreateOutput('result', Sdf.ValueTypeNames.Float3)
    else:
        diffuse.Set(Gf.Vec3f(*(hex_rgb(color) if isinstance(color, str) else color)))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return material


def bind(stage, prim_path, material):
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(prim_path)).Bind(material)


class BeadTrace:
    """Deposited bead as chunked linear BasisCurves; only the open chunk is rewritten."""

    def __init__(self, stage, root, width, color_range, max_points=4096):
        self.stage, self.root, self.width = stage, root, width
        self.color_range, self.max_points = color_range, max_points
        UsdGeom.Xform.Define(stage, root)
        self.material = preview_material(stage, root + '/bead_material', None, roughness=0.35)
        self.chunks = 0
        self.strand_open = False
        self.total_points = 0
        self._new_chunk()

    def _new_chunk(self):
        self.curve = UsdGeom.BasisCurves.Define(self.stage, f'{self.root}/chunk_{self.chunks:04d}')
        self.curve.CreateTypeAttr(UsdGeom.Tokens.linear)
        self.curve.CreateWrapAttr(UsdGeom.Tokens.nonperiodic)
        self.curve.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        self.curve.CreateWidthsAttr(Vt.FloatArray([self.width]))
        self.color = self.curve.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
        bind(self.stage, self.curve.GetPath(), self.material)
        self.chunks += 1
        self.points, self.colors, self.counts = [], [], []
        self.dirty = False

    def add(self, point, height):
        if len(self.points) >= self.max_points:
            last = (self.points[-1], self.colors[-1]) if self.strand_open else None
            self.flush()
            self._new_chunk()
            if last is not None:  # continue the strand across chunks
                self.points.append(last[0])
                self.colors.append(last[1])
                self.counts.append(1)
        if not self.strand_open:
            self.counts.append(0)
            self.strand_open = True
        self.points.append(Gf.Vec3f(*map(float, point)))
        self.colors.append(Gf.Vec3f(*turbo(height / self.color_range)))
        self.counts[-1] += 1
        self.total_points += 1
        self.dirty = True

    def end_strand(self):
        self.strand_open = False

    def flush(self):
        """Write the open chunk (curves need at least two vertices)."""
        if not self.dirty:
            return
        points, colors, counts, start = [], [], [], 0
        for count in self.counts:
            if count >= 2:
                points += self.points[start:start + count]
                colors += self.colors[start:start + count]
                counts.append(count)
            start += count
        if counts:
            self.curve.GetPointsAttr().Set(Vt.Vec3fArray(points))
            self.curve.GetCurveVertexCountsAttr().Set(Vt.IntArray(counts))
            self.color.Set(Vt.Vec3fArray(colors))
        self.dirty = False


def draw_preprint(stage, cell, path, layers, drop):
    """Draw G-code layers as already deposited, exactly where AxisForge would print them."""
    strands = read_deposition(path, layers)
    if not strands:
        selection = f'layers {layers[0]}-{layers[1]}' if layers else 'any layer'
        raise ValueError(f'{path}: no deposition in {selection} (are there ;LAYER:n markers?)')
    trace = BeadTrace(stage, '/World/preprint', args.bead_width_mm / 1000, args.color_range_mm)
    for _, vertices in strands:
        for gcode, point in zip(vertices, cell.gcode_to_world(vertices)):
            trace.add(point - drop, gcode[2])  # colour by height above the bed, as when live
        trace.end_strand()
    trace.flush()
    found = sorted({layer for layer, _ in strands if layer is not None})
    span = f'layers {found[0]}-{found[-1]}' if found else 'all moves'
    print(f'[print_cell] preprinted {span} of {path}: {len(strands)} strands, '
          f'{trace.total_points} points', flush=True)


def build_scene(cell, robot_usd):
    """Floor, table, print bed, UR16e and a simplified extruder; world = base_link."""
    stage_utils.create_new_stage(template='default stage')
    stage = stage_utils.get_current_stage()
    height = args.table_height
    materials = {}

    def material(color, **kwargs):
        if color not in materials:
            materials[color] = preview_material(
                stage, f'/World/Looks/m_{color.lstrip("#")}', color, **kwargs)
        return materials[color]

    def add_box(path, center, size, color, local=False, **kwargs):
        place = {'translations' if local else 'positions': [list(center)]}
        Cube(path, sizes=1.0, scales=[list(size)], colors=color, **place)
        bind(stage, path, material(color, **kwargs))

    GroundPlane('/World/ground', positions=[[0.0, 0.0, -height]])
    DomeLight('/World/dome').set_intensities(np.array([800.0]))
    DistantLight('/World/sun').set_intensities(np.array([1500.0]))

    # Table: the robot base and the bed stand on its top (z = 0).
    bed = cell.bed_center
    lo = np.minimum([0.0, 0.0], bed[:2]) - 0.35
    hi = np.maximum([0.0, 0.0], bed[:2]) + 0.35
    top = 0.04
    add_box('/World/table/top', [*(lo + hi) / 2, -top / 2], [*(hi - lo), top], '#8b6a4a')
    for i, (x, y) in enumerate([(lo[0] + 0.05, lo[1] + 0.05), (lo[0] + 0.05, hi[1] - 0.05),
                                (hi[0] - 0.05, lo[1] + 0.05), (hi[0] - 0.05, hi[1] - 0.05)]):
        add_box(f'/World/table/leg_{i}', [x, y, -(height + top) / 2],
                [0.06, 0.06, height - top], '#5a4632')

    # Print bed: aluminium stand and a PEI sheet whose top is AxisForge's z_offset.
    plate = 0.004
    bx, by = cell.bed_size
    add_box('/World/bed/stand', [bed[0], bed[1], (bed[2] - plate) / 2],
            [bx * 0.8, by * 0.8, bed[2] - plate], '#9aa0a6', metallic=0.6, roughness=0.35)
    add_box('/World/bed/plate', [bed[0], bed[1], bed[2] - plate / 2], [bx, by, plate], '#262626',
            roughness=0.8)

    usd = robot_usd or path_join(get_assets_root_path(),
                                 'Isaac/Robots/UniversalRobots/ur16e/ur16e.usd')
    print(f'[print_cell] robot asset: {usd}')
    stage_utils.add_reference_to_stage(usd_path=usd, path=ROBOT)

    # Simplified extruder in tool0 coordinates (z out of the flange, nozzle tip at TCP).
    tip, tool = cell.tcp, TOOL0 + '/extruder/'
    Cylinder(tool + 'mount', radii=0.045, heights=0.012, axes='Z',
             translations=[[0.0, 0.0, 0.006]], colors='#30343a')
    bind(stage, tool + 'mount', material('#30343a'))
    add_box(tool + 'bracket', [tip[0] / 2, tip[1] / 2, 0.018],
            [abs(tip[0]) + 0.05, 0.05, 0.012], '#30343a', local=True)
    body_top, body_bottom = 0.024, tip[2] - 0.03
    add_box(tool + 'body', [tip[0], tip[1], (body_top + body_bottom) / 2],
            [0.05, 0.05, body_bottom - body_top], '#d24a1d', local=True)
    add_box(tool + 'heater', [tip[0], tip[1], tip[2] - 0.019], [0.02, 0.02, 0.012],
            '#c0c0c0', local=True, metallic=0.8, roughness=0.3)
    Cone(tool + 'nozzle', radii=0.004, heights=0.007, axes='Z',
         translations=[[tip[0], tip[1], tip[2] - 0.0035]], colors='#d4a017')
    bind(stage, tool + 'nozzle', material('#d4a017', metallic=0.9, roughness=0.25))
    return stage


def disable_gravity(stage):
    """Nothing is dynamic: no gravity, so the teleported arm cannot sag between steps."""
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            UsdPhysics.Scene(prim).GetGravityMagnitudeAttr().Set(0.0)


def add_cameras(stage, cell):
    """Stage cameras for the named viewpoints (world = base_link frame).

    Kit's own /OmniverseKit_Persp lives in the session layer and the GUI viewport resets
    it after a new stage loads, so viewpoints are real cameras the viewport is switched to.
    """
    bed = cell.bed_center
    views = {
        'overview': ([bed[0] + 1.2, bed[1] - 1.5, 1.0], [bed[0] * 0.5, bed[1] * 0.5, 0.25]),
        'bed': ([bed[0] + 0.16, bed[1] - 0.2, bed[2] + 0.14], list(bed)),
    }
    for name, (eye, target) in views.items():
        camera = UsdGeom.Camera.Define(stage, f'{CAMERAS}/{name}')
        camera.CreateFocalLengthAttr(18.15)  # same field of view as Kit's perspective camera
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.005, 100.0))
        ViewportManager.set_camera_view(camera.GetPath().pathString, eye=eye, target=target)


def show_camera(name):
    """Point the active viewport (window or headless) at one of the add_cameras views."""
    ViewportManager.wait_for_viewport()
    ViewportManager.set_camera(f'{CAMERAS}/{name}')


def tool0_pose():
    positions, orientations = XformPrim(TOOL0).get_world_poses()
    return np.asarray(positions.numpy()[0], float), quat_to_matrix(orientations.numpy()[0])


def kinematic_check(cell, robot, q):
    """Compare the simulated nozzle tip with AxisForge's DH model at joint state q."""
    position, rotation = tool0_pose()
    sim_tip = position + rotation @ cell.tcp
    dh_tip = nozzle_tip(q, cell.tcp)
    error = np.linalg.norm(sim_tip - dh_tip) * 1000
    print(f'[print_cell] nozzle tip sim {np.round(sim_tip, 4).tolist()} m, DH '
          f'{np.round(dh_tip, 4).tolist()} m, error {error:.3f} mm')
    print(f'[print_cell] bed top centre {np.round(cell.bed_center, 4).tolist()} m; tip is '
          f'{(sim_tip[2] - cell.bed_center[2]) * 1000:.1f} mm above the bed')
    return error


def main():
    cell = CellGeometry(args.config)
    stage = build_scene(cell, args.robot_usd)
    SimulationManager.setup_simulation(dt=1.0 / 120.0, device='cpu')
    disable_gravity(stage)
    for _ in range(3):
        omni.kit.app.get_app().update()
    bed = cell.bed_center
    add_cameras(stage, cell)
    show_camera(args.camera)

    app_utils.play()
    simulation_app.update()
    robot = Articulation(ROBOT)
    names = list(robot.dof_names)
    if sorted(names) != sorted(JOINT_NAMES):
        raise RuntimeError(f'Unexpected UR16e joints: {names}')
    order = [JOINT_NAMES.index(name) for name in names]  # JOINT_NAMES order -> sim DOF order
    robot.set_dof_positions(cell.seed[order][None, :])
    for _ in range(5):
        simulation_app.update()

    error = kinematic_check(cell, robot, cell.seed)
    show_camera(args.camera)  # again: the GUI may still have switched cameras while loading
    drop = np.array([0.0, 0.0, args.layer_height_mm / 2000])  # bead centre below the tip
    if args.preprint:
        draw_preprint(stage, cell, args.preprint, preprint_layers, drop)
    if args.check:
        # Test bead: a 40 mm square spiral rising 4 mm, to check curve rendering and colours.
        trace = BeadTrace(stage, '/World/print_check', args.bead_width_mm / 1000,
                          args.color_range_mm)
        for i in range(0 if args.preprint else 400):  # preprinted layers show the bead instead
            ring = 0.02 - 0.0006 * (i // 40)
            side, u = (i % 40) // 10, (i % 10) / 10
            corner = [(-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1)]
            (x0, y0), (x1, y1) = corner[side], corner[side + 1]
            z = 0.0003 + 0.004 * i / 400
            trace.add(bed + [ring * (x0 + (x1 - x0) * u), ring * (y0 + (y1 - y0) * u), z],
                      z * 1000)
        trace.flush()
        if args.screenshot:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            for _ in range(60):  # let the renderer converge
                simulation_app.update()
            capture = capture_viewport_to_file(get_active_viewport(), args.screenshot)
            simulation_app.run_coroutine(capture.wait_for_result())  # capture completes async
            print(f'[print_cell] screenshot {args.screenshot}')
        print('[print_cell] CHECK ' + ('PASS' if error < 0.5 else 'FAIL'))
        return

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C is handled below
    ros = RosInterface(cell.tcp)
    executor = SingleThreadedExecutor()
    executor.add_node(ros)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:  # Ctrl-C: rclpy's handler shut the context down
            pass

    threading.Thread(target=spin, daemon=True).start()
    trace = BeadTrace(stage, '/World/print', args.bead_width_mm / 1000, args.color_range_mm)
    sample = args.sample_mm / 1000
    last_point = None
    last_report = last_snapshot = time.monotonic()
    if args.snapshot:
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    # SimulationApp's own Ctrl-C handler tears Kit down mid-frame and then hangs at exit;
    # instead finish the frame, stop ROS and let simulation_app.close() shut down cleanly.
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda signum, frame: stop.set())
    print('[print_cell] ready: waiting for /joint_command (ros2 run axisforge_sim ur_sim_driver)',
          flush=True)
    try:
        while simulation_app.is_running() and not stop.is_set():
            command = ros.latest()
            if command is not None:
                robot.set_dof_positions(command[order][None, :])
            simulation_app.update()
            if not app_utils.is_playing():
                continue
            measured = robot.get_dof_positions().numpy()[0]
            velocity = robot.get_dof_velocities().numpy()[0]
            ros.publish_state(names, measured, velocity)

            for tip in ros.drain():
                if tip is None:
                    trace.end_strand()
                    last_point = None
                elif last_point is None or np.linalg.norm(tip - last_point) >= sample:
                    trace.add(tip - drop, (tip[2] - bed[2]) * 1000)
                    last_point = tip
            trace.flush()
            now = time.monotonic()
            if now - last_report > 30:
                print(f'[print_cell] bead points {trace.total_points}, chunks {trace.chunks}',
                      flush=True)
                last_report = now
            if args.snapshot and now - last_snapshot > args.snapshot_period:
                capture_viewport_to_file(get_active_viewport(), args.snapshot)  # completes async
                last_snapshot = now
    finally:
        print(f'[print_cell] stopping; bead points {trace.total_points}', flush=True)
        executor.shutdown()
        ros.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    finally:
        simulation_app.close()
