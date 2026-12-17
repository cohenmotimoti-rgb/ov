#!/usr/bin/env python3
"""
Open a USD scene, spawn a Pegasus Iris with PX4 at a given position, and play.

Inside the container:
    /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py
    /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py --usd /isaac-sim/ov/paris.usd --yaw 90
    /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py --geo 37.8199 -122.4783 60
    /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py --stream_url rtsp://localhost:8554/camera_stream
    /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py --stream_url rtsp://localhost:8554/camera_stream --headless
    ./python.sh fly_drone.py ...     # the same from /isaac-sim, through the link in the image

Suggested: --headless with --stream_url (the hidden viewport isn't rendered then), watch the stream in
QGroundControl. Stop leftovers of a killed run with ./stop_drone.sh.

The simulation is held to real time (--no_realtime turns that off; Kit's own frame-rate limiter is
off, --kit_rate_limit puts it back), and every 10 s a line
"[fly_drone] real-time 0.97x, stream 29.6 fps" shows whether it keeps up.

QGroundControl on the host connects on UDP 14550.
"""

import argparse
import gc
import sys
import time

import numpy as np

DEFAULT_POS = [0.0, 0.0, -15.0]


def resolution(text):
    try:
        w, h = (int(v) for v in text.lower().split("x"))
        return w, h
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected WIDTHxHEIGHT, got {text!r}")

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/isaac-sim/ov/sanfrancisco.usd",
                    help="Scene to open. If it contains /World/quadrotor, the drone starts at its position "
                         "(unless --pos/--geo is given) and is replaced by a live Pegasus drone.")
where = parser.add_mutually_exclusive_group()
where.add_argument("--pos", type=float, nargs=3, metavar=("X", "Y", "Z"),
                   help="Spawn position in stage meters (X=East, Y=North, Z=Up). "
                        f"Default: the scene's /World/quadrotor position, else {DEFAULT_POS} "
                        "(ground level at the San Francisco georeference origin).")
where.add_argument("--geo", type=float, nargs=3, metavar=("LAT", "LON", "HEIGHT"),
                   help="Spawn position in degrees and meters above the WGS84 ellipsoid "
                        "(same height reference as Cesium, not above ground). Needs a CesiumGeoreference in the scene.")
parser.add_argument("--yaw", type=float, default=0.0, help="Spawn heading in degrees.")
parser.add_argument("--cam_rpy", type=float, nargs=3, metavar=("ROLL", "PITCH", "YAW"), default=[0.0, 0.0, 0.0],
                    help="Drone camera angles in degrees, relative to the drone. 0 0 0 = straight ahead; "
                         "positive PITCH tilts down (0 90 0 = straight down).")
parser.add_argument("--stream_url",
                    help="Stream the drone camera. rtsp://HOST:PORT/PATH (an RTSP server is started if none "
                         "listens there and HOST is this machine), or zmq:tcp://HOST:PORT[?format=raw|jpeg]"
                         "[&topic=camera/image][&quality=80] (PUB socket that connects, like isaacsim.zmq.bridge).")
parser.add_argument("--stream_res", type=resolution, default=(1280, 720), metavar="WxH",
                    help="Drone camera resolution (default 1280x720).")
parser.add_argument("--stream_fps", type=float, default=30.0,
                    help="Stream frame rate in frames per simulated second (default 30); the same per wall-clock "
                         "second when the simulation keeps up with real time.")
parser.add_argument("--headless", action="store_true",
                    help="No Isaac Sim window. With --stream_url, the hidden viewport isn't rendered either and "
                         "Cesium loads tiles only for the drone camera.")
parser.add_argument("--no_pegasus_patch", action="store_true",
                    help="Use Pegasus's original per-step vehicle code instead of the faster version in "
                         "pegasus_speedup.py (for comparing).")
parser.add_argument("--kit_rate_limit", action="store_true",
                    help="Keep Kit's own frame-rate limiter (off by default: it sleeps after fast frames "
                         "and cost about 8%% of real time; fly_drone.py keeps real time itself).")
parser.add_argument("--no_gc_freeze", action="store_true",
                    help="Don't freeze the start-up objects for Python's garbage collector (for comparing).")
parser.add_argument("--no_realtime", action="store_true",
                    help="Run as fast as the machine allows instead of holding the simulation to real time.")
args, _ = parser.parse_known_args()

# Headless + stream: nobody sees the viewport, so don't render it (and don't load Cesium tiles for it).
# Without a stream the viewport is the only view Cesium loads tiles for, so it stays on.
DRONE_VIEW_ONLY = bool(args.headless and args.stream_url)
REALTIME_LOG_PERIOD = 10.0   # s of wall time between "[fly_drone] real-time ..." lines
REALTIME_MAX_LAG = 0.5       # s behind real time before giving up on catching up

from isaacsim import SimulationApp  # noqa: E402

# Full experience = same Kit app as start-gui.sh; Cesium needs its viewport/render plumbing.
simulation_app = SimulationApp(
    {
        "headless": args.headless,
        "extra_args": [
            "--ext-folder", "/opt/PegasusSimulator/extensions",
            "--ext-folder", "/opt/cesium-exts",
            "--ext-folder", "/opt/kit-exts",  # extra registry extensions baked into the image (plan.md §2)
            "--enable", "pegasus.simulator",
            "--enable", "cesium.omniverse",
            "--enable", "omni.kit.window.environment",  # Environments window
            # The full app enables the ROS2 bridge at startup; no ROS here, so skip it.
            "--/isaac/startup/ros_bridge_extension=",
            # Renderer settings Cesium needs (same as start-gui.sh). Isaac Sim already turns on
            # the Fabric Scene Delegate, so Cesium never applies the other three itself, and
            # without them Isaac Sim crashed while loading the globe. Keep FSD on: Cesium requires it.
            "--/app/useFabricSceneDelegate=true",
            "--/app/usdrt/scene_delegate/enableProxyCubes=false",
            "--/app/usdrt/scene_delegate/geometryStreaming/enabled=false",
            "--/omnihydra/parallelHydraSprimSync=false",
            # Kit's frame-rate limiter makes every frame last at least 1/rendering rate and sleeps after
            # quick ones; that sleep can't make up for slow frames, so it capped the simulation at
            # ~0.92x real time (Kit CPU trace, 2026-12-16). The real-time limiter in the main loop
            # keeps real time instead. Isaac Sim's base app has it off too.
            *([] if args.kit_rate_limit else ["--/app/runLoops/main/rateLimitEnabled=false"]),
        ],
    },
    experience="/isaac-sim/apps/isaacsim.exp.full.kit",
)

import socket  # noqa: E402
from urllib.parse import urlparse  # noqa: E402

import carb  # noqa: E402
import cesium.omniverse.extension as cesium_ext  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from cesium.omniverse.bindings import Viewport as CesiumView  # noqa: E402
from isaacsim.core.utils.stage import is_stage_loading, open_stage  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from camera_stream import open_stream  # noqa: E402
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig  # noqa: E402
from pegasus.simulator.logic.graphical_sensors.monocular_camera import MonocularCamera  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS  # noqa: E402

import pegasus_speedup  # noqa: E402

if not args.no_pegasus_patch:
    pegasus_speedup.apply()   # before any vehicle is created

DRONE_PRIM = "/World/quadrotor"

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def geodetic_to_ecef(lat, lon, height):
    lat, lon = np.radians(lat), np.radians(lon)
    n = WGS84_A / np.sqrt(1.0 - WGS84_E2 * np.sin(lat) ** 2)
    return np.array([
        (n + height) * np.cos(lat) * np.cos(lon),
        (n + height) * np.cos(lat) * np.sin(lon),
        (n * (1.0 - WGS84_E2) + height) * np.sin(lat),
    ])


def geodetic_to_stage(geo, origin):
    """Cesium puts the georeference origin at (0,0,0) with X=East, Y=North, Z=Up."""
    d = geodetic_to_ecef(*geo) - geodetic_to_ecef(*origin)
    lat0, lon0 = np.radians(origin[0]), np.radians(origin[1])
    east = np.array([-np.sin(lon0), np.cos(lon0), 0.0])
    north = np.array([-np.sin(lat0) * np.cos(lon0), -np.sin(lat0) * np.sin(lon0), np.cos(lat0)])
    up = np.array([np.cos(lat0) * np.cos(lon0), np.cos(lat0) * np.sin(lon0), np.sin(lat0)])
    return [float(east @ d), float(north @ d), float(up @ d)]


def unresolved_cesium_host(usd_path, timeout=30.0):
    """Wait until the scene's Cesium ion server resolves; return it if it never does.

    Cesium connects once, when the scene opens: a DNS failure at that moment
    leaves the map empty for the whole run.
    """
    scene = Usd.Stage.Open(usd_path, Usd.Stage.LoadNone)
    hosts = {urlparse(p.GetAttribute("cesium:ionServerApiUrl").Get() or "").hostname
             for p in scene.Traverse() if p.GetTypeName() == "CesiumIonServerPrim"} - {None}
    deadline = time.monotonic() + timeout
    for host in hosts:
        while True:
            try:
                socket.getaddrinfo(host, 443)
                break
            except socket.gaierror:
                if time.monotonic() > deadline:
                    return host
                carb.log_warn(f"[fly_drone] waiting for DNS to resolve {host}")
                time.sleep(2.0)
    return None


class CesiumWithDroneCamera:
    """Stands in for Cesium's interface and adds the drone camera to the views it loads tiles for.

    Cesium only loads tiles for what viewport windows see, so without this the drone camera
    shows an empty scene whenever no viewport looks through it.
    """

    def __init__(self, real, drone_view, drone_only=False):
        self._real = real
        self._drone_view = drone_view
        self._drone_only = drone_only   # True: ignore the viewport (headless, not rendered)

    def on_update_frame(self, viewports, wait_for_loading_tiles):
        views = [] if self._drone_only else list(viewports)
        return self._real.on_update_frame(views + [self._drone_view()], wait_for_loading_tiles)

    def __getattr__(self, name):
        return getattr(self._real, name)


def main() -> int:
    host = unresolved_cesium_host(args.usd)
    if host:
        carb.log_error(f"[fly_drone] cannot resolve {host}: no network/DNS, Cesium would show no map")
        return 1

    if not open_stage(args.usd):
        carb.log_error(f"[fly_drone] could not open {args.usd}")
        return 1
    while is_stage_loading():
        simulation_app.update()

    stage = omni.usd.get_context().get_stage()
    saved_pos = None
    saved = stage.GetPrimAtPath(DRONE_PRIM)
    if saved.IsValid():
        saved_pos = list(UsdGeom.Xformable(saved).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                         .ExtractTranslation())
        # A saved drone has no PX4 link (that's a Python object); Pegasus spawns a live one in its place.
        stage.RemovePrim(DRONE_PRIM)

    pg = PegasusInterface()

    origin = None
    for prim in stage.Traverse():
        if prim.GetTypeName() == "CesiumGeoreferencePrim":
            origin = [prim.GetAttribute(f"cesium:georeferenceOrigin:{k}").Get()
                      for k in ("latitude", "longitude", "height")]
            break
    if origin is not None:
        # Pegasus computes GPS from its own origin, so align it with the Cesium georeference.
        pg.set_global_coordinates(*origin)

    if args.geo:
        if origin is None:
            carb.log_error(f"[fly_drone] --geo needs a CesiumGeoreference in {args.usd}; use --pos")
            return 1
        pos = geodetic_to_stage(args.geo, origin)
        carb.log_warn(f"[fly_drone] --geo {args.geo} -> stage position {[round(v, 2) for v in pos]}")
    elif args.pos:
        pos = args.pos
    elif saved_pos:
        pos = saved_pos
        carb.log_warn(f"[fly_drone] starting at the scene's {DRONE_PRIM}: {[round(v, 2) for v in pos]}")
    else:
        pos = DEFAULT_POS

    if args.stream_url:
        # Render only as often as the stream needs. Pegasus renders at 60 Hz by default, so half the
        # frames were rendered for nobody, and rendering is what limits real time. Physics stays at
        # 250 Hz (what PX4 expects); only the number of physics steps between two renders grows.
        pg.set_world_settings(rendering_dt=1.0 / args.stream_fps)
    pg.initialize_world()
    carb.log_warn(f"[fly_drone] physics {1.0 / pg.world.get_physics_dt():.0f} Hz, "
                  f"rendering {1.0 / pg.world.get_rendering_dt():.0f} Hz")

    backend = PX4MavlinkBackend(PX4MavlinkBackendConfig({
        "vehicle_id": 0,
        "px4_autolaunch": True,
        "px4_dir": pg.px4_path,
        "px4_vehicle_model": pg.px4_default_airframe,
    }))
    config = MultirotorConfig()
    config.backends = [backend]
    # Same camera the GUI's Load Vehicle adds: /World/quadrotor/body/camera.
    camera = MonocularCamera("camera", config={
        "resolution": args.stream_res,
        "frequency": args.stream_fps,
        "depth": False,
    })
    config.graphical_sensors = [camera]

    vehicle = Multirotor(
        DRONE_PRIM,
        ROBOTS["Iris"],
        0,
        pos,
        Rotation.from_euler("XYZ", [0.0, 0.0, args.yaw], degrees=True).as_quat(),
        config=config,
    )

    # Pegasus hands Isaac Sim an (x,y,z,w) quaternion where (w,x,y,z) is expected (its default only
    # works by accident), so set the camera angle ourselves. "world" axes: X forward, Z up.
    roll, pitch, yaw = args.cam_rpy
    qx, qy, qz, qw = Rotation.from_euler("ZYX", [yaw, pitch, roll], degrees=True).as_quat()
    camera._camera.set_local_pose(orientation=[qw, qx, qy, qz], camera_axes="world")

    # Look at the drone so Cesium streams the tiles around it.
    x, y, z = pos
    pg.set_viewport_camera([x - 8.0, y - 8.0, z + 4.0], [x, y, z])

    cam_prim = stage.GetPrimAtPath(camera._camera.prim_path)
    cam_on_body = UsdGeom.Xformable(cam_prim).GetLocalTransformation()

    def drone_camera_view():
        # Pose from Pegasus's physics state: the camera prim's own transform isn't updated
        # unless something renders through it. Body pose is ENU with [qx, qy, qz, qw].
        s = vehicle.state
        qx, qy, qz, qw = (float(v) for v in s.attitude)
        body = Gf.Matrix4d().SetTransform(Gf.Rotation(Gf.Quatd(qw, qx, qy, qz)),
                                          Gf.Vec3d(*(float(v) for v in s.position)))
        view = CesiumView()
        view.viewMatrix = (cam_on_body * body).GetInverse()
        view.projMatrix = UsdGeom.Camera(cam_prim).GetCamera(Usd.TimeCode.Default()).frustum.ComputeProjectionMatrix()
        view.width, view.height = float(args.stream_res[0]), float(args.stream_res[1])
        return view

    stream = None
    real_cesium = cesium_ext._cesium_omniverse_interface
    if args.stream_url:
        cesium_ext._cesium_omniverse_interface = CesiumWithDroneCamera(real_cesium, drone_camera_view, DRONE_VIEW_ONLY)
        try:
            stream = open_stream(args.stream_url, *args.stream_res, args.stream_fps)
        except (RuntimeError, ValueError, OSError) as e:
            cesium_ext._cesium_omniverse_interface = real_cesium
            carb.log_error(f"[fly_drone] cannot stream: {e}")
            return 1

    pg.world.reset()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    # Stream frames go out on a fixed grid in simulation time (every 1/stream_fps s of simulated time),
    # not "period after the last one": each step advances the simulation by the same amount, so
    # a step that ends a little early doesn't make the stream skip a frame. At real time this is
    # stream_fps frames per wall-clock second too.
    period = 1.0 / args.stream_fps
    next_frame = None
    far_clip_set = False
    if DRONE_VIEW_ONLY:
        # Only now, with the scene loaded and the drone spawned: scene loading (textures, materials,
        # the sky) only finishes while something renders, so turning the viewport off at startup
        # left fly_drone.py waiting forever in the is_stage_loading() loop.
        viewport = get_active_viewport()
        if viewport:
            viewport.updates_enabled = False
            carb.log_warn("[fly_drone] headless + stream: viewport not rendered, Cesium loads tiles for the drone camera only")
        else:
            carb.log_warn("[fly_drone] headless + stream: no viewport found to turn off")
    if not args.no_gc_freeze:
        # Python's garbage collector now and then scans every object, including the millions Kit,
        # USD and Isaac Sim created at start-up and keep until exit: 10.5% of the main thread and
        # pauses of up to 270 ms (Kit CPU trace, 2026-12-16). gc.freeze() takes all objects that
        # exist now out of its scans; new objects are still collected as usual.
        gc.collect()
        gc.freeze()
        carb.log_warn(f"[fly_drone] garbage collector: {gc.get_freeze_count()} start-up objects frozen")
    # Real time: wall clock and simulation time, both counted from the first step.
    wall_start = sim_start = None
    log_wall = log_sim = None
    frames_sent = 0
    try:
        while simulation_app.is_running():
            pg.world.step(render=True)

            now, sim_now = time.monotonic(), pg.world.current_time
            if wall_start is None:
                wall_start, sim_start = now, sim_now
                log_wall, log_sim = now, sim_now
            ahead = (sim_now - sim_start) - (now - wall_start)
            if ahead > 0 and not args.no_realtime:
                time.sleep(ahead)          # simulation is ahead of the clock: wait
            elif ahead < -REALTIME_MAX_LAG:
                wall_start, sim_start = now, sim_now   # too far behind: don't rush to catch up
            if now - log_wall >= REALTIME_LOG_PERIOD:
                carb.log_warn(f"[fly_drone] real-time {(sim_now - log_sim) / (now - log_wall):.2f}x"
                              + (f", stream {frames_sent / (now - log_wall):.1f} fps" if stream else ""))
                log_wall, log_sim, frames_sent = now, sim_now, 0
            # Pegasus publishes the Camera object in its state once the sensor is running.
            cam = camera.state.get("camera")
            if cam and not far_clip_set:
                # Pegasus sets a 100 m view distance when the sim starts; from altitude that hides the ground.
                cam.set_clipping_range(0.1, 50000.0)
                far_clip_set = True
            if next_frame is not None and next_frame - sim_now > 2 * period:
                next_frame = None          # simulation time went backwards (reset): restart the grid
            if stream and (next_frame is None or sim_now >= next_frame - 1e-6):
                frame = cam.get_rgba(device="cpu") if cam else None
                if frame is not None and frame.shape[:2] == (args.stream_res[1], args.stream_res[0]):
                    stream.send(frame)
                    frames_sent += 1
                    next_frame = sim_now + period if next_frame is None else next_frame + period
                    # 250 Hz physics doesn't divide 1/30 s evenly, so steps are 32 or 36 ms: a long one
                    # can pass two grid points, and the next step sends the second one. Only restart
                    # the grid when more than a whole frame behind (the machine can't keep up).
                    if next_frame < sim_now - period:
                        next_frame = sim_now + period
    finally:
        cesium_ext._cesium_omniverse_interface = real_cesium
        if stream:
            stream.close()
        timeline.stop()
        simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
