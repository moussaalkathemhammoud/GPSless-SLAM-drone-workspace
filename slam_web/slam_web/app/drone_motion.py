import json
import math
import os
import signal
import socket
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from app.flight_backend import FlightBackend, create_backend
from app.nav_estimator import NavEstimator, NavPose, norm_deg
from app.path_follower import FollowerParams, Path as FlightPath, PathFollower, rounded_square
from app.slam_backend import get_backend
from app.slam_packet import parse as parse_slam_packet, to_sample

# ============================================================
# drone_motion.py
#
# Long-lived motion controller used by slam_web (run as `python -m app.drone_motion`).
#
# Navigation is driven by SLAM: the SLAM pose stream (forwarded by slam_web's UDP listener)
# goes through NavEstimator, and every motion is a continuous path flown by PathFollower on
# that nav pose. The flight controller is pluggable (flight_backend.py: airsim | px4 | sim).
#
# Supports (same UDP commands as before):
# - Static mapping loop: rounded-square laps (MODE="mapping")
# - Explore mode: external goto/hover/forward commands (MODE="explore")
# - Missions from file (waypoints flown as one smooth path)
# - Calibration-only motion primitives ("calib_run", "calib_static_run")
# - Pose publishing to slam_web/missions/airsim_pose.json for FastAPI.
# ============================================================

# ---------------- Config ----------------
DRONE_CMD_IP = os.getenv("DRONE_CMD_IP", "127.0.0.1")
DRONE_CMD_PORT = int(os.getenv("DRONE_CMD_PORT", "6006"))
# slam_web's UDP listener forwards every SLAM pose packet here.
SLAM_POSE_FWD_IP = os.getenv("SLAM_POSE_FWD_IP", "127.0.0.1")
SLAM_POSE_FWD_PORT = int(os.getenv("SLAM_POSE_FWD_PORT", "5006"))


def _env_f(name: str, default: float) -> float:
    try:
        return float(os.getenv(name, str(default)))
    except Exception:
        return default


# NED: negative is up.
ALTITUDE = _env_f("DRONE_ALTITUDE_NED", -10.0)
SAFE_MIN_ALTITUDE = _env_f("DRONE_SAFE_MIN_ALT_NED", -2.0)

# Static mapping defaults.
SPEED = _env_f("MAPPING_SPEED_MPS", 1.0)
LEG_LENGTH = _env_f("MAPPING_LEG_M", 23.0)
TURN_RADIUS = _env_f("MAPPING_TURN_RADIUS_M", 3.0)
HOVER_TIME = _env_f("MAPPING_HOVER_S", 0.0)

CONTROL_HZ = max(5.0, min(_env_f("CONTROL_HZ", 10.0), 50.0))
CONTROL_DT = 1.0 / CONTROL_HZ
YAW_RATE_MAX = _env_f("YAW_RATE_MAX_DPS", 30.0)
ACCEL_MAX = _env_f("ACCEL_MAX_MPS2", 0.8)
# Forward camera (ORB-SLAM3) needs the drone to face its travel direction; a 360 deg lidar does not.
FACE_TRAVEL = os.getenv("FACE_TRAVEL", "1").lower() not in ("0", "false", "no")
GOTO_TOL_M = max(0.1, min(_env_f("GOTO_TOL_M", 0.35), 5.0))

# Where navigation feedback comes from: "slam" (fallback to the vehicle estimate when SLAM is stale),
# "slam_strict" (hold position while SLAM is lost) or "vehicle" (ignore SLAM, e.g. PX4 already fuses it).
NAV_POSE_SOURCE = os.getenv("NAV_POSE_SOURCE", "slam").strip().lower()
SLAM_STALE_S = _env_f("SLAM_STALE_S", 0.6)
# Same scale factor slam_web's UDP listener applies (SLAM output units -> meters).
SLAM_POSE_SCALE = _env_f("SLAM_POSE_SCALE", 1.0)
# PX4 only: send the SLAM nav pose to EKF2 as external vision (set EKF2_EV_CTRL on the PX4 side).
PX4_FORWARD_VISION = os.getenv("PX4_FORWARD_VISION", "0").lower() in ("1", "true", "yes")
# Print pose and commands once a second while flying a path.
DEBUG = os.getenv("DRONE_MOTION_DEBUG", "0").lower() in ("1", "true", "yes")

# ---------------- Global state ----------------
MODE = "mapping"  # "mapping" | "explore"
running = True

backend: Optional[FlightBackend] = None
# SLAM_MAX_DISAGREE_M: treat SLAM as failed when it drifts this far from the flight controller's own
# estimate (simulation, or a drone that still has GPS). Set 0 for GPS-less flight on SLAM.
SLAM_MAX_DISAGREE_M = float(os.getenv("SLAM_MAX_DISAGREE_M", "8"))
nav = NavEstimator(
    sensor_offset_frd=get_backend().sensor_offset_frd,
    prefer_slam=NAV_POSE_SOURCE != "vehicle",
    stale_s=SLAM_STALE_S,
    max_disagree_m=SLAM_MAX_DISAGREE_M,
)
nav_lock = threading.Lock()

# Auto-mapping: take off once SLAM is alive, hover (held by the flight controller) until SLAM has been
# steady for this many seconds, then re-anchor and start flying on it.
SLAM_SETTLE_S = float(os.getenv("SLAM_SETTLE_S", "20"))
_slam_seen_since: Optional[float] = None
SLAM_SETTLE_DRIFT_M = float(os.getenv("SLAM_SETTLE_DRIFT_M", "1.0"))
_settle_ref: tuple[float, float] = (0.0, 0.0)
_slam_last_fresh = 0.0
_slam_settled = False

_BASE_DIR = Path(__file__).resolve().parent.parent  # slam_web/
_POSE_FILE = _BASE_DIR / "missions" / "airsim_pose.json"
_SPAWN_FILE = _BASE_DIR / "missions" / "airsim_spawn_xy.json"
_CALIB_STATUS_FILE = _BASE_DIR / "missions" / "calib_motion_status.json"

calib_abort_evt = threading.Event()
calib_active_evt = threading.Event()
mission_active_id: Optional[str] = None
_slam_frame_default = get_backend().frame


def _write_json(path: Path, payload: dict) -> None:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(path.suffix + ".tmp")
        tmp.write_text(json.dumps(payload))
        os.replace(tmp, path)  # readers never see a half-written file
    except Exception:
        pass


def _write_calib_status(payload: dict) -> None:
    d = dict(payload)
    d["ts"] = time.time()
    _write_json(_CALIB_STATUS_FILE, d)


# ---------------- Task runner ----------------
# Exactly one motion task runs at a time; starting a new one cancels the previous one.
class Cancelled(Exception):
    pass


_task_lock = threading.Lock()
_task_thread: Optional[threading.Thread] = None
_task_cancel = threading.Event()
_task_name = "idle"
# Path being flown, for the UI: {"pts": [[x, y, z], ...], "s": progress m, "carrot": [x, y, z]}.
_plan: Optional[dict] = None
# What the current task is doing right now ("holding" while it holds position), for the UI.
_task_phase: Optional[str] = None


def _start_task(name: str, fn: Callable[[threading.Event], None]) -> None:
    global _task_thread, _task_cancel, _task_name
    with _task_lock:
        old, old_cancel = _task_thread, _task_cancel
        old_cancel.set()
        if old is not None and old.is_alive() and old is not threading.current_thread():
            old.join(timeout=3.0)
        cancel = threading.Event()

        def run() -> None:
            global _task_name, _plan
            try:
                fn(cancel)
            except Cancelled:
                pass
            except Exception as e:
                print(f"[drone_motion] task {name} failed: {type(e).__name__}: {e}", flush=True)
            finally:
                if _task_cancel is cancel:
                    _task_name = "idle"
                    _plan = None
                    if running and not cancel.is_set():
                        # Finished on its own: make the flight controller hold position
                        # (PX4 would otherwise trigger its offboard-loss failsafe).
                        try:
                            backend.hover()
                        except Exception:
                            pass

        _task_cancel = cancel
        _task_name = name
        _task_thread = threading.Thread(target=run, name=f"task-{name}", daemon=True)
        _task_thread.start()


def _task_active() -> bool:
    return _task_thread is not None and _task_thread.is_alive()


def _check(cancel: threading.Event) -> None:
    if cancel.is_set() or not running:
        raise Cancelled()


# ---------------- Navigation helpers ----------------
def _nav_pose() -> Optional[NavPose]:
    with nav_lock:
        return nav.nav_pose()


def _wait_nav(cancel: threading.Event, timeout_s: float = 10.0) -> NavPose:
    t0 = time.monotonic()
    while True:
        _check(cancel)
        p = _nav_pose()
        if p is not None:
            return p
        if time.monotonic() - t0 > timeout_s:
            raise RuntimeError("no vehicle state")
        time.sleep(0.05)


def _send(p: NavPose, vn: float, ve: float, z: float, yaw: float) -> None:
    with nav_lock:
        cvx, cvy, cz, cyaw = nav.nav_to_vehicle(p, vn, ve, z, yaw)
    backend.velocity(cvx, cvy, cz, cyaw, CONTROL_DT * 3.0)


def _safe_z(z: float) -> float:
    return min(float(z), SAFE_MIN_ALTITUDE)


def ensure_airborne(cancel: threading.Event, z_ned: float) -> None:
    p = _wait_nav(cancel)
    if p.z > -1.0:  # on (or near) the ground
        backend.takeoff(_safe_z(z_ned))


def hold(cancel: threading.Event, seconds: float, z: Optional[float] = None, yaw: Optional[float] = None) -> None:
    """Hold the current nav position (closed loop on the nav pose)."""
    global _task_phase
    p0 = _wait_nav(cancel)
    x0, y0 = p0.x, p0.y
    z = p0.z if z is None else z
    yaw = p0.yaw_deg if yaw is None else yaw
    t_end = time.monotonic() + seconds
    _task_phase = "holding"
    try:
        while time.monotonic() < t_end:
            _check(cancel)
            p = _wait_nav(cancel)
            vn = max(-0.5, min(0.5, 0.8 * (x0 - p.x)))
            ve = max(-0.5, min(0.5, 0.8 * (y0 - p.y)))
            _send(p, vn, ve, z, yaw)
            time.sleep(CONTROL_DT)
    finally:
        _task_phase = None


def rotate_to_yaw(cancel: threading.Event, yaw_deg: float, tol_deg: float = 3.0, timeout_s: float = 20.0) -> None:
    p0 = _wait_nav(cancel)
    x0, y0, z0 = p0.x, p0.y, p0.z
    cmd = p0.yaw_deg
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        _check(cancel)
        p = _wait_nav(cancel)
        err = norm_deg(yaw_deg - p.yaw_deg)
        if abs(err) <= tol_deg:
            break
        step = YAW_RATE_MAX * CONTROL_DT
        cmd = norm_deg(cmd + max(-step, min(step, norm_deg(yaw_deg - cmd))))
        _send(p, 0.8 * (x0 - p.x), 0.8 * (y0 - p.y), z0, cmd)
        time.sleep(CONTROL_DT)


CLIMB_FIRST_M = float(os.getenv("CLIMB_FIRST_M", "1.0"))


def _climb_first(cancel: threading.Event, p0: NavPose, z_target: float, timeout_s: float = 30.0) -> None:
    """
    Climb in place before flying sideways when the next target is higher than we are.
    Following the path climbs gradually, so a transit at the old, lower altitude can clip a roof
    (seen in AirSim Neighborhood: goto at 10 m, then a mission at 15 m hit a roof corner).
    Descents still happen along the path (the safe direction).
    """
    if CLIMB_FIRST_M <= 0 or z_target > p0.z - CLIMB_FIRST_M:  # NED: higher = more negative
        return
    x0, y0, yaw = p0.x, p0.y, p0.yaw_deg
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        _check(cancel)
        p = _wait_nav(cancel)
        if abs(p.z - z_target) < 0.5:
            return
        vn = max(-0.5, min(0.5, 0.8 * (x0 - p.x)))
        ve = max(-0.5, min(0.5, 0.8 * (y0 - p.y)))
        _send(p, vn, ve, z_target, yaw)
        time.sleep(CONTROL_DT)


def fly_path(
    cancel: threading.Event,
    points: list[tuple[float, float, float]],
    *,
    speed: float,
    face_travel: Optional[bool] = None,
    on_progress: Optional[Callable[[float, float], None]] = None,
) -> bool:
    """Fly a polyline (nav frame, NED) continuously. Returns True when the end was reached."""
    p = _wait_nav(cancel)
    if points:
        _climb_first(cancel, p, _safe_z(points[0][2]))
        p = _wait_nav(cancel)
    pts = [(p.x, p.y, p.z)] + [(x, y, _safe_z(z)) for x, y, z in points]
    params = FollowerParams(
        v_max=max(0.2, min(float(speed), 5.0)),
        a_max=ACCEL_MAX,
        yaw_rate_max=YAW_RATE_MAX,
        face_travel=FACE_TRAVEL if face_travel is None else face_travel,
        goal_tol=GOTO_TOL_M,
    )
    path = FlightPath(pts)
    # Start from the part of the current velocity that already points along the path.
    h = math.radians(path.heading_at(0.0))
    speed0 = max(0.0, p.vx * math.cos(h) + p.vy * math.sin(h))
    f = PathFollower(path, params, start_speed=min(speed0, params.v_max), start_yaw_deg=p.yaw_deg)
    global _plan, _task_phase
    _task_phase = None
    step = max(1, len(path.pts) // 400)  # keep the published plan small
    plan = {"pts": [list(q) for q in path.pts[::step]] + ([list(path.pts[-1])] if (len(path.pts) - 1) % step else []),
            "s": 0.0, "length": path.length, "carrot": None}
    _plan = plan
    try:
        return _fly_loop(cancel, f, plan, on_progress)
    finally:
        if _plan is plan:
            _plan = None


def _fly_loop(cancel: threading.Event, f: PathFollower, plan: dict,
              on_progress: Optional[Callable[[float, float], None]]) -> bool:
    last = time.monotonic()
    last_dbg = 0.0
    lost_since: Optional[float] = None
    while True:
        _check(cancel)
        now = time.monotonic()
        dt, last = now - last, now
        p = _wait_nav(cancel)
        if NAV_POSE_SOURCE == "slam_strict" and p.source != "slam":
            # SLAM lost: hold position on the vehicle estimate until SLAM is back.
            lost_since = lost_since or now
            backend.hover()
            time.sleep(0.2)
            if now - lost_since > 30.0:
                return False
            last = time.monotonic()
            continue
        lost_since = None
        cmd = f.step(p.x, p.y, p.z, p.yaw_deg, dt)
        _send(p, cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg)
        plan["s"], plan["carrot"] = cmd.progress_m, (list(f.carrot) if f.carrot else None)
        if DEBUG and now - last_dbg >= 1.0:
            last_dbg = now
            print(f"[drone_motion] pos=({p.x:.2f},{p.y:.2f},{p.z:.2f}) yaw={p.yaw_deg:.0f} v=({p.vx:.2f},{p.vy:.2f}) src={p.source} "
                  f"cmd v=({cmd.vx:.2f},{cmd.vy:.2f}) z={cmd.z:.2f} yaw={cmd.yaw_deg:.0f} s={cmd.progress_m:.1f} rem={cmd.remaining_m:.1f}", flush=True)
        if on_progress is not None:
            on_progress(cmd.progress_m, cmd.remaining_m)
        if cmd.done:
            return True
        time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - now)))


def _heading_point(p: NavPose, dist_m: float, yaw_deg: Optional[float] = None) -> tuple[float, float]:
    a = math.radians(p.yaw_deg if yaw_deg is None else yaw_deg)
    return (p.x + math.cos(a) * dist_m, p.y + math.sin(a) * dist_m)


def _arc_right(p: NavPose, radius: float, angle_deg: float = 90.0, step_deg: float = 10.0) -> list[tuple[float, float, float]]:
    h = math.radians(p.yaw_deg)
    ox, oy = p.x + math.cos(h + math.pi / 2) * radius, p.y + math.sin(h + math.pi / 2) * radius
    a0 = math.atan2(p.y - oy, p.x - ox)
    n = max(2, int(angle_deg / step_deg))
    return [(ox + math.cos(a0 + math.radians(angle_deg) * k / n) * radius,
             oy + math.sin(a0 + math.radians(angle_deg) * k / n) * radius, p.z) for k in range(1, n + 1)]


# ---------------- Tasks ----------------
def task_goto(x: float, y: float, z: float, velocity: float) -> Callable[[threading.Event], None]:
    def run(cancel: threading.Event) -> None:
        ensure_airborne(cancel, z)
        fly_path(cancel, [(x, y, z)], speed=velocity)
        hold(cancel, 1e9)

    return run


def task_forward(dist_m: float, speed_mps: float, z: float) -> Callable[[threading.Event], None]:
    def run(cancel: threading.Event) -> None:
        ensure_airborne(cancel, z)
        p = _wait_nav(cancel)
        tx, ty = _heading_point(p, dist_m)
        fly_path(cancel, [(tx, ty, z)], speed=speed_mps)
        hold(cancel, 1e9)

    return run


def task_hover() -> Callable[[threading.Event], None]:
    def run(cancel: threading.Event) -> None:
        backend.hover()
        while True:
            _check(cancel)
            time.sleep(0.2)

    return run


def task_mapping() -> Callable[[threading.Event], None]:
    """Static mapping: rounded-square laps (LEG_LENGTH sides, right turns) from the current pose."""

    def run(cancel: threading.Event) -> None:
        ensure_airborne(cancel, ALTITUDE)
        p = _wait_nav(cancel)
        loop = rounded_square(p.x, p.y, _safe_z(ALTITUDE), p.yaw_deg, LEG_LENGTH, TURN_RADIUS)
        while MODE == "mapping":
            _check(cancel)
            if not fly_path(cancel, loop[1:], speed=SPEED):
                break
            if HOVER_TIME > 0:
                hold(cancel, HOVER_TIME)

    return run


def _waypoints_from_file(data: dict) -> list[tuple[float, float, float, float, float]]:
    """(x, y, z, velocity, hover_s) per waypoint."""
    default_v = max(0.2, min(_env_f("MISSION_VELOCITY_MPS", 1.0), 3.0))
    # Default: no stop at intermediate waypoints (stopping at every point made missions jerky).
    default_hover = max(0.0, min(_env_f("MISSION_WP_HOVER_S", 0.0), 5.0))
    z_default = float(data.get("z_ned", ALTITUDE))
    out = []
    for wp in data.get("waypoints_xyz") or data.get("waypoints") or data.get("points") or []:
        if isinstance(wp, (list, tuple)) and len(wp) >= 3:
            out.append((float(wp[0]), float(wp[1]), float(wp[2]), default_v, default_hover))
        elif isinstance(wp, dict):
            out.append((
                float(wp.get("x", 0.0)),
                float(wp.get("y", 0.0)),
                float(wp.get("z", z_default)),
                max(0.2, min(float(wp.get("velocity", default_v)), 3.0)),
                max(0.0, min(float(wp.get("hover_s", default_hover)), 5.0)),
            ))
    return out


def task_mission(path: str, mission_id: str) -> Callable[[threading.Event], None]:
    def run(cancel: threading.Event) -> None:
        global mission_active_id
        try:
            data = json.loads(Path(path).read_text())
            wps = _waypoints_from_file(data)
            if not wps:
                return
            set_mode("explore")
            ensure_airborne(cancel, float(data.get("z_ned", ALTITUDE)))
            # Split the mission into continuous runs: only waypoints with an explicit hover stop the drone.
            runs: list[tuple[list[tuple[float, float, float]], float, float]] = []
            cur: list[tuple[float, float, float]] = []
            for x, y, z, v, hover_s in wps:
                cur.append((x, y, z))
                if hover_s > 0:
                    runs.append((cur, v, hover_s))
                    cur = []
            if cur:
                runs.append((cur, wps[-1][3], 0.0))
            while True:
                for pts, v, hover_s in runs:
                    _check(cancel)
                    fly_path(cancel, pts, speed=v)
                    if hover_s > 0:
                        hold(cancel, hover_s)
                if not bool(data.get("loop", False)):
                    break
            hold(cancel, 1e9)
        finally:
            if mission_active_id == mission_id:
                mission_active_id = None

    return run


def task_calib_square(payload: dict) -> Callable[[threading.Event], None]:
    """Calibration: rotate in place to each yaw, then fly a straight leg (phases rotate / forward)."""

    def run(cancel: threading.Event) -> None:
        try:
            side_m = max(1.0, float(payload.get("side_m", 8.0)))
            z = float(payload.get("z", ALTITUDE))
            speed = max(0.2, min(float(payload.get("speed_mps", 0.7)), 2.0))
            repeats = max(1, int(payload.get("repeats", 1)))
            pause_s = max(0.0, min(float(payload.get("pause_s", 0.7)), 3.0))
            yaw_seq = [float(y) for y in (payload.get("yaw_seq_deg") or [0.0, 90.0, 180.0, 270.0])]
            dist_seq = payload.get("dist_seq_m")
            dists = [float(d) for d in dist_seq] if isinstance(dist_seq, list) and len(dist_seq) == len(yaw_seq) else [side_m] * len(yaw_seq)

            ensure_airborne(cancel, z)
            _write_calib_status({"running": True, "phase": "start"})
            for rep in range(repeats):
                for yaw_deg, dist_m in zip(yaw_seq, dists):
                    if calib_abort_evt.is_set():
                        raise Cancelled()
                    _write_calib_status({"running": True, "phase": "rotate", "yaw_deg": yaw_deg, "repeat": rep + 1})
                    rotate_to_yaw(cancel, yaw_deg)
                    hold(cancel, pause_s, z=_safe_z(z), yaw=yaw_deg)
                    _write_calib_status({"running": True, "phase": "forward", "yaw_deg": yaw_deg, "dist_m": dist_m, "repeat": rep + 1})
                    p = _wait_nav(cancel)
                    tx, ty = _heading_point(p, dist_m, yaw_deg)
                    fly_path(cancel, [(tx, ty, z)], speed=speed)
                    hold(cancel, pause_s)
            _write_calib_status({"running": False, "phase": "done", "aborted": False})
        except Cancelled:
            _write_calib_status({"running": False, "phase": "done", "aborted": True})
            raise
        finally:
            calib_active_evt.clear()

    return run


def task_calib_static(payload: dict) -> Callable[[threading.Event], None]:
    """Calibration mimicking static mapping: straight legs, hover at corners, arc turns."""

    def run(cancel: threading.Event) -> None:
        try:
            side_m = max(1.0, float(payload.get("side_m", 5.0)))
            z = float(payload.get("z", ALTITUDE))
            speed = max(0.2, min(float(payload.get("speed_mps", 0.6)), 2.0))
            laps = max(1, int(payload.get("laps", 2)))
            hover_s = max(0.0, min(float(payload.get("hover_s", 0.6)), 3.0))

            ensure_airborne(cancel, z)
            _write_calib_status({"running": True, "phase": "start", "laps": laps})
            corner = 0
            for lap in range(laps):
                for leg in range(4):
                    if calib_abort_evt.is_set():
                        raise Cancelled()
                    _write_calib_status({"running": True, "phase": "leg_forward", "lap": lap + 1, "leg": leg + 1, "side_m": side_m})
                    p = _wait_nav(cancel)
                    tx, ty = _heading_point(p, side_m)
                    fly_path(cancel, [(tx, ty, z)], speed=speed)
                    corner += 1
                    _write_calib_status({"running": True, "phase": "hover", "corner": corner, "lap": lap + 1, "leg": leg + 1})
                    hold(cancel, hover_s)
                    _write_calib_status({"running": True, "phase": "turn_arc", "corner": corner, "lap": lap + 1, "leg": leg + 1})
                    # Arc turn on the spot of the corner (radius 1.5 m), facing along the arc.
                    p = _wait_nav(cancel)
                    fly_path(cancel, _arc_right(p, 1.5), speed=min(speed, 0.6), face_travel=True)
            _write_calib_status({"running": False, "phase": "done", "aborted": False})
        except Cancelled:
            _write_calib_status({"running": False, "phase": "done", "aborted": True})
            raise
        finally:
            calib_active_evt.clear()

    return run


def set_mode(new_mode: str) -> None:
    global MODE
    m = str(new_mode or "").strip().lower()
    if m not in ("mapping", "explore"):
        return
    # Don't let mapping fight active missions/calibration.
    if m == "mapping" and (mission_active_id is not None or calib_active_evt.is_set()):
        return
    MODE = m


# ---------------- Telemetry + SLAM input ----------------
def _telemetry_loop() -> None:
    """Poll the vehicle state, feed the nav estimator and publish the pose file for FastAPI."""
    spawn_written = False
    last_collision = 0.0
    collided, collision_ts = False, 0.0
    period = max(0.05, min(_env_f("AIRSIM_POSE_PUBLISH_S", 0.05), 1.0))
    while running:
        t0 = time.monotonic()
        try:
            st = backend.get_state()
            with nav_lock:
                nav.update_vehicle(st)
                p = nav.nav_pose()
                anchor = nav.anchor_info()
            if not spawn_written:
                _write_json(_SPAWN_FILE, {"x": st.x, "y": st.y})
                spawn_written = True
            if t0 - last_collision > 1.0:
                last_collision = t0
                try:
                    collided, collision_ts = backend.collision()
                except Exception:
                    pass
            truth = backend.get_truth()
            payload = {
                # Vehicle (flight controller) pose: what the SLAM<->vehicle calibration tools pair against.
                "x": st.x, "y": st.y, "z": st.z,
                "vx": st.vx, "vy": st.vy, "vz": st.vz,
                "v_xy": math.hypot(st.vx, st.vy),
                "yaw_deg": (st.yaw_deg + 360.0) % 360.0,
                "ts": time.monotonic(),
                "backend": backend.name,
                "task": _task_name,
                "task_phase": _task_phase,
                "mode": MODE,
                "has_collided": collided,
                "collision_time_stamp": collision_ts,
            }
            if p is not None:
                # Nav pose: what the drone actually steers by (SLAM-driven when source == "slam").
                payload["nav"] = {
                    "x": p.x, "y": p.y, "z": p.z,
                    "yaw_deg": (p.yaw_deg + 360.0) % 360.0,
                    "source": p.source,
                    "slam_age_s": p.slam_age_s,
                }
                if PX4_FORWARD_VISION and p.source == "slam":
                    backend.send_vision_pose(p.x, p.y, p.z, p.yaw_deg)
            if anchor is not None:
                payload["nav_anchor"] = anchor
            payload["slam_diverged"] = nav.diverged
            if _plan is not None:
                payload["plan"] = _plan
            if truth is not None:
                payload["truth"] = {"x": truth.x, "y": truth.y, "z": truth.z, "yaw_deg": (truth.yaw_deg + 360.0) % 360.0}
                if p is not None:
                    payload["nav_err_m"] = math.hypot(p.x - truth.x, p.y - truth.y)
            _write_json(_POSE_FILE, payload)
        except Exception:
            pass
        time.sleep(max(0.0, period - (time.monotonic() - t0)))


def _slam_listener() -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    except Exception:
        pass
    sock.bind((SLAM_POSE_FWD_IP, SLAM_POSE_FWD_PORT))
    sock.settimeout(0.5)
    while running:
        try:
            data, _ = sock.recvfrom(65535)
        except socket.timeout:
            continue
        except Exception:
            time.sleep(0.1)
            continue
        d = parse_slam_packet(data, default_frame=_slam_frame_default)
        if d is None:
            continue
        if SLAM_POSE_SCALE != 1.0:
            d["x"], d["y"], d["z"] = d["x"] * SLAM_POSE_SCALE, d["y"] * SLAM_POSE_SCALE, d["z"] * SLAM_POSE_SCALE
        with nav_lock:
            was = nav.diverged
            nav.update_slam(to_sample(d))
            now_div = nav.diverged
        if now_div and not was:
            print(f"[drone_motion] SLAM DIVERGED: >{SLAM_MAX_DISAGREE_M:.0f} m from the flight controller's estimate; "
                  "ignoring SLAM until the next SLAM session (slam_reset)", flush=True)


# ---------------- Commands ----------------
def _handle(msg: dict) -> None:
    global mission_active_id
    t = msg.get("type")

    if t == "mode":
        set_mode(msg.get("mode", "mapping"))
        if MODE == "explore" and _task_name == "mapping":
            _start_task("hover", task_hover())
        elif MODE == "mapping" and _task_name in ("idle", "hover", "goto", "forward"):
            _start_mapping()

    elif t == "hover":
        set_mode("explore")
        _start_task("hover", task_hover())

    elif t == "goto":
        if MODE != "explore":
            return
        _start_task("goto", task_goto(
            float(msg.get("x", 0.0)), float(msg.get("y", 0.0)), float(msg.get("z", ALTITUDE)),
            float(msg.get("velocity", 1.2)),
        ))

    elif t == "forward":
        set_mode("explore")
        dist_m = max(0.0, min(float(msg.get("dist_m", 0.0)), 200.0))
        speed = max(0.2, min(float(msg.get("speed_mps", 1.0)), 3.0))
        _start_task("forward", task_forward(dist_m, speed, _safe_z(float(msg.get("z", ALTITUDE)))))

    elif t == "mission_start":
        mid = str(msg.get("mission_id", "") or "")
        mfile = str(msg.get("mission_file", ""))
        if mfile:
            mission_active_id = mid or "mission"
            _start_task("mission", task_mission(mfile, mission_active_id))

    elif t == "mission_abort":
        mid = str(msg.get("mission_id", "") or "")
        # If the caller provides an id, only abort that mission.
        if mission_active_id is not None and (not mid or mid == mission_active_id):
            mission_active_id = None
            _start_task("hover", task_hover())

    elif t == "calib_stop":
        calib_abort_evt.set()
        _write_calib_status({"running": False, "phase": "stop"})

    elif t in ("calib_run", "calib_static_run"):
        if calib_active_evt.is_set():
            return
        calib_abort_evt.clear()
        calib_active_evt.set()
        set_mode("explore")
        fn = task_calib_square(msg) if t == "calib_run" else task_calib_static(msg)
        _start_task(t, fn)

    elif t == "slam_reset":
        # New SLAM session: re-anchor the nav frame on the next SLAM sample.
        global _slam_seen_since, _slam_settled
        with nav_lock:
            nav.reset()
        _slam_seen_since, _slam_settled = None, False
        if _task_name == "mapping":
            _start_mapping()  # not on the new session's pose until it has settled


def _command_server() -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((DRONE_CMD_IP, DRONE_CMD_PORT))
    sock.settimeout(0.5)
    while running:
        try:
            data, _addr = sock.recvfrom(65535)
        except socket.timeout:
            continue
        try:
            _handle(json.loads(data.decode("utf-8")))
        except Exception as e:
            print(f"[drone_motion] bad command: {type(e).__name__}: {e}", flush=True)


def shutdown(sig, frame):
    global running
    running = False
    _task_cancel.set()


def _slam_ready() -> bool:
    """
    True when the drone may fly on SLAM (always with NAV_POSE_SOURCE=vehicle): SLAM has tracked the
    flight controller's estimate to within SLAM_SETTLE_DRIFT_M for SLAM_SETTLE_S without a break.
    """
    global _slam_seen_since, _slam_settled, _settle_ref, _slam_last_fresh
    if NAV_POSE_SOURCE == "vehicle" or _slam_settled:
        return True
    now = time.monotonic()
    with nav_lock:
        if nav.diverged:
            nav.reset()  # not flying on SLAM yet: anchor again and give it another chance
        p, v = nav.nav_pose(), nav.last_vehicle
        fresh = nav.anchored and p is not None and v is not None and p.source == "slam"
        off = (p.x - v.x, p.y - v.y) if fresh else None
    if off is None:
        if now - _slam_last_fresh > 3.0:  # a single late sample doesn't restart the count
            _slam_seen_since = None
        return False
    _slam_last_fresh = now
    if _slam_seen_since is None or math.dist(off, _settle_ref) > SLAM_SETTLE_DRIFT_M:
        _slam_seen_since, _settle_ref = now, off
    if now - _slam_seen_since < SLAM_SETTLE_S:
        return False
    # Settled: re-anchor so the startup drift doesn't become an offset in the nav frame.
    with nav_lock:
        nav.reset()
    _slam_settled = True
    print(f"[drone_motion] SLAM steady for {SLAM_SETTLE_S:.0f} s: re-anchored, starting", flush=True)
    time.sleep(1.0)  # let the next SLAM sample re-anchor before the task reads the nav pose
    return True


def task_takeoff_and_settle() -> Callable[[threading.Event], None]:
    """
    Climb straight up and let SLAM settle in a hover held by the flight controller.
    On the ground a downward-looking lidar sees mostly flat ground around the drone, which says
    nothing about heading: LIO-SAM slowly rotated there, and was steady at mapping altitude.
    """

    def run(cancel: threading.Event) -> None:
        global _slam_seen_since
        if _wait_nav(cancel).z < -1.0:
            backend.hover()  # already flying (SLAM restarted): stay put
        while not nav.anchored:  # don't leave the ground before SLAM is alive
            _check(cancel)
            time.sleep(0.2)
        ensure_airborne(cancel, ALTITUDE)
        backend.hover()
        _slam_seen_since = None  # only the time in the air counts
        last_msg = time.monotonic()
        while not _slam_ready():
            _check(cancel)
            if time.monotonic() - last_msg > 10.0:
                last_msg = time.monotonic()
                print(f"[drone_motion] hovering, waiting for SLAM ({_slam_wait_reason()})", flush=True)
            time.sleep(0.2)

    return run


def _start_mapping() -> None:
    """Fly mapping laps, or first take off and let SLAM settle when it hasn't yet."""
    if _slam_settled or NAV_POSE_SOURCE == "vehicle":
        _start_task("mapping", task_mapping())
    else:
        _start_task("takeoff", task_takeoff_and_settle())


def _slam_wait_reason() -> str:
    if _slam_seen_since is None:
        return "no SLAM pose yet"
    return f"settling {time.monotonic() - _slam_seen_since:.0f}/{SLAM_SETTLE_S:.0f} s"


def main() -> None:
    global backend
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    backend = create_backend()
    while running:
        try:
            backend.connect()
            break
        except Exception as e:
            print(f"[drone_motion] waiting for {backend.name} flight backend: {type(e).__name__}: {e}", flush=True)
            time.sleep(2.0)
            backend = create_backend()
    print(f"[drone_motion] connected: backend={backend.name} nav_source={NAV_POSE_SOURCE} slam={get_backend().name}", flush=True)

    threading.Thread(target=_telemetry_loop, daemon=True).start()
    threading.Thread(target=_slam_listener, daemon=True).start()
    threading.Thread(target=_command_server, daemon=True).start()

    # Supervisor: in mapping mode with nothing else to do, fly mapping laps (once SLAM is ready).
    last_wait_msg = 0.0
    while running:
        if MODE == "mapping" and not _task_active():
            if nav.anchored or NAV_POSE_SOURCE == "vehicle":
                _start_mapping()
            elif time.monotonic() - last_wait_msg > 10.0:
                last_wait_msg = time.monotonic()
                print(f"[drone_motion] mapping: waiting for SLAM ({_slam_wait_reason()})", flush=True)
        time.sleep(0.2)

    try:
        backend.release()
    except Exception:
        pass


if __name__ == "__main__":
    main()
