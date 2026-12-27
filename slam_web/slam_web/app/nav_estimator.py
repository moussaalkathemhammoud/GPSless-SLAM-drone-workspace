from __future__ import annotations

"""
nav_estimator.py

Turns the SLAM pose stream into the navigation pose drone_motion steers by.

Frames:
  - SLAM frame: whatever the SLAM backend uses ("cam_rdf" for ORB-SLAM3, "flu" for LIO-SAM).
  - Vehicle frame: local NED of the flight backend (AirSim / PX4 local position).
  - Nav frame: local NED, anchored so it coincides with the vehicle frame at the moment SLAM
    starts (first sample). After that the nav pose is driven only by SLAM, so drift of the
    vehicle's own estimate (or ground truth in sim) no longer affects where the drone flies.

The anchor replaces the manual SLAM<->AirSim calibration for navigation. Missions and goto
targets are expressed in the nav frame, which equals the frame lat/lng is converted to.

Pure logic, no I/O: drone_motion feeds it SLAM samples and vehicle states.
"""

import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]

# v_frd = M @ v_sensor for each supported SLAM frame convention.
_FRAME_TO_FRD: dict[str, Mat3] = {
    "frd": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    "flu": ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)),
    # camera optical frame: x right, y down, z forward
    "cam_rdf": ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
}


def _matmul(a: Mat3, b: Mat3) -> Mat3:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))  # type: ignore[return-value]


def _transpose(a: Mat3) -> Mat3:
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))  # type: ignore[return-value]


def _matvec(a: Mat3, v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    )


def quat_to_mat(qx: float, qy: float, qz: float, qw: float) -> Mat3:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def norm_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def rot_xy(x: float, y: float, deg: float) -> tuple[float, float]:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c * x - s * y, s * x + c * y)


@dataclass
class SlamSample:
    x: float
    y: float
    z: float
    # Orientation of the sensor in the SLAM frame; None when the sender only provides position.
    quat: Optional[tuple[float, float, float, float]] = None  # (qx, qy, qz, qw)
    frame: str = "flu"
    ts: float = field(default_factory=time.monotonic)  # monotonic seconds: the wall clock can jump


@dataclass
class VehicleState:
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw_deg: float
    ts: float = field(default_factory=time.monotonic)


@dataclass
class NavPose:
    x: float
    y: float
    z: float
    yaw_deg: float
    vx: float
    vy: float
    vz: float
    source: str  # "slam" | "vehicle"
    slam_age_s: Optional[float]


def body_pose_from_slam(s: SlamSample, sensor_offset_frd: tuple[float, float, float]) -> tuple[tuple[float, float, float], Optional[float]]:
    """
    SLAM sensor pose -> vehicle body position in an FRD-aligned SLAM world, plus body yaw (deg).
    Yaw is None when the sample has no orientation.
    """
    m = _FRAME_TO_FRD.get(s.frame, _FRAME_TO_FRD["flu"])
    p_w = _matvec(m, (s.x, s.y, s.z))
    if s.quat is None:
        return p_w, None
    r_ws = quat_to_mat(*s.quat)
    # Body orientation in the converted world: R_wb = M R_ws M^T
    r_wb = _matmul(_matmul(m, r_ws), _transpose(m))
    off = _matvec(r_wb, sensor_offset_frd)
    p_b = (p_w[0] - off[0], p_w[1] - off[1], p_w[2] - off[2])
    yaw = math.degrees(math.atan2(r_wb[1][0], r_wb[0][0]))
    return p_b, yaw


class NavEstimator:
    def __init__(
        self,
        *,
        sensor_offset_frd: tuple[float, float, float] = (0.0, 0.0, 0.0),
        prefer_slam: bool = True,
        stale_s: float = 0.6,
        jump_m: float = 4.0,
        max_extrapolate_s: float = 0.3,
        offset_alpha: float = 0.2,
        max_disagree_m: float = 0.0,
    ) -> None:
        self.sensor_offset_frd = sensor_offset_frd
        self.prefer_slam = prefer_slam
        # Divergence guard: if the SLAM nav pose and the flight controller's own estimate drift apart
        # by more than this (horizontally, beyond the slowly-tracked normal offset), SLAM is treated as
        # failed until reset() (a new SLAM session). 0 disables it: use 0 when the flight controller
        # has no independent position (GPS-less flight on SLAM), where the two are not independent.
        self.max_disagree_m = max_disagree_m
        self.diverged = False
        self._disagree_ref: Optional[tuple[float, float]] = None
        self.stale_s = stale_s
        self.jump_m = jump_m
        self.max_extrapolate_s = max_extrapolate_s
        self._anchor: Optional[tuple[tuple[float, float, float], float, tuple[float, float, float], float]] = None
        self._last_nav: Optional[tuple[float, float, float, float, float]] = None  # x, y, z, yaw, ts
        self._last_vehicle: Optional[VehicleState] = None
        # Vehicle states of the last ~2 s, to compare each SLAM sample with the vehicle at the same time.
        self._veh_hist: deque[VehicleState] = deque(maxlen=200)
        # Smoothed vehicle-minus-nav offsets (yaw deg, z m). Measured at the SLAM sample time: using the
        # *current* vehicle yaw against a 0.1-0.2 s old SLAM yaw made the yaw command oscillate in turns.
        self.offset_alpha = offset_alpha
        self._off_yaw: Optional[float] = None
        self._off_z = 0.0
        self.resets = 0

    @property
    def anchored(self) -> bool:
        return self._anchor is not None

    @property
    def last_vehicle(self) -> Optional[VehicleState]:
        return self._last_vehicle

    def reset(self) -> None:
        """Forget the anchor (call when the SLAM session restarts)."""
        self.diverged = False
        self._disagree_ref = None
        self._anchor = None
        self._last_nav = None
        self._off_yaw = None
        self._off_z = 0.0

    def anchor_info(self) -> Optional[dict]:
        if self._anchor is None:
            return None
        ref, ref_yaw, b0, b0_yaw = self._anchor
        return {
            "nav_ref": list(ref),
            "nav_ref_yaw_deg": ref_yaw,
            "slam_body_ref": list(b0),
            "slam_body_ref_yaw_deg": b0_yaw,
            "rotation_deg": norm_deg(ref_yaw - b0_yaw),
            "resets": self.resets,
        }

    def update_vehicle(self, v: VehicleState) -> None:
        self._last_vehicle = v
        self._veh_hist.append(v)

    def _vehicle_at(self, ts: float) -> Optional[VehicleState]:
        if not self._veh_hist:
            return None
        return min(self._veh_hist, key=lambda v: abs(v.ts - ts))

    def update_slam(self, s: SlamSample) -> Optional[tuple[float, float, float, float]]:
        """Feed one SLAM sample. Returns the resulting nav pose (x, y, z, yaw) or None if not usable."""
        v = self._last_vehicle
        p_b, yaw_b = body_pose_from_slam(s, self.sensor_offset_frd)
        if not all(math.isfinite(c) for c in p_b):
            return None
        if yaw_b is None:
            # Position-only SLAM: heading comes from the vehicle.
            if v is None:
                return None
            yaw_b = v.yaw_deg if self._anchor is None else v.yaw_deg - norm_deg(self._anchor[1] - self._anchor[3])

        if self._anchor is not None:
            nav = self._apply(p_b, yaw_b)
            last = self._last_nav
            if last is not None:
                d = math.dist(nav[:3], last[:3])
                dt = s.ts - last[4]
                if dt < -1.0 or (d > self.jump_m and dt < 1.0):
                    # SLAM restarted or relocalized into a new frame: re-anchor at the last good nav pose
                    # so the drone keeps flying in the same nav frame.
                    self._anchor = ((last[0], last[1], last[2]), last[3], p_b, yaw_b)
                    self.resets += 1
                    nav = self._apply(p_b, yaw_b)
        else:
            if v is None:
                return None
            self._anchor = ((v.x, v.y, v.z), v.yaw_deg, p_b, yaw_b)
            nav = self._apply(p_b, yaw_b)

        vs = self._vehicle_at(s.ts)
        if self.max_disagree_m > 0 and vs is not None and not self.diverged:
            dx, dy = nav[0] - vs.x, nav[1] - vs.y
            if self._disagree_ref is None:
                self._disagree_ref = (dx, dy)
            else:
                rx, ry = self._disagree_ref
                if math.hypot(dx - rx, dy - ry) > self.max_disagree_m:
                    self.diverged = True
                    return None
                # Follow slow drift between the two estimates (normal SLAM drift / heading offset).
                self._disagree_ref = (rx + 0.002 * (dx - rx), ry + 0.002 * (dy - ry))
        if self.diverged:
            return None
        self._last_nav = (nav[0], nav[1], nav[2], nav[3], s.ts)
        if vs is not None:
            m_yaw, m_z = norm_deg(vs.yaw_deg - nav[3]), vs.z - nav[2]
            if self._off_yaw is None:
                self._off_yaw, self._off_z = m_yaw, m_z
            else:
                a = self.offset_alpha
                self._off_yaw = norm_deg(self._off_yaw + a * norm_deg(m_yaw - self._off_yaw))
                self._off_z += a * (m_z - self._off_z)
        return nav

    def _apply(self, p_b: tuple[float, float, float], yaw_b: float) -> tuple[float, float, float, float]:
        assert self._anchor is not None
        ref, ref_yaw, b0, b0_yaw = self._anchor
        rot = ref_yaw - b0_yaw
        dx, dy = rot_xy(p_b[0] - b0[0], p_b[1] - b0[1], rot)
        return (ref[0] + dx, ref[1] + dy, ref[2] + (p_b[2] - b0[2]), norm_deg(yaw_b + rot))

    def nav_pose(self, now: Optional[float] = None) -> Optional[NavPose]:
        v = self._last_vehicle
        if v is None:
            return None
        now = time.monotonic() if now is None else now
        last = self._last_nav
        age = None if last is None else max(0.0, now - last[4])
        if self.prefer_slam and last is not None and age is not None and age <= self.stale_s:
            off = self._off_yaw if self._off_yaw is not None else norm_deg(v.yaw_deg - last[3])
            # Vehicle velocity rotated into the nav frame, used for latency compensation and control damping.
            vx, vy = rot_xy(v.vx, v.vy, -off)
            k = min(age, self.max_extrapolate_s)
            # Heading: the fresh vehicle yaw mapped into the nav frame (the SLAM yaw is a sample old).
            yaw = norm_deg(v.yaw_deg - off)
            return NavPose(last[0] + vx * k, last[1] + vy * k, last[2] + v.vz * k, yaw, vx, vy, v.vz, "slam", age)
        return NavPose(v.x, v.y, v.z, v.yaw_deg, v.vx, v.vy, v.vz, "vehicle", age)

    def nav_to_vehicle(self, nav: NavPose, vn: float, ve: float, z_nav: float, yaw_nav_deg: float) -> tuple[float, float, float, float]:
        """Convert a nav-frame command (horizontal velocity, altitude, yaw) to the vehicle frame."""
        v = self._last_vehicle
        if v is None or nav.source == "vehicle":
            return vn, ve, z_nav, yaw_nav_deg
        rot = self._off_yaw if self._off_yaw is not None else norm_deg(v.yaw_deg - nav.yaw_deg)
        cvx, cvy = rot_xy(vn, ve, rot)
        return cvx, cvy, z_nav + self._off_z, norm_deg(yaw_nav_deg + rot)
