from __future__ import annotations

"""
airsim_pose.py

Small helper to read the drone's *actual* AirSim pose for visualization and missions.
This avoids using SLAM/ORB pose for the geo map, which can be in a different frame/scale.

This module is intentionally standalone (does not import drone_motion.py) to avoid
side effects and keep changes isolated.
"""

import math
import json
import os
import threading
import time
from typing import Any, Optional

import airsim

from .shared_paths import AIRSIM_POSE_FILE

# AIRSIM_DRONE_IP is the older name, kept for existing setups.
AIRSIM_DRONE_IP = os.getenv("AIRSIM_DRONE_IP") or os.getenv("AIRSIM_IP", "127.0.0.1")

_tls = threading.local()


def _get_client() -> airsim.MultirotorClient:
    """
    AirSim's Python client uses msgpack-rpc (tornado IOLoop) under the hood.
    Sharing a single client across multiple FastAPI worker threads can trigger:
      RuntimeError: IOLoop is already running

    To keep this isolated and stable, we keep one client per thread (thread-local).
    """
    c: Optional[airsim.MultirotorClient] = getattr(_tls, "client", None)
    if c is None:
        c = airsim.MultirotorClient(ip=AIRSIM_DRONE_IP)
        c.confirmConnection()
        _tls.client = c
    return c


def get_airsim_pose() -> dict[str, Any]:
    """
    Returns AirSim NED pose in meters:
      - x: forward/north
      - y: right/east
      - z: down (negative is up)

    Uses the pose drone_motion publishes when it is fresh (one connection to the flight
    controller, works for every FLIGHT_BACKEND); falls back to AirSim RPC otherwise.
    """
    try:
        d = json.loads(AIRSIM_POSE_FILE.read_text())
        if abs(time.monotonic() - float(d.get("ts", 0.0))) < 1.0:
            return d
    except Exception:
        pass
    if os.getenv("FLIGHT_BACKEND", "airsim").strip().lower() != "airsim":
        raise RuntimeError("drone_motion is not publishing a pose (is it running?)")
    c = _get_client()
    s = c.getMultirotorState()
    p = s.kinematics_estimated.position
    o = s.kinematics_estimated.orientation
    _, _, yaw = airsim.to_eularian_angles(o)
    yaw_deg = (math.degrees(yaw) % 360.0 + 360.0) % 360.0

    try:
        ci = c.simGetCollisionInfo()
        has_collided = bool(ci.has_collided)
        collision_ts = float(ci.time_stamp or 0.0)
    except Exception:
        has_collided = False
        collision_ts = 0.0

    return {
        "x": float(p.x_val),
        "y": float(p.y_val),
        "z": float(p.z_val),
        "yaw_deg": float(yaw_deg),
        "has_collided": has_collided,
        "collision_time_stamp": collision_ts,
    }
