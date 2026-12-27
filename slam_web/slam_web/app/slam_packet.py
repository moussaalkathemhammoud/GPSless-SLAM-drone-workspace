from __future__ import annotations

"""
slam_packet.py

Parser for the SLAM pose UDP stream (shared by udp_listener and drone_motion).

Two formats are accepted:

  v2 (JSON, sent by the LIO-SAM bridge and the current ORB-SLAM3 bridge):
    {"v": 2, "frame": "flu" | "cam_rdf", "p": [x, y, z], "q": [qx, qy, qz, qw], "ts": <epoch s>, "mono": <monotonic s>}

  legacy (text, older ORB-SLAM3 bridge builds):
    "x y z yaw [ts] [extras...]"   -- no orientation; yaw is not reliable

`frame` tells consumers how to interpret the axes (see nav_estimator._FRAME_TO_FRD).
"""

import json
import math
import time
from typing import Any, Optional

from app.nav_estimator import SlamSample, body_pose_from_slam


def parse(data: bytes, *, default_frame: str = "cam_rdf") -> Optional[dict[str, Any]]:
    """Returns a dict with x, y, z, yaw (rad, body heading), ts, ts_source, ts_sender, quat, frame; or None."""
    try:
        text = data.decode("utf-8").strip()
    except Exception:
        return None
    if not text:
        return None
    now = time.monotonic()
    mono = None
    legacy_yaw = 0.0
    if text.startswith("{"):
        try:
            d = json.loads(text)
            p = d["p"]
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            q = d.get("q")
            quat = None if q is None else (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
            frame = str(d.get("frame", default_frame))
            ts_sender = d.get("ts")
            mono = d.get("mono")
        except Exception:
            return None
    else:
        try:
            parts = [float(v) for v in text.split()]
        except ValueError:
            return None
        if len(parts) < 4:
            return None
        x, y, z = parts[0], parts[1], parts[2]
        legacy_yaw = parts[3]
        quat, frame = None, default_frame
        ts_sender = parts[4] if len(parts) >= 5 else None

    if not all(math.isfinite(v) for v in (x, y, z)):
        return None

    # ts is on this machine's monotonic clock: WSL's wall clock can jump by seconds, and every
    # jump back looked like a SLAM restart. Senders on this machine add "mono"; otherwise an
    # epoch stamp is converted through its age.
    if mono is not None and abs(now - float(mono)) < 60.0:
        ts, ts_source = float(mono), "sender"
    elif ts_sender is not None and float(ts_sender) > 1e8:
        ts, ts_source = now - (time.time() - float(ts_sender)), "sender"
    else:
        ts, ts_source = now, "arrival"

    yaw = legacy_yaw
    if quat is not None:
        _, yaw_deg = body_pose_from_slam(SlamSample(x, y, z, quat=quat, frame=frame), (0.0, 0.0, 0.0))
        yaw = math.radians(yaw_deg or 0.0)
    return {
        "x": x,
        "y": y,
        "z": z,
        "yaw": yaw,
        "ts": ts,
        "ts_source": ts_source,
        "ts_sender": None if ts_sender is None else float(ts_sender),
        "quat": quat,
        "frame": frame,
    }


def to_sample(d: dict[str, Any]) -> SlamSample:
    return SlamSample(d["x"], d["y"], d["z"], quat=d.get("quat"), frame=d.get("frame", "flu"), ts=d["ts"])
