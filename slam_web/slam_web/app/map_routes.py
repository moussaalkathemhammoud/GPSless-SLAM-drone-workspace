from __future__ import annotations

"""
map_routes.py: SLAM map and live state for the UI, all in the nav frame (local NED metres).

  GET  /map/status          map availability, versions, anchor
  GET  /map/2d.png          top-down height map (query: axes, res, v)
  GET  /map/2d/meta         its placement (bounds in display metres) and legend values
  GET  /map/cloud.bin       map point cloud, float32 x,y,z (nav NED), for the 3D view
  GET  /map/scan.bin        latest registered scan, same format
  GET  /map/keyframes       SLAM keyframe trajectory in the nav frame
  GET  /map/live            one snapshot of the live state (same as a WebSocket message)
  WS   /map/ws              live state pushed at ~10 Hz, with incremental flown-path points
"""

import asyncio
import json
import math
import threading
import time
from typing import Optional

import numpy as np
from fastapi import APIRouter, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response

from .shared_paths import AIRSIM_POSE_FILE
from .slam_backend import get_backend
from .slam_map import SlamMapStore
from .slam_session import get_slam_state

router = APIRouter(prefix="/map", tags=["Map"])

_BACKEND = get_backend()
STORE = SlamMapStore(_BACKEND.keyframe_file.parent, _BACKEND.keyframe_file, default_frame=_BACKEND.frame)

POSE_MAX_AGE_S = 2.0
TRAIL_MIN_STEP_M = 0.25
TRAIL_MAX_POINTS = 20000


# ---------------- pose file ----------------
_pose_cache: dict = {"mtime": None, "data": None}


def read_pose() -> Optional[dict]:
    """drone_motion's pose file, or None when missing / stale."""
    try:
        st = AIRSIM_POSE_FILE.stat()
    except OSError:
        return None
    if _pose_cache["mtime"] != st.st_mtime:
        try:
            _pose_cache["data"] = json.loads(AIRSIM_POSE_FILE.read_text())
            _pose_cache["mtime"] = st.st_mtime
        except (OSError, ValueError):
            return _pose_cache["data"]
    d = _pose_cache["data"]
    if not d or abs(time.monotonic() - float(d.get("ts", 0.0))) > POSE_MAX_AGE_S:
        return None
    return d


def current_anchor() -> Optional[dict]:
    d = read_pose()
    return (d or {}).get("nav_anchor")


# ---------------- flown path (server side, shared by all clients) ----------------
class Trail:
    def __init__(self):
        self.lock = threading.Lock()
        self.pts: list[list] = []  # [x, y, z, source]
        self.epoch = 0             # bumps when the trail is cleared

    def add(self, x: float, y: float, z: float, source: str) -> None:
        with self.lock:
            if self.pts:
                lx, ly, lz, ls = self.pts[-1]
                if ls == source and math.hypot(x - lx, y - ly) < TRAIL_MIN_STEP_M and abs(z - lz) < TRAIL_MIN_STEP_M:
                    return
            self.pts.append([round(x, 3), round(y, 3), round(z, 3), source])
            if len(self.pts) > TRAIL_MAX_POINTS:
                # Thin the older half instead of dropping history.
                half = len(self.pts) // 2
                self.pts = self.pts[:half:2] + self.pts[half:]
                self.epoch += 1

    def clear(self) -> None:
        with self.lock:
            self.pts = []
            self.epoch += 1

    def since(self, epoch: int, n: int) -> tuple[int, int, list]:
        """New points for a client that has `n` points of `epoch`. Sends everything after a reset."""
        with self.lock:
            if epoch != self.epoch or n > len(self.pts):
                return self.epoch, 0, list(self.pts)
            return self.epoch, n, self.pts[n:]


TRAIL = Trail()


def _trail_sampler() -> None:
    """Record the flown nav path at 5 Hz, whether or not a browser is connected."""
    while True:
        try:
            d = read_pose()
            if d is not None:
                nav = d.get("nav") or {"x": d.get("x"), "y": d.get("y"), "z": d.get("z"), "source": "vehicle"}
                TRAIL.add(float(nav["x"]), float(nav["y"]), float(nav["z"]), str(nav.get("source", "vehicle")))
        except (TypeError, ValueError, KeyError):
            pass
        time.sleep(0.2)


threading.Thread(target=_trail_sampler, name="map-trail", daemon=True).start()


def _pose_brief(p: Optional[dict]) -> Optional[dict]:
    if not p:
        return None
    return {k: (round(float(p[k]), 3) if isinstance(p.get(k), (int, float)) else p.get(k))
            for k in ("x", "y", "z", "yaw_deg", "source", "slam_age_s") if k in p}


def live_state() -> dict:
    """Everything the map views need each tick (small: no clouds)."""
    d = read_pose()
    meta = STORE.meta()
    out: dict = {
        "ts": time.time(),
        "slam_state": get_slam_state(),
        "slam_backend": _BACKEND.name,
        "map": {"seq": meta.get("map_seq", 0), "scan_seq": meta.get("scan_seq", 0),
                "has_map": meta.get("has_map", False), "has_scan": meta.get("has_scan", False)},
        "online": d is not None,
    }
    if d is None:
        return out
    nav = d.get("nav") or {"x": d.get("x"), "y": d.get("y"), "z": d.get("z"), "yaw_deg": d.get("yaw_deg"), "source": "vehicle"}
    out.update({
        "nav": _pose_brief(nav),
        "vehicle": _pose_brief(d),
        "truth": _pose_brief(d.get("truth")),
        "nav_err_m": d.get("nav_err_m"),
        "speed": round(math.hypot(float(d.get("vx", 0.0)), float(d.get("vy", 0.0))), 2),
        "task": d.get("task"),
        "task_phase": d.get("task_phase"),
        "flight_backend": d.get("backend"),
        "anchored": bool(d.get("nav_anchor")),
        "slam_diverged": bool(d.get("slam_diverged", False)),
        "anchor": d.get("nav_anchor"),
        "plan": d.get("plan"),
        "has_collided": bool(d.get("has_collided", False)),
    })
    return out


# ---------------- REST ----------------
@router.get("/status")
def map_status():
    a = current_anchor()
    meta = STORE.meta()
    pts = STORE.nav_cloud("map", a)
    return {
        "ok": True,
        "backend": _BACKEND.name,
        "anchored": a is not None,
        "anchor": a,
        "map_seq": meta.get("map_seq", 0),
        "scan_seq": meta.get("scan_seq", 0),
        "has_map": meta.get("has_map", False),
        "map_points": 0 if pts is None else int(len(pts)),
    }


def _no_data(msg: str):
    return JSONResponse(status_code=404, content={"ok": False, "error": msg})


@router.get("/2d/meta")
def map2d_meta(axes: str = Query("en_up"), res: float = Query(0.2, ge=0.05, le=2.0)):
    a = current_anchor()
    if a is None:
        return _no_data("SLAM not anchored yet (needs drone_motion and a SLAM pose stream)")
    hm = STORE.height_map(a, axes, res)
    if hm is None:
        return _no_data("no SLAM map yet")
    return {k: v for k, v in hm.items() if k != "png"} | {"ok": True, "map_seq": STORE.meta().get("map_seq", 0)}


@router.get("/2d.png")
def map2d_png(axes: str = Query("en_up"), res: float = Query(0.2, ge=0.05, le=2.0)):
    a = current_anchor()
    hm = STORE.height_map(a, axes, res) if a else None
    if hm is None:
        return _no_data("no anchored SLAM map")
    return Response(content=hm["png"], media_type="image/png", headers={"Cache-Control": "no-store"})


def _cloud_response(which: str):
    pts = STORE.nav_cloud(which, current_anchor())
    if pts is None:
        return _no_data(f"no anchored {which}")
    return Response(content=np.ascontiguousarray(pts, dtype="<f4").tobytes(), media_type="application/octet-stream",
                    headers={"Cache-Control": "no-store", "X-Point-Count": str(len(pts))})


@router.get("/cloud.bin")
def map_cloud():
    return _cloud_response("map")


@router.get("/scan.bin")
def map_scan():
    return _cloud_response("scan")


@router.get("/keyframes")
def map_keyframes():
    pts = STORE.keyframes_nav(current_anchor())
    if pts is None:
        return {"ok": False, "points": []}
    return {"ok": True, "points": np.round(pts, 3).tolist()}


@router.get("/live")
def map_live():
    return live_state() | {"trail": TRAIL.since(-1, 0)[2]}


@router.post("/trail/clear")
def trail_clear():
    TRAIL.clear()
    return {"ok": True}


@router.websocket("/ws")
async def map_ws(ws: WebSocket):
    await ws.accept()
    epoch, n = -1, 0
    try:
        while True:
            msg = await asyncio.to_thread(live_state)
            epoch_new, start, pts = TRAIL.since(epoch, n)
            msg["trail"] = {"epoch": epoch_new, "start": start, "pts": pts}
            epoch, n = epoch_new, start + len(pts)
            await ws.send_text(json.dumps(msg))
            await asyncio.sleep(0.1)
    except (WebSocketDisconnect, RuntimeError):
        pass
