from __future__ import annotations

"""
slam_map.py

Puts the SLAM map into the nav frame (local NED, the frame missions, goto targets and the drone
marker use), so the web UI shows map, trajectory and drone without any manual calibration.

Inputs (written by the LIO-SAM ROS bridge, see airsim_lio_bridge/slam_web_bridge.py):
  - map_cloud.bin / scan_cloud.bin: float32 x,y,z triples in the SLAM frame
  - map_meta.json: {"frame", "map_seq", "scan_seq", "ts"}
  - live_keyframes.tum: keyframe trajectory (SLAM frame)
and drone_motion's pose file, whose "nav_anchor" ties the SLAM frame to the nav frame (see
nav_estimator.NavEstimator.anchor_info).

Pure numpy, no FastAPI: map_routes.py serves it.
"""

import json
import math
import os
import struct
import threading
import zlib
from pathlib import Path
from typing import Optional

import numpy as np

from .nav_estimator import _FRAME_TO_FRD

# --------------------------------------------------------------------------------------
# Frames
# --------------------------------------------------------------------------------------


def slam_points_to_nav(pts: np.ndarray, frame: str, anchor: dict) -> np.ndarray:
    """
    SLAM-frame points (N x 3) -> nav frame (local NED), with the same anchor the drone flies by:
    nav = ref + Rz(rotation) * (M p - b0), z: ref_z + (M p)_z - b0_z.
    """
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    m = np.asarray(_FRAME_TO_FRD.get(frame, _FRAME_TO_FRD["flu"]), dtype=np.float64)
    p_w = pts @ m.T
    b0 = np.asarray(anchor["slam_body_ref"], dtype=np.float64)
    ref = np.asarray(anchor["nav_ref"], dtype=np.float64)
    a = math.radians(float(anchor["rotation_deg"]))
    c, s = math.cos(a), math.sin(a)
    d = p_w - b0
    out = np.empty_like(d)
    out[:, 0] = ref[0] + c * d[:, 0] - s * d[:, 1]
    out[:, 1] = ref[1] + s * d[:, 0] + c * d[:, 1]
    out[:, 2] = ref[2] + d[:, 2]
    return out


# Display axes of the SLAM map in the UI (frontend axisMode). Returns (u, v) in metres where u is
# screen-right and v is screen-up, matching airsimXYToSlamMapLatLng() (lng = u, lat = v).
def display_uv(x: np.ndarray, y: np.ndarray, axes: str) -> tuple[np.ndarray, np.ndarray]:
    if axes == "en_down":
        return y, x
    if axes == "ne_up":
        return x, -y
    if axes == "ne_down":
        return x, y
    return y, -x  # "en_up" (default)


# --------------------------------------------------------------------------------------
# 2D height map
# --------------------------------------------------------------------------------------

# Height above ground (m) -> colour. Low obstacles teal, tall ones red.
_STOPS = [
    (0.4, (63, 182, 168)),
    (2.0, (143, 209, 79)),
    (5.0, (242, 201, 76)),
    (9.0, (242, 153, 74)),
    (14.0, (235, 87, 87)),
]
GROUND_RGBA = (148, 160, 174, 120)
OBSTACLE_MIN_H = 0.4  # m above ground; below this a cell counts as ground / free space


def height_colors(h: np.ndarray) -> np.ndarray:
    hs = np.array([s[0] for s in _STOPS])
    cols = np.array([s[1] for s in _STOPS], dtype=np.float64)
    out = np.empty((h.shape[0], 3))
    for k in range(3):
        out[:, k] = np.interp(h, hs, cols[:, k])
    return out.astype(np.uint8)


def estimate_ground_up(up: np.ndarray) -> float:
    """Ground height (up-positive) as a low percentile of all map points; robust to a few outliers below ground."""
    env = os.getenv("MAP_GROUND_UP_M")
    if env:
        try:
            return float(env)
        except ValueError:
            pass
    if up.size == 0:
        return 0.0
    return float(np.percentile(up, 2.0))


def render_height_map(nav_pts: np.ndarray, *, res: float = 0.2, axes: str = "en_up", pad_m: float = 2.0,
                      max_px: int = 4096) -> Optional[dict]:
    """
    Top-down raster of nav-frame points. Each cell shows the tallest point in it: ground cells grey,
    obstacles coloured by height above ground. Returns {"png": bytes, "bounds": [[v0,u0],[v1,u1]], ...}
    with bounds in display metres (multiply by the UI's SCALE for Leaflet lat/lng).
    """
    if nav_pts is None or len(nav_pts) == 0:
        return None
    up = -nav_pts[:, 2]
    ground = estimate_ground_up(up)
    h = up - ground
    u, v = display_uv(nav_pts[:, 0], nav_pts[:, 1], axes)
    u0, u1 = float(u.min()) - pad_m, float(u.max()) + pad_m
    v0, v1 = float(v.min()) - pad_m, float(v.max()) + pad_m
    res = max(res, (u1 - u0) / max_px, (v1 - v0) / max_px)
    w = int(math.ceil((u1 - u0) / res))
    hgt = int(math.ceil((v1 - v0) / res))
    col = np.clip(((u - u0) / res).astype(np.int64), 0, w - 1)
    row = np.clip(((v1 - v) / res).astype(np.int64), 0, hgt - 1)  # row 0 = top (max v)
    idx = row * w + col
    hmax = np.full(w * hgt, -np.inf)
    np.maximum.at(hmax, idx, h)
    hmax = _fill_gaps(hmax.reshape(hgt, w))
    hmax = _grow_ground(hmax, OBSTACLE_MIN_H, radius=2).reshape(-1)
    occupied = np.isfinite(hmax)
    rgba = np.zeros((w * hgt, 4), dtype=np.uint8)
    ground_cells = occupied & (hmax < OBSTACLE_MIN_H)
    obst = occupied & ~ground_cells
    rgba[ground_cells] = GROUND_RGBA
    if obst.any():
        rgba[obst, :3] = height_colors(hmax[obst])
        rgba[obst, 3] = 255
    png = encode_png(rgba.reshape(hgt, w, 4))
    return {
        "png": png,
        "bounds": [[v0, u0], [v0 + hgt * res, u0 + w * res]],
        "res": res,
        "width": w,
        "height": hgt,
        "ground_up_m": ground,
        "max_height_m": float(np.nanmax(np.where(np.isfinite(hmax), hmax, np.nan))) if occupied.any() else 0.0,
        "axes": axes,
    }


def _fill_gaps(grid: np.ndarray, passes: int = 2) -> np.ndarray:
    """
    Fill empty cells (-inf) that have at least 3 occupied neighbours with the neighbours' median
    height. Lidar maps are sparser than the raster, so surfaces would otherwise look speckled;
    isolated points and the map's outer edge are left alone.
    """
    g = grid
    for _ in range(passes):
        p = np.pad(g, 1, constant_values=-np.inf)
        h, w = g.shape
        nb = np.stack([p[1 + dy: 1 + dy + h, 1 + dx: 1 + dx + w]
                       for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx])
        valid = np.isfinite(nb)
        cnt = valid.sum(axis=0)
        fill = ~np.isfinite(g) & (cnt >= 3)
        if not fill.any():
            break
        med = np.nanmedian(np.where(valid[:, fill], nb[:, fill], np.nan), axis=0)
        g = g.copy()
        g[fill] = med
    return g


def _grow_ground(grid: np.ndarray, min_h: float, radius: int = 2) -> np.ndarray:
    """Mark empty cells within `radius` cells of observed ground as ground (never touches obstacles)."""
    ground = np.isfinite(grid) & (grid < min_h)
    grown = ground.copy()
    h, w = grid.shape
    p = np.pad(ground, radius)
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dy * dy + dx * dx <= radius * radius:
                grown |= p[radius + dy: radius + dy + h, radius + dx: radius + dx + w]
    out = grid.copy()
    out[grown & ~np.isfinite(grid)] = 0.0
    return out


def encode_png(rgba: np.ndarray) -> bytes:
    """Minimal RGBA8 PNG encoder (no Pillow in the venv)."""
    h, w, _ = rgba.shape
    raw = np.zeros((h, 1 + w * 4), dtype=np.uint8)
    raw[:, 1:] = rgba.reshape(h, w * 4)  # filter byte 0 (None) per row

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw.tobytes(), 6)) + chunk(b"IEND", b"")


# --------------------------------------------------------------------------------------
# File access with caching
# --------------------------------------------------------------------------------------


def read_cloud(path: Path) -> Optional[np.ndarray]:
    try:
        data = path.read_bytes()
    except OSError:
        return None
    n = len(data) // 12
    if n == 0:
        return np.zeros((0, 3), dtype=np.float32)
    return np.frombuffer(data[: n * 12], dtype="<f4").reshape(n, 3)


def read_tum_positions(path: Path) -> np.ndarray:
    pts = []
    try:
        with open(path, "r") as fh:
            for line in fh:
                parts = line.split()
                if len(parts) >= 4 and not line.startswith("#"):
                    try:
                        pts.append((float(parts[1]), float(parts[2]), float(parts[3])))
                    except ValueError:
                        continue
    except OSError:
        pass
    return np.asarray(pts, dtype=np.float64).reshape(-1, 3)


def anchor_key(anchor: Optional[dict]) -> Optional[tuple]:
    if not anchor:
        return None
    return (
        tuple(round(float(c), 3) for c in anchor.get("nav_ref", [])),
        tuple(round(float(c), 3) for c in anchor.get("slam_body_ref", [])),
        round(float(anchor.get("rotation_deg", 0.0)), 2),
        anchor.get("resets", 0),
    )


class SlamMapStore:
    """Reads the bridge's files, anchors them to the nav frame and caches the results per map version."""

    def __init__(self, map_dir: Path, keyframe_file: Path, default_frame: str = "flu"):
        self.map_dir = Path(map_dir)
        self.keyframe_file = Path(keyframe_file)
        self.default_frame = default_frame
        self._lock = threading.Lock()
        self._cache: dict[tuple, object] = {}

    def meta(self) -> dict:
        try:
            m = json.loads((self.map_dir / "map_meta.json").read_text())
        except (OSError, ValueError):
            m = {}
        m.setdefault("frame", self.default_frame)
        m.setdefault("map_seq", 0)
        m.setdefault("scan_seq", 0)
        m["has_map"] = (self.map_dir / "map_cloud.bin").exists()
        m["has_scan"] = (self.map_dir / "scan_cloud.bin").exists()
        return m

    def _cached(self, key: tuple, build):
        with self._lock:
            if key in self._cache:
                return self._cache[key]
        val = build()
        with self._lock:
            # Keep only the latest few entries (map versions change every few seconds).
            if len(self._cache) > 16:
                self._cache.clear()
            self._cache[key] = val
        return val

    def nav_cloud(self, which: str, anchor: Optional[dict]) -> Optional[np.ndarray]:
        """Map ("map") or latest scan ("scan") in the nav frame, float32 N x 3. None if unavailable."""
        if not anchor:
            return None
        meta = self.meta()
        seq = meta.get("map_seq" if which == "map" else "scan_seq", 0)
        path = self.map_dir / ("map_cloud.bin" if which == "map" else "scan_cloud.bin")
        try:
            mtime = path.stat().st_mtime
        except OSError:
            return None

        def build():
            pts = read_cloud(path)
            if pts is None:
                return None
            return slam_points_to_nav(pts, meta["frame"], anchor).astype(np.float32)

        return self._cached(("cloud", which, seq, mtime, anchor_key(anchor)), build)

    def height_map(self, anchor: Optional[dict], axes: str, res: float) -> Optional[dict]:
        pts = self.nav_cloud("map", anchor)
        if pts is None or len(pts) == 0:
            return None
        meta = self.meta()
        key = ("h2d", meta.get("map_seq"), anchor_key(anchor), axes, round(res, 3), len(pts))
        return self._cached(key, lambda: render_height_map(pts.astype(np.float64), res=res, axes=axes))

    def keyframes_nav(self, anchor: Optional[dict]) -> Optional[np.ndarray]:
        if not anchor:
            return None
        try:
            mtime = self.keyframe_file.stat().st_mtime
        except OSError:
            return None
        frame = self.meta()["frame"]

        def build():
            pts = read_tum_positions(self.keyframe_file)
            if len(pts) == 0:
                return pts
            return slam_points_to_nav(pts, frame, anchor)

        return self._cached(("kf", mtime, anchor_key(anchor)), build)
