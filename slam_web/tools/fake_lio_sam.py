#!/usr/bin/env python3
"""
fake_lio_sam.py: stand-in for LIO-SAM + its ROS bridge, for UI and navigation work without ROS.

It reads the simulator ground truth from drone_motion's pose file (run drone_motion with
FLIGHT_BACKEND=sim), and produces exactly what airsim_lio_bridge/slam_web_bridge.py produces:
  - SLAM poses (JSON v2, frame "flu") on UDP SLAM_UDP_PORT (5005) at 10 Hz, in a SLAM frame that
    starts at the drone and is rotated by --frame-rot degrees (like a real SLAM session)
  - map_cloud.bin (accumulated, voxel-downsampled), scan_cloud.bin, map_meta.json and
    live_keyframes.tum in LIO_SAM_OUTPUT_DIR (~/.slam_web/lio_sam)

The world is synthetic: ground plane, box buildings and trees. Points are "seen" within --range m.

    FLIGHT_BACKEND=sim ../venv/bin/python -m app.drone_motion      # in slam_web/slam_web
    ../venv/bin/python ../tools/fake_lio_sam.py
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
POSE_FILE = HERE.parent / "slam_web" / "missions" / "airsim_pose.json"


def build_world(seed: int = 7) -> np.ndarray:
    """Synthetic outdoor scene in NED (z down, ground at z = 0)."""
    rng = np.random.default_rng(seed)
    parts = []
    # Ground: 120 x 120 m.
    g = rng.uniform(-60, 60, (60000, 2))
    parts.append(np.c_[g, rng.normal(0.0, 0.03, len(g))])

    def box(x0, y0, sx, sy, h, n):
        # Walls + roof of a box building.
        pts = []
        per = n // 5
        for _ in range(per):
            t = rng.uniform(0, 1)
            z = -rng.uniform(0, h)
            side = rng.integers(0, 4)
            if side == 0:
                pts.append((x0 + t * sx, y0, z))
            elif side == 1:
                pts.append((x0 + t * sx, y0 + sy, z))
            elif side == 2:
                pts.append((x0, y0 + t * sy, z))
            else:
                pts.append((x0 + sx, y0 + t * sy, z))
        roof = np.c_[rng.uniform(x0, x0 + sx, n - per), rng.uniform(y0, y0 + sy, n - per), np.full(n - per, -h)]
        return np.vstack([np.array(pts), roof])

    buildings = [(15, 8, 10, 14, 9), (-25, 12, 12, 9, 14), (-20, -28, 16, 10, 6), (22, -26, 9, 9, 4),
                 (35, 18, 8, 20, 11), (-40, -5, 7, 12, 3)]
    for b in buildings:
        parts.append(box(*b, n=int(250 * (b[2] + b[3]) * max(1.0, b[4] / 4))))
    # Trees: trunk + crown.
    for _ in range(28):
        cx, cy = rng.uniform(-55, 55, 2)
        if any(bx - 2 < cx < bx + sx + 2 and by - 2 < cy < by + sy + 2 for bx, by, sx, sy, _ in buildings):
            continue
        h = rng.uniform(4, 8)
        trunk = np.c_[cx + rng.normal(0, 0.1, 80), cy + rng.normal(0, 0.1, 80), -rng.uniform(0, h * 0.5, 80)]
        crown = rng.normal(0, 1, (500, 3))
        crown = crown / np.linalg.norm(crown, axis=1, keepdims=True) * rng.uniform(0.3, 1.0, (500, 1)) * (h * 0.3)
        crown += (cx, cy, -h * 0.7)
        parts.append(np.vstack([trunk, crown]))
    return np.vstack(parts).astype(np.float64)


def voxel(xyz: np.ndarray, leaf: float) -> np.ndarray:
    keys = np.floor(xyz / leaf).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return xyz[np.sort(idx)]


def write_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frame-rot", type=float, default=37.0, help="SLAM frame rotation vs the start heading (deg)")
    ap.add_argument("--noise", type=float, default=0.02, help="pose noise (m)")
    ap.add_argument("--range", type=float, default=35.0, help="lidar range (m)")
    ap.add_argument("--port", type=int, default=int(os.getenv("SLAM_UDP_PORT", "5005")))
    args = ap.parse_args()

    out = Path(os.path.expanduser(os.getenv("LIO_SAM_OUTPUT_DIR", "~/.slam_web/lio_sam")))
    out.mkdir(parents=True, exist_ok=True)
    for f in ("map_cloud.bin", "scan_cloud.bin", "map_meta.json", "live_keyframes.tum"):
        try:
            (out / f).unlink()
        except FileNotFoundError:
            pass

    world = build_world()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rng = np.random.default_rng(0)
    origin = None  # (x, y, z, yaw) NED of the SLAM origin
    seen = np.zeros(len(world), dtype=bool)
    keyframes: list[str] = []
    map_seq = scan_seq = 0
    last_map = last_scan = last_kf = 0.0
    last_kf_pos = None
    print(f"[fake_lio_sam] world {len(world)} pts, waiting for {POSE_FILE}", flush=True)

    def to_slam(pts_ned: np.ndarray) -> np.ndarray:
        """NED world -> SLAM FLU frame anchored at `origin`, rotated by frame_rot."""
        a = -math.radians(origin[3] + args.frame_rot)
        d = pts_ned - np.array(origin[:3])
        fx = math.cos(a) * d[:, 0] - math.sin(a) * d[:, 1]
        fy = math.sin(a) * d[:, 0] + math.cos(a) * d[:, 1]
        return np.c_[fx, -fy, -d[:, 2]]

    def meta():
        write_atomic(out / "map_meta.json", json.dumps({"frame": "flu", "map_seq": map_seq, "scan_seq": scan_seq, "ts": time.time()}).encode())

    while True:
        t0 = time.monotonic()
        try:
            d = json.loads(POSE_FILE.read_text())
        except (OSError, ValueError):
            time.sleep(0.5)
            continue
        if abs(t0 - float(d.get("ts", 0))) > 2.0:
            time.sleep(0.5)
            continue
        tr = d.get("truth") or d
        pos = np.array([tr["x"], tr["y"], tr["z"]], dtype=np.float64)
        yaw = float(tr.get("yaw_deg", 0.0))
        if origin is None:
            origin = (pos[0], pos[1], pos[2], yaw)
            print(f"[fake_lio_sam] SLAM origin at {origin}", flush=True)

        # Pose packet.
        p = to_slam((pos + rng.normal(0, args.noise, 3))[None, :])[0]
        h = -math.radians(yaw - origin[3] - args.frame_rot)
        pkt = {"v": 2, "frame": "flu", "p": p.tolist(), "q": [0.0, 0.0, math.sin(h / 2), math.cos(h / 2)], "ts": time.time(), "mono": time.monotonic()}
        sock.sendto(json.dumps(pkt).encode(), ("127.0.0.1", args.port))

        # Keyframes every 1 m.
        if last_kf_pos is None or np.linalg.norm(pos - last_kf_pos) > 1.0:
            last_kf_pos = pos.copy()
            keyframes.append(f"{time.time():.6f} {p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {pkt['q'][0]} {pkt['q'][1]} {pkt['q'][2]} {pkt['q'][3]}")
        if t0 - last_kf > 1.0:
            last_kf = t0
            write_atomic(out / "live_keyframes.tum", ("\n".join(keyframes) + "\n").encode())

        # Scan at 2 Hz: points in range of a 16-beam, +-15 deg lidar (approximate the elevation limit).
        if t0 - last_scan > 0.5:
            last_scan = t0
            rel = world - pos
            dist = np.linalg.norm(rel, axis=1)
            elev = np.degrees(np.arcsin(np.clip(-rel[:, 2] / np.maximum(dist, 1e-6), -1, 1)))
            vis = (dist < args.range) & (dist > 0.5) & (np.abs(elev) < 16.0 + 30.0 * (dist < 8))
            seen |= vis
            scan = world[vis]
            if len(scan) > 15000:
                scan = scan[rng.choice(len(scan), 15000, replace=False)]
            write_atomic(out / "scan_cloud.bin", to_slam(scan).astype("<f4").tobytes())
            scan_seq += 1
            meta()

        # Map every 3 s.
        if t0 - last_map > 3.0 and seen.any():
            last_map = t0
            m = voxel(world[seen], 0.25)
            write_atomic(out / "map_cloud.bin", to_slam(m).astype("<f4").tobytes())
            map_seq += 1
            meta()

        time.sleep(max(0.0, 0.1 - (time.monotonic() - t0)))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
