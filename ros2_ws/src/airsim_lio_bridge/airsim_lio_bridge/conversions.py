"""
Pure numpy conversions between AirSim output and what LIO-SAM expects (no ROS imports, unit-tested).

AirSim publishes sensor data in FRD/NED (x forward, y right, z down); LIO-SAM expects ROS
conventions: FLU body frame and ENU world frame. AirSim lidar points also lack the per-point
`ring` and `time` fields LIO-SAM needs for its range image and motion de-skewing.
"""

from __future__ import annotations

import math

import numpy as np

# Quaternions are (x, y, z, w).
# Body: FLU -> FRD is a 180 deg rotation about x.
Q_FRD_FLU = (1.0, 0.0, 0.0, 0.0)
# World: NED -> ENU swaps x/y and flips z: 180 deg about (1, 1, 0)/sqrt(2).
Q_ENU_NED = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def frd_to_flu_vec(x: float, y: float, z: float) -> tuple[float, float, float]:
    return (x, -y, -z)


def ned_frd_quat_to_enu_flu(q):
    """Orientation of an FRD body in NED  ->  orientation of the FLU body in ENU."""
    return quat_mul(quat_mul(Q_ENU_NED, q), Q_FRD_FLU)


def frd_to_flu_points(xyz: np.ndarray) -> np.ndarray:
    out = np.array(xyz, dtype=np.float32, copy=True)
    out[:, 1] *= -1.0
    out[:, 2] *= -1.0
    return out


def clean_points(xyz: np.ndarray, min_range: float, max_range: float) -> np.ndarray:
    """Drop NaN/inf and out-of-range points (LIO-SAM requires a dense cloud)."""
    finite = np.isfinite(xyz).all(axis=1)
    r = np.linalg.norm(np.where(finite[:, None], xyz, 0.0), axis=1)
    return xyz[finite & (r >= min_range) & (r <= max_range)]


def ring_index(xyz: np.ndarray, n_scan: int, vfov_lower_deg: float, vfov_upper_deg: float) -> np.ndarray:
    """Laser channel per point from its elevation angle (AirSim spaces channels evenly over the FOV)."""
    elev = np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))
    span = max(vfov_upper_deg - vfov_lower_deg, 1e-6)
    ring = np.rint((elev - vfov_lower_deg) / span * (n_scan - 1))
    return np.clip(ring, 0, n_scan - 1).astype(np.uint16)


SNAPSHOT_TAIL_S = 0.05


def snapshot_times(n: int) -> np.ndarray:
    """
    Per-point time offsets (s) for an AirSim sweep: all zero. AirSim casts every ray of an update at
    the same instant, from one pose, and lists the points laser by laser (UnrealLidarSensor.cpp), so
    there is no motion distortion to undo. Pretending the sweep was spinning made LIO-SAM "correct"
    undistorted scans and shifted them against the IMU: fine in a hover, divergence when moving.

    Only the last point gets a small offset: LIO-SAM takes the scan end from it and needs a few IMU
    samples between start and end, or it ignores the IMU for that scan.
    """
    t = np.zeros(n, dtype=np.float32)
    if n:
        t[-1] = SNAPSHOT_TAIL_S
    return t


# Point layout matching LIO-SAM's VelodynePointXYZIRT (x y z intensity ring time).
POINT_DTYPE = np.dtype(
    {
        "names": ["x", "y", "z", "intensity", "ring", "time"],
        "formats": [np.float32, np.float32, np.float32, np.float32, np.uint16, np.float32],
        "offsets": [0, 4, 8, 12, 16, 20],
        "itemsize": 24,
    }
)


def build_points(xyz: np.ndarray, ring: np.ndarray, t: np.ndarray, intensity: float = 100.0) -> np.ndarray:
    pts = np.zeros(xyz.shape[0], dtype=POINT_DTYPE)
    pts["x"], pts["y"], pts["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    pts["intensity"] = intensity
    pts["ring"] = ring
    pts["time"] = t
    return pts


def xyz_from_cloud_bytes(data: bytes, point_step: int, offsets: tuple[int, int, int]) -> np.ndarray:
    """Read float32 x, y, z from a PointCloud2 data buffer."""
    raw = np.frombuffer(data, dtype=np.uint8)
    n = raw.size // point_step
    rows = raw[: n * point_step].reshape(n, point_step)
    cols = [rows[:, o : o + 4].copy().view(np.float32).reshape(n) for o in offsets]
    return np.stack(cols, axis=1)


def voxel_downsample(xyz: np.ndarray, leaf: float, max_points: int = 0) -> np.ndarray:
    """Keep one point (the centroid) per `leaf`-sized voxel; optionally cap the count by striding."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if xyz.shape[0] == 0 or leaf <= 0:
        return xyz
    keys = np.floor(xyz / leaf).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    sums = np.zeros((counts.shape[0], 3), dtype=np.float64)
    np.add.at(sums, inv, xyz)
    out = (sums / counts[:, None]).astype(np.float32)
    if max_points and out.shape[0] > max_points:
        out = out[:: int(np.ceil(out.shape[0] / max_points))]
    return out


def write_cloud_atomic(path, xyz: np.ndarray) -> None:
    """Write float32 x, y, z triples (little endian, no header) atomically."""
    import os

    tmp = f"{path}.tmp"
    with open(tmp, "wb") as fh:
        fh.write(np.ascontiguousarray(xyz, dtype="<f4").tobytes())
    os.replace(tmp, path)
