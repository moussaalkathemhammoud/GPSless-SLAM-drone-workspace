from __future__ import annotations

"""
slam_backend.py

Single place describing the selected SLAM backend (SLAM_BACKEND env var):
  - lio_sam    (default) LIO-SAM on ROS 2, started via scripts/run_lio_sam.sh
  - orb_slam3  ORB-SLAM3 stereo bridge (the previous pipeline)

Both backends publish the same things to slam_web:
  - pose stream on UDP SLAM_UDP_PORT (see udp_listener.py for the packet format)
  - a keyframe trajectory in TUM format (keyframe_file)

This module has no imports from the rest of the app so it can be used by drone_motion too.
"""

import os
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]  # drone_project/


@dataclass(frozen=True)
class SlamBackend:
    name: str
    cmd: list[str]
    cwd: Path
    log_path: Path
    keyframe_file: Path
    # SLAM pose frame convention: "cam_rdf" (camera: x right, y down, z forward) or "flu" (x fwd, y left, z up)
    frame: str
    # Ground-plane axes of the SLAM frame, used by the SLAM<->AirSim calibration tools.
    align_axes: str
    # Sensor position in the vehicle body frame (FRD, meters): used to turn the sensor pose into a body pose.
    sensor_offset_frd: tuple[float, float, float]


def _f(name: str, default: float) -> float:
    try:
        return float(os.getenv(name, str(default)))
    except Exception:
        return default


def get_backend() -> SlamBackend:
    name = os.getenv("SLAM_BACKEND", "lio_sam").strip().lower()
    if name in ("orb", "orb_slam3", "orbslam3"):
        root = Path(os.path.expanduser(os.getenv("ORB_SLAM3_ROOT", "~/ORB_SLAM3")))
        return SlamBackend(
            name="orb_slam3",
            cmd=[
                "./Examples_old/Stereo-Inertial/airsim_stereo_bridge",
                "Vocabulary/ORBvoc.txt",
                "Examples_old/Stereo-Inertial/Stereo-Airsim.yaml",
            ],
            cwd=root,
            log_path=root / "slam.log",
            keyframe_file=root / "live_keyframes.tum",
            frame="cam_rdf",
            align_axes="x,z",
            sensor_offset_frd=(
                _f("SLAM_CAMERA_OFF_X_M", 0.25),
                _f("SLAM_CAMERA_OFF_Y_M", 0.0),
                _f("SLAM_CAMERA_OFF_Z_M", -0.30),
            ),
        )

    out_dir = Path(os.path.expanduser(os.getenv("LIO_SAM_OUTPUT_DIR", "~/.slam_web/lio_sam")))
    return SlamBackend(
        name="lio_sam",
        cmd=[str(REPO_ROOT / "scripts" / "run_lio_sam.sh")],
        cwd=REPO_ROOT,
        log_path=out_dir / "lio_sam.log",
        keyframe_file=out_dir / "live_keyframes.tum",
        frame="flu",
        align_axes="x,y",
        sensor_offset_frd=(
            _f("SLAM_LIDAR_OFF_X_M", 0.0),
            _f("SLAM_LIDAR_OFF_Y_M", 0.0),
            _f("SLAM_LIDAR_OFF_Z_M", -0.15),
        ),
    )
