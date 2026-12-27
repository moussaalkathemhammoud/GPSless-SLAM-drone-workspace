# GPS-less SLAM drone workspace

Everything needed to run the GPS-less SLAM drone stack: AirSim on Windows, the rest in WSL, and the
same code ready for a real PX4 drone.

| Path | What it is |
|---|---|
| `slam_web/` | FastAPI backend, web frontend, mission planner and the motion controller (`slam_web/slam_web/app/drone_motion.py`) |
| `slam_web/tests/` | Unit and closed-loop tests for the motion/navigation code (`python3 -m unittest discover -s slam_web/tests`) |
| `ros2_ws/src/airsim_lio_bridge/` | ROS 2 package: AirSim lidar/IMU → LIO-SAM, LIO-SAM pose → slam_web |
| `ros2_ws/docker/` | ROS 2 Humble image for LIO-SAM (Ubuntu 24.04 has no ROS 1, LIO-SAM's ros2 branch targets Humble) |
| `scripts/` | `run_px4_sitl.sh`, `run_lio_sam.sh`, `wslconfig.example` |
| `slam_web/orb_slam3_custom/` | Local ORB-SLAM3 changes (patch + the live AirSim stereo bridge) |
| `airsim_config/settings.json` | AirSim settings (copy to `%USERPROFILE%\Documents\AirSim\settings.json` on Windows) |
| `LIO-SAM/` | Submodule: TixiaoShan/LIO-SAM, `ros2` branch (default SLAM backend) |
| `ORB_SLAM3/` | Submodule: UZ-SLAMLab/ORB_SLAM3 (previous SLAM backend, still selectable) |
| `PX4-Autopilot/` | Submodule: PX4 firmware for SITL |
| `AirSim/` | Submodule: microsoft/AirSim (Python client, ROS 2 wrapper, PX4 scripts) |

## How it fits together

```
 AirSim (Windows) ──lidar/IMU──▶ airsim_lio_bridge ──▶ LIO-SAM ──▶ slam_web_bridge ─┐
        ▲                         (ROS 2, run_lio_sam.sh)                          │ UDP 5005 pose (JSON v2)
        │                                                                          ▼
   PX4 SITL / real PX4 ◀── MAVLink (MAVSDK) or AirSim RPC ── drone_motion ◀── slam_web (FastAPI, UI)
                                                          (UDP 6006 cmds, UDP 5006 forwarded poses)
```

- **SLAM drives navigation.** slam_web forwards every SLAM pose to drone_motion. `nav_estimator.py`
  anchors the SLAM frame to the vehicle's local NED frame when SLAM starts; after that the drone
  steers by the SLAM pose. If SLAM goes stale it falls back to the flight controller's estimate
  (`NAV_POSE_SOURCE=slam`), or holds position (`slam_strict`).
- **Continuous motion.** `path_follower.py` flies goto targets, missions and mapping laps as one
  smooth path: monotonic progress (never chases a passed point), speed planned for corners and
  the stop, rate-limited yaw, brake-and-turn instead of flying tail-first.
- **Pluggable flight controller** (`flight_backend.py`, `FLIGHT_BACKEND`): `airsim` (AirSim API,
  also with a PX4 vehicle inside AirSim), `px4` (MAVSDK straight to PX4: SITL, HITL or a real
  drone), `sim` (built-in kinematic model, no simulator).
- **Pluggable SLAM** (`slam_backend.py`, `SLAM_BACKEND`): `lio_sam` (default) or `orb_slam3`.
- **Live map, no calibration needed.** The ROS bridge exports LIO-SAM's map cloud and latest scan;
  `slam_map.py` places them in the nav frame with the same anchor the drone flies by, so map,
  flown path and drone always line up. The main map shows a 2D height map (ground grey, obstacles
  coloured by height), the flown path (green on SLAM, amber on the fallback), the planned path and
  carrot, the live scan and ground-truth/flight-controller ghosts. The mini map is a 3D view of the
  point cloud (orbit, follow, top view, enlarge). Data comes from `/map/*` and one WebSocket
  (`/map/ws`, 10 Hz). The old calibration tools still work but are no longer needed for display.

## Setup

```bash
git clone --recurse-submodules <this repo> ~/drone_project
for d in slam_web AirSim PX4-Autopilot LIO-SAM ORB_SLAM3; do ln -s ~/drone_project/$d ~/$d; done
~/drone_project/slam_web/venv/bin/pip install -r ~/drone_project/slam_web/slam_web/requirements_base.txt
```

The code expects the folders at `~/<name>` (for example `~/ORB_SLAM3`), hence the symlinks.
Copy `airsim_config/settings.json` to `%USERPROFILE%\Documents\AirSim\settings.json` on Windows.

**LIO-SAM runtime:** enable Docker Desktop → Settings → Resources → WSL integration for this
distro, then build once (image + colcon workspace incl. AirLib; slow, and the image download is
about 1.5 GB):

```bash
scripts/run_lio_sam.sh build      # `rebuild` forces a clean workspace build
```

After that, *Start* in the UI launches LIO-SAM in a few seconds.

Networking of the container: Docker Desktop's `--network host` is Docker's own VM, not this WSL
distro, so `run_lio_sam.sh` uses a normal Docker network. Poses go to this distro's IP (slam_web
listens on all interfaces when `SLAM_BACKEND=lio_sam` and drops packets from non-private
addresses), slam_web's mode commands reach the bridge through the published UDP port 6007, and
AirSim on Windows is reached as `host.docker.internal`.
A native ROS 2 install works too (`ROS_DISTRO`, e.g. `jazzy` on 24.04; LIO-SAM may then need GTSAM 4.2).

**ORB-SLAM3** (only with `SLAM_BACKEND=orb_slam3`):

```bash
git -C ORB_SLAM3 apply ../slam_web/orb_slam3_custom/patches/orb_slam3_local_changes.patch
rsync -a slam_web/orb_slam3_custom/files/ ORB_SLAM3/
```

## Running

### AirSim + PX4 SITL (default)

1. Enable WSL mirrored networking (`scripts/wslconfig.example`) and run `wsl --shutdown` once.
2. Start AirSim (Unreal) on Windows.
3. In WSL: `scripts/run_px4_sitl.sh`, wait for `Simulator connected on TCP port 4560`.
4. Start slam_web (`cd slam_web/slam_web && ../venv/bin/uvicorn app.main:app`), then *Start* in the UI.
   `/slam/start` launches LIO-SAM (`scripts/run_lio_sam.sh`) and drone_motion.

**Session with LIO-SAM:** once SLAM is anchored (the map legend says "SLAM anchored", usually within
a second of the first pose), click-to-go on either map, missions and Return Home are available:
no calibration run is needed. *Finish map* saves the map (`~/.slam_web/lio_sam/map/`) and the
state shows "Map saved"; LIO-SAM keeps tracking and extending the map afterwards (it has no
frozen-map localization mode). The old calibration tools are still there for ORB-SLAM3.

With the default `FLIGHT_BACKEND=airsim`, drone_motion flies through AirSim's API, and AirSim forwards
the commands to PX4. To talk MAVLink to PX4 directly, as on the real drone, set `FLIGHT_BACKEND=px4`
and change `ControlPortLocal` in settings.json to `14541`, so AirSim's own API link frees port 14540.

### Without a simulator

`tools/fake_lio_sam.py` stands in for LIO-SAM + its ROS bridge (synthetic buildings and trees,
pose stream, map and scan files), so the whole UI and SLAM navigation run without ROS:

```bash
cd slam_web/slam_web
FLIGHT_BACKEND=sim ../venv/bin/python -m app.drone_motion &
../venv/bin/python ../tools/fake_lio_sam.py &
../venv/bin/uvicorn app.main:app      # then send the drone on a mapping lap from the UI
```


`FLIGHT_BACKEND=sim` uses a kinematic model, which is handy for UI and mission work. PX4's own
physics also work without AirSim:

```bash
cd PX4-Autopilot/build/px4_sitl_default && PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx ./bin/px4 -d
FLIGHT_BACKEND=px4 NAV_POSE_SOURCE=vehicle  # for drone_motion / slam_web
```

### Real drone

Run slam_web, drone_motion and LIO-SAM on the companion computer. Use `FLIGHT_BACKEND=px4` with
`PX4_URL=serial:///dev/ttyACM0:921600` (or the UDP port of mavlink-router). Run your lidar driver
and set `use_airsim:=false imu_source:=px4 lidar_topic:=<driver topic>` in the LIO-SAM launch.
To let PX4's EKF2 fuse SLAM (GPS-less flight), set `PX4_FORWARD_VISION=1`, `NAV_POSE_SOURCE=vehicle`
and, on PX4, `EKF2_EV_CTRL` (horizontal position + yaw).

## Configuration

| Variable | Default | What |
|---|---|---|
| `SLAM_BACKEND` | `lio_sam` | `lio_sam` or `orb_slam3` |
| `FLIGHT_BACKEND` | `airsim` | `airsim`, `px4` or `sim` |
| `PX4_URL` | `udpin://0.0.0.0:14540` | MAVSDK link to PX4 |
| `NAV_POSE_SOURCE` | `slam` | `slam` (fallback to vehicle), `slam_strict` (hold when SLAM is lost), `vehicle` |
| `SLAM_STALE_S` | `0.6` | SLAM age after which the fallback kicks in |
| `PX4_FORWARD_VISION` | `0` | PX4 only: send the SLAM nav pose to EKF2 as vision |
| `FACE_TRAVEL` | `1` | Yaw along the path (forward camera). `0` keeps the heading, fine for a 360° lidar |
| `MAPPING_LEG_M` / `MAPPING_TURN_RADIUS_M` / `MAPPING_SPEED_MPS` | `23` / `3` / `1.0` | Mapping lap (rounded square) |
| `MISSION_VELOCITY_MPS` / `MISSION_WP_HOVER_S` | `1.0` / `0` | Missions fly continuously unless a hover is set |
| `YAW_RATE_MAX_DPS` / `ACCEL_MAX_MPS2` / `CONTROL_HZ` | `30` / `0.8` / `10` | Motion limits |
| `GOTO_TOL_M` | `0.35` | Arrival tolerance |
| `DRONE_MOTION_DEBUG` | `0` | Print pose and commands once a second |
| `AIRSIM_IP` | `127.0.0.1` | AirSim RPC (drone_motion, airsim_pose, stereo bridge, ROS wrapper) |
| `DRONE_CMD_IP` / `DRONE_CMD_PORT` | `127.0.0.1` / `6006` | slam_web → drone_motion commands |
| `SLAM_CMD_IP` / `SLAM_CMD_PORT` | `127.0.0.1` / `6007` | slam_web → SLAM mode commands |
| `SLAM_UDP_IP` / `SLAM_UDP_PORT` | `127.0.0.1` / `5005` | SLAM pose stream → slam_web |
| `SLAM_POSE_FWD_PORT` | `5006` | slam_web → drone_motion pose forwarding |
| `SLAM_LIDAR_OFF_X/Y/Z_M` | `0` / `0` / `-0.15` | Lidar position in the body (FRD); `SLAM_CAMERA_OFF_*` for ORB-SLAM3 |
| `LIO_SAM_OUTPUT_DIR` | `~/.slam_web/lio_sam` | Log, keyframe trajectory, saved map and the web map files (`map_cloud.bin`, `scan_cloud.bin`, `map_meta.json`) |
| `MAP_GROUND_UP_M` | auto | Ground height for the 2D height map (default: 2nd percentile of the map) |
| `PX4_SIM_HOST_ADDR` | auto | Where PX4 finds AirSim (only needed in NAT mode) |

The recorded datasets (`AirsimSeq/`, `Tdataset/`) are not part of the repository.
