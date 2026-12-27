# LIO-SAM + PX4 refactor: review notes

Branch `lio-sam-px4`, uncommitted. These notes cover what changed, why, what was measured, and
what still needs testing on your machine.

## Problems found in the old motion code

1. **Motion was not linked to SLAM.** `drone_motion.py` flew only on AirSim's
   `kinematics_estimated` (ground truth with simple_flight). SLAM poses were only drawn on the map.
   The ORB bridge's "yaw" was `atan2(R10, R00)` in the camera frame, which is roll about the optical
   axis, not heading.
2. **Turning a lot.** Before *every* waypoint the drone stopped, hovered and `rotateToYaw`'d to face
   it. Missions are densely smoothed, so that meant dozens of stop-rotate cycles. The mapping loop
   also stopped and hovered at every leg end.
3. **Moving backward.** `moveToPositionAsync` overshoots. The "refine" passes then aimed at the
   target again (now behind the drone) and flew back, sometimes after another 180° rotate.
   Waypoints were also chased individually, so a passed point could be chased again.

## What replaced it

| File | Change |
|---|---|
| `app/path_follower.py` (new) | Continuous path follower: monotonic progress, carrot steering, corner- and stop-aware speed profile with vehicle-lag compensation, rate-limited yaw, brake-and-turn when the path is behind the nose, gentle settle at the goal |
| `app/nav_estimator.py` (new) | SLAM → nav pose: frame conversion (LIO-SAM FLU, ORB camera RDF), lever arm, anchoring to the vehicle frame at SLAM start, re-anchoring on relocalization jumps, stale fallback, time-aligned vehicle↔nav offsets |
| `app/flight_backend.py` (new) | `airsim` / `px4` (MAVSDK, offboard velocity + Hold) / `sim` backends |
| `app/slam_backend.py`, `app/slam_packet.py` (new) | SLAM backend selection, shared pose-packet parser (JSON v2 with orientation, legacy text still accepted) |
| `app/drone_motion.py` | Rewritten on the modules above. Same UDP commands, pose/calibration files and calibration phases. One task at a time (a new command cancels the old one), and the drone holds position when a task ends |
| `app/udp_listener.py` | Uses the shared parser and forwards every pose packet to drone_motion (UDP 5006) |
| `app/slam_process.py`, `kf_reader.py` | Start/stop and keyframe file per SLAM backend. Stop waits for the process to exit |
| `app/slam_routes.py` | Alignment axes follow the backend (`x,y` for LIO-SAM). `/slam/start` resets the nav anchor and reports SLAM start failures |
| `app/mission_routes.py` | `/mission/drone/pose` returns the nav pose (what the drone steers by) plus `vehicle`, `truth` and `nav_err_m` |
| `app/airsim_pose.py` | Reads drone_motion's pose file first (single connection to the flight controller) |
| ORB bridge (`orb_slam3_custom/files/bridge/airsim_stereo_bridge.cc`) | Sends JSON v2 with the full camera quaternion, and only while tracking is OK. Rebuilt |
| `ros2_ws/src/airsim_lio_bridge/` (new) | Lidar converter (FRD→FLU, adds `ring`/`time`, dedups, restamps to sweep start), IMU converter (AirSim or PX4 uXRCE-DDS → FLU/ENU), slam_web bridge (pose UDP, TUM keyframes, `save_map` on finalize), launch file, LIO-SAM params for AirSim |
| `ros2_ws/docker/Dockerfile`, `scripts/run_lio_sam.sh` (new) | ROS 2 Humble runtime, native or Docker, builds the workspace on first run |
| `airsim_config/settings.json` | Lidar made usable for LIO-SAM: 144k pts/s (900 per ring), ±15° vertical FOV, 360°, `SensorLocalFrame`, mounted 0.15 m above centre; explicit IMU. **Also copied to Windows.** |
| `LIO-SAM` submodule | Switched to the `ros2` branch (`08af3f3`) |

## Map visualization

| File | What |
|---|---|
| `ros2_ws/.../slam_web_bridge.py` | Also exports LIO-SAM's `map_global` (every few s) and `cloud_registered` (2 Hz) as voxel-downsampled float32 files + `map_meta.json`. `lio_sam_airsim.yaml` makes `map_global` dense enough (0.25 m leaf, keyframe every 2 m) |
| `app/slam_map.py` (new) | SLAM-frame points -> nav frame with the drone's own anchor (`nav_anchor` in the pose file); 2D height map rendering (gap fill, ground growth, own PNG encoder: no Pillow) |
| `app/map_routes.py` (new) | `/map/status`, `/map/2d.png` + `/map/2d/meta`, `/map/cloud.bin`, `/map/scan.bin`, `/map/keyframes`, `/map/live`, WebSocket `/map/ws` (10 Hz, incremental flown path). Flown path sampled server side at 5 Hz, cleared on `/slam/start` |
| `app/drone_motion.py`, `path_follower.py` | Publish the path being flown and the follower's carrot point (`plan` in the pose file) |
| `frontend/live_map.js` (new) | Live hub (WebSocket with polling fallback) + 2D layers on the main map, layer toggles, legend, follow mode, heading arrow |
| `frontend/mini3d.js` (new) | three.js 3D mini map (cloud by height, scan, flown path, plan, drone model) |
| `tools/fake_lio_sam.py` (new) | Synthetic world + LIO-SAM stand-in for testing without ROS |

Tested with `FLIGHT_BACKEND=sim` + `fake_lio_sam.py` + headless Chrome screenshots (light and dark):
anchored automatically, nav error vs truth 2-8 cm, 2D map lines up with the flown path, 3D view
renders. Not tested with real LIO-SAM output (needs the Docker runtime).

## Measured

Unit and closed-loop tests: `python3 -m unittest discover -s slam_web/tests` (18 tests) and
`ros2_ws/src/airsim_lio_bridge/test` (6 tests). All pass.

End to end with the `sim` backend, FastAPI in the loop and a fake LIO-SAM stream (10 Hz, 37° frame
rotation, 2 cm noise):

| Scenario | Result |
|---|---|
| Mapping lap (15 m square) | 100% of samples on the SLAM nav pose; nav error vs truth mean 4 cm, max 12 cm; no backward motion |
| Goto behind the drone (−20, −10) | Arrived within 3 cm; one heading change; only reverse motion is a ≤0.1 m/s settle |
| Lawnmower mission (50 waypoints) via API | Continuous ~1 m/s, stops only at the loop restart; nav error max 13 cm |
| Calibration `calib_static_run` | All phases in order (leg_forward → hover → turn_arc …) → done |

Against **real PX4 firmware** (SITL with PX4's SIH physics, `FLIGHT_BACKEND=px4`): arm, takeoff,
offboard mapping lap (smooth 317° of yaw for a lap), goto 26 m at 2 m/s (arrived 0.13 m, settled
≤0.25 m, no tail-first motion), hover → PX4 Hold, and drone_motion shutdown → PX4 keeps holding (no failsafe).

Bug found and fixed during testing: comparing the current vehicle yaw with a stale SLAM yaw made the
yaw oscillate ±6° on straight legs. Offsets are now measured at the SLAM sample time and low-passed.
There is a regression test (`test_closed_loop.py`).

## LIO-SAM migration: final state

| Change | Why |
|---|---|
| `scripts/run_lio_sam.sh build` / `rebuild` | Build image + workspace ahead of time; the AirSim ROS 2 wrapper compiles AirLib from source inside the container (GCC, Ubuntu 22.04), so the host's 24.04 `libAirLib.a` is not used |
| Launch: images off, `world_frame_id: world_ned`, `coordinate_system_enu: false` | LIO-SAM uses no camera images; ENU mode would make the wrapper transform the lidar too (double conversion with our converters) |
| Click-to-go / Geo click-to-go / Return Home unlocked once SLAM is anchored | Navigation is valid from the first anchored pose; waiting for "Finish map" was an ORB-SLAM3 + manual-calibration requirement |
| `/mission/goto` accepts `x`/`y` (nav metres) as well as `lat`/`lng` | The live SLAM map is in the nav frame; no lat/lng round trip |
| Mode command sent only on the change to "localization"; the bridge saves the map once per change | Every goto used to resend it, which would make LIO-SAM save its map on every click |
| Container networking: normal Docker network, poses to the WSL IP, published UDP 6007, AirSim via `host.docker.internal`; slam_web listens on 0.0.0.0 for lio_sam (private senders only) | Measured: with Docker Desktop, `--network host` is Docker's VM (container IP 192.168.65.3); UDP to 127.0.0.1 never reached WSL. WSL IP and a published port work both ways |
| "Map saved" instead of "Localization (frozen)" for LIO-SAM | LIO-SAM keeps mapping after the save |
| drone_motion: plan cleared on arrival, `task_phase: holding` | The UI showed a finished path and "Go to" while the drone was holding at the target |

Built and smoke-tested in the container (all nodes, topics and `/lio_sam/save_map` up; a
best-effort odometry message arrives at slam_web in WSL). Fixes found that way:

| Problem | Fix |
|---|---|
| AirSim ROS 2 wrapper did not compile on Humble (`tf2/LinearMath/Matrix3x3.h` not found: Humble nests headers per package and the targets did not declare tf2) | `ros2_ws/patches/airsim_ros2_humble.patch` (tf2 deps in `CMakeLists.txt`), applied to the AirSim submodule by `run_lio_sam.sh` |
| LIO-SAM publishes odometry best-effort; the bridge's reliable subscription would never receive a pose | Bridge subscribes best-effort |
| "Finish map" before LIO-SAM has a map crashed mapOptimization (`pcl::IOException`, empty cloud) | Bridge only saves once a map was published; LIO-SAM nodes respawn if they die |

Still open: a run against AirSim (the image is built: `drone_project/lio_sam:humble`, 4.4 GB). ORB-SLAM3 stays selectable
(`SLAM_BACKEND=orb_slam3`); its cameras remain in `settings.json`.

## Why LIO-SAM kept failing in motion, and the fix (2026-12-25)

| Cause found | Fix |
|---|---|
| Lidar timing was wrong: AirSim casts a whole sweep at one instant and lists it laser by laser, but the converter treated it as a spinning scan (made-up point times, stamp 0.1 s early). Invisible in a hover, divergence as soon as the drone moves | `snapshot_times`: no per-point time, stamp kept. LIO-SAM's raw track then matched ground truth to 1-2 cm through turns (25 keyframes, ~30 s; 29 m off before) |
| IMU holes of 3-8 s: single AirSim API connections freeze for ~5 s now and then, and UDP packets were dropped inside the container | `airsim_imu_relay.py`: three connections merged by timestamp, a late reply (> 0.25 s) replaces the connection, TCP to the container via `host.docker.internal`. Longest gap in the demo flight: 27 ms |
| **WSL's wall clock jumps ~5 s and back every ~5.5 s** (probably two time sources disagreeing; Windows and WSL were 5 s apart). `NavEstimator` took each backward step for a SLAM restart and re-anchored: 22 times in one flight, while LIO-SAM's own track was within 2 cm | All timing uses `time.monotonic()`; SLAM packets carry a `mono` stamp (the container shares the kernel clock). Wall time only for saved dates. `tests/test_clock.py` |
| One lap's raw LIO-SAM track jumped as it closed its loop | `loopClosureEnableFlag: false`, a precaution: not tested separately from the clock fix. Long flights have no loop correction |
| Chrome kept running an old copy of the UI after updates | `Cache-Control: no-cache` on `/` and `/frontend/` |
| On the ground the lidar sees mostly flat ground, so heading slowly rotates | Take off first, settle SLAM in a hover held by PX4 (`SLAM_SETTLE_S`, must agree with PX4 within `SLAM_SETTLE_DRIFT_M`), then fly on it |
| "mapping" could start before SLAM had settled | All starts go through `_start_mapping()` |
| Clicks that draw a mission area also sent fly-to commands | Ignored while a drawing tool is active |
| Transit to a higher mission clipped a roof | Climb in place first (`CLIMB_FIRST_M`) |

Demo flight (`docs/demo_final.mp4`), SLAM error vs AirSim ground truth, sampled about once a second:

| Part | On SLAM | Mean | Max |
|---|---|---|---|
| Takeoff and settling (~20 s) | 26/26 | 0.14 m | 0.35 m |
| Mapping lap | 54/54 | 0.29 m | 0.65 m |
| 58 m click-to-go | 37/37 | 0.50 m | 0.68 m |
| Mission at 15 m, 60-76 m out | 50/50 | 0.43 m | 0.88 m |
| Home (mission centre) | 45/45 | 0.49 m | 1.66 m |
| 71 m back to the takeoff point | 76/78 | ~0.5 m | 0.92 m |

The video joins two flights: Start, takeoff and lap were re-flown (29/29 on SLAM, mean 0.26 m, max 0.64 m) because the
recorder keeps only 50 frames; everything from the click-to-go on is the flight in the table.

No divergence and no LIO-SAM resets. Both flights were flown with both the clock fix and loop closure off. The earlier
"long-range heading drift" did not come back.
In this recording the four mission-corner clicks still sent short fly-to commands (cached old page); retested
afterwards on the new page: none sent. "Home" flies to the centre of the mission area, not to the takeoff point.
CPU reached 97 C / 99 % in flight in the previous take.

## First live runs: AirSim Neighborhood + PX4 SITL + LIO-SAM (2026-11-15)

Result: mapping lap, goto and a 60 s hover fully on SLAM, mean error vs AirSim ground truth 0.87 m
(max 2.0 m), no LIO-SAM resets. Flown with `FLIGHT_BACKEND=px4 PX4_URL=udpin://0.0.0.0:14550`.

| Problem found live | Fix |
|---|---|
| AirSim never loaded our settings: Windows Documents is redirected to OneDrive | Settings go to `OneDrive\Documents\AirSim\settings.json` (old file kept as `settings.pre-px4.json`) |
| PX4 started in the background floods its log with shell prompts (EOF loop, 30% CPU) | `run_px4_sitl.sh` gives PX4 a silent stdin when there is no terminal |
| Lidar at 144k pts/s: AirSim needs ~25 us per point, ~0.7 s per sweep | 60k pts/s (~100 ms per sweep, ~8 Hz), `Horizon_SCAN` 375 |
| IMU only ~20 Hz through the AirSim ROS wrapper from the Docker VM | `scripts/airsim_imu_relay.py` polls it from WSL (~150 Hz) into the container over UDP (`imu_source:=udp`) |
| LIO-SAM crashed on repeated IMU stamps (`dt <= 0`) | IMU converter drops non-increasing stamps |
| 25k TF errors/min: LIO-SAM ros2 publishes odom->base_link without parent when `lidarFrame == baselinkFrame` | Separate `lidar_link` frame (identity static TF) |
| LIO-SAM stalled silently in Docker (no output from imageProjection) | `--shm-size=1g` and `ROS_LOCALHOST_ONLY=1` for the container |
| ~1 m startup drift while LIO-SAM's IMU bias settles | Auto-mapping waits for SLAM + `SLAM_SETTLE_S` (20 s), then re-anchors before takeoff |
| Hovering at 10-12 m: "Not enough features", then divergence (±15 deg lidar sees a thin far band) | Lidar looks down: vertical FOV -45..+15 deg; `edgeFeatureMinValidNum` 5 |
| A diverged SLAM pose kept steering the drone (re-anchor-on-jump followed it) | Divergence guard: SLAM ignored once it is > `SLAM_MAX_DISAGREE_M` (8 m) from the flight controller's estimate, until the next session. Set 0 for GPS-less flight |
| Stale map from the previous session shown in the UI | `run_lio_sam.sh` clears the web map files at launch |
| WSL mirrored networking is now active | Verified: container <-> WSL UDP both ways and container -> AirSim (`host.docker.internal`) |

Operational: don't resize/refocus the AirSim window during a PX4 lockstep flight (sim stalls look like
sensor failures to PX4; it triggered flight termination once). Docker Desktop failed after an unclean
shutdown on a stale `AppData\Local\Docker\run\userAnalyticsOtlpHttp.sock`; renaming the `run`
folder fixed it (do not use "Reset to factory defaults": it deletes the LIO-SAM image).

## Demo flight with live drone footage (2026-12-25, evening)

`docs/demo_live.mp4`: Start, draw a mission, fly it, save its map, then three click-to-go flights inside that map.

| Part | SLAM in control | SLAM vs truth, mean / max |
|---|---|---|
| Mission, 188 m path | 97 % | 1.73 / 4.06 m |
| Three click-to-go flights | 96 % | 1.32 / 3.06 m |

- Less accurate than the earlier flights (0.3-0.5 m). The error is mostly sideways and grows with distance, like a heading
  error of about 2 degrees. The cause is not confirmed.
- Filming both the page at 30 fps and the drone at 6 fps during the flight overloaded the CPU and SLAM diverged (8 m; the guard
  switched to PX4 as designed). With 8 fps and 2.5 fps in the long legs it held.
- New AirSim camera `chase` in `airsim_config/settings.json`: 4.2 m behind the drone. No gimbal, because a stabilised yaw keeps
  it facing north.
- `index.html`: the leftover red, un-anchored track is cleared once the live map is active. It can still show from a previous
  session until Start is pressed. After a saved session, Start stays disabled until the page is reloaded.

## Not tested yet

- **Real hardware.** Everything so far was flown in AirSim.
- **Loop closure.** It is off (`loopClosureEnableFlag: false`) and was not tested separately from the clock fix.

The demo videos named above are not in the repository.

## Tuning knobs if something feels off

- Turns too slow or too fast: `YAW_RATE_MAX_DPS` (30), `MAPPING_TURN_RADIUS_M` (3).
- Overshoot on another vehicle: `FollowerParams.response_lag_s` (0.5 s) in `path_follower.py`, or `ACCEL_MAX_MPS2`.
- With LIO-SAM's 360° lidar the drone doesn't need to face its travel direction: `FACE_TRAVEL=0` removes all turning.
- See what the controller does: `DRONE_MOTION_DEBUG=1`.
