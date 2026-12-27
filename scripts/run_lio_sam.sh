#!/usr/bin/env bash
# Run LIO-SAM on AirSim data and stream its pose to slam_web (started by slam_web when SLAM_BACKEND=lio_sam).
#
# Uses a native ROS 2 install if `ros2` is available (ROS_DISTRO, default humble), otherwise the
# Docker image from ros2_ws/docker (needs Docker Desktop's WSL integration enabled).
# The colcon workspace (AirSim ROS 2 wrapper, LIO-SAM ros2 branch, airsim_lio_bridge) is built on first run.
#
# Extra arguments are passed to the launch file, e.g.:  scripts/run_lio_sam.sh rviz:=true
# `scripts/run_lio_sam.sh build` only builds (image + workspace), so the first Start in the UI is fast.
# `scripts/run_lio_sam.sh rebuild` forces a clean workspace rebuild.
set -euo pipefail

ACTION=launch
case "${1:-}" in
    build) ACTION=build; shift ;;
    rebuild) ACTION=build; shift; rm -rf "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/ros2_ws/"{build,install,log} ;;
esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
IMAGE="${LIO_SAM_IMAGE:-drone_project/lio_sam:humble}"
DISTRO="${ROS_DISTRO:-humble}"
OUT_DIR="${LIO_SAM_OUTPUT_DIR:-$HOME/.slam_web/lio_sam}"
mkdir -p "$OUT_DIR"
# A new session builds a new map: drop the previous session's web map files so the UI
# doesn't show a stale (or diverged) map until LIO-SAM publishes the new one.
if [ "$ACTION" = launch ]; then
    rm -f "$OUT_DIR"/{map_cloud.bin,scan_cloud.bin,map_meta.json,live_keyframes.tum}
fi

# Local fixes to third-party sources (ROS 2 Humble include layout), applied once.
for patch in "$WS"/patches/airsim_*.patch; do
    [ -f "$patch" ] || continue
    if git -C "$ROOT/AirSim" apply --check "$patch" 2>/dev/null; then
        echo "[run_lio_sam] applying $(basename "$patch") to AirSim"
        git -C "$ROOT/AirSim" apply "$patch"
    fi
done

# Builds only what is missing; delete ros2_ws/install to force a rebuild.
read -r -d '' BUILD_AND_LAUNCH <<EOF || true
set -e
source /opt/ros/$DISTRO/setup.bash
cd "$WS"
if [ ! -f install/setup.bash ] || [ "$ACTION" = build ]; then
    echo "[run_lio_sam] building ROS 2 workspace (first run, takes a while)..."
    colcon build --symlink-install \
        --base-paths "$ROOT/AirSim/ros2/src" "$ROOT/LIO-SAM" "$WS/src" \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source install/setup.bash
if [ "$ACTION" = build ]; then echo "[run_lio_sam] workspace ready"; exit 0; fi
exec ros2 launch airsim_lio_bridge airsim_lio_sam.launch.py $*
EOF

if command -v ros2 >/dev/null 2>&1 || [ -f "/opt/ros/$DISTRO/setup.bash" ]; then
    exec bash -c "$BUILD_AND_LAUNCH"
fi

if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        echo "[run_lio_sam] building Docker image $IMAGE ..."
        docker build -t "$IMAGE" "$WS/docker"
    fi
    # Docker Desktop's "host" network is its own VM, not this WSL distro, so use a normal network:
    #  - poses go to this distro's IP (slam_web listens on all interfaces for lio_sam)
    #  - slam_web's mode commands reach the bridge through the published UDP command port
    #  - AirSim on Windows is host.docker.internal (127.0.0.1 would be the container itself)
    WSL_IP="$(hostname -I | awk '{print $1}')"
    C_AIRSIM_IP="${AIRSIM_IP:-127.0.0.1}"
    case "$C_AIRSIM_IP" in 127.*|localhost) C_AIRSIM_IP=host.docker.internal ;; esac
    C_UDP_IP="${SLAM_UDP_IP:-127.0.0.1}"
    case "$C_UDP_IP" in 127.*|localhost) C_UDP_IP="$WSL_IP" ;; esac
    CMD_PORT="${SLAM_CMD_PORT:-6007}"
    X11_ARGS=()
    if [ -d /tmp/.X11-unix ] && [ -n "${DISPLAY:-}" ]; then  # rviz:=true through WSLg
        X11_ARGS=(-v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY="$DISPLAY")
    fi
    # The wrapper's IMU only reaches ~20 Hz from the Docker VM; LIO-SAM needs >= 100 Hz. Poll it from
    # WSL instead (a few ms per call); the container connects to the relay over TCP (imu_source:=tcp;
    # UDP lost packets inside the container and LIO-SAM diverged on the holes).
    IMU_PORT="${LIO_IMU_PORT:-6008}"
    RELAY_PID=""
    if [ "$ACTION" = launch ] && [ "${LIO_IMU_SOURCE:-tcp}" = tcp ]; then
        W_AIRSIM_IP="${AIRSIM_IP:-127.0.0.1}"
        if [ "$(wslinfo --networking-mode 2>/dev/null)" = nat ]; then
            case "$W_AIRSIM_IP" in 127.*|localhost) W_AIRSIM_IP="$(ip route | awk '/default/ {print $3; exit}')" ;; esac
        fi
        "$ROOT/slam_web/venv/bin/python" "$ROOT/scripts/airsim_imu_relay.py" \
            --airsim "$W_AIRSIM_IP" --vehicle "${AIRSIM_VEHICLE:-PX4}" --listen "127.0.0.1:$IMU_PORT" &
        RELAY_PID=$!
        trap '[ -n "$RELAY_PID" ] && kill "$RELAY_PID" 2>/dev/null' EXIT
    fi
    # --shm-size / ROS_LOCALHOST_ONLY: ROS 2 moves the large point clouds through shared memory;
    # Docker's 64 MB default can run out, and the UDP fallback then loses cloud fragments under
    # load (LIO-SAM stalls without a single error).
    # --cpus: keep the laptop cool (measured use is well under 2 cores).
    docker run --rm --init --name slam_web_lio_sam --shm-size=1g -e ROS_LOCALHOST_ONLY=1 --cpus="${LIO_CPUS:-4}" \
        -p "$CMD_PORT:$CMD_PORT/udp" \
        -e LIO_IMU_SOURCE="${LIO_IMU_SOURCE:-tcp}" -e LIO_IMU_HOST=host.docker.internal -e LIO_IMU_PORT="$IMU_PORT" -e AIRSIM_VEHICLE="${AIRSIM_VEHICLE:-PX4}" \
        --user "$(id -u):$(id -g)" \
        -e HOME="$HOME" \
        -e AIRSIM_IP="$C_AIRSIM_IP" \
        -e SLAM_UDP_IP="$C_UDP_IP" -e SLAM_UDP_PORT="${SLAM_UDP_PORT:-5005}" \
        -e SLAM_CMD_PORT="$CMD_PORT" -e SLAM_CMD_BIND_IP=0.0.0.0 -e LIO_SAM_OUTPUT_DIR="$OUT_DIR" \
        "${X11_ARGS[@]}" \
        -v "$ROOT:$ROOT" -v "$OUT_DIR:$OUT_DIR" \
        "$IMAGE" bash -c "$BUILD_AND_LAUNCH"
    exit $?
fi

echo "[run_lio_sam] No ROS 2 ($DISTRO) and no usable Docker found." >&2
echo "  Option A: enable Docker Desktop > Settings > Resources > WSL integration for this distro." >&2
echo "  Option B: install ROS 2 natively (Ubuntu 24.04: Jazzy; set ROS_DISTRO=jazzy)." >&2
echo "  Or use ORB-SLAM3 instead: SLAM_BACKEND=orb_slam3" >&2
exit 1
