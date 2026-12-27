#!/usr/bin/env bash
# Start PX4 SITL for AirSim (airframe 10016_none_iris). AirSim must be running on Windows first:
# PX4 connects to AirSim's TCP port 4560 and waits for "Simulator connected".
#
# With WSL mirrored networking (see scripts/wslconfig.example) Windows is reachable on localhost.
# In the default NAT mode the Windows host is the WSL default gateway, so it is used automatically.
# Override with: PX4_SIM_HOST_ADDR=<ip> scripts/run_px4_sitl.sh
set -euo pipefail

PX4_DIR="${PX4_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../PX4-Autopilot" && pwd)}"

if [ -z "${PX4_SIM_HOST_ADDR:-}" ]; then
    if [ "$(wslinfo --networking-mode 2>/dev/null)" = "nat" ]; then
        PX4_SIM_HOST_ADDR="$(ip route show default | awk '{print $3; exit}')"
        export PX4_SIM_HOST_ADDR
    fi
fi
echo "PX4 SIM HOST: ${PX4_SIM_HOST_ADDR:-localhost}"

cd "$PX4_DIR"
# Without a terminal (started in the background, by a service, ...) PX4's interactive shell reads EOF
# in a tight loop: it burns a CPU core and floods the log with prompts. Give it an input that never ends.
if [ ! -t 0 ]; then
    exec 0< <(sleep infinity)
fi
exec make px4_sitl none_iris
