#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}/fika_ws"
HMI_DIR="${SCRIPT_DIR}/fika-robot-hmi-main"

MODE="sim"
PROFILE="balanced"
STEP_MODE="false"
HEADLESS="false"
PRESENTATION="false"
DO_BUILD=0
REAL_SCALE="false"
REAL_VISION="false"
SKIP_PREFLIGHT=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Unified FIKA Main Autonomous System Launcher (ROS 2 + MoveIt + HMI + Digital Twin)

Options:
  --sim                         Simulation mode (default, safe mock hardware)
  --real                        Physical UR10 + UR10e hardware mode
  --trajectory-profile <name>   baseline | conservative | balanced | fastest | coordinated (default: balanced)
  --step-mode                   Start in step-by-step commissioning mode
  --presentation                Print and open/highlight Digital Twin (/twin) URL
  --headless                    Disable RViz2 GUI
  --real-scale                  Use physical ESP32 scale in --sim mode
  --real-vision                 Use physical C922 camera in --sim mode
  --build                       Rebuild ROS 2 workspace and Nuxt HMI before launch
  --skip-preflight              Skip check_real_robot_setup.py in --real mode
  -h, --help                    Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim) MODE="sim"; shift ;;
    --real) MODE="real"; REAL_SCALE="true"; REAL_VISION="true"; shift ;;
    --trajectory-profile) PROFILE="$2"; shift 2 ;;
    --step-mode) STEP_MODE="true"; shift ;;
    --presentation) PRESENTATION="true"; shift ;;
    --headless) HEADLESS="true"; shift ;;
    --real-scale) REAL_SCALE="true"; shift ;;
    --real-vision) REAL_VISION="true"; shift ;;
    --build) DO_BUILD=1; shift ;;
    --skip-preflight) SKIP_PREFLIGHT=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

# Locate ROS 2 distro
ROS_DISTRO_DIR="$(ls -d /opt/ros/*/setup.bash 2>/dev/null | head -n 1 || true)"
if [[ -z "${ROS_DISTRO_DIR}" ]]; then
  echo "ERROR: No ROS 2 installation found under /opt/ros/" >&2
  exit 1
fi

# Locate Node binary
if ! command -v node >/dev/null 2>&1; then
  NODE_CANDIDATE="/home/mullai/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin"
  if [[ -d "${NODE_CANDIDATE}" ]]; then
    export PATH="${NODE_CANDIDATE}:${PATH}"
  fi
fi

if [[ "${DO_BUILD}" -eq 1 ]]; then
  echo "[launch_fika_main] Building ROS 2 workspace and Nuxt HMI..."
  set +u
  source "${ROS_DISTRO_DIR}"
  set -u
  (cd "${WS_DIR}" && colcon build --packages-select workcell_urdf)
  (cd "${HMI_DIR}" && npm run build)
fi

if [[ "${MODE}" == "real" && "${SKIP_PREFLIGHT}" -eq 0 ]]; then
  echo "[launch_fika_main] Running physical robot preflight checks..."
  python3 "${SCRIPT_DIR}/check_real_robot_setup.py"
fi

if [[ ! -f "${HMI_DIR}/.output/server/index.mjs" ]]; then
  echo "[launch_fika_main] Building Nuxt HMI production bundle..."
  (cd "${HMI_DIR}" && npm run build)
fi

PIDS=()
cleanup() {
  echo ""
  echo "[launch_fika_main] Shutting down FIKA Main Autonomous System..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill -INT "${pid}" 2>/dev/null || true
    fi
  done
  pkill -TERM -f "fika_autonomous_core/rviz_hmi_server.py" 2>/dev/null || true
  pkill -TERM -f "workcell_control.launch.py" 2>/dev/null || true
  sleep 1.5
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  done
  pkill -KILL -f "fika_autonomous_core/rviz_hmi_server.py" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

set +u
source "${ROS_DISTRO_DIR}"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

USE_MOCK="true"
[[ "${MODE}" == "real" ]] && USE_MOCK="false"
GUI_FLAG="true"
[[ "${HEADLESS}" == "true" ]] && GUI_FLAG="false"

echo "[launch_fika_main] Launching ROS 2 workcell_control.launch.py (mode=${MODE}, profile=${PROFILE})..."
ros2 launch workcell_urdf workcell_control.launch.py \
  use_mock_hardware:="${USE_MOCK}" \
  gui:="${GUI_FLAG}" \
  use_real_scale:="${REAL_SCALE}" \
  use_real_vision:="${REAL_VISION}" \
  trajectory_profile:="${PROFILE}" \
  step_mode:="${STEP_MODE}" &
PIDS+=($!)

echo "[launch_fika_main] Starting Nuxt HMI server on http://0.0.0.0:3000 ..."
NUXT_PUBLIC_BACKEND_MODE=live \
NUXT_PUBLIC_WS_URL=ws://localhost:8765 \
PORT=3000 \
HOST=0.0.0.0 \
node "${HMI_DIR}/.output/server/index.mjs" &
PIDS+=($!)

LAPTOP_IP="$(ip route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src"){print $(i+1); exit}}' || true)"
if [[ -z "${LAPTOP_IP}" ]]; then
  LAPTOP_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
fi
[[ -z "${LAPTOP_IP}" ]] && LAPTOP_IP="127.0.0.1"

echo "FIKA ROBOTIC CAFÉ"
echo "----------------------------------------"
echo "System: MAIN AUTONOMOUS"
echo "Mode: ${MODE^^}"
echo "Trajectory profile: ${PROFILE^^}"
echo "Step mode: ${STEP_MODE}"
echo ""
echo "Customer HMI (iPad / Phone / Laptop):"
echo "http://${LAPTOP_IP}:3000"
echo ""
echo "Admin Dashboard:"
echo "http://${LAPTOP_IP}:3000/dev"
echo ""
echo "Live Digital Twin:"
echo "http://${LAPTOP_IP}:3000/twin"
echo ""
echo "WebSocket:"
echo "ws://${LAPTOP_IP}:8765"
echo ""
echo "Vision / Telemetry:"
echo "http://${LAPTOP_IP}:8766/camera.mjpg"
echo ""
echo "Global ordering session: READY"
echo "Maximum active orders: 1"
echo "Available coffee sizes: 90 ml, 120 ml (180 ml admin-gated)"
echo "----------------------------------------"
if [[ "${PRESENTATION}" == "true" ]]; then
  echo "[Presentation Mode] Open http://${LAPTOP_IP}:3000/twin in fullscreen (F11)."
fi
python3 -c "
import sys
try:
    import qrcode
    qr = qrcode.QRCode(border=1)
    qr.add_data('http://${LAPTOP_IP}:3000')
    qr.print_ascii(invert=True)
except Exception:
    pass
" 2>/dev/null || true
echo "Press Ctrl+C to shut down cleanly."

wait
