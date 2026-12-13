#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKUP_DIR="${SCRIPT_DIR}/polyscope_backup_bridge"
VENV_PY="${SCRIPT_DIR}/Collaborative-robotic-coffee-serving-system/.venv_linux/bin/python3"
if [[ -x "${VENV_PY}" ]]; then
  PY_BIN="${VENV_PY}"
else
  PY_BIN="python3"
fi

MODE="full"
DRY_RUN=0
SIM_ROBOT=0
DUMMY_SCALE=0
ROBOT_IP="192.168.50.101"
ANGLE_OFFSET_DEG=""
TAKEOVER=0
BACKEND_HOST="127.0.0.1"
BACKEND_PORT="9877"
HMI_PORT="8090"

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Standalone FIKA PolyScope Backup Launcher (Zero ROS 2 / MoveIt / Node)

Options:
  --dry-run             Run without connecting to physical UR10e RTDE
  --sim                 Connect RTDE to URSim (127.0.0.1)
  --dummy-scale         Use simulated scale instead of ESP32 USB serial
  --robot-ip <ip>           UR10e IP (default: 192.168.50.101)
  --angle-offset-deg <deg>  Pour angle offset in degrees (e.g. -1.8)
  --takeover                Stop any lingering Main Autonomous process before starting Backup
  --backend-only            Start only Scale/RTDE backend (no backup HMI)
  --hmi-only            Start only Backup Customer HMI (points to --backend-host)
  --backend-host <ip>   Remote backend host for --hmi-only (default: 127.0.0.1)
  --hmi-port <port>     Backup Customer HMI HTTP port (default: 8090)
  -h, --help            Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --sim) SIM_ROBOT=1; shift ;;
    --dummy-scale) DUMMY_SCALE=1; shift ;;
    --robot-ip) ROBOT_IP="$2"; shift 2 ;;
    --angle-offset-deg) ANGLE_OFFSET_DEG="$2"; shift 2 ;;
    --takeover) TAKEOVER=1; shift ;;
    --backend-only) MODE="backend-only"; shift ;;
    --hmi-only) MODE="hmi-only"; shift ;;
    --backend-host) BACKEND_HOST="$2"; shift 2 ;;
    --hmi-port) HMI_PORT="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

PIDS=()
cleanup() {
  echo ""
  echo "[launch_fika_backup] Stopping background processes..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill "${pid}" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ "${MODE}" != "hmi-only" ]]; then
  if [[ "${TAKEOVER}" -eq 1 ]]; then
    echo "[launch_fika_backup] --takeover: stopping any lingering Main Autonomous processes..."
    pkill -TERM -f "fika_autonomous_core/rviz_hmi_server.py" 2>/dev/null || true
    pkill -TERM -f "workcell_control.launch.py" 2>/dev/null || true
    sleep 1
    pkill -KILL -f "fika_autonomous_core/rviz_hmi_server.py" 2>/dev/null || true
    rm -f /tmp/fika_controller_ownership.lock
  fi

  BACKEND_ARGS=()
  [[ "${DRY_RUN}" -eq 1 ]] && BACKEND_ARGS+=(--dry-run)
  [[ "${SIM_ROBOT}" -eq 1 ]] && BACKEND_ARGS+=(--sim)
  [[ "${DUMMY_SCALE}" -eq 1 ]] && BACKEND_ARGS+=(--dummy-scale)
  [[ -n "${ROBOT_IP}" ]] && BACKEND_ARGS+=(--robot-ip "${ROBOT_IP}")
  [[ -n "${ANGLE_OFFSET_DEG}" ]] && BACKEND_ARGS+=(--angle-offset-deg "${ANGLE_OFFSET_DEG}")

  echo "[launch_fika_backup] Starting PolyScope RTDE + Scale backend..."
  "${PY_BIN}" "${BACKUP_DIR}/local_scale_hmi_rtde.py" "${BACKEND_ARGS[@]}" &
  BACKEND_PID=$!
  PIDS+=("${BACKEND_PID}")
  sleep 1
  if ! kill -0 "${BACKEND_PID}" 2>/dev/null; then
    echo "ERROR: PolyScope RTDE + Scale backend exited on startup (see message above)." >&2
    echo "Tip: if an old process is still holding the lock, run with --takeover" >&2
    exit 1
  fi
fi

if [[ "${MODE}" != "backend-only" ]]; then
  echo "[launch_fika_backup] Starting Backup Customer HMI on http://0.0.0.0:${HMI_PORT} ..."
  "${PY_BIN}" "${BACKUP_DIR}/backup_hmi_server.py" \
    --port "${HMI_PORT}" \
    --backend-host "${BACKEND_HOST}" \
    --backend-port "${BACKEND_PORT}" &
  PIDS+=($!)
fi

LAPTOP_IP="$(ip route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src"){print $(i+1); exit}}' || true)"
if [[ -z "${LAPTOP_IP}" ]]; then
  LAPTOP_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
fi
[[ -z "${LAPTOP_IP}" ]] && LAPTOP_IP="127.0.0.1"

echo "FIKA ROBOTIC CAFÉ"
echo "----------------------------------------"
echo "System: STANDALONE POLYSCOPE BACKUP (ZERO ROS 2)"
echo "Mode: $( [[ "${DRY_RUN}" -eq 1 ]] && echo 'DRY-RUN' || ( [[ "${SIM_ROBOT}" -eq 1 ]] && echo 'URSIM' || echo 'PHYSICAL' ) )"
echo ""
echo "Backup Customer HMI (iPad / Phone / Laptop):"
echo "http://${LAPTOP_IP}:${HMI_PORT}"
echo ""
echo "Backend HTTP API:"
echo "http://${BACKEND_HOST}:${BACKEND_PORT}/status"
echo ""
echo "Global ordering session: READY"
echo "Maximum active orders: 1"
echo "Available coffee sizes: 90 ml, 120 ml"
echo "----------------------------------------"
"${PY_BIN}" -c "
try:
    import qrcode
    qr = qrcode.QRCode(border=1)
    qr.add_data('http://${LAPTOP_IP}:${HMI_PORT}')
    qr.print_ascii(invert=True)
except Exception:
    pass
" 2>/dev/null || true
echo "Press Ctrl+C to stop cleanly."

wait
