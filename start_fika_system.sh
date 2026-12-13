#!/usr/bin/env bash
# ==============================================================================
# FIKA Coffee Serving System - Integrated Startup Script
# Launches:
# 1. Nuxt HMI (port 3000)
# 2. Python Supervisor backend (port 8765, mode: workcell)
# 3. ROS 2 Workcell Orchestrator & Vision Verifier (optional flag)
# ==============================================================================

set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
NODE_BIN="/home/mullai/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node"

# Source ROS 2 and Workspaces environment
source /opt/ros/jazzy/setup.bash
[ -f /home/mullai/test_ws/install/setup.bash ] && source /home/mullai/test_ws/install/setup.bash
[ -f /home/mullai/fika/fika_ws/install/setup.bash ] && source /home/mullai/fika/fika_ws/install/setup.bash

echo "=========================================================="
echo " Starting FIKA Dual-Arm Coffee Serving Workcell System    "
echo "=========================================================="

# 1. Check virtualenv
SUPERVISOR_DIR="$DIR/Collaborative-robotic-coffee-serving-system"
PYTHON_BIN="$SUPERVISOR_DIR/.venv_linux/bin/python"

if [ ! -f "$PYTHON_BIN" ]; then
    echo "Error: Python venv not found at $PYTHON_BIN"
    exit 1
fi

MODE="${1:---mode workcell}"

# Ensure ports 8765 and 3000 are freed from any prior runs
fuser -k 8765/tcp 2>/dev/null || true
fuser -k 3000/tcp 2>/dev/null || true
sleep 0.5

echo "Starting Supervisor WebSocket backend on ws://0.0.0.0:8765..."
cd "$SUPERVISOR_DIR"
PYTHONPATH="/home/mullai/fika/fika_ws/src/workcell_urdf/scripts:.:$PYTHONPATH" "$PYTHON_BIN" main.py $MODE &
SUPERVISOR_PID=$!

echo "Starting Nuxt Frontend HMI on http://localhost:3000..."
cd "$DIR/fika-robot-hmi-main"
PORT=3000 NUXT_PUBLIC_BACKEND_MODE=live "$NODE_BIN" .output/server/index.mjs &
NUXT_PID=$!

echo "FIKA System is running!"
echo " - HMI Kiosk: http://localhost:3000"
echo " - Supervisor WebSocket: ws://localhost:8765"
echo "Press Ctrl+C to stop all services."

trap "kill $SUPERVISOR_PID $NUXT_PID 2>/dev/null; echo 'Services stopped.'; exit 0" SIGINT SIGTERM

wait
