#!/usr/bin/env bash
# ==============================================================================
# FIKA DUAL-ROBOT COFFEE SERVING WORKCELL
# Unified Full-System Offline Simulation Launcher
# ==============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# ANSI Colors
CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BOLD='\033[1m'
NC='\033[0m'

echo -e "${CYAN}${BOLD}"
echo "========================================================================"
echo "          FIKA WORKCELL — FULL-SYSTEM OFFLINE SIMULATION               "
echo "========================================================================"
echo -e "${NC}"
echo -e " [Mode] : ${GREEN}OFFLINE SIMULATION WITH 100% PHYSICAL PARITY${NC}"
echo -e " [Arms] : UR10 (Cup Handling) | UR10e (Kettle Handling & Pouring)"
echo -e " [Core] : Unified Collision-Aware Architecture (MoveIt + PyBullet + RViz)"
echo -e " [Gate] : Strict Execution Verification & Grip Tolerances Enforced"
echo "------------------------------------------------------------------------"

# 1. Environment Sourcing
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source "/opt/ros/jazzy/setup.bash"
else
    echo -e "${RED}[ERROR] ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash${NC}"
    exit 1
fi

if [ -f "${SCRIPT_DIR}/fika_ws/install/setup.bash" ]; then
    source "${SCRIPT_DIR}/fika_ws/install/setup.bash"
else
    echo -e "${YELLOW}[WARN] fika_ws/install/setup.bash not found. Building workspace...${NC}"
    (cd "${SCRIPT_DIR}/fika_ws" && colcon build --symlink-install)
    source "${SCRIPT_DIR}/fika_ws/install/setup.bash"
fi

export PYTHONPATH="${SCRIPT_DIR}:${SCRIPT_DIR}/Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages:${PYTHONPATH}"

# 2. Parse CLI Options
SINGLE_CUP="false"
STEP_MODE="false"
VISION_MODE="mode_a_simulated"
TRAJECTORY_PROFILE="balanced"
NO_RVIZ="false"

while [[ "$#" -gt 0 ]]; do
    case $1 in
        --single-cup) SINGLE_CUP="true"; shift ;;
        --step-mode) STEP_MODE="true"; shift ;;
        --vision-mode) VISION_MODE="$2"; shift 2 ;;
        --trajectory-profile) TRAJECTORY_PROFILE="$2"; shift 2 ;;
        --no-rviz|--headless) NO_RVIZ="true"; shift ;;
        -h|--help)
            echo "Usage: $0 [options]"
            echo "Options:"
            echo "  --single-cup                Use single cup mode (Cup 1 at recorded pose)"
            echo "  --step-mode                 Start in step-by-step execution mode"
            echo "  --vision-mode <mode>        Vision mode: mode_a_simulated (default), mode_b_recorded, mode_c_physical"
            echo "  --trajectory-profile <name> Trajectory profile: baseline, conservative, balanced (default), fastest, coordinated"
            echo "  --headless, --no-rviz       Run server without GUI RViz window"
            exit 0
            ;;
        *) echo "Unknown parameter: $1"; exit 1 ;;
    esac
done

# 3. Port Arbitration (8765)
PORT=8765
if command -v fuser >/dev/null 2>&1; then
    PIDS=$(fuser ${PORT}/tcp 2>/dev/null || true)
    if [ -n "${PIDS}" ]; then
        echo -e "${YELLOW}[Arbitration] Freeing port ${PORT} from lingering processes: ${PIDS}${NC}"
        fuser -k -9 ${PORT}/tcp >/dev/null 2>&1 || true
        sleep 0.5
    fi
fi

# 4. Graceful Shutdown Trap
cleanup() {
    echo -e "\n${YELLOW}[Shutdown] Terminating simulation nodes gracefully...${NC}"
    kill 0 2>/dev/null || true
    wait 2>/dev/null || true
    echo -e "${GREEN}[Shutdown] Clean exit complete.${NC}"
}
trap cleanup SIGINT SIGTERM EXIT

echo -e " [HMI WebSocket] : ws://localhost:8765"
echo -e " [Vision Mode]   : ${VISION_MODE}"
echo -e " [Traj Profile]  : ${TRAJECTORY_PROFILE}"
echo -e " [Step-by-Step]  : ${STEP_MODE}"
echo -e " [Single Cup]    : ${SINGLE_CUP}"
echo "------------------------------------------------------------------------"

if [ "${NO_RVIZ}" = "true" ]; then
    echo -e "${GREEN}[Startup] Launching standalone Autonomous Supervisor & Simulation Server...${NC}"
    python3 "${SCRIPT_DIR}/fika_autonomous_core/rviz_hmi_server.py" \
        --vision-mode "${VISION_MODE}" \
        --trajectory-profile "${TRAJECTORY_PROFILE}" \
        $([ "${SINGLE_CUP}" = "true" ] && echo "--single-cup") \
        $([ "${STEP_MODE}" = "true" ] && echo "--step-mode")
else
    echo -e "${GREEN}[Startup] Launching full ROS 2 workcell, RViz2, and Autonomous Supervisor...${NC}"
    ros2 launch workcell_urdf fika_simulation.launch.py \
        single_cup:=${SINGLE_CUP} \
        step_mode:=${STEP_MODE} \
        vision_mode:=${VISION_MODE} \
        trajectory_profile:=${TRAJECTORY_PROFILE}
fi
