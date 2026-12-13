#!/usr/bin/env bash
# ==============================================================================
# FIKA Robot Project — Dual-Robot Calibration Extraction
# Extracts factory-calibrated kinematics YAML from each physical robot controller
# per official Universal Robots ROS 2 Driver procedure.
#
# Robot A (UR10e, kettle arm): 192.168.50.101 -> config/robot_a_ur10e_kinematics.yaml
# Robot B (UR10, mug arm):     192.168.50.102 -> config/robot_b_ur10_kinematics.yaml
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CONFIG_DIR="${PKG_DIR}/config"

ROBOT_A_IP="192.168.50.101"
ROBOT_B_IP="192.168.50.102"
ROBOT_A_TARGET="${CONFIG_DIR}/robot_a_ur10e_kinematics.yaml"
ROBOT_B_TARGET="${CONFIG_DIR}/robot_b_ur10_kinematics.yaml"

echo "=== FIKA Dual-Robot Kinematics Extraction ==="

# Check network connectivity
check_robot_ip() {
    local ip="$1"
    local name="$2"
    if ping -c 1 -W 1 "${ip}" >/dev/null 2>&1; then
        echo "[OK] ${name} (${ip}) is reachable."
        return 0
    else
        echo "[FAIL] ${name} (${ip}) is unreachable. Check cable and network interface."
        return 1
    fi
}

# Source ROS 2 environment
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi
if [ -f "${PKG_DIR}/../../install/setup.bash" ]; then
    source "${PKG_DIR}/../../install/setup.bash"
fi

# Extract Robot A (UR10e)
echo "Checking Robot A (UR10e)..."
if check_robot_ip "${ROBOT_A_IP}" "Robot A (UR10e)"; then
    echo "Extracting calibration from ${ROBOT_A_IP} to ${ROBOT_A_TARGET}..."
    ros2 launch ur_calibration calibration_correction.launch.py \
        robot_ip:="${ROBOT_A_IP}" \
        target_filename:="${ROBOT_A_TARGET}"
    echo "[SUCCESS] Robot A calibration saved."
else
    echo "[SKIP] Skipping Robot A extraction."
fi

# Extract Robot B (UR10)
echo "Checking Robot B (UR10)..."
if check_robot_ip "${ROBOT_B_IP}" "Robot B (UR10)"; then
    echo "Extracting calibration from ${ROBOT_B_IP} to ${ROBOT_B_TARGET}..."
    ros2 launch ur_calibration calibration_correction.launch.py \
        robot_ip:="${ROBOT_B_IP}" \
        target_filename:="${ROBOT_B_TARGET}"
    echo "[SUCCESS] Robot B calibration saved."
else
    echo "[SKIP] Skipping Robot B extraction."
fi
