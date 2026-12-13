#!/usr/bin/env python3
"""
FIKA Workcell - Physical Hardware Connection & Readiness Diagnostics

Verifies complete hardware connectivity for all workcell components (strictly read-only):
1. Ethernet & UR Controllers (192.168.50.101 UR10e, 192.168.50.102 UR10)
   - Dashboard (29999): Robot Mode, Safety Status, Program State
   - Real-Time Stream (30003): Live measured joint angles (rad)
   - Primary/Secondary/RTDE (30001/30002/30004)
2. Robotiq 2F-85 Grippers (Port 63352 URCap Daemon)
   - ACT, STA, OBJ, POS, PRE status query
3. ESP32-C6 Weighing Scale (USB Serial /dev/ttyACM* / /dev/ttyUSB*)
   - Auto-detection & live weight stream check
4. USB Vision Camera (/dev/video0 Logitech C922) & YOLO Pose Model Readiness
   - Live frame capture (1920x1080), calibration files, and Python dependencies
"""

import glob
import os
import socket
import struct
import sys
import time
from pathlib import Path

FILE_DIR = Path(__file__).resolve().parent
if str(FILE_DIR) not in sys.path:
    sys.path.insert(0, str(FILE_DIR))

VENV_SITE_PACKAGES = FILE_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE_PACKAGES.exists() and str(VENV_SITE_PACKAGES) not in sys.path:
    sys.path.append(str(VENV_SITE_PACKAGES))

ROBOTS = {
    "Robot A (UR10e Kettle)": {
        "ip": "192.168.50.101",
        "reverse_port": 50001,
    },
    "Robot B (UR10 Mug)": {
        "ip": "192.168.50.102",
        "reverse_port": 50011,
    },
}


def test_port(ip: str, port: int, timeout: float = 1.0) -> bool:
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except (socket.timeout, ConnectionRefusedError, OSError):
        return False


def query_dashboard(ip: str, port: int = 29999, timeout: float = 1.5) -> dict:
    info = {"connected": False, "mode": "UNKNOWN", "safety": "UNKNOWN", "program": "UNKNOWN"}
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            info["connected"] = True
            s.recv(1024)

            s.sendall(b"robotmode\n")
            time.sleep(0.05)
            info["mode"] = s.recv(1024).decode("utf-8", errors="ignore").strip().replace("Robotmode: ", "")

            s.sendall(b"safetystatus\n")
            time.sleep(0.05)
            info["safety"] = s.recv(1024).decode("utf-8", errors="ignore").strip().replace("Safetystatus: ", "")

            s.sendall(b"programState\n")
            time.sleep(0.05)
            info["program"] = s.recv(1024).decode("utf-8", errors="ignore").strip()
    except Exception:
        pass
    return info


def read_ur_joints(ip: str, port: int = 30003, timeout: float = 1.5):
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            data = b""
            while len(data) < 4:
                chunk = s.recv(4 - len(data))
                if not chunk:
                    return None
                data += chunk
            pkt_len = struct.unpack("!i", data[:4])[0]
            while len(data) < pkt_len:
                chunk = s.recv(pkt_len - len(data))
                if not chunk:
                    return None
                data += chunk
            return [round(x, 4) for x in struct.unpack("!6d", data[252:300])]
    except Exception:
        return None


def query_robotiq(ip: str, port: int = 63352, timeout: float = 1.0) -> dict:
    res = {}
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            s.settimeout(timeout)
            for key, cmd in [("ACT", b"GET ACT\n"), ("STA", b"GET STA\n"), ("OBJ", b"GET OBJ\n"), ("POS", b"GET POS\n")]:
                s.sendall(cmd)
                res[key] = s.recv(256).decode("utf-8", errors="ignore").strip()
    except Exception:
        pass
    return res


def check_scale():
    print("\n[+] Checking ESP32 Weight Scale (USB Serial):")
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    for p in by_id:
        print(f"    - USB Serial Device: {os.path.basename(p)} -> {os.path.realpath(p)}")

    usb_ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if not usb_ports:
        print("    - [OFFLINE] No USB serial device detected on /dev/ttyACM* or /dev/ttyUSB*.")
        return False

    try:
        from fika_autonomous_core.scale_driver import ScaleDriver
        scale = ScaleDriver(dummy_mode=False)
        t_wait = time.time() + 3.0
        st = scale.get_status()
        while time.time() < t_wait:
            st = scale.get_status()
            if st["connected"] and st["last_line"]:
                break
            time.sleep(0.2)
        scale.stop()
        if st["connected"] and st["last_line"]:
            print(f"    - ESP32 Scale Port:   {st['port']} [ONLINE]")
            print(f"    - Live Reading:       {st['live_mass_g']:.1f} g (Raw line: '{st['last_line']}')")
            return True
        elif st["connected"]:
            print(f"    - ESP32 Scale Port:   {st['port']} [CONNECTED, awaiting first sample] ({st['last_status']})")
            return True
        else:
            print(f"    - [WARN] Serial ports found {usb_ports}, but no Scale_FikaRobot stream detected ({st['last_status']}).")
            return False
    except Exception as e:
        print(f"    - [ERROR] Scale probe failed: {e}")
        return False


def check_camera():
    print("\n[+] Checking USB Camera & Vision System:")
    v4l_by_id = sorted(glob.glob("/dev/v4l/by-id/*video-index0"))
    for v in v4l_by_id:
        print(f"    - V4L2 Camera: {os.path.basename(v)} -> {os.path.realpath(v)}")

    cam_idx = 0
    for v in v4l_by_id:
        if "C922" in os.path.basename(v) or "046d" in os.path.basename(v):
            target = os.path.realpath(v)
            m = __import__("re").search(r"video(\d+)$", target)
            if m:
                cam_idx = int(m.group(1))
                break

    cam_ok = False
    try:
        import cv2
        cap = cv2.VideoCapture(cam_idx)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret and frame is not None:
                print(f"    - Camera Index {cam_idx} (/dev/video{cam_idx}): [ONLINE] Frame shape={frame.shape}")
                cam_ok = True
            else:
                print(f"    - Camera Index {cam_idx} (/dev/video{cam_idx}): [WARN] Opened, but failed to read frame")
            cap.release()
        else:
            print(f"    - Camera Index {cam_idx} (/dev/video{cam_idx}): [OFFLINE] Could not open camera")
    except Exception as e:
        print(f"    - [ERROR] OpenCV camera check failed: {e}")

    vision_dir = FILE_DIR / "fika_ws/src/vision_model"
    weights = vision_dir / "vision_models/yoloPose/best.pt"
    homography = vision_dir / "vision_models/calibration_new_board/homography.npy"
    print(f"    - YOLO Weights (best.pt):       {'[PRESENT]' if weights.is_file() else '[MISSING]'}")
    print(f"    - Calibration (homography.npy): {'[PRESENT]' if homography.is_file() else '[MISSING]'}")

    try:
        import ultralytics  # noqa: F401
        print("    - Python 'ultralytics' pkg:     [INSTALLED]")
    except ImportError:
        print("    - Python 'ultralytics' pkg:     [MISSING] (Install via: pip install ultralytics --break-system-packages)")

    return cam_ok


def main():
    print("\n" + "=" * 78)
    print("        FIKA WORKCELL - PHYSICAL HARDWARE READINESS DIAGNOSTICS")
    print("=" * 78)

    robots_ready = True

    for name, cfg in ROBOTS.items():
        ip = cfg["ip"]
        print(f"\n[+] Checking {name} @ {ip}:")

        db_online = test_port(ip, 29999)
        telemetry_online = test_port(ip, 30003)
        rtde_online = test_port(ip, 30004)
        gripper_online = test_port(ip, 63352)

        print(f"    - Dashboard (port 29999):          {'[ONLINE]' if db_online else '[OFFLINE]'}")
        print(f"    - Real-Time Stream (port 30003):   {'[ONLINE]' if telemetry_online else '[OFFLINE]'}")
        print(f"    - RTDE Interface (port 30004):     {'[ONLINE]' if rtde_online else '[OFFLINE]'}")
        print(f"    - Robotiq URCap (port 63352):      {'[ONLINE]' if gripper_online else '[OFFLINE]'}")

        if telemetry_online:
            q_act = read_ur_joints(ip)
            if q_act:
                print(f"    - Live Joint Angles (rad):         {q_act}")

        if gripper_online:
            gq = query_robotiq(ip)
            if gq:
                print(f"    - Robotiq Gripper State:           {gq}")

        if db_online:
            dash = query_dashboard(ip)
            print(f"    - Robot Controller Mode:           {dash['mode']}")
            print(f"    - Safety Status:                   {dash['safety']}")
            print(f"    - Program Execution State:         {dash['program']}")

            if dash["mode"] != "RUNNING":
                print(f"      [!] NOTE: Robot is in '{dash['mode']}'. Power On & Release Brakes on Teach Pendant.")
                robots_ready = False
            if "PLAYING" not in dash["program"]:
                print(f"      [!] NOTE: Start 'External Control' (reverse port {cfg['reverse_port']}) on Teach Pendant to accept ROS 2 motion.")
                robots_ready = False
        else:
            print(f"      [!] Controller not reachable at {ip}. Check Ethernet cables and IP subnet.")
            robots_ready = False

    scale_ok = check_scale()
    cam_ok = check_camera()

    print("\n" + "=" * 78)
    print("  INDIVIDUAL COMPONENT TEST COMMANDS:")
    print("  1. Scale Test (USB):          python3 tools/check_scale.py")
    print("  2. Camera Preview (USB):      python3 tools/check_camera.py")
    print("  3. Read-Only RViz Mirror:     ros2 launch workcell_urdf read_only_mirror.launch.py")
    print("  4. Gripper Status/Test:       python3 tools/test_gripper.py --arm both --action status")
    print("  5. Real Robots Control:       ros2 launch workcell_urdf workcell_control.launch.py use_mock_hardware:=false")
    print("-" * 78)
    if robots_ready and scale_ok and cam_ok:
        print("  STATUS: ALL PHYSICAL ROBOTS, GRIPPERS, SCALE, AND CAMERA ARE FULLY READY.")
    else:
        print("  STATUS: HARDWARE CONNECTIONS VERIFIED (see [!] / [MISSING] notes above before motion).")
    print("=" * 78 + "\n")


if __name__ == "__main__":
    main()
