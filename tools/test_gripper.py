#!/usr/bin/env python3
"""
FIKA Workcell - Standalone Robotiq 2F-85 Gripper Test Utility (Port 63352)
Allows safely inspecting and testing each physical Robotiq gripper individually
via the UR controller's Robotiq URCap socket daemon (zero robot arm movement).
"""

import argparse
import socket
import sys
import time

GRIPPERS = {
    "ur10e": {"name": "Robot A (UR10e Kettle Gripper)", "ip": "192.168.50.101", "port": 63352},
    "ur10":  {"name": "Robot B (UR10 Mug Gripper)",     "ip": "192.168.50.102", "port": 63352},
}


def query_cmd(sock: socket.socket, cmd: str) -> str:
    sock.sendall((cmd.strip() + "\n").encode("utf-8"))
    return sock.recv(256).decode("utf-8", errors="ignore").strip()


def read_status(ip: str, port: int = 63352) -> dict:
    with socket.create_connection((ip, port), timeout=2.0) as s:
        s.settimeout(2.0)
        return {
            "ACT": query_cmd(s, "GET ACT"),
            "GTO": query_cmd(s, "GET GTO"),
            "STA": query_cmd(s, "GET STA"),
            "OBJ": query_cmd(s, "GET OBJ"),
            "POS": query_cmd(s, "GET POS"),
            "PRE": query_cmd(s, "GET PRE"),
        }


def run_action(arm: str, action: str, value: int, speed: int, force: int):
    cfg = GRIPPERS[arm]
    ip, port = cfg["ip"], cfg["port"]
    print(f"\n[+] {cfg['name']} @ {ip}:{port}")

    try:
        st = read_status(ip, port)
    except Exception as e:
        print(f"    [OFFLINE] Cannot connect to Robotiq daemon: {e}")
        return 1

    print(f"    Current Status: {st}")

    if "?" in st.get("ACT", ""):
        print("    [!] Gripper reports 'ACT ?' — 24V tool power is OFF (arm controller is likely POWER_OFF).")
        print("        Power ON the robot arm on the Teach Pendant before actuating the gripper.")
        return 0 if action == "status" else 2

    if action == "status":
        pos_parts = st["POS"].split()
        if len(pos_parts) == 2 and pos_parts[1].isdigit():
            raw = int(pos_parts[1])
            rad = (raw / 255.0) * 0.8
            print(f"    Finger Position: raw={raw}/255 ({rad:.3f} rad)")
        return 0

    with socket.create_connection((ip, port), timeout=3.0) as s:
        s.settimeout(3.0)
        if action == "activate":
            print("    -> Sending SET ACT 1, SET GTO 1 (activating gripper sweep)...")
            print("      ", query_cmd(s, "SET ACT 1"))
            print("      ", query_cmd(s, "SET GTO 1"))
            time.sleep(2.0)
        else:
            if "ACT 1" not in st["ACT"]:
                print("    -> Gripper not active (ACT 0); activating first...")
                query_cmd(s, "SET ACT 1")
                query_cmd(s, "SET GTO 1")
                time.sleep(2.0)

            target_raw = 0 if action == "open" else (255 if action == "close" else max(0, min(255, value)))
            print(f"    -> Moving gripper: POS={target_raw}/255 (speed={speed}, force={force})...")
            query_cmd(s, f"SET SPE {max(0, min(255, speed))}")
            query_cmd(s, f"SET FOR {max(0, min(255, force))}")
            query_cmd(s, f"SET POS {target_raw}")
            query_cmd(s, "SET GTO 1")
            time.sleep(1.2)

    st_after = read_status(ip, port)
    print(f"    Updated Status: {st_after}")
    return 0


def main():
    parser = argparse.ArgumentParser(description="FIKA Individual Robotiq 2F-85 Gripper Tester")
    parser.add_argument("--arm", choices=["ur10", "ur10e", "both"], default="both")
    parser.add_argument("--action", choices=["status", "activate", "open", "close", "pos"], default="status")
    parser.add_argument("--value", type=int, default=0, help="Raw position 0 (open) .. 255 (closed) for --action pos")
    parser.add_argument("--speed", type=int, default=128, help="Gripper speed 0..255 (default conservative 128)")
    parser.add_argument("--force", type=int, default=100, help="Gripper force 0..255 (default conservative 100)")
    args = parser.parse_args()

    arms = ["ur10e", "ur10"] if args.arm == "both" else [args.arm]
    rc = 0
    for arm in arms:
        res = run_action(arm, args.action, args.value, args.speed, args.force)
        if res != 0:
            rc = res
    sys.exit(rc)


if __name__ == "__main__":
    main()
