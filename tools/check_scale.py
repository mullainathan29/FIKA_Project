#!/usr/bin/env python3
"""
FIKA Workcell - ESP32 Scale Diagnostic & Integration Utility
Supports the Scale_FikaRobot ESP32-C6 firmware:
  - HX711 5kg Load Cell on ESP32-C6 (DT=GPIO18, SCK=GPIO19).
  - Continuous 115200 baud streaming.
  - Interactive Tare ('t'), Calibrate ('c <g>'), and Raw ADC ('r') commands.
  - Verification of ROS 2 /fika/scale_weight and /fika/process_state pipeline.
"""

import argparse
import glob
import os
import sys
import time

# Ensure fika root is in path
FILE_DIR = os.path.dirname(os.path.abspath(__file__))
FIKA_DIR = os.path.abspath(os.path.join(FILE_DIR, ".."))
if FIKA_DIR not in sys.path:
    sys.path.insert(0, FIKA_DIR)

from fika_autonomous_core.scale_driver import ScaleDriver


def find_usb_serial_ports():
    candidates = (
        sorted(glob.glob("/dev/ttyACM*")) +
        sorted(glob.glob("/dev/ttyUSB*")) +
        sorted(glob.glob("/dev/serial/by-id/*"))
    )
    return [os.path.realpath(c) for c in candidates if os.path.exists(c)]


def render_bar(grams: float, max_g: float = 1000.0, width: int = 25) -> str:
    fraction = max(0.0, min(1.0, grams / max_g))
    filled = int(round(fraction * width))
    empty = width - filled
    return "█" * filled + "░" * empty


def run_cli_monitor(port: str = None, duration: float = None):
    print("=" * 72)
    print("       FIKA WORKCELL — ESP32 SCALE DIAGNOSTIC & TEST TOOL")
    print("=" * 72)
    print("Firmware : Scale_FikaRobot (ESP32-C6 + HX711 Load Cell)")
    print("Baudrate : 115200")
    print("-" * 72)

    ports = find_usb_serial_ports()
    if not ports and not port:
        print("\n⏳ No USB serial scale detected on /dev/ttyACM* or /dev/ttyUSB*.")
        print("   Please connect the ESP32-C6 USB-C cable to your computer.")
        print("   Waiting for device connection (Ctrl+C to abort)...", end="", flush=True)
        spinner = ["|", "/", "-", "\\"]
        idx = 0
        while not ports:
            time.sleep(0.4)
            ports = find_usb_serial_ports()
            idx += 1
            print(f"\r   Waiting for device connection {spinner[idx % 4]} ", end="", flush=True)
        print("\n")

    scale = ScaleDriver(port=port, dummy_mode=False)

    # Allow auto-probe to find active port
    time.sleep(1.2)
    target_port = scale.active_port or scale._find_port() or (port if port else (find_usb_serial_ports()[0] if find_usb_serial_ports() else None))

    if target_port:
        print(f" Detected scale device on port: {target_port}")
        if not os.access(target_port, os.R_OK | os.W_OK):
            print(f"\n⚠️  Permission warning for {target_port}:")
            print(f"   Current user cannot read/write {target_port}.")
            print(f"   To fix, run in a separate terminal:")
            print(f"      sudo chmod 666 /dev/ttyACM* /dev/ttyUSB*")
            print(f"   or permanently add your user to dialout:")
            print(f"      sudo usermod -a -G dialout $USER\n")

    status = scale.get_status()

    if scale.connected:
        print(f" Connected to physical ESP32 scale on {scale.active_port}!")
    else:
        print(f"⚠️  Scale running in simulation fallback mode ({status.get('last_status')}).")

    print(f" Empty Kettle Tare Reference : {scale.empty_kettle_mass_g:.1f} g")
    print("\nCommands:")
    print("   [t] Tare (Zero scale)    [c <g>] Calibrate known grams (e.g. c 500)")
    print("   [r] Query raw ADC counts [q] Quit")
    print("-" * 72)

    import select

    start_time = time.time()
    last_print = 0.0

    try:
        while True:
            now = time.time()
            if duration and (now - start_time) > duration:
                break

            # Check if user typed a command in terminal
            if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                cmd = sys.stdin.readline().strip()
                if cmd.lower() == "q":
                    print("\nExiting diagnostic tool.")
                    break
                elif cmd.lower() == "t":
                    scale.tare()
                    print("\n>> Tare command dispatched. Scale zeroed.")
                elif cmd.lower().startswith("c"):
                    parts = cmd.split()
                    if len(parts) > 1:
                        try:
                            weight = float(parts[1])
                            scale.calibrate(weight)
                            print(f"\n>> Calibration command sent for {weight:.1f} g.")
                        except ValueError:
                            print(f"\n>> Invalid weight: {parts[1]}")
                    else:
                        print("\n>> Usage: c <grams>, e.g. c 500")
                elif cmd.lower() == "r":
                    scale.request_raw()
                    print("\n>> Raw ADC reading requested from ESP32.")

            # Live terminal stream update at 10 Hz
            if now - last_print >= 0.1:
                last_print = now
                mass = scale.read_mass_g()
                net_coffee = scale.read_net_coffee_g()
                status = scale.get_status()
                bar = render_bar(mass, max_g=1400.0, width=18)
                hw_tag = f"ESP32 [{status['port']}]" if scale.connected else "Simulated"
                raw_info = f"ADC: {status['last_raw_adc']}" if status.get("last_raw_adc") else f"Raw: {status['raw_mass_g']:.1f}g"

                sys.stdout.write(
                    f"\r[{hw_tag}] Gross: {mass:6.1f} g | Coffee: {net_coffee:5.1f} g |{bar}| {raw_info:14} ({status['last_status']})   "
                )
                sys.stdout.flush()

            time.sleep(0.03)

    except KeyboardInterrupt:
        print("\n\nDiagnostic monitor stopped by user.")
    finally:
        scale.stop()
        print("\nScale driver stopped.")


def run_ros_verifier():
    print("=" * 72)
    print("       FIKA WORKCELL — ROS 2 SCALE PIPELINE VERIFIER")
    print("=" * 72)
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Float32, String
        import json
    except ImportError:
        print("ROS 2 rclpy not found. Please source your ROS 2 environment first:")
        print("  source /opt/ros/jazzy/setup.bash")
        return

    rclpy.init()
    node = Node("scale_pipeline_verifier")

    scale_mass = {"value": None, "count": 0}
    process_weight = {"value": None, "coffee": None, "count": 0}

    def weight_cb(msg: Float32):
        scale_mass["value"] = msg.data
        scale_mass["count"] += 1

    def process_cb(msg: String):
        try:
            d = json.loads(msg.data)
            if "kettle_weight_g" in d:
                process_weight["value"] = d["kettle_weight_g"]
                process_weight["coffee"] = d.get("net_coffee_g", 0.0)
                process_weight["count"] += 1
        except Exception:
            pass

    node.create_subscription(Float32, "/fika/scale_weight", weight_cb, 10)
    node.create_subscription(String, "/fika/process_state", process_cb, 10)

    print("Listening to topics: /fika/scale_weight and /fika/process_state...")
    print("Empty kettle tare calibrated at: 620.0 g")
    print("Press Ctrl+C to stop.\n")

    start_t = time.time()
    try:
        while time.time() - start_t < 15.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            gross = scale_mass['value'] if scale_mass['value'] is not None else 0.0
            p_gross = process_weight['value'] if process_weight['value'] is not None else 0.0
            p_coffee = process_weight['coffee'] if process_weight['coffee'] is not None else 0.0
            sys.stdout.write(
                f"\r/fika/scale_weight: {gross:6.1f} g (msgs: {scale_mass['count']}) | "
                f"/fika/process_state: Gross {p_gross:6.1f} g (Coffee: {p_coffee:5.1f} g, msgs: {process_weight['count']})   "
            )
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        print("\nROS 2 verifier finished.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="FIKA Scale Diagnostic Tool")
    parser.add_argument("--port", type=str, default=None, help="Explicit serial port (e.g. /dev/ttyACM0)")
    parser.add_argument("--ros", action="store_true", help="Verify live ROS 2 topic telemetry instead of direct serial")
    parser.add_argument("--duration", type=float, default=None, help="Auto-exit after N seconds")
    args = parser.parse_args()

    if args.ros:
        run_ros_verifier()
    else:
        run_cli_monitor(port=args.port, duration=args.duration)
