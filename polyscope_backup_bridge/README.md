# PolyScope Backup Bridge (Zero-ROS2)

Standalone backup integration for running PolyScope on the physical UR10e / UR10 (RTDE on UR10e + Digital I/O to UR10) without ROS 2.

## Architecture

1. **Your Machine (Scale + HMI Host)** runs [`scale_hmi_bridge.py`](scale_hmi_bridge.py):
   - Links to [`fika_autonomous_core/scale_driver.py`](../fika_autonomous_core/scale_driver.py) to read the ESP32 scale over USB serial (or `--dummy-scale` for testing).
   - Serves the Nuxt HMI WebSocket (`ws://0.0.0.0:8765`), an HTTP JSON API (`http://0.0.0.0:9877`), and a TCP JSON-lines stream (`0.0.0.0:9876`).
2. **Colleague's Machine (Same LAN, Pure Python, No ROS 2)** uses [`colleague_client.py`](colleague_client.py) (stdlib-only) and [`polyscope_rtde_runner.py`](polyscope_rtde_runner.py):
   - Subscribes to `tcp://<YOUR_IP>:9876` and receives live JSON packets containing:
     - `start` (`0` or `1`)
     - `quantity_ml` (ordered volume in ml, e.g. `90.0`, `120.0`, `180.0`, or custom)
     - `scale_raw_weight_g` (live gross scale reading in grams)
   - Automatically computes the lookup-table pouring angle from `scale_raw_weight_g` and `quantity_ml`, writes RTDE register `42`, pulses `REG_START = 1`, and acknowledges `start -> 0`.

## Quick Start

### On Your Machine (with ESP32 Scale + HMI)
```bash
python3 /home/mullai/fika/polyscope_backup_bridge/scale_hmi_bridge.py
```
*(For offline testing without hardware, add `--dummy-scale --initial-coffee 750`.)*

### On Colleague's Machine (Same Network, No ROS 2)
Copy `colleague_client.py` (and `polyscope_rtde_runner.py` if needed) and run:
```bash
# Live subscription check (prints start, quantity_ml, scale_raw_weight_g)
python3 colleague_client.py --host <YOUR_PC_IP> --port 9876

# Dry-run with angle calculation (no UR10e connection)
python3 polyscope_rtde_runner.py --bridge-host <YOUR_PC_IP> --dry-run

# Real UR10e RTDE execution
python3 polyscope_rtde_runner.py --bridge-host <YOUR_PC_IP> --robot-ip 192.168.50.101
```

### Triggering an Order Without Nuxt HMI
```bash
curl -X POST http://<YOUR_PC_IP>:9877/order \
  -H 'Content-Type: application/json' \
  -d '{"quantity_ml": 150}'
```
