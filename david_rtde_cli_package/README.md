# FIKA Standalone RTDE + ESP32 Scale CLI Package

Self-contained zero-ROS2 CLI package for running RTDE pouring evaluations directly from a laptop connected to the UR10e (`192.168.50.101`) and ESP32 USB weighing scale.

## 1. Install Dependencies
```bash
pip install -r requirements.txt
```

## 2. Offline Dry-Run Test (No Robot / No Scale Needed)
```bash
python3 rtde_cli_runner.py --dry-run --dummy-scale --dose 90
python3 rtde_cli_runner.py --dry-run --dummy-scale --dose 120
```

## 3. Physical Evaluation on UR10e + ESP32 Scale
1. Connect the ESP32 scale via USB (auto-detects `/dev/ttyACM*` / `/dev/ttyUSB*`, or pass `--scale-port COM3` on Windows).
2. Ensure the PolyScope program is running on UR10e (`192.168.50.101`) and waiting for `REG_START=42`, `REG_ANGLE=42`, `REG_STATUS=42`.
3. Run interactive CLI mode:
```bash
python3 rtde_cli_runner.py --robot-ip 192.168.50.101
```
4. At the prompt, enter `90` or `120` (or `status`, `tare`, `q`).
   - All trials are automatically logged to `evaluation_log.csv`.
   - You can also run a single dose directly with `--dose 90` or `--dose 120`.
