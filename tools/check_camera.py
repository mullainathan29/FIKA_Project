#!/usr/bin/env python3
"""
FIKA Workcell - Standalone USB Camera & Vision Test Utility
Tests the Logitech C922 Pro Stream Webcam (/dev/video0), homography board
rectification, and optionally YOLO Pose detection (CoffeeVision) individually.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

FIKA_DIR = Path(__file__).resolve().parents[1]
VENV_SITE_PACKAGES = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE_PACKAGES.exists() and str(VENV_SITE_PACKAGES) not in sys.path:
    sys.path.append(str(VENV_SITE_PACKAGES))

VISION_DIR = FIKA_DIR / "fika_ws/src/vision_model"
CALIB_DIR = VISION_DIR / "vision_models/calibration_new_board"
WEIGHTS_PATH = VISION_DIR / "vision_models/yoloPose/best.pt"


def test_camera_raw(index: int, width: int, height: int, headless: bool, rectified: bool, snapshot_path: str | None):
    print("=" * 72)
    print("       FIKA WORKCELL — USB CAMERA DIAGNOSTIC & PREVIEW TOOL")
    print("=" * 72)
    print(f"Camera Index : /dev/video{index}")
    print(f"Resolution   : {width}x{height}")

    cap = cv2.VideoCapture(index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    if not cap.isOpened():
        print(f"[FAIL] Could not open camera index {index} (/dev/video{index}).")
        return 1

    # Warm up auto-exposure
    frame = None
    for _ in range(5):
        ret, f = cap.read()
        if ret and f is not None:
            frame = f
        time.sleep(0.05)

    if frame is None:
        print(f"[FAIL] Camera /dev/video{index} opened, but returned empty frames.")
        cap.release()
        return 1

    print(f"[OK] Frame captured cleanly: shape={frame.shape}, dtype={frame.dtype}")

    H = None
    out_w, out_h = 800, 600
    if rectified and (CALIB_DIR / "homography.npy").is_file() and (CALIB_DIR / "calibration_config.json").is_file():
        H = np.load(CALIB_DIR / "homography.npy")
        with (CALIB_DIR / "calibration_config.json").open("r", encoding="utf-8") as f:
            cfg = json.load(f)
        out_w = int(cfg["output_width"])
        out_h = int(cfg["output_height"])
        print(f"[OK] Loaded homography calibration ({out_w}x{out_h}, {cfg['pixels_per_mm']} px/mm)")

    if snapshot_path:
        cv2.imwrite(snapshot_path, frame)
        print(f"[OK] Saved raw snapshot to {snapshot_path}")

    if headless:
        cap.release()
        print("[OK] Headless camera verification completed successfully.")
        return 0

    print("Live preview running. Press [q] or [ESC] to quit, [s] to save snapshot.")
    win_name = "FIKA Camera Preview (/dev/video0)"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_name, 1280, 720)

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                continue

            disp = cv2.warpPerspective(frame, H, (out_w, out_h)) if H is not None else frame
            cv2.imshow(win_name, disp)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("s"):
                out_file = str(FIKA_DIR / "scratch/camera_snapshot.png")
                Path(out_file).parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(out_file, frame)
                print(f"[Saved] {out_file}")
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()

    return 0


def test_yolo_vision(index: int, width: int, height: int, headless: bool, attempts: int, stop_on_success: bool):
    try:
        import ultralytics  # noqa: F401
    except ImportError:
        print("\n[ERROR] Cannot run YOLO Pose inference: Python package 'ultralytics' is not installed.")
        print("Install it with:")
        print("  pip install ultralytics --break-system-packages")
        return 1

    if str(VISION_DIR) not in sys.path:
        sys.path.insert(0, str(VISION_DIR))
    from devices.coffee_vision import CoffeeVision

    print("=" * 72)
    print("       FIKA WORKCELL — LIVE YOLO POSE DETECTION TEST")
    print("=" * 72)
    print(f"Model        : {WEIGHTS_PATH}")
    print(f"Calibration  : {CALIB_DIR}")
    print(f"Camera Index : /dev/video{index} ({width}x{height})")
    print("Press [q] inside the video window at any time to quit.")
    print("-" * 72)

    with CoffeeVision(
        model_path=WEIGHTS_PATH,
        calibration_dir=CALIB_DIR,
        camera_index=index,
        camera_width=width,
        camera_height=height,
        confidence_threshold=0.80,
    ) as vision:
        res = vision.run_verification(
            max_attempts=attempts,
            verification_interval_s=0.5,
            show_window=not headless,
            stop_on_success=stop_on_success,
        )
        print("YOLO Verification Result:", res)
    return 0


def main():
    parser = argparse.ArgumentParser(description="FIKA USB Camera & Vision Individual Tester")
    parser.add_argument("--index", type=int, default=0, help="Video device index (default: 0 -> /dev/video0 Logitech C922)")
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--rectified", action="store_true", help="Display homography-rectified board view")
    parser.add_argument("--yolo", action="store_true", help="Run full CoffeeVision YOLO Pose inference test")
    parser.add_argument("--attempts", type=int, default=240, help="Max verification samples in --yolo mode (default: 240 = ~2 min)")
    parser.add_argument("--stop-on-success", action="store_true", help="Stop immediately once Kettle & Cup 1 verify OK")
    parser.add_argument("--headless", action="store_true", help="Capture frame and exit without GUI window")
    parser.add_argument("--snapshot", type=str, default=None, help="Optional file path to save a captured frame")
    args = parser.parse_args()

    if args.yolo:
        sys.exit(test_yolo_vision(args.index, args.width, args.height, args.headless, args.attempts, args.stop_on_success))
    sys.exit(test_camera_raw(args.index, args.width, args.height, args.headless, args.rectified, args.snapshot))


if __name__ == "__main__":
    main()
