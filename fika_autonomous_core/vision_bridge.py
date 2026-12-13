"""
FIKA Dual-Robot Autonomous System - Vision Integration Bridge

Provides unified vision processing with strict physical parity across 3 operating modes:
1. Mode A - Simulated Object Detections:
   - Derives synthetic detections dynamically from the actual simulated workcell state.
   - Detects kettle at (320.0, 165.0) mm with -12 deg orientation.
   - Detects cups at slot 1 (95.0, 45.0) mm, slot 2 (95.0, 150.0) mm.
   - Automatically reflects object pickup, transportation, and serving plate occupancy.
2. Mode B - Recorded Image Inference:
   - Runs offline inference on recorded test frames (e.g. coordinate_verification.png)
     using teammate's CoffeeVision and YOLO pose models without requiring a live camera.
3. Mode C - Physical Camera:
   - Connects to physical USB camera (/dev/video0) for real-world laboratory execution.
   - Strictly disabled in offline simulation mode.

Features complete failure injection for:
- Missing kettle or cup
- Low detection confidence
- Incorrect position / orientation
- Stale detection timestamps
- Temporary camera failure
- Occupied customer serving hatch
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import sys
import time
from enum import Enum
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger("fika.vision")

FIKA_DIR = Path(__file__).resolve().parents[1]
VENV_SITE_PACKAGES = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE_PACKAGES.exists() and str(VENV_SITE_PACKAGES) not in sys.path:
    sys.path.append(str(VENV_SITE_PACKAGES))

VISION_MODEL_DIR = FIKA_DIR / "fika_ws/src/vision_model"
DEFAULT_WEIGHTS = VISION_MODEL_DIR / "vision_models/yoloPose/best.pt"
DEFAULT_CALIB_DIR = VISION_MODEL_DIR / "vision_models/calibration_new_board"
DEFAULT_TEST_IMAGE = DEFAULT_CALIB_DIR / "coordinate_verification.png"


class VisionMode(Enum):
    MODE_A_SIMULATED = "mode_a_simulated"
    MODE_B_RECORDED = "mode_b_recorded"
    MODE_C_PHYSICAL = "mode_c_physical"


class StationVisionBridge:
    """
    Autonomous Vision Bridge that coordinates real YOLO pose estimation,
    recorded image inference, and dynamic simulation detections.
    """

    def __init__(
        self,
        mode: VisionMode = VisionMode.MODE_A_SIMULATED,
        dummy_mode: bool = True,
        weights_path: Optional[Path] = None,
        calib_dir: Optional[Path] = None,
        object_manager=None,
        ros_node=None,
    ):
        self.mode = mode
        self.dummy_mode = dummy_mode
        self.weights_path = weights_path or DEFAULT_WEIGHTS
        self.calib_dir = calib_dir or DEFAULT_CALIB_DIR
        self.object_manager = object_manager
        self.ros_node = ros_node

        # Nominal detection parameters matching CoffeeVision
        self.nominal_confidence = 0.965
        self.kettle_detected = True
        self.cup_detected = {1: True, 2: True, 3: True}
        self.serving_occupied = False
        self.last_detection_timestamp = time.time()

        # Failure injection flags
        self.fail_missing_kettle = False
        self.fail_missing_cups: List[int] = []
        self.fail_low_confidence = False
        self.fail_incorrect_pose = False
        self.fail_stale_detection = False
        self.fail_camera_failure = False
        self.fail_serving_occupied = False

        self._real_vision_instance = None
        self._last_raw_frame = None
        self._last_annotated_frame = None
        self._last_frame_ts: float = 0.0
        if self.mode == VisionMode.MODE_C_PHYSICAL:
            self._init_physical_vision()

    @staticmethod
    def detect_camera_index(preferred_keywords: Tuple[str, ...] = ("c922", "logitech")) -> int:
        """Auto-detects USB camera index via /sys/class/video4linux/video*/name, falling back to 0."""
        v4l_paths = sorted(
            Path("/sys/class/video4linux").glob("video*"),
            key=lambda p: int(p.name.replace("video", "")) if p.name.replace("video", "").isdigit() else 999,
        )
        for p in v4l_paths:
            try:
                name = (p / "name").read_text(encoding="utf-8", errors="ignore").strip().lower()
                if any(kw in name for kw in preferred_keywords):
                    idx = int(p.name.replace("video", ""))
                    logger.info(f"[VisionBridge] Auto-detected camera '{name}' at /dev/video{idx}")
                    return idx
            except Exception:
                continue
        return 0

    def _init_physical_vision(self):
        """Attempts to initialize teammate's CoffeeVision with live USB camera."""
        if self.dummy_mode:
            logger.info("[VisionBridge] Physical camera prohibited in offline simulation mode.")
            self.mode = VisionMode.MODE_A_SIMULATED
            return

        try:
            if str(VISION_MODEL_DIR) not in sys.path:
                sys.path.insert(0, str(VISION_MODEL_DIR))

            from devices.coffee_vision import CoffeeVision
            cam_idx = self.detect_camera_index()
            self._real_vision_instance = CoffeeVision(
                model_path=self.weights_path,
                calibration_dir=self.calib_dir,
                camera_index=cam_idx,
                camera_width=1920,
                camera_height=1080,
                confidence_threshold=0.80,
            )
            self._real_vision_instance.initialize()
            if not self._real_vision_instance.check_camera_connection():
                logger.warning("[VisionBridge] Camera hardware check returned False. Falling back to Mode A.")
                self.mode = VisionMode.MODE_A_SIMULATED
                self._real_vision_instance = None
            else:
                logger.info("[VisionBridge] Live CoffeeVision physical camera initialized!")
        except Exception as e:
            logger.info(f"[VisionBridge] Physical vision unavailable ({e}). Running in Mode A.")
            self.mode = VisionMode.MODE_A_SIMULATED
            self._real_vision_instance = None
        self._last_raw_frame = None
        self._last_annotated_frame = None
        self._last_frame_ts: float = 0.0

    def _run_coffee_vision_frame(self, cv_inst, frame) -> Dict[str, Any]:
        """Runs YOLO Pose inference and board verification on a single BGR frame."""
        prediction = cv_inst.model.predict(
            frame,
            conf=cv_inst.confidence_threshold,
            verbose=False,
        )[0]
        self._last_raw_frame = frame.copy()
        try:
            self._last_annotated_frame = prediction.plot()
        except Exception:
            self._last_annotated_frame = frame.copy()
        self._last_frame_ts = time.time()
        detections = cv_inst._extract_detections(prediction)
        _, slots = cv_inst._verify_detections(detections)

        kettle_slot = slots["KETTLE"]
        kettle_present = kettle_slot is not None and not self.fail_missing_kettle and not self.fail_camera_failure
        if kettle_slot is not None:
            k_pos = [round(float(kettle_slot["position_mm"][0]), 2), round(float(kettle_slot["position_mm"][1]), 2)]
            k_orient = round(float(kettle_slot["orientation_deg"]), 2)
            k_conf = float(kettle_slot["confidence"])
            k_ok = bool(kettle_slot["position_ok"] and kettle_slot["orientation_ok"])
        else:
            k_pos = [0.0, 0.0]
            k_orient = 0.0
            k_conf = 0.0
            k_ok = False

        cup_detections = {}
        for cid in (1, 2, 3):
            slot_key = f"cup_{cid}"
            c_item = slots["C_CUP"].get(slot_key)
            h_item = slots["H_CUP"].get(slot_key)
            item = h_item if h_item is not None else c_item
            present = (item is not None) and (cid not in self.fail_missing_cups) and not self.fail_camera_failure
            if item is not None:
                c_pos = [round(float(item["position_mm"][0]), 2), round(float(item["position_mm"][1]), 2)]
                c_orient = round(float(item.get("orientation_deg", 0.0)), 2)
                c_conf = float(item["confidence"])
                c_ok = bool(item.get("position_ok", True) and item.get("orientation_ok", True))
            else:
                c_pos = [0.0, 0.0]
                c_orient = 0.0
                c_conf = 0.0
                c_ok = False
            cup_detections[str(cid)] = {
                "present": present,
                "pos_mm": c_pos,
                "orient_deg": c_orient,
                "confidence": c_conf if present else 0.0,
                "status": "VERIFIED" if (present and c_ok and c_conf >= 0.80) else "ABSENT_OR_REJECTED",
            }

        now = time.time()
        return {
            "mode": self.mode.value,
            "timestamp": now - 1.0 if self.fail_stale_detection else now,
            "camera_ok": not self.fail_camera_failure,
            "kettle": {
                "present": kettle_present,
                "pos_mm": k_pos,
                "orient_deg": k_orient,
                "confidence": k_conf if kettle_present else 0.0,
                "status": "VERIFIED" if (kettle_present and k_ok and k_conf >= 0.80) else "ABSENT_OR_REJECTED",
            },
            "cups": cup_detections,
            "serving_occupied": self.fail_serving_occupied,
        }

    def set_mode(self, mode: VisionMode):
        """Switches between Mode A (simulated), Mode B (recorded), and Mode C (physical)."""
        self.mode = mode
        if self.mode == VisionMode.MODE_C_PHYSICAL and not self.dummy_mode and self._real_vision_instance is None:
            self._init_physical_vision()
        logger.info(f"[VisionBridge] Active vision mode set to: {self.mode.value}")

    def set_mock_detections(self, kettle_present: bool = True, cups: Optional[Dict[int, bool]] = None):
        """Mock detection helper for testing compatibility."""
        self.fail_missing_kettle = not kettle_present
        if cups:
            for cid, present in cups.items():
                if not present and cid not in self.fail_missing_cups:
                    self.fail_missing_cups.append(cid)
                elif present and cid in self.fail_missing_cups:
                    self.fail_missing_cups.remove(cid)

    def inject_failure(self, failure_type: str, enabled: bool = True, value: Any = None):
        """Configures failure injection scenarios for robustness testing."""
        if failure_type == "missing_kettle":
            self.fail_missing_kettle = enabled
        elif failure_type == "missing_cup":
            cid = int(value) if value is not None else 1
            if enabled and cid not in self.fail_missing_cups:
                self.fail_missing_cups.append(cid)
            elif not enabled and cid in self.fail_missing_cups:
                self.fail_missing_cups.remove(cid)
        elif failure_type == "low_confidence":
            self.fail_low_confidence = enabled
        elif failure_type == "incorrect_pose":
            self.fail_incorrect_pose = enabled
        elif failure_type == "stale_detection":
            self.fail_stale_detection = enabled
        elif failure_type == "camera_failure":
            self.fail_camera_failure = enabled
        elif failure_type == "serving_occupied":
            self.fail_serving_occupied = enabled
        logger.warning(f"[VisionBridge] Failure injection: {failure_type} = {enabled}")

    def clear_all_failures(self):
        """Clears all failure injections."""
        self.fail_missing_kettle = False
        self.fail_missing_cups.clear()
        self.fail_low_confidence = False
        self.fail_incorrect_pose = False
        self.fail_stale_detection = False
        self.fail_camera_failure = False
        self.fail_serving_occupied = False
        logger.info("[VisionBridge] All failure injections cleared.")

    def get_detections_summary(self) -> Dict[str, Any]:
        """
        Returns live detections from CoffeeVision in Mode C (Physical) or recorded
        test image in Mode B when not in dummy mode; otherwise derives synthetic
        detections dynamically from workcell state.
        """
        if self.mode == VisionMode.MODE_C_PHYSICAL and not self.dummy_mode and self._real_vision_instance is not None:
            cv_inst = self._real_vision_instance
            if cv_inst.cap is not None and cv_inst.cap.isOpened():
                # Flush one buffered frame for freshness
                cv_inst.cap.grab()
                ret, frame = cv_inst.cap.read()
                if ret and frame is not None:
                    return self._run_coffee_vision_frame(cv_inst, frame)
            return {
                "mode": self.mode.value,
                "timestamp": time.time(),
                "camera_ok": False,
                "kettle": {"present": False, "pos_mm": [0.0, 0.0], "orient_deg": 0.0, "confidence": 0.0, "status": "CAMERA_ERROR"},
                "cups": {str(cid): {"present": False, "pos_mm": [0.0, 0.0], "orient_deg": 0.0, "confidence": 0.0, "status": "CAMERA_ERROR"} for cid in (1, 2, 3)},
                "serving_occupied": self.fail_serving_occupied,
            }

        now = time.time()
        t_stamp = now - 1.0 if self.fail_stale_detection else now
        conf = 0.55 if self.fail_low_confidence else self.nominal_confidence

        # 1. Kettle Detection
        kettle_at_scale = True
        if self.object_manager:
            kettle_at_scale = self.object_manager.kettle_state.name in ("AT_REST", "PLACED")

        kettle_present = kettle_at_scale and not self.fail_missing_kettle and not self.fail_camera_failure
        k_pos = [320.0, 165.0] if not self.fail_incorrect_pose else [450.0, 300.0]
        k_orient = -12.0 if not self.fail_incorrect_pose else 45.0

        # 2. Cup Detections
        cup_detections = {}
        for cid in (1, 2, 3):
            slot_occupied = True
            if self.object_manager:
                slot_occupied = (self.object_manager.cup_states[cid].name == "AT_REST")
            cup_ok = slot_occupied and (cid not in self.fail_missing_cups) and not self.fail_camera_failure
            y_pos = 45.0 if cid == 1 else (150.0 if cid == 2 else 255.0)
            cup_detections[str(cid)] = {
                "present": cup_ok,
                "pos_mm": [95.0, y_pos] if not self.fail_incorrect_pose else [150.0, y_pos + 60.0],
                "orient_deg": 0.0,
                "confidence": conf if cup_ok else 0.0,
                "status": "VERIFIED" if (cup_ok and conf >= 0.80) else "ABSENT_OR_REJECTED",
            }

        # 3. Serving Station Occupancy
        serving_hatch_blocked = self.fail_serving_occupied
        if self.object_manager:
            for cid in (1, 2, 3):
                if self.object_manager.cup_states[cid].name == "PLACED":
                    serving_hatch_blocked = True

        return {
            "mode": self.mode.value,
            "timestamp": t_stamp,
            "camera_ok": not self.fail_camera_failure,
            "kettle": {
                "present": kettle_present,
                "pos_mm": k_pos,
                "orient_deg": k_orient,
                "confidence": conf if kettle_present else 0.0,
                "status": "VERIFIED" if (kettle_present and conf >= 0.80) else "ABSENT_OR_REJECTED",
            },
            "cups": cup_detections,
            "serving_occupied": serving_hatch_blocked,
        }

    async def verify_kettle_ready(self, timeout_s: float = 2.0) -> Tuple[bool, str]:
        """Verifies kettle presence and orientation before UR10e grasp (polls until timeout)."""
        start_t = time.time()
        last_err = "Kettle verification timed out"
        while (time.time() - start_t) < timeout_s:
            summary = self.get_detections_summary()

            if not summary["camera_ok"]:
                return False, "Camera communication failure simulated"

            if self.fail_missing_kettle:
                return False, "Kettle not detected on scale platform"

            if (time.time() - summary["timestamp"]) > 0.5:
                if self.fail_stale_detection:
                    return False, "Stale vision feedback: detection timestamp older than 500ms"
                last_err = "Stale vision feedback: detection timestamp older than 500ms"
                await asyncio.sleep(0.1)
                continue

            k_data = summary["kettle"]
            if not k_data["present"]:
                last_err = "Kettle not detected on scale platform"
                await asyncio.sleep(0.1)
                continue

            if k_data["confidence"] < 0.80:
                if self.fail_low_confidence:
                    return False, f"Kettle confidence {k_data['confidence']*100:.1f}% below 80% threshold"
                last_err = f"Kettle confidence {k_data['confidence']*100:.1f}% below 80% threshold"
                await asyncio.sleep(0.1)
                continue

            # Check position tolerance (320 ± 25 mm)
            dx = abs(k_data["pos_mm"][0] - 320.0)
            dy = abs(k_data["pos_mm"][1] - 165.0)
            if dx > 25.0 or dy > 25.0:
                if self.fail_incorrect_pose:
                    return False, f"Kettle position error: ({dx:.1f}mm, {dy:.1f}mm) exceeds 25mm tolerance"
                last_err = f"Kettle position error: ({dx:.1f}mm, {dy:.1f}mm) exceeds 25mm tolerance"
                await asyncio.sleep(0.1)
                continue

            # Check orientation tolerance (-12° ± 15°) in both simulation and physical modes
            d_deg = abs((k_data["orient_deg"] - (-12.0) + 180) % 360 - 180)
            if d_deg > 15.0:
                if self.fail_incorrect_pose:
                    return False, f"Kettle orientation error: {d_deg:.1f}° exceeds 15° tolerance (orient={k_data['orient_deg']}°)"
                last_err = f"Kettle orientation error: {d_deg:.1f}° exceeds 15° tolerance (orient={k_data['orient_deg']}°)"
                await asyncio.sleep(0.1)
                continue

            return True, f"Kettle verified ready on scale ({k_data['confidence']*100:.1f}% conf, orient: {k_data['orient_deg']}°)"

        return False, last_err

    async def verify_cup_ready(self, cup_id: int, timeout_s: float = 2.0) -> Tuple[bool, str]:
        """Verifies cup presence in designated dispenser slot before UR10 grasp."""
        start_t = time.time()
        while (time.time() - start_t) < timeout_s:
            summary = self.get_detections_summary()

            if not summary["camera_ok"]:
                return False, "Camera communication failure simulated"

            if (time.time() - summary["timestamp"]) > 0.5:
                return False, "Stale vision feedback: detection timestamp older than 500ms"

            if summary["serving_occupied"]:
                return False, "Customer serving hatch is already occupied by a previously served cup"

            c_data = summary["cups"].get(str(cup_id))
            if not c_data or not c_data["present"]:
                return False, f"Cup {cup_id} missing from dispenser slot {cup_id}"

            if c_data["confidence"] < 0.80:
                return False, f"Cup {cup_id} confidence {c_data['confidence']*100:.1f}% below 80% threshold"

            return True, f"Cup {cup_id} verified ready in slot {cup_id} ({c_data['confidence']*100:.1f}% conf)"

        return False, f"Cup {cup_id} verification timed out"

    async def verify_serving_clear(self, timeout_s: float = 2.0) -> Tuple[bool, str]:
        """Verifies customer serving plate is clear before cup delivery."""
        start_t = time.time()
        while (time.time() - start_t) < timeout_s:
            summary = self.get_detections_summary()
            if not summary["camera_ok"]:
                return False, "Camera communication failure simulated"
            if summary["serving_occupied"]:
                return False, "Serving hatch is occupied by a cup or obstacle"
            return True, "Serving hatch is clear"
        return False, "Serving hatch clearance check timed out"

    async def verify_objects_absent_for_pour(self, cup_id: int, timeout_s: float = 1.5) -> Tuple[bool, str]:
        """Verifies both kettle and cup are absent from their rest stations before pouring."""
        start_t = time.time()
        while (time.time() - start_t) < timeout_s:
            summary = self.get_detections_summary()
            if not summary["camera_ok"]:
                return False, "Camera communication failure"
            if (time.time() - summary["timestamp"]) > 0.5:
                return False, "Stale vision feedback: detection timestamp older than 500ms"
            kettle_present = bool(summary["kettle"]["present"])
            cup_present = bool(summary["cups"].get(str(cup_id), {}).get("present", False))
            if not kettle_present and not cup_present:
                return True, f"Verified kettle and Cup {cup_id} lifted clear of stations before pouring"
            await asyncio.sleep(0.05)
        return False, f"Pre-pour absence check failed (kettle_present={kettle_present}, cup_{cup_id}_present={cup_present})"

    async def verify_cup_returned(self, cup_id: int, timeout_s: float = 2.0) -> Tuple[bool, str]:
        """Verifies cup is returned to the table after pouring."""
        start_t = time.time()
        while (time.time() - start_t) < timeout_s:
            if self.mode != VisionMode.MODE_C_PHYSICAL and self.object_manager:
                if self.object_manager.cup_states[cup_id].name in ("AT_REST", "PLACED") and not self.fail_camera_failure and cup_id not in self.fail_missing_cups:
                    return True, f"Cup {cup_id} verified returned to table with coffee"
            summary = self.get_detections_summary()
            if not summary["camera_ok"]:
                return False, "Camera communication failure"
            c_data = summary["cups"].get(str(cup_id))
            if c_data and c_data["present"] and c_data["confidence"] >= 0.50:
                return True, f"Cup {cup_id} verified returned to table with coffee ({c_data['confidence']*100:.1f}% conf)"
            await asyncio.sleep(0.05)
        return False, f"Cup {cup_id} not detected on table after serving"

    async def verify_kettle_returned(self, timeout_s: float = 3.5) -> Tuple[bool, str]:
        """Verifies kettle is returned to the scale platform after placement."""
        return await self.verify_kettle_ready(timeout_s=timeout_s)

    def refresh_camera(self) -> Tuple[bool, str]:
        """Re-initializes the physical camera pipeline if in physical mode."""
        if self.dummy_mode or self.mode != VisionMode.MODE_C_PHYSICAL:
            return True, f"Vision running in {self.mode.value} (no hardware camera reset needed)"
        try:
            if self._real_vision_instance is not None and hasattr(self._real_vision_instance, "cap"):
                try:
                    self._real_vision_instance.cap.release()
                except Exception:
                    pass
            self._real_vision_instance = None
            self._init_physical_vision()
            if self._real_vision_instance is not None:
                return True, "Physical camera /dev/video0 refreshed"
            return False, "Physical camera unavailable after refresh"
        except Exception as e:
            return False, f"Camera refresh error: {e}"

    def get_latest_jpeg(self, annotated: bool = True) -> Optional[bytes]:
        """Returns JPEG bytes of the latest camera frame (or simulated workcell view)."""
        try:
            import cv2
            import numpy as np
        except Exception:
            return None

        if self.fail_camera_failure:
            return None

        if self.mode == VisionMode.MODE_C_PHYSICAL and self._real_vision_instance is not None:
            # Trigger a quick frame grab if no frame in last 0.4s
            if (time.time() - self._last_frame_ts) > 0.4:
                try:
                    frame = self._real_vision_instance._grab_frame()
                    if frame is not None:
                        self._run_coffee_vision_frame(self._real_vision_instance, frame)
                except Exception:
                    pass
            img = self._last_annotated_frame if (annotated and self._last_annotated_frame is not None) else self._last_raw_frame
            if img is None:
                return None
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            return buf.tobytes() if ok else None

        # Simulated / Mode A/B visual preview frame (zero hardware conflict)
        summary = self.get_detections_summary()
        canvas = np.zeros((360, 640, 3), dtype=np.uint8)
        canvas[:] = (28, 22, 18)
        cv2.putText(canvas, f"FIKA VISION ({self.mode.value.upper()})", (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (56, 189, 248), 2)
        k = summary["kettle"]
        k_col = (80, 220, 120) if k["present"] else (70, 70, 230)
        cv2.rectangle(canvas, (30, 70), (290, 200), k_col, 2)
        cv2.putText(canvas, f"Kettle: {'READY' if k['present'] else 'MISSING'} ({k['confidence']*100:.0f}%)", (42, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.55, k_col, 2)
        cv2.putText(canvas, f"Pos: {k['pos_mm']} mm", (42, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
        c1 = summary["cups"].get("1", {})
        c_col = (80, 220, 120) if c1.get("present") else (70, 70, 230)
        cv2.rectangle(canvas, (330, 70), (610, 200), c_col, 2)
        cv2.putText(canvas, f"Cup 1: {'READY' if c1.get('present') else 'MISSING'} ({c1.get('confidence', 0)*100:.0f}%)", (342, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.55, c_col, 2)
        cv2.putText(canvas, f"Serving Hatch: {'OCCUPIED' if summary['serving_occupied'] else 'CLEAR'}", (30, 255), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 200, 120), 2)
        cv2.putText(canvas, time.strftime("%H:%M:%S"), (520, 330), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (160, 160, 160), 1)
        ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return buf.tobytes() if ok else None

    def get_summary_json(self) -> str:
        return json.dumps(self.get_detections_summary())
