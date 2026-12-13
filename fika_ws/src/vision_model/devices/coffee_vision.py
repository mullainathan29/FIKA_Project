"""
Coffee scene vision module.

The public API is CoffeeVision.run_verification().
It returns fixed-slot verification vectors:
    KETTLE: [value]
    C_CUP:  [cup_1, cup_2]
    H_CUP:  [cup_1, cup_2]

A value is 1 only when the corresponding fixed target is satisfied.
C_CUP checks position. H_CUP and KETTLE check position AND orientation.
"""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from ultralytics import YOLO


class CoffeeVision:
    # ---------------------------------------------------------
    # Configuration copied from the validated offline notebook
    # ---------------------------------------------------------

    FIXED_CUP_POSITIONS_MM = {
        "cup_1": (95.0, 45.0),
        "cup_2": (95.0, 150.0),
    }
    CUP_POSITION_TOLERANCE_MM = 35.0
    CUP_TARGET_RADIUS_MM = 30.0

    FIXED_KETTLE_POSITION_MM = (320.0, 165.0)
    KETTLE_POSITION_TOLERANCE_MM = 25.0
    FIXED_KETTLE_ORIENTATION_DEG = (-12.0) % 360.0
    KETTLE_ORIENTATION_TOLERANCE_DEG = 10.0
    KETTLE_ORIENTATION_VECTOR_LENGTH_MM = 50.0
    KETTLE_TARGET_RADIUS_MM = 68.0

    FIXED_H_CUP_ORIENTATION_DEG = 0.0
    H_CUP_ORIENTATION_TOLERANCE_DEG = 10.0
    H_CUP_TARGET_RADIUS_MM = 25.0

    OK_COLOR_BGR = (0, 255, 0)
    NOK_COLOR_BGR = (150, 150, 150)
    TARGET_CUP_COLOR_BGR = (0, 255, 255)
    TARGET_KETTLE_COLOR_BGR = (255, 0, 255)

    KEYPOINT_RADIUS = 4
    TARGET_MARKER_RADIUS = 6
    TARGET_LINE_THICKNESS = 1
    DETECTED_LINE_THICKNESS = 1
    ARROW_THICKNESS = 1
    ARROW_TIP_LENGTH = 0.15
    LABEL_FONT = cv2.FONT_HERSHEY_SIMPLEX
    LABEL_SCALE = 0.5
    LABEL_THICKNESS = 1
    STATUS_LABEL_SCALE = 0.5
    STATUS_LABEL_THICKNESS = 1
    STATUS_LABEL_MARGIN_PX = 24

    # YOLO keypoint indices from the offline notebook
    CUP_POSITION_KEYPOINT = 0
    H_CUP_POSITION_KEYPOINT = 2
    H_CUP_ORIENTATION_KEYPOINT_0 = 0
    H_CUP_ORIENTATION_KEYPOINT_1 = 1
    KETTLE_POSITION_KEYPOINT = 2
    KETTLE_ORIENTATION_KEYPOINT_0 = 0
    KETTLE_ORIENTATION_KEYPOINT_1 = 1

    def __init__(
        self,
        model_path: str | Path,
        calibration_dir: str | Path,
        camera_index: int = 0,
        camera_width: int = 1920,
        camera_height: int = 1080,
        confidence_threshold: float = 0.80,
        window_name: str = "Coffee Vision - Live Verification",
    ) -> None:
        self.model_path = Path(model_path).expanduser()
        self.calibration_dir = Path(calibration_dir).expanduser()
        self.camera_index = camera_index
        self.camera_width = camera_width
        self.camera_height = camera_height
        self.confidence_threshold = confidence_threshold
        self.window_name = window_name

        self.model = None
        self.cap = None
        self.homography = None
        self.pixels_per_mm = None
        self.rectified_width_px = None
        self.rectified_height_px = None
        self._initialized = False

    # ---------------------------------------------------------
    # Initialization and resource management
    # ---------------------------------------------------------

    def initialize(self) -> None:
        """Load model and calibration, then open the camera."""
        if self._initialized:
            return

        if not self.model_path.is_file():
            raise FileNotFoundError(f"YOLO model not found: {self.model_path}")

        homography_path = self.calibration_dir / "homography.npy"
        config_path = self.calibration_dir / "calibration_config.json"

        if not homography_path.is_file():
            raise FileNotFoundError(f"Homography not found: {homography_path}")
        if not config_path.is_file():
            raise FileNotFoundError(f"Calibration config not found: {config_path}")

        self.homography = np.load(homography_path)
        with config_path.open("r", encoding="utf-8") as file:
            calibration = json.load(file)

        self.pixels_per_mm = float(calibration["pixels_per_mm"])
        self.rectified_width_px = int(calibration["output_width"])
        self.rectified_height_px = int(calibration["output_height"])

        self.model = YOLO(str(self.model_path))

        self.cap = cv2.VideoCapture(self.camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.camera_width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.camera_height)

        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            raise RuntimeError(
                f"Could not open camera index {self.camera_index}. "
                "Check usbipd/WSL and /dev/video*."
            )

        self._initialized = True

        print("CoffeeVision initialized")
        print(f"Model: {self.model_path}")
        print(f"Camera: index={self.camera_index}")
        print(f"Model classes: {self.model.names}")
        print(
            f"Calibration output: "
            f"{self.rectified_width_px} x {self.rectified_height_px}"
        )

    def check_camera_connection(self) -> bool:
        """Check that the camera is open and can provide a frame."""

        if self.cap is None or not self.cap.isOpened():
            return False

        ret, frame = self.cap.read()

        return ret and frame is not None

    def close(self) -> None:
        """Release camera and close the OpenCV window."""
        if self.cap is not None:
            self.cap.release()
            self.cap = None

        try:
            cv2.destroyWindow(self.window_name)
            cv2.destroyAllWindows()
        except cv2.error:
            pass

        self._initialized = False

    def __enter__(self) -> "CoffeeVision":
        self.initialize()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    # ---------------------------------------------------------
    # Geometry helpers
    # ---------------------------------------------------------

    def _project_point(self, point_px):
        point = np.array(
            [[[float(point_px[0]), float(point_px[1])]]],
            dtype=np.float32,
        )
        projected = cv2.perspectiveTransform(point, self.homography)
        x_rect_px = float(projected[0, 0, 0])
        y_rect_px = float(projected[0, 0, 1])
        x_mm = x_rect_px / self.pixels_per_mm
        y_mm = y_rect_px / self.pixels_per_mm
        return (x_mm, y_mm), (x_rect_px, y_rect_px)

    @staticmethod
    def _angular_difference(angle_1, angle_2):
        return abs(((angle_1 - angle_2 + 180.0) % 360.0) - 180.0)

    @staticmethod
    def _orientation_angle(point_1, point_0):
        x1, y1 = point_1
        x0, y0 = point_0
        return float(np.degrees(np.arctan2(-(y0 - y1), x0 - x1)) % 360.0)

    @staticmethod
    def _distance(position_a, position_b):
        return float(np.linalg.norm(
            np.asarray(position_a, dtype=float)
            - np.asarray(position_b, dtype=float)
        ))

    def _mm_to_pixel(self, position_mm):
        return (
            int(round(position_mm[0] * self.pixels_per_mm)),
            int(round(position_mm[1] * self.pixels_per_mm)),
        )

    # ---------------------------------------------------------
    # Detection and target assignment
    # ---------------------------------------------------------

    @staticmethod
    def _class_kind(class_name: str) -> str | None:
        name = class_name.lower()
        if "h_cup" in name or "h-cup" in name:
            return "H_CUP"
        if "kettle" in name:
            return "KETTLE"
        if "c_cup" in name or "cup" in name:
            return "C_CUP"
        return None

    def _extract_detections(self, result):
        detections = {"KETTLE": [], "C_CUP": [], "H_CUP": []}

        if result.boxes is None or result.keypoints is None:
            return detections

        for detection_index, box in enumerate(result.boxes):
            class_id = int(box.cls[0])
            class_name = str(self.model.names[class_id])
            kind = self._class_kind(class_name)
            if kind is None:
                continue

            keypoints = result.keypoints.xy[detection_index].cpu().numpy()
            if keypoints is None or len(keypoints) < 3:
                continue

            def project_kp(index):
                x, y = float(keypoints[index][0]), float(keypoints[index][1])
                if x <= 0 or y <= 0:
                    return None
                position_mm, rectified_px = self._project_point((x, y))
                return {
                    "original_px": (x, y),
                    "rectified_px": rectified_px,
                    "position_mm": position_mm,
                }

            if kind == "C_CUP":
                kp = project_kp(self.CUP_POSITION_KEYPOINT)
                if kp is None:
                    continue
                detections[kind].append({
                    "confidence": float(box.conf[0]),
                    "position_mm": kp["position_mm"],
                    "position_px": kp["rectified_px"],
                })

            elif kind == "H_CUP":
                pos_kp = project_kp(self.H_CUP_POSITION_KEYPOINT)
                kp0 = project_kp(self.H_CUP_ORIENTATION_KEYPOINT_0)
                kp1 = project_kp(self.H_CUP_ORIENTATION_KEYPOINT_1)
                if pos_kp is None or kp0 is None or kp1 is None:
                    continue

                angle = self._orientation_angle(
                    kp1["position_mm"], kp0["position_mm"]
                )
                detections[kind].append({
                    "confidence": float(box.conf[0]),
                    "position_mm": pos_kp["position_mm"],
                    "position_px": pos_kp["rectified_px"],
                    "orientation_deg": angle,
                    "orientation_points_px": (
                        kp1["rectified_px"], kp0["rectified_px"]
                    ),
                })

            elif kind == "KETTLE":
                pos_kp = project_kp(self.KETTLE_POSITION_KEYPOINT)
                kp0 = project_kp(self.KETTLE_ORIENTATION_KEYPOINT_0)
                kp1 = project_kp(self.KETTLE_ORIENTATION_KEYPOINT_1)
                if pos_kp is None or kp0 is None or kp1 is None:
                    continue

                angle = self._orientation_angle(
                    kp1["position_mm"], kp0["position_mm"]
                )
                detections[kind].append({
                    "confidence": float(box.conf[0]),
                    "position_mm": pos_kp["position_mm"],
                    "position_px": pos_kp["rectified_px"],
                    "orientation_deg": angle,
                    "orientation_points_px": (
                        kp1["rectified_px"], kp0["rectified_px"]
                    ),
                })

        return detections

    def _assign_fixed_slots(self, candidates, targets, position_tolerance):
        """
        One-to-one greedy assignment: a candidate can occupy at most one
        fixed target, and a fixed target can receive at most one candidate.
        Among candidates within tolerance, the smallest position error wins.
        """
        slots = {name: None for name in targets}
        possible = []

        for candidate_index, candidate in enumerate(candidates):
            for target_name, target_position in targets.items():
                error = self._distance(candidate["position_mm"], target_position)
                if error <= position_tolerance:
                    possible.append((error, -candidate["confidence"],
                                     candidate_index, target_name))

        possible.sort()
        used_candidates = set()
        used_targets = set()

        for error, _, candidate_index, target_name in possible:
            if candidate_index in used_candidates or target_name in used_targets:
                continue
            candidate = dict(candidates[candidate_index])
            candidate["target_name"] = target_name
            candidate["position_error_mm"] = error
            candidate["position_ok"] = True
            slots[target_name] = candidate
            used_candidates.add(candidate_index)
            used_targets.add(target_name)

        return slots

    def _verify_detections(self, detections):
        cup_slots = self._assign_fixed_slots(
            detections["C_CUP"],
            self.FIXED_CUP_POSITIONS_MM,
            self.CUP_POSITION_TOLERANCE_MM,
        )
        h_cup_slots = self._assign_fixed_slots(
            detections["H_CUP"],
            self.FIXED_CUP_POSITIONS_MM,
            self.CUP_POSITION_TOLERANCE_MM,
        )

        # C_CUP: slot value is 1 when a C_CUP occupies that fixed position.
        c_cup_vector = [
            int(cup_slots[name] is not None)
            for name in self.FIXED_CUP_POSITIONS_MM
        ]

        # H_CUP: slot value requires both position assignment and orientation.
        h_cup_vector = []
        for name in self.FIXED_CUP_POSITIONS_MM:
            item = h_cup_slots[name]
            if item is None:
                h_cup_vector.append(0)
                continue
            angle_error = self._angular_difference(
                item["orientation_deg"],
                self.FIXED_H_CUP_ORIENTATION_DEG,
            )
            item["orientation_error_deg"] = angle_error
            item["orientation_ok"] = (
                angle_error <= self.H_CUP_ORIENTATION_TOLERANCE_DEG
            )
            h_cup_vector.append(int(item["orientation_ok"]))

        # KETTLE: one fixed object; select the candidate closest to its target.
        kettle_vector = [0]
        kettle_selected = None
        if detections["KETTLE"]:
            ranked = sorted(
                detections["KETTLE"],
                key=lambda item: (
                    self._distance(
                        item["position_mm"], self.FIXED_KETTLE_POSITION_MM
                    ),
                    -item["confidence"],
                ),
            )
            candidate = ranked[0]
            position_error = self._distance(
                candidate["position_mm"], self.FIXED_KETTLE_POSITION_MM
            )
            angle_error = self._angular_difference(
                candidate["orientation_deg"],
                self.FIXED_KETTLE_ORIENTATION_DEG,
            )
            candidate = dict(candidate)
            candidate["position_error_mm"] = position_error
            candidate["orientation_error_deg"] = angle_error
            candidate["position_ok"] = (
                position_error <= self.KETTLE_POSITION_TOLERANCE_MM
            )
            candidate["orientation_ok"] = (
                angle_error <= self.KETTLE_ORIENTATION_TOLERANCE_DEG
            )
            kettle_selected = candidate
            kettle_vector = [int(
                candidate["position_ok"] and candidate["orientation_ok"]
            )]

        return {
            "KETTLE": kettle_vector,
            "C_CUP": c_cup_vector,
            "H_CUP": h_cup_vector,
        }, {
            "KETTLE": kettle_selected,
            "C_CUP": cup_slots,
            "H_CUP": h_cup_slots,
        }

    # ---------------------------------------------------------
    # Visualization
    # ---------------------------------------------------------

    def _status_color(self, is_ok):
        return self.OK_COLOR_BGR if bool(is_ok) else self.NOK_COLOR_BGR

    def _draw_label(self, image, label, center, radius, color):
        (text_width, text_height), baseline = cv2.getTextSize(
            label, self.LABEL_FONT, self.STATUS_LABEL_SCALE,
            self.STATUS_LABEL_THICKNESS
        )
        x = int(center[0] - text_width // 2)
        y = int(center[1] + radius + self.STATUS_LABEL_MARGIN_PX + text_height)
        if y + baseline >= image.shape[0] - 4:
            y = int(center[1] - radius - self.STATUS_LABEL_MARGIN_PX)
        x = max(4, min(x, image.shape[1] - text_width - 4))
        y = max(text_height + 4, min(y, image.shape[0] - baseline - 4))
        cv2.putText(
            image, label, (x, y), self.LABEL_FONT,
            self.STATUS_LABEL_SCALE, color, self.STATUS_LABEL_THICKNESS,
            cv2.LINE_AA
        )

    def _draw_frame(self, frame, slots, detections):
        rectified = cv2.warpPerspective(
            frame, self.homography,
            (self.rectified_width_px, self.rectified_height_px)
        )
        visual = rectified.copy()

        # Fixed C_CUP / H_CUP positions and tolerance circles.
        cup_tolerance_px = int(
            self.CUP_POSITION_TOLERANCE_MM * self.pixels_per_mm
        )
        for target_name, target_mm in self.FIXED_CUP_POSITIONS_MM.items():
            target_px = self._mm_to_pixel(target_mm)
            cv2.drawMarker(
                visual, target_px, self.TARGET_CUP_COLOR_BGR,
                cv2.MARKER_CROSS, 14, self.TARGET_LINE_THICKNESS,
                cv2.LINE_AA
            )
            cv2.circle(
                visual, target_px, cup_tolerance_px,
                self.TARGET_CUP_COLOR_BGR, self.TARGET_LINE_THICKNESS
            )
            cv2.putText(
                visual, target_name.upper(), (target_px[0] + 8, target_px[1] - 8),
                self.LABEL_FONT, 0.4, self.TARGET_CUP_COLOR_BGR, 1, cv2.LINE_AA
            )

        # C_CUP detections assigned to fixed slots.
        cup_radius = int(self.CUP_TARGET_RADIUS_MM * self.pixels_per_mm)
        for target_name, item in slots["C_CUP"].items():
            if item is None:
                continue
            center = tuple(int(round(v)) for v in item["position_px"])
            color = self._status_color(True)
            cv2.circle(visual, center, cup_radius, color, self.DETECTED_LINE_THICKNESS)
            cv2.circle(visual, center, self.KEYPOINT_RADIUS, color, -1, cv2.LINE_AA)
            slot_number = list(self.FIXED_CUP_POSITIONS_MM).index(target_name) + 1
            self._draw_label(
                visual, f"CUP {slot_number} OK", center, cup_radius, color
            )

        # H_CUP: position circle/center indicate position; orientation
        # keypoints and arrow indicate orientation; label indicates both.
        h_radius = int(self.H_CUP_TARGET_RADIUS_MM * self.pixels_per_mm)
        for target_name, item in slots["H_CUP"].items():
            if item is None:
                continue
            center = tuple(int(round(v)) for v in item["position_px"])
            pos_color = self._status_color(True)
            orient_color = self._status_color(item["orientation_ok"])
            cv2.circle(visual, center, h_radius, pos_color, self.DETECTED_LINE_THICKNESS)
            cv2.circle(visual, center, self.KEYPOINT_RADIUS, pos_color, -1, cv2.LINE_AA)
            p1, p0 = item["orientation_points_px"]
            p1 = tuple(int(round(v)) for v in p1)
            p0 = tuple(int(round(v)) for v in p0)
            cv2.circle(visual, p1, self.KEYPOINT_RADIUS, orient_color, -1, cv2.LINE_AA)
            cv2.circle(visual, p0, self.KEYPOINT_RADIUS, orient_color, -1, cv2.LINE_AA)
            cv2.arrowedLine(
                visual, p1, p0, orient_color, self.ARROW_THICKNESS,
                cv2.LINE_AA, tipLength=self.ARROW_TIP_LENGTH
            )
            slot_number = list(self.FIXED_CUP_POSITIONS_MM).index(target_name) + 1
            overall_ok = bool(item["orientation_ok"])
            self._draw_label(
                visual,
                f"H_CUP {slot_number} {'OK' if overall_ok else 'NOK'}",
                center, h_radius, self._status_color(overall_ok)
            )

        # Kettle target position and reference orientation.
        kettle_target_px = self._mm_to_pixel(self.FIXED_KETTLE_POSITION_MM)
        kettle_tol_px = int(
            self.KETTLE_POSITION_TOLERANCE_MM * self.pixels_per_mm
        )
        cv2.circle(
            visual, kettle_target_px, kettle_tol_px,
            self.TARGET_KETTLE_COLOR_BGR, self.TARGET_LINE_THICKNESS
        )
        cv2.drawMarker(
            visual, kettle_target_px, self.TARGET_KETTLE_COLOR_BGR,
            cv2.MARKER_CROSS, 14, self.TARGET_LINE_THICKNESS, cv2.LINE_AA
        )
        angle_rad = np.deg2rad(self.FIXED_KETTLE_ORIENTATION_DEG)
        length_px = int(
            self.KETTLE_ORIENTATION_VECTOR_LENGTH_MM * self.pixels_per_mm
        )
        end = (
            int(kettle_target_px[0] + length_px * np.cos(angle_rad)),
            int(kettle_target_px[1] - length_px * np.sin(angle_rad)),
        )
        cv2.arrowedLine(
            visual, kettle_target_px, end, self.TARGET_KETTLE_COLOR_BGR,
            self.ARROW_THICKNESS, cv2.LINE_AA,
            tipLength=self.ARROW_TIP_LENGTH
        )

        kettle = slots["KETTLE"]
        if kettle is not None:
            center = tuple(int(round(v)) for v in kettle["position_px"])
            pos_color = self._status_color(kettle["position_ok"])
            orient_color = self._status_color(kettle["orientation_ok"])
            radius = int(self.KETTLE_TARGET_RADIUS_MM * self.pixels_per_mm)
            cv2.circle(visual, center, radius, pos_color, self.DETECTED_LINE_THICKNESS)
            cv2.circle(visual, center, self.KEYPOINT_RADIUS, pos_color, -1, cv2.LINE_AA)
            p1, p0 = kettle["orientation_points_px"]
            p1 = tuple(int(round(v)) for v in p1)
            p0 = tuple(int(round(v)) for v in p0)
            cv2.circle(visual, p1, self.KEYPOINT_RADIUS, orient_color, -1, cv2.LINE_AA)
            cv2.circle(visual, p0, self.KEYPOINT_RADIUS, orient_color, -1, cv2.LINE_AA)
            cv2.arrowedLine(
                visual, p1, p0, orient_color, self.ARROW_THICKNESS,
                cv2.LINE_AA, tipLength=self.ARROW_TIP_LENGTH
            )
            overall = bool(kettle["position_ok"] and kettle["orientation_ok"])
            self._draw_label(
                visual, f"KETTLE {'OK' if overall else 'NOK'}",
                center, radius, self._status_color(overall)
            )
        
        # Show verification vectors at the bottom-left of the image.
        overlay_lines = [
            f"Kettle: {self._last_verification['KETTLE']}",
            f"C cups: {self._last_verification['C_CUP']}",
            f"H cups: {self._last_verification['H_CUP']}",
            f"Attempt: {self._attempt_number}",
        ]

        line_spacing = 24
        bottom_margin = 18

        for i, line in enumerate(overlay_lines):
            y = (visual.shape[0] - bottom_margin - (len(overlay_lines) - 1 - i) * line_spacing)

            cv2.putText(visual,
                line,
                (12, y),
                self.LABEL_FONT,
                0.55,
                (0, 0, 0),
                1,
                cv2.LINE_AA)


        return visual

    # ---------------------------------------------------------
    # Public verification API
    # ---------------------------------------------------------

    def run_verification(
        self,
        max_attempts: int = 10,
        verification_interval_s: float = 0.5,
        show_window: bool = True,
        stop_on_success: bool = True,
    ) -> dict[str, Any]:
        """
        Run up to max_attempts verification samples.

        Success condition for this first integration test:
          - KETTLE[0] == 1, AND
          - C_CUP[0] == 1 OR H_CUP[0] == 1.

        The preview remains live between verification samples. Press Q to stop.
        """
        if not self._initialized:
            self.initialize()
        if max_attempts < 1:
            raise ValueError("max_attempts must be at least 1")
        if verification_interval_s < 0:
            raise ValueError("verification_interval_s cannot be negative")

        self._attempt_number = 0
        self._last_verification = {
            "KETTLE": [0],
            "C_CUP": [0] * len(self.FIXED_CUP_POSITIONS_MM),
            "H_CUP": [0] * len(self.FIXED_CUP_POSITIONS_MM),
        }

        reason = "MAX_ATTEMPTS_REACHED"
        success = False
        last_visual = None
        last_frame = None
        next_verification_time = 0.0

        if show_window:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)

            cv2.resizeWindow(self.window_name, 1400, 900)

        try:
            while self._attempt_number < max_attempts:
                ret, frame = self.cap.read()
                if not ret or frame is None:
                    reason = "CAMERA_READ_FAILED"
                    break

                last_frame = frame

                now = time.monotonic()
                verification_ran = False

                if now >= next_verification_time:
                    verification_ran = True
                    self._attempt_number += 1

                    prediction = self.model.predict(
                        frame,
                        conf=self.confidence_threshold,
                        verbose=False,
                    )[0]

                    detections = self._extract_detections(prediction)
                    verification, slots = self._verify_detections(detections)
                    self._last_verification = verification

                    last_visual = self._draw_frame(frame, slots, detections)
                    next_verification_time = now + verification_interval_s

                    kettle_ok = verification["KETTLE"][0] == 1
                    first_c_cup_ok = verification["C_CUP"][0] == 1
                    first_h_cup_ok = verification["H_CUP"][0] == 1

                    success = kettle_ok and (first_c_cup_ok or first_h_cup_ok)

                    print(
                        f"Attempt {self._attempt_number}/{max_attempts} | "
                        f"KETTLE={verification['KETTLE']} | "
                        f"C_CUP={verification['C_CUP']} | "
                        f"H_CUP={verification['H_CUP']} | "
                        f"success={success}"
                    )

                    if success and stop_on_success:
                        reason = "SUCCESS"
                        if show_window and last_visual is not None:
                            cv2.imshow(self.window_name, last_visual)
                            cv2.waitKey(1)
                        break

                # Show the annotated rectified frame on verification samples.
                # Between samples, keep displaying the newest live camera frame.
                if show_window:
                    display_frame = last_visual if verification_ran else frame
                    cv2.imshow(self.window_name, display_frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key == ord("q"):
                        reason = "USER_QUIT"
                        break

            if self._attempt_number >= max_attempts and not success:
                reason = "MAX_ATTEMPTS_REACHED"

        finally:
            if show_window:
                cv2.destroyWindow(self.window_name)

        return {
            "VERIFICATION": {
                "KETTLE": list(self._last_verification["KETTLE"]),
                "C_CUP": list(self._last_verification["C_CUP"]),
                "H_CUP": list(self._last_verification["H_CUP"]),
            },
            "success": bool(success),
            "attempts": int(self._attempt_number),
            "reason": reason,
        }
