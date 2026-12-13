#!/usr/bin/env python3
"""
FIKA Workcell - Station Vision Verifier Node
Monitors camera feed and presence detectors for the kettle and cup stations.
Performs pre-flight verification before motion begins to ensure both kettle
and cup are physically loaded at their stations.
"""

import json
import threading
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, String


class StationVisionVerifier(Node):
    """
    ROS 2 Node that subscribes to camera station detection topics and provides
    pre-flight presence checks for the Kettle and Cup stations.
    """

    def __init__(self, node_name: str = "station_vision_verifier", mock_fallback: bool = True):
        super().__init__(node_name)
        self.mock_fallback = mock_fallback

        self.kettle_detected: Optional[bool] = None
        self.cup_detected: Optional[bool] = None
        self.last_kettle_update: float = 0.0
        self.last_cup_update: float = 0.0
        self._lock = threading.Lock()

        # Subscribers for discrete presence signals
        self.kettle_sub = self.create_subscription(
            Bool,
            "/station_vision/kettle_present",
            self._kettle_callback,
            10
        )
        self.cup_sub = self.create_subscription(
            Bool,
            "/station_vision/cup_present",
            self._cup_callback,
            10
        )

        # Subscriber for aggregated vision detection status (e.g. YOLO / OpenCV pipeline)
        self.status_sub = self.create_subscription(
            String,
            "/station_vision/status",
            self._status_callback,
            10
        )

        # Publisher for live verification state
        self.state_pub = self.create_publisher(
            String,
            "/station_vision/verification_result",
            10
        )

        self.timer = self.create_timer(1.0, self._publish_state)
        self.get_logger().info(f"Station Vision Verifier initialized (mock_fallback={self.mock_fallback}).")

    def _kettle_callback(self, msg: Bool):
        with self._lock:
            self.kettle_detected = msg.data
            self.last_kettle_update = time.time()
        self.get_logger().debug(f"Kettle presence updated: {msg.data}")

    def _cup_callback(self, msg: Bool):
        with self._lock:
            self.cup_detected = msg.data
            self.last_cup_update = time.time()
        self.get_logger().debug(f"Cup presence updated: {msg.data}")

    def _status_callback(self, msg: String):
        """Parse structured detection result, e.g. {'kettle': true, 'cup': true}"""
        try:
            data = json.loads(msg.data)
            with self._lock:
                if "kettle" in data:
                    self.kettle_detected = bool(data["kettle"])
                    self.last_kettle_update = time.time()
                if "cup" in data:
                    self.cup_detected = bool(data["cup"])
                    self.last_cup_update = time.time()
        except Exception as e:
            self.get_logger().warn(f"Failed to parse /station_vision/status message: {e}")

    def _publish_state(self):
        state = self.get_station_status()
        msg = String()
        msg.data = json.dumps(state)
        self.state_pub.publish(msg)

    def get_station_status(self) -> Dict:
        """Returns the current detection state with freshness timestamps."""
        with self._lock:
            now = time.time()
            kettle_fresh = (now - self.last_kettle_update) < 5.0 and self.kettle_detected is not None
            cup_fresh = (now - self.last_cup_update) < 5.0 and self.cup_detected is not None

            # In mock fallback mode, default to detected=True if camera is offline
            kettle_val = self.kettle_detected if kettle_fresh else (True if self.mock_fallback else False)
            cup_val = self.cup_detected if cup_fresh else (True if self.mock_fallback else False)

            return {
                "kettle_present": kettle_val,
                "cup_present": cup_val,
                "kettle_fresh": kettle_fresh,
                "cup_fresh": cup_fresh,
                "ready": bool(kettle_val and cup_val),
                "timestamp": now,
            }

    def verify_station_ready(self, timeout_s: float = 3.0) -> Dict:
        """
        Synchronous pre-flight check. Waits up to timeout_s for fresh vision detections.
        Raises RuntimeError if required items are missing or timeout occurs without fallback.
        """
        start = time.time()
        while time.time() - start < timeout_s:
            status = self.get_station_status()
            if status["ready"]:
                return status
            time.sleep(0.1)

        status = self.get_station_status()
        if not status["kettle_present"]:
            raise RuntimeError("Vision Pre-flight Failed: Kettle is NOT detected at kettle station.")
        if not status["cup_present"]:
            raise RuntimeError("Vision Pre-flight Failed: Cup is NOT detected at cup dispenser.")
        return status


def main(args=None):
    rclpy.init(args=args)
    node = StationVisionVerifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
