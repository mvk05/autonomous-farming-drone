#!/usr/bin/env python3
"""Detect crop-stress indicators (yellowing/browning) from the live camera feed
and publish GPS-tagged detections for health_mapper to consume.

Classical-CV Phase 1 (_detect_stress_classical): HSV color thresholding, not
a trained model. detect_stress() is the dispatcher -- it uses a YOLOv8 model
instead when STRESS_MODEL_WEIGHTS_PATH is set to real trained weights,
falling back to the classical detector otherwise (missing path, missing
weights file, or the ultralytics package not installed).

IMPORTANT: no trained weights ship with this codebase, and none are expected
to exist yet -- there is no labeled crop-stress dataset to train on. This is
plumbing only: the swap-in point so a real model can be dropped in later via
one config value, without the capture/publish/tagging code around it
changing. STRESS_MODEL_WEIGHTS_PATH unset (the current default) means every
real deployment today still runs the classical detector, exactly as before.
"""

# Python 3.8 (ROS2 Foxy's default, matching this vehicle's Jetson Nano --
# see HARDWARE.md) evaluates function annotations eagerly and doesn't support
# subscripting builtin generics (list[dict], tuple[...]) at all -- this file
# uses that syntax below, so it needs its evaluation deferred to stay
# importable on 3.8. Everywhere else already supports it as a no-op.
from __future__ import annotations


import asyncio
import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_control.drone_controller import connect_and_prepare

# Path to trained YOLOv8 weights (.pt). Unset/empty by default -- see module
# docstring. Settable via env var so a Jetson deployment can point at a real
# model file without a code change once one exists.
STRESS_MODEL_WEIGHTS_PATH = os.environ.get("DRONE_STRESS_MODEL_WEIGHTS", "")

# YOLO detections below this confidence are discarded, same role as
# MIN_STRESS_AREA_PX for the classical detector (suppress low-quality noise).
YOLO_MIN_CONFIDENCE = 0.4

_yolo_model = None          # lazily loaded, cached -- see _get_yolo_model()
_yolo_load_attempted = False
_yolo_load_warned = False

# Separate mavlink instance from grid_mission.py's 14580, so both nodes can hold
# independent MAVSDK connections to PX4 at once (SITL only tolerates one client
# per instance/port -- see drone_controller.PX4_CONNECTION_URL).
VISION_CONNECTION_URL = "udpout://127.0.0.1:14280"

CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
CAMERA_FRAMERATE = 30

# Rate-limit detection to avoid pegging the Jetson running per-frame CV against
# a full-framerate stream; frames between intervals are still captured/dropped
# to keep the capture buffer fresh, just not processed.
DETECTION_INTERVAL_S = 1.0

# HSV hue is 0-179 in OpenCV. Vegetation mask (saturation/value bounds) excludes
# sky/soil/pavement so only plant matter is classified as healthy vs stressed.
VEGETATION_SATURATION_MIN = 40
VEGETATION_VALUE_MIN = 40
HEALTHY_HUE_RANGE = (35, 85)     # green
STRESSED_HUE_RANGE = (10, 35)    # yellow/brown

MIN_STRESS_AREA_PX = 200


def open_capture(source) -> cv2.VideoCapture:
    """Open a video source for capture.

    `source` is either the live camera GStreamer pipeline string (built by
    build_camera_pipeline()) or, for testing without hardware, a plain file
    path/index -- cv2.VideoCapture accepts both transparently.
    """
    if isinstance(source, str) and "!" in source:
        return cv2.VideoCapture(source, cv2.CAP_GSTREAMER)
    return cv2.VideoCapture(source)


def build_camera_pipeline(width: int = CAMERA_WIDTH, height: int = CAMERA_HEIGHT,
                           framerate: int = CAMERA_FRAMERATE) -> str:
    """GStreamer pipeline for the Arducam IMX219 over the Jetson's Argus CSI stack."""
    return (
        f"nvarguscamerasrc ! "
        f"video/x-raw(memory:NVMM),width={width},height={height},"
        f"framerate={framerate}/1,format=NV12 ! "
        f"nvvidconv ! video/x-raw,format=BGRx ! "
        f"videoconvert ! video/x-raw,format=BGR ! "
        f"appsink drop=true max-buffers=1"
    )


def _get_yolo_model():
    """Lazily load and cache the configured YOLOv8 model, if any. Returns
    None (never raises) if no weights are configured, the file doesn't
    exist, or the ultralytics package isn't installed -- any of those just
    means detect_stress() falls back to the classical detector."""
    global _yolo_model, _yolo_load_attempted, _yolo_load_warned

    if _yolo_model is not None or _yolo_load_attempted:
        return _yolo_model
    _yolo_load_attempted = True

    if not STRESS_MODEL_WEIGHTS_PATH:
        return None
    if not os.path.exists(STRESS_MODEL_WEIGHTS_PATH):
        if not _yolo_load_warned:
            print(f"WARNING: DRONE_STRESS_MODEL_WEIGHTS={STRESS_MODEL_WEIGHTS_PATH!r} "
                  f"does not exist -- falling back to the classical HSV detector.")
            _yolo_load_warned = True
        return None

    try:
        from ultralytics import YOLO
    except ImportError:
        if not _yolo_load_warned:
            print("WARNING: STRESS_MODEL_WEIGHTS_PATH is set but the 'ultralytics' "
                  "package isn't installed (pip install ultralytics) -- falling back "
                  "to the classical HSV detector.")
            _yolo_load_warned = True
        return None

    _yolo_model = YOLO(STRESS_MODEL_WEIGHTS_PATH)
    return _yolo_model


def _detect_stress_yolo(frame: np.ndarray, model) -> list[dict]:
    """Run a loaded YOLOv8 model and adapt its boxes to the same per-region
    dict shape _detect_stress_classical() returns, so health_mapper and
    everything downstream of detect_stress() doesn't need to know which
    detector produced a given detection.

    severity comes from the model's own confidence score, consistent with
    _detect_stress_classical's severity being "how sure is this really
    stressed", not a class label.
    """
    results = model(frame, verbose=False)[0]
    detections = []
    for box in results.boxes:
        confidence = float(box.conf[0])
        if confidence < YOLO_MIN_CONFIDENCE:
            continue
        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
        detections.append({
            "pixel_x": int((x1 + x2) / 2),
            "pixel_y": int((y1 + y2) / 2),
            "area_px": float((x2 - x1) * (y2 - y1)),
            "severity": confidence,
        })
    return detections


def detect_stress(frame: np.ndarray) -> list[dict]:
    """Find stressed regions in a BGR frame -- dispatches to a trained
    YOLOv8 model if STRESS_MODEL_WEIGHTS_PATH is configured and loadable,
    otherwise the classical HSV detector (see module docstring)."""
    model = _get_yolo_model()
    if model is not None:
        return _detect_stress_yolo(frame, model)
    return _detect_stress_classical(frame)


def _detect_stress_classical(frame: np.ndarray) -> list[dict]:
    """Find yellow/brown (stressed) regions within vegetation in a BGR frame.

    Returns one dict per detected region: pixel_x, pixel_y (centroid),
    area_px, and severity (stressed-pixel fraction of the region's bounding box).
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    vegetation_mask = (sat >= VEGETATION_SATURATION_MIN) & (val >= VEGETATION_VALUE_MIN)
    stressed_mask = (
        vegetation_mask
        & (hue >= STRESSED_HUE_RANGE[0]) & (hue < STRESSED_HUE_RANGE[1])
    ).astype(np.uint8) * 255

    contours, _ = cv2.findContours(stressed_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    detections = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_STRESS_AREA_PX:
            continue

        x, y, w, h = cv2.boundingRect(contour)
        bbox_mask = stressed_mask[y:y + h, x:x + w]
        severity = float(np.count_nonzero(bbox_mask)) / float(bbox_mask.size)

        moments = cv2.moments(contour)
        centroid_x = int(moments["m10"] / moments["m00"])
        centroid_y = int(moments["m01"] / moments["m00"])

        detections.append({
            "pixel_x": centroid_x,
            "pixel_y": centroid_y,
            "area_px": float(area),
            "severity": severity,
        })

    return detections


class VisionDetectorNode(Node):
    """Captures frames, runs detect_stress(), and publishes GPS-tagged results."""

    def __init__(self):
        super().__init__('vision_detector')
        self.get_logger().info("Vision detector node started.")
        self.publisher = self.create_publisher(String, '/vision_detector/detections', 10)

        self._latest_position = None
        self._telemetry_thread = threading.Thread(
            target=self._run_telemetry_loop, daemon=True,
        )
        self._telemetry_thread.start()

    def _run_telemetry_loop(self):
        asyncio.run(self._telemetry_main())

    async def _telemetry_main(self):
        drone = await connect_and_prepare(self, VISION_CONNECTION_URL)
        async for position in drone.telemetry.position():
            self._latest_position = {
                "lat": position.latitude_deg,
                "lon": position.longitude_deg,
                "relative_altitude_m": position.relative_altitude_m,
            }

    def publish_detection(self, detection: dict) -> None:
        payload = dict(detection)
        payload["timestamp"] = time.time()
        payload["position"] = self._latest_position
        msg = String()
        msg.data = json.dumps(payload)
        self.publisher.publish(msg)
        self.get_logger().info(f"Detection: {msg.data}")

    def run_capture_loop(self, source) -> None:
        capture = open_capture(source)
        if not capture.isOpened():
            self.get_logger().error(f"Could not open video source: {source}")
            return

        last_detection_time = 0.0
        try:
            while rclpy.ok():
                ret, frame = capture.read()
                if not ret:
                    self.get_logger().warn("Frame read failed, retrying...", throttle_duration_sec=5.0)
                    time.sleep(0.5)
                    continue

                now = time.time()
                if now - last_detection_time >= DETECTION_INTERVAL_S:
                    last_detection_time = now
                    for detection in detect_stress(frame):
                        self.publish_detection(detection)

                rclpy.spin_once(self, timeout_sec=0)
        finally:
            capture.release()


def main(args=None):
    rclpy.init(args=args)
    node = VisionDetectorNode()

    try:
        node.run_capture_loop(build_camera_pipeline())
    except KeyboardInterrupt:
        node.get_logger().warn("Vision detector interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
