#!/usr/bin/env python3
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from mediapipe_revo3_input.canonical_jsonl import canonical_to_dict
from mediapipe_revo3_input.hand_geometry import (
    FeatureCalibration,
    FeatureFilter,
    GeometryConfig,
    GeometryError,
    extract_geometry,
    landmarks_to_numpy,
)
from mediapipe_revo3_input.message_builder import build_canonical_message, build_stale_message
from mediapipe_revo3_input.tracking import TrackingLossPolicy, require_single_hand_count
from revo3_retarget_msgs.msg import CanonicalHandState


class JsonlRecorder:
    def __init__(self, path: Path, overwrite: bool) -> None:
        if path.exists() and not overwrite:
            raise FileExistsError(f"refusing to overwrite recording: {path}")
        path.parent.mkdir(parents=True, exist_ok=True)
        self._handle = path.open("w", encoding="utf-8")
        self._handle.write(json.dumps({
            "type": "metadata",
            "schema_version": 1,
            "source": "mediapipe",
            "created_unix": time.time(),
            "raw_world_landmarks": "meters; recorded for debug only",
        }, ensure_ascii=False, separators=(",", ":")) + "\n")
        self._handle.flush()

    def write(self, message: CanonicalHandState, timestamp_ns: int, raw_landmarks: np.ndarray | None, label: str) -> None:
        record: dict[str, object] = {
            "type": "frame",
            "label": label,
            "timestamp_monotonic_ns": int(timestamp_ns),
            "canonical": canonical_to_dict(message),
        }
        if raw_landmarks is not None:
            record["raw_world_landmarks"] = [[float(value) for value in row] for row in raw_landmarks]
        self._handle.write(json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n")
        self._handle.flush()

    def close(self) -> None:
        self._handle.close()


class MediapipeRevo3InputNode(Node):
    def __init__(self) -> None:
        super().__init__("mediapipe_revo3_input")
        self.source = self._string("source", "mediapipe")
        self.expected_side = self._string("expected_side", "right").lower()
        if self.expected_side != "right":
            raise ValueError("the MVP accepts expected_side=right only")
        self.canonical_topic = self._string("canonical_topic", "/revo3_retarget/canonical_hand_state")
        self.status_topic = self._string("status_topic", "/revo3_retarget/mediapipe_status")
        self.camera_index = int(self.declare_parameter("camera_index", 0).value)
        self.camera_width = int(self.declare_parameter("camera_width", 640).value)
        self.camera_height = int(self.declare_parameter("camera_height", 480).value)
        self.camera_fps = float(self.declare_parameter("camera_fps", 30.0).value)
        self.mirror_input = bool(self.declare_parameter("mirror_input", False).value)
        self.timestamp_source = self._string("timestamp_source", "monotonic").lower()
        if self.timestamp_source not in ("monotonic", "camera_msec"):
            raise ValueError("timestamp_source must be monotonic or camera_msec")
        self.show_overlay = bool(self.declare_parameter("show_overlay", True).value)
        self.overlay_window_name = self._string("overlay_window_name", "Revo3 MediaPipe right hand")
        self.stale_republish_hz = float(self.declare_parameter("stale_republish_hz", 2.0).value)
        if not math.isfinite(self.stale_republish_hz) or self.stale_republish_hz < 0.0:
            raise ValueError("stale_republish_hz must be non-negative")
        timeout_s = float(self.declare_parameter("tracking_timeout_ms", 250).value) / 1000.0
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("tracking_timeout_ms must be positive")
        self.loss_policy = TrackingLossPolicy(timeout_s)
        self._last_stale_publish_s: float | None = None
        self._last_mediapipe_timestamp_ms = -1
        self._last_status_s = 0.0
        self._last_overlay: tuple[str, float, np.ndarray | None] = ("starting", 0.0, None)
        self._published = 0
        self._dropped = 0
        self._frame_count = 0
        self._start_s = time.monotonic()

        self.geometry_config = GeometryConfig(
            hand_scale_reference_m=float(self.declare_parameter("hand_scale_reference_m", 0.085).value),
            hand_scale_min=float(self.declare_parameter("hand_scale_min", 0.60).value),
            hand_scale_max=float(self.declare_parameter("hand_scale_max", 1.60).value),
            thumb_ik_reach_scale=float(self.declare_parameter("thumb_ik_reach_scale", 1.0).value),
            thumb_ik_axis_matrix=self._vector("thumb_ik_axis_matrix", 9, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]).reshape(3, 3),
            thumb_ik_offset_m=self._vector("thumb_ik_offset_m", 3, [0.0, 0.0, 0.0]),
        )
        self.feature_filter = FeatureFilter(FeatureCalibration(
            ema_alpha=float(self.declare_parameter("feature_ema_alpha", 0.45).value),
            finger_gain=self._vector("finger_flexion_gain", 12, [1.0] * 12),
            finger_offset_deg=self._vector("finger_flexion_offset_deg", 12, [0.0] * 12),
            finger_deadband_deg=self._vector("finger_flexion_deadband_deg", 12, [0.4] * 12),
            spread_gain=self._vector("finger_spread_gain", 4, [1.0] * 4),
            spread_offset_deg=self._vector("finger_spread_offset_deg", 4, [0.0] * 4),
            spread_deadband_deg=self._vector("finger_spread_deadband_deg", 4, [0.35] * 4),
            thumb_gain=self._vector("thumb_posture_gain", 4, [1.0] * 4),
            thumb_offset_deg=self._vector("thumb_posture_offset_deg", 4, [0.0] * 4),
            thumb_deadband_deg=self._vector("thumb_posture_deadband_deg", 4, [0.5] * 4),
        ))

        model_path = self._resolve_model_path(self._string("model_path", ""))
        options = vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=str(model_path)),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=require_single_hand_count(int(self.declare_parameter("max_num_hands", 1).value)),
            min_hand_detection_confidence=float(self.declare_parameter("min_hand_detection_confidence", 0.55).value),
            min_hand_presence_confidence=float(self.declare_parameter("min_hand_presence_confidence", 0.55).value),
            min_tracking_confidence=float(self.declare_parameter("min_tracking_confidence", 0.55).value),
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)
        self.capture = cv2.VideoCapture(self.camera_index)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.camera_width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.camera_height)
        self.capture.set(cv2.CAP_PROP_FPS, self.camera_fps)
        if not self.capture.isOpened():
            self.landmarker.close()
            raise RuntimeError(f"camera_index={self.camera_index} cannot be opened")

        self.publisher = self.create_publisher(CanonicalHandState, self.canonical_topic, 10)
        self.status_publisher = self.create_publisher(String, self.status_topic, 10)
        recording = self._string("record_jsonl_path", "")
        self.recorder = JsonlRecorder(Path(recording), bool(self.declare_parameter("record_jsonl_overwrite", False).value)) if recording else None
        period_s = 1.0 / max(self.camera_fps, 1.0)
        self.timer = self.create_timer(period_s, self._tick)
        self.get_logger().info(
            f"MediaPipe Revo3 input ready camera={self.camera_index} {self.camera_width}x{self.camera_height} "
            f"fps={self.camera_fps:.1f} expected_side={self.expected_side} topic={self.canonical_topic}"
        )

    def _string(self, name: str, default: str) -> str:
        return str(self.declare_parameter(name, default).value).strip()

    def _vector(self, name: str, size: int, default: list[float]) -> np.ndarray:
        values = np.asarray(self.declare_parameter(name, default).value, dtype=float)
        if values.shape != (size,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{name} must have exactly {size} finite values")
        return values

    def _resolve_model_path(self, configured: str) -> Path:
        candidates: list[Path] = []
        if configured:
            candidates.append(Path(configured).expanduser())
        root = os.environ.get("RETARGET_ROOT", "")
        if root:
            candidates.append(Path(root).resolve().parent.parent / "models" / "hand_landmarker.task")
        for candidate in candidates:
            if candidate.is_file():
                return candidate
        raise FileNotFoundError("set model_path or RETARGET_ROOT so hand_landmarker.task can be found")

    def _timestamp_ms(self) -> int | None:
        if self.timestamp_source == "camera_msec":
            value = self.capture.get(cv2.CAP_PROP_POS_MSEC)
            if not math.isfinite(value):
                return None
            timestamp_ms = int(round(value))
        else:
            timestamp_ms = time.monotonic_ns() // 1_000_000
        if timestamp_ms <= self._last_mediapipe_timestamp_ms:
            return None
        self._last_mediapipe_timestamp_ms = timestamp_ms
        return timestamp_ms

    def _expected_hand(self, result) -> tuple[object, float] | None:
        for index, landmarks in enumerate(result.hand_world_landmarks):
            labels = result.handedness[index] if index < len(result.handedness) else []
            category = labels[0] if labels else None
            name = str(getattr(category, "category_name", "")).strip().lower()
            if name == self.expected_side:
                confidence = float(getattr(category, "score", 0.0))
                if math.isfinite(confidence) and 0.0 <= confidence <= 1.0:
                    return landmarks, confidence
        return None

    def _tick(self) -> None:
        now_s = time.monotonic()
        ok, frame = self.capture.read()
        self._frame_count += 1
        if not ok or frame is None:
            self._lost(now_s, "camera_read_failed")
            return
        if self.mirror_input:
            frame = cv2.flip(frame, 1)
        timestamp_ms = self._timestamp_ms()
        if timestamp_ms is None:
            self._lost(now_s, "timestamp_regression")
            self._draw_overlay(frame)
            return
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.landmarker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), timestamp_ms)
        selected = self._expected_hand(result)
        if selected is None:
            self._lost(now_s, "expected_right_hand_not_detected")
            self._draw_overlay(frame)
            return
        landmarks, confidence = selected
        try:
            raw = landmarks_to_numpy(landmarks)
            geometry = extract_geometry(raw, self.geometry_config)
            finger, spread, thumb = self.feature_filter.update(geometry)
        except (GeometryError, ValueError) as exc:
            self._lost(now_s, f"invalid_landmarks:{exc}")
            self._draw_overlay(frame)
            return

        message = build_canonical_message(
            geometry, finger, spread, thumb, self.expected_side, self.source, confidence,
            self.get_clock().now().to_msg(),
        )
        self.publisher.publish(message)
        if self.recorder is not None:
            self.recorder.write(message, time.monotonic_ns(), raw, "live")
        self.loss_policy.observe_valid(now_s)
        self._published += 1
        self._last_overlay = ("tracking", confidence, finger)
        self._publish_status("tracking", confidence, "")
        self._draw_overlay(frame)

    def _lost(self, now_s: float, reason: str) -> None:
        self._dropped += 1
        action = self.loss_policy.on_loss(now_s)
        if action == "stale" or (
            action == "stale_wait" and self.stale_republish_hz > 0.0 and
            (self._last_stale_publish_s is None or now_s - self._last_stale_publish_s >= 1.0 / self.stale_republish_hz)
        ):
            message = build_stale_message(self.expected_side, self.source, self.get_clock().now().to_msg())
            self.publisher.publish(message)
            if self.recorder is not None:
                self.recorder.write(message, time.monotonic_ns(), None, reason)
            self._last_stale_publish_s = now_s
        self._last_overlay = (action, 0.0, None)
        self._publish_status(action, 0.0, reason)

    def _publish_status(self, state: str, confidence: float, detail: str) -> None:
        now_s = time.monotonic()
        if state == "tracking" and now_s - self._last_status_s < 0.2:
            return
        self._last_status_s = now_s
        elapsed = max(now_s - self._start_s, 1e-6)
        payload = {
            "state": state,
            "expected_side": self.expected_side,
            "confidence": round(confidence, 4),
            "camera_frames": self._frame_count,
            "canonical_frames": self._published,
            "dropped_frames": self._dropped,
            "camera_fps": round(self._frame_count / elapsed, 2),
            "canonical_hz": round(self._published / elapsed, 2),
            "detail": detail,
        }
        self.status_publisher.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def _draw_overlay(self, frame: np.ndarray) -> None:
        if not self.show_overlay:
            return
        state, confidence, features = self._last_overlay
        elapsed = max(time.monotonic() - self._start_s, 1e-6)
        lines = [
            f"state={state} side={self.expected_side} confidence={confidence:.2f}",
            f"camera={self._frame_count / elapsed:.1f}Hz canonical={self._published / elapsed:.1f}Hz dropped={self._dropped}",
        ]
        if features is not None:
            lines.append("flex=" + ",".join(f"{value:.0f}" for value in features))
        for row, line in enumerate(lines):
            cv2.putText(frame, line, (12, 28 + 24 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (30, 240, 30), 2, cv2.LINE_AA)
        cv2.imshow(self.overlay_window_name, frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            rclpy.shutdown()

    def destroy_node(self):
        if getattr(self, "recorder", None) is not None:
            self.recorder.close()
        if getattr(self, "capture", None) is not None:
            self.capture.release()
        if getattr(self, "landmarker", None) is not None:
            self.landmarker.close()
        if self.show_overlay:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main() -> int:
    rclpy.init()
    node = MediapipeRevo3InputNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
