from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


WRIST = 0
THUMB_CMC, THUMB_MCP, THUMB_IP, THUMB_TIP = 1, 2, 3, 4
FINGERS = (
    ("index", 5, 6, 7, 8),
    ("middle", 9, 10, 11, 12),
    ("ring", 13, 14, 15, 16),
    ("little", 17, 18, 19, 20),
)


class GeometryError(ValueError):
    """The input cannot produce a safe palm-local canonical frame."""


def _unit(vector: np.ndarray, name: str) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if not math.isfinite(norm) or norm < 1e-8:
        raise GeometryError(f"{name} is degenerate")
    return vector / norm


def _angle_deg(first: np.ndarray, second: np.ndarray) -> float:
    a = _unit(first, "first angle vector")
    b = _unit(second, "second angle vector")
    return math.degrees(math.acos(float(np.clip(np.dot(a, b), -1.0, 1.0))))


def _flexion_deg(parent: np.ndarray, joint: np.ndarray, child: np.ndarray) -> float:
    return float(np.clip(180.0 - _angle_deg(parent - joint, child - joint), 0.0, 180.0))


def _signed_planar_angle_deg(reference: np.ndarray, candidate: np.ndarray, normal: np.ndarray) -> float:
    ref = _unit(reference - normal * float(np.dot(reference, normal)), "spread reference")
    current = _unit(candidate - normal * float(np.dot(candidate, normal)), "spread candidate")
    return math.degrees(math.atan2(float(np.dot(np.cross(ref, current), normal)), float(np.dot(ref, current))))


@dataclass(frozen=True)
class GeometryConfig:
    hand_scale_reference_m: float
    hand_scale_min: float
    hand_scale_max: float
    thumb_ik_reach_scale: float
    thumb_ik_axis_matrix: np.ndarray
    thumb_ik_offset_m: np.ndarray

    def __post_init__(self) -> None:
        if not (self.hand_scale_reference_m > 0.0 and self.hand_scale_min > 0.0 and self.hand_scale_max >= self.hand_scale_min):
            raise ValueError("invalid hand-scale configuration")
        if not math.isfinite(self.thumb_ik_reach_scale) or self.thumb_ik_reach_scale <= 0.0:
            raise ValueError("thumb_ik_reach_scale must be finite and positive")
        if np.asarray(self.thumb_ik_axis_matrix).shape != (3, 3):
            raise ValueError("thumb_ik_axis_matrix must be 3x3")
        if np.asarray(self.thumb_ik_offset_m).shape != (3,):
            raise ValueError("thumb_ik_offset_m must have three entries")


@dataclass(frozen=True)
class CanonicalGeometry:
    palm_local_points: np.ndarray
    thumb_ik_points: np.ndarray
    finger_flexion_deg: np.ndarray
    finger_spread_deg: np.ndarray
    thumb_posture_deg: np.ndarray
    thumb_posture_valid: np.ndarray
    hand_scale: float


@dataclass(frozen=True)
class FeatureCalibration:
    ema_alpha: float
    finger_gain: np.ndarray
    finger_offset_deg: np.ndarray
    finger_deadband_deg: np.ndarray
    spread_gain: np.ndarray
    spread_offset_deg: np.ndarray
    spread_deadband_deg: np.ndarray
    thumb_gain: np.ndarray
    thumb_offset_deg: np.ndarray
    thumb_deadband_deg: np.ndarray

    def __post_init__(self) -> None:
        expected = ((self.finger_gain, 12), (self.finger_offset_deg, 12), (self.finger_deadband_deg, 12),
                    (self.spread_gain, 4), (self.spread_offset_deg, 4), (self.spread_deadband_deg, 4),
                    (self.thumb_gain, 4), (self.thumb_offset_deg, 4), (self.thumb_deadband_deg, 4))
        if not math.isfinite(self.ema_alpha) or not 0.0 < self.ema_alpha <= 1.0:
            raise ValueError("ema_alpha must be in (0, 1]")
        for value, size in expected:
            array = np.asarray(value, dtype=float)
            if array.shape != (size,) or not np.all(np.isfinite(array)):
                raise ValueError(f"expected {size} finite calibration values")


class FeatureFilter:
    """Per-feature gain/offset, EMA, and deadband without cross-finger coupling."""

    def __init__(self, calibration: FeatureCalibration):
        self._calibration = calibration
        self._previous: dict[str, np.ndarray] = {}

    def reset(self) -> None:
        self._previous.clear()

    def update(self, geometry: CanonicalGeometry) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return (
            self._apply("finger", geometry.finger_flexion_deg, self._calibration.finger_gain,
                        self._calibration.finger_offset_deg, self._calibration.finger_deadband_deg),
            self._apply("spread", geometry.finger_spread_deg, self._calibration.spread_gain,
                        self._calibration.spread_offset_deg, self._calibration.spread_deadband_deg),
            self._apply("thumb", geometry.thumb_posture_deg, self._calibration.thumb_gain,
                        self._calibration.thumb_offset_deg, self._calibration.thumb_deadband_deg,
                        geometry.thumb_posture_valid),
        )

    def _apply(
        self,
        name: str,
        values: np.ndarray,
        gain: np.ndarray,
        offset: np.ndarray,
        deadband: np.ndarray,
        valid: np.ndarray | None = None,
    ) -> np.ndarray:
        values = np.asarray(values, dtype=float)
        adjusted = values * gain + offset
        if valid is None:
            valid = np.ones(adjusted.shape, dtype=bool)
        previous = self._previous.get(name)
        if previous is None:
            output = adjusted.copy()
        else:
            output = previous.copy()
            output[valid] = previous[valid] + self._calibration.ema_alpha * (adjusted[valid] - previous[valid])
            keep = valid & (np.abs(output - previous) < deadband)
            output[keep] = previous[keep]
        self._previous[name] = output.copy()
        return output


def landmarks_to_numpy(landmarks) -> np.ndarray:
    points = np.asarray([[float(item.x), float(item.y), float(item.z)] for item in landmarks], dtype=float)
    if points.shape != (21, 3):
        raise GeometryError(f"expected 21 world landmarks, got shape {points.shape}")
    if not np.all(np.isfinite(points)):
        raise GeometryError("world landmarks contain NaN or infinity")
    return points


def extract_geometry(world_landmarks: np.ndarray, config: GeometryConfig) -> CanonicalGeometry:
    points = np.asarray(world_landmarks, dtype=float)
    if points.shape != (21, 3) or not np.all(np.isfinite(points)):
        raise GeometryError("world landmarks must be a finite [21, 3] array")

    palm_width = float(np.linalg.norm(points[5] - points[17]))
    if not math.isfinite(palm_width) or palm_width < 1e-6:
        raise GeometryError("palm width is degenerate")
    hand_scale = float(np.clip(config.hand_scale_reference_m / palm_width, config.hand_scale_min, config.hand_scale_max))
    scaled = (points - points[WRIST]) * hand_scale

    axis_x = _unit(scaled[5] - scaled[17], "palm x axis")
    forward = scaled[9]
    axis_y = _unit(forward - axis_x * float(np.dot(forward, axis_x)), "palm y axis")
    axis_z = _unit(np.cross(axis_x, axis_y), "palm z axis")
    rotation = np.stack((axis_x, axis_y, axis_z), axis=1)
    local = scaled @ rotation

    # Wrist-to-MCP is the stable palm/metacarpal proxy used for MCP flexion.
    # Unlike an average palm point it preserves each finger's neutral ray.
    palm_proxy = local[WRIST]
    flexion: list[float] = []
    spreads: list[float] = []
    middle_direction = local[10] - local[9]
    for _, mcp, pip, dip, tip in FINGERS:
        flexion.extend((
            _flexion_deg(palm_proxy, local[mcp], local[pip]),
            _flexion_deg(local[mcp], local[pip], local[dip]),
            _flexion_deg(local[pip], local[dip], local[tip]),
        ))
        spreads.append(_signed_planar_angle_deg(middle_direction, local[pip] - local[mcp], np.array((0.0, 0.0, 1.0))))

    thumb_spread = _signed_planar_angle_deg(
        middle_direction, local[THUMB_MCP] - local[THUMB_CMC], np.array((0.0, 0.0, 1.0)))
    thumb_mcp = _flexion_deg(local[THUMB_CMC], local[THUMB_MCP], local[THUMB_IP])
    thumb_pip = _flexion_deg(local[THUMB_MCP], local[THUMB_IP], local[THUMB_TIP])
    thumb_posture = np.asarray((thumb_spread, thumb_mcp, thumb_pip, math.nan), dtype=float)
    thumb_valid = np.asarray((True, True, True, False), dtype=bool)

    matrix = np.asarray(config.thumb_ik_axis_matrix, dtype=float)
    offset = np.asarray(config.thumb_ik_offset_m, dtype=float)
    ik_points = (local * config.thumb_ik_reach_scale) @ matrix.T + offset
    if not np.all(np.isfinite(ik_points)):
        raise GeometryError("thumb IK transform produced non-finite points")
    return CanonicalGeometry(
        palm_local_points=local,
        thumb_ik_points=ik_points,
        finger_flexion_deg=np.asarray(flexion, dtype=float),
        finger_spread_deg=np.asarray(spreads, dtype=float),
        thumb_posture_deg=thumb_posture,
        thumb_posture_valid=thumb_valid,
        hand_scale=hand_scale,
    )
