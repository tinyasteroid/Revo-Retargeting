from __future__ import annotations

import json
from pathlib import Path
from typing import Iterable

from geometry_msgs.msg import Point
from revo3_retarget_msgs.msg import CanonicalHandState


def _point_to_dict(point: Point) -> dict[str, float]:
    return {"x": float(point.x), "y": float(point.y), "z": float(point.z)}


def _point_from_dict(data: dict[str, object]) -> Point:
    point = Point()
    point.x = float(data.get("x", 0.0))
    point.y = float(data.get("y", 0.0))
    point.z = float(data.get("z", 0.0))
    return point


def canonical_to_dict(message: CanonicalHandState) -> dict[str, object]:
    return {
        "header": {
            "sec": int(message.header.stamp.sec),
            "nanosec": int(message.header.stamp.nanosec),
            "frame_id": str(message.header.frame_id),
        },
        "side": str(message.side),
        "source": str(message.source),
        "valid": bool(message.valid),
        "stale": bool(message.stale),
        "tracking_confidence": float(message.tracking_confidence),
        "finger_flexion_deg": [float(value) for value in message.finger_flexion_deg],
        "finger_spread_deg": [float(value) for value in message.finger_spread_deg],
        "thumb_tip": _point_to_dict(message.thumb_tip),
        "thumb_tip_valid": bool(message.thumb_tip_valid),
        "finger_tips": [_point_to_dict(point) for point in message.finger_tips],
        "finger_tip_valid": [bool(value) for value in message.finger_tip_valid],
        "thumb_distal": _point_to_dict(message.thumb_distal),
        "thumb_distal_valid": bool(message.thumb_distal_valid),
        "thumb_proximal": _point_to_dict(message.thumb_proximal),
        "thumb_proximal_valid": bool(message.thumb_proximal_valid),
        "thumb_ik_tip": _point_to_dict(message.thumb_ik_tip),
        "thumb_ik_tip_valid": bool(message.thumb_ik_tip_valid),
        "thumb_ik_finger_tips": [_point_to_dict(point) for point in message.thumb_ik_finger_tips],
        "thumb_ik_finger_tip_valid": [bool(value) for value in message.thumb_ik_finger_tip_valid],
        "thumb_ik_distal": _point_to_dict(message.thumb_ik_distal),
        "thumb_ik_distal_valid": bool(message.thumb_ik_distal_valid),
        "thumb_ik_proximal": _point_to_dict(message.thumb_ik_proximal),
        "thumb_ik_proximal_valid": bool(message.thumb_ik_proximal_valid),
        "thumb_posture_deg": [float(value) for value in message.thumb_posture_deg],
        "thumb_posture_valid": [bool(value) for value in message.thumb_posture_valid],
    }


def canonical_from_dict(data: dict[str, object]) -> CanonicalHandState:
    message = CanonicalHandState()
    header = data.get("header", {})
    if isinstance(header, dict):
        message.header.stamp.sec = int(header.get("sec", 0))
        message.header.stamp.nanosec = int(header.get("nanosec", 0))
        message.header.frame_id = str(header.get("frame_id", ""))
    message.side = str(data.get("side", ""))
    message.source = str(data.get("source", ""))
    message.valid = bool(data.get("valid", False))
    message.stale = bool(data.get("stale", False))
    message.tracking_confidence = float(data.get("tracking_confidence", 0.0))
    message.finger_flexion_deg = [float(value) for value in data.get("finger_flexion_deg", [])]
    message.finger_spread_deg = [float(value) for value in data.get("finger_spread_deg", [])]
    message.thumb_tip = _point_from_dict(dict(data.get("thumb_tip", {})))
    message.thumb_tip_valid = bool(data.get("thumb_tip_valid", False))
    message.finger_tips = [_point_from_dict(dict(item)) for item in data.get("finger_tips", [])]
    message.finger_tip_valid = [bool(value) for value in data.get("finger_tip_valid", [])]
    message.thumb_distal = _point_from_dict(dict(data.get("thumb_distal", {})))
    message.thumb_distal_valid = bool(data.get("thumb_distal_valid", False))
    message.thumb_proximal = _point_from_dict(dict(data.get("thumb_proximal", {})))
    message.thumb_proximal_valid = bool(data.get("thumb_proximal_valid", False))
    message.thumb_ik_tip = _point_from_dict(dict(data.get("thumb_ik_tip", {})))
    message.thumb_ik_tip_valid = bool(data.get("thumb_ik_tip_valid", False))
    message.thumb_ik_finger_tips = [_point_from_dict(dict(item)) for item in data.get("thumb_ik_finger_tips", [])]
    message.thumb_ik_finger_tip_valid = [bool(value) for value in data.get("thumb_ik_finger_tip_valid", [])]
    message.thumb_ik_distal = _point_from_dict(dict(data.get("thumb_ik_distal", {})))
    message.thumb_ik_distal_valid = bool(data.get("thumb_ik_distal_valid", False))
    message.thumb_ik_proximal = _point_from_dict(dict(data.get("thumb_ik_proximal", {})))
    message.thumb_ik_proximal_valid = bool(data.get("thumb_ik_proximal_valid", False))
    message.thumb_posture_deg = [float(value) for value in data.get("thumb_posture_deg", [])]
    message.thumb_posture_valid = [bool(value) for value in data.get("thumb_posture_valid", [])]
    return message


def write_records(path: Path, records: Iterable[dict[str, object]], overwrite: bool = False) -> None:
    if path.exists() and not overwrite:
        raise FileExistsError(f"refusing to overwrite fixture: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for record in records:
            handle.write(json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n")


def load_records(path: Path) -> list[dict[str, object]]:
    records: list[dict[str, object]] = []
    with path.open("r", encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, start=1):
            text = line.strip()
            if not text:
                continue
            try:
                record = json.loads(text)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_number}: invalid JSON: {exc}") from exc
            if not isinstance(record, dict):
                raise ValueError(f"{path}:{line_number}: record must be an object")
            records.append(record)
    return records
