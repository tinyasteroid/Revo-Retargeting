from __future__ import annotations

import numpy as np

from geometry_msgs.msg import Point
from revo3_retarget_msgs.msg import CanonicalHandState

from .hand_geometry import CanonicalGeometry


def _point(values: np.ndarray) -> Point:
    point = Point()
    point.x, point.y, point.z = (float(values[0]), float(values[1]), float(values[2]))
    return point


def build_canonical_message(
    geometry: CanonicalGeometry,
    finger_flexion_deg: np.ndarray,
    finger_spread_deg: np.ndarray,
    thumb_posture_deg: np.ndarray,
    side: str,
    source: str,
    tracking_confidence: float,
    stamp=None,
) -> CanonicalHandState:
    message = CanonicalHandState()
    if stamp is not None:
        message.header.stamp = stamp
    message.header.frame_id = f"{side}_palm_local_m"
    message.side = side
    message.source = source
    message.valid = True
    message.stale = False
    message.tracking_confidence = float(tracking_confidence)
    message.finger_flexion_deg = [float(value) for value in finger_flexion_deg]
    message.finger_spread_deg = [float(value) for value in finger_spread_deg]
    message.thumb_tip = _point(geometry.palm_local_points[4])
    message.thumb_tip_valid = True
    message.finger_tips = [_point(geometry.palm_local_points[index]) for index in (8, 12, 16, 20)]
    message.finger_tip_valid = [True, True, True, True]
    message.thumb_distal = _point(geometry.palm_local_points[3])
    message.thumb_distal_valid = True
    message.thumb_proximal = _point(geometry.palm_local_points[2])
    message.thumb_proximal_valid = True
    message.thumb_ik_tip = _point(geometry.thumb_ik_points[4])
    message.thumb_ik_tip_valid = True
    message.thumb_ik_finger_tips = [_point(geometry.thumb_ik_points[index]) for index in (8, 12, 16, 20)]
    message.thumb_ik_finger_tip_valid = [True, True, True, True]
    message.thumb_ik_distal = _point(geometry.thumb_ik_points[3])
    message.thumb_ik_distal_valid = True
    message.thumb_ik_proximal = _point(geometry.thumb_ik_points[2])
    message.thumb_ik_proximal_valid = True
    message.thumb_posture_deg = [
        float(value) if bool(valid) else 0.0
        for value, valid in zip(thumb_posture_deg, geometry.thumb_posture_valid)
    ]
    message.thumb_posture_valid = [bool(value) for value in geometry.thumb_posture_valid]
    return message


def build_stale_message(side: str, source: str, stamp=None) -> CanonicalHandState:
    message = CanonicalHandState()
    if stamp is not None:
        message.header.stamp = stamp
    message.header.frame_id = f"{side}_palm_local_m"
    message.side = side
    message.source = source
    message.valid = False
    message.stale = True
    message.tracking_confidence = 0.0
    return message
