import numpy as np
import pytest

from mediapipe_revo3_input.hand_geometry import (
    FeatureCalibration,
    FeatureFilter,
    GeometryConfig,
    GeometryError,
    extract_geometry,
)
from mediapipe_revo3_input.synthetic import synthetic_right_hand


def config() -> GeometryConfig:
    return GeometryConfig(0.085, 0.60, 1.60, 1.0, np.eye(3), np.zeros(3))


def calibration(alpha: float = 1.0) -> FeatureCalibration:
    return FeatureCalibration(
        alpha,
        np.ones(12), np.zeros(12), np.zeros(12),
        np.ones(4), np.zeros(4), np.zeros(4),
        np.ones(4), np.zeros(4), np.zeros(4),
    )


def test_open_to_fist_increases_all_finger_flexion():
    opened = extract_geometry(synthetic_right_hand(), config())
    fist = extract_geometry(
        synthetic_right_hand({name: (55.0, 70.0, 60.0) for name in ("index", "middle", "ring", "little")}),
        config(),
    )
    assert np.all(np.isfinite(opened.finger_flexion_deg))
    assert np.all(fist.finger_flexion_deg > opened.finger_flexion_deg + 25.0)
    assert np.all(np.isfinite(fist.thumb_ik_points))


@pytest.mark.parametrize(("finger", "offset"), (("index", 0), ("middle", 3), ("ring", 6), ("little", 9)))
def test_each_finger_curl_does_not_change_other_fingers_at_same_magnitude(finger: str, offset: int):
    opened = extract_geometry(synthetic_right_hand(), config())
    curled = extract_geometry(synthetic_right_hand({finger: (55.0, 70.0, 60.0)}), config())
    delta = curled.finger_flexion_deg - opened.finger_flexion_deg
    unaffected = np.concatenate((delta[:offset], delta[offset + 3:]))
    assert np.min(delta[offset:offset + 3]) > 25.0
    assert np.max(np.abs(unaffected)) < 1e-6


def test_thumb_posture_is_auxiliary_and_dip_is_not_fabricated():
    geometry = extract_geometry(synthetic_right_hand(thumb_curl=50.0), config())
    assert geometry.thumb_posture_valid.tolist() == [True, True, True, False]
    assert np.isnan(geometry.thumb_posture_deg[3])


def test_invalid_landmarks_are_rejected():
    invalid = synthetic_right_hand()
    invalid[8, 1] = np.nan
    with pytest.raises(GeometryError):
        extract_geometry(invalid, config())


def test_feature_filter_uses_ema_and_deadband_per_feature():
    first = extract_geometry(synthetic_right_hand(), config())
    second = extract_geometry(synthetic_right_hand({"index": (20.0, 0.0, 0.0)}), config())
    settings = calibration(alpha=0.5)
    settings = FeatureCalibration(
        settings.ema_alpha,
        settings.finger_gain, settings.finger_offset_deg, np.full(12, 0.01),
        settings.spread_gain, settings.spread_offset_deg, settings.spread_deadband_deg,
        settings.thumb_gain, settings.thumb_offset_deg, settings.thumb_deadband_deg,
    )
    filtered = FeatureFilter(settings)
    base, _, _ = filtered.update(first)
    current, _, _ = filtered.update(second)
    raw_delta = second.finger_flexion_deg[0] - first.finger_flexion_deg[0]
    assert current[0] - base[0] == pytest.approx(raw_delta * 0.5)
