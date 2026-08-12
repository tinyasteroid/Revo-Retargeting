import pytest

from mediapipe_revo3_input.tracking import TrackingLossPolicy, require_single_hand_count


def test_requires_exactly_one_hand():
    assert require_single_hand_count(1) == 1
    with pytest.raises(ValueError, match="exactly 1"):
        require_single_hand_count(0)
    with pytest.raises(ValueError, match="exactly 1"):
        require_single_hand_count(2)


def test_holds_then_announces_stale_once():
    policy = TrackingLossPolicy(timeout_s=0.25)
    policy.observe_valid(10.0)
    assert policy.on_loss(10.24) == "hold"
    assert policy.on_loss(10.25) == "stale"
    assert policy.on_loss(10.30) == "stale_wait"


def test_valid_frame_resets_stale_state():
    policy = TrackingLossPolicy(timeout_s=0.25)
    policy.observe_valid(0.0)
    assert policy.on_loss(1.0) == "stale"
    policy.observe_valid(1.1)
    assert policy.on_loss(1.2) == "hold"
