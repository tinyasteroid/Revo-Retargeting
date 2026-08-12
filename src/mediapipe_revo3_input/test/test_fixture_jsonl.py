from mediapipe_revo3_input.canonical_jsonl import canonical_from_dict
from mediapipe_revo3_input.generate_fixture import build_fixture_records


def test_fixture_has_seven_named_valid_right_hand_frames():
    records = build_fixture_records()
    frames = [record for record in records if record["type"] == "frame"]
    assert [record["label"] for record in frames] == [
        "open", "fist", "index_curl", "middle_curl", "ring_curl", "little_curl", "thumb_flex",
    ]
    for record in frames:
        message = canonical_from_dict(record["canonical"])
        assert message.side == "right"
        assert message.source == "mediapipe"
        assert message.valid and not message.stale
        assert len(message.finger_flexion_deg) == 12
        assert len(message.finger_spread_deg) == 4
        assert all(message.finger_tip_valid)
        assert all(message.thumb_ik_finger_tip_valid)
