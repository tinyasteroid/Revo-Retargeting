#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from mediapipe_revo3_input.canonical_jsonl import canonical_to_dict, write_records
from mediapipe_revo3_input.hand_geometry import FeatureCalibration, FeatureFilter, GeometryConfig, extract_geometry
from mediapipe_revo3_input.message_builder import build_canonical_message
from mediapipe_revo3_input.synthetic import synthetic_right_hand


def _geometry_config() -> GeometryConfig:
    return GeometryConfig(0.085, 0.60, 1.60, 1.0, np.eye(3), np.zeros(3))


def _calibration() -> FeatureCalibration:
    return FeatureCalibration(
        ema_alpha=1.0,
        finger_gain=np.ones(12), finger_offset_deg=np.zeros(12), finger_deadband_deg=np.zeros(12),
        spread_gain=np.ones(4), spread_offset_deg=np.zeros(4), spread_deadband_deg=np.zeros(4),
        thumb_gain=np.ones(4), thumb_offset_deg=np.zeros(4), thumb_deadband_deg=np.zeros(4),
    )


def build_fixture_records() -> list[dict[str, object]]:
    gestures = (
        ("open", {}, 0.0),
        ("fist", {name: (55.0, 70.0, 60.0) for name in ("index", "middle", "ring", "little")}, 45.0),
        ("index_curl", {"index": (50.0, 65.0, 55.0)}, 0.0),
        ("middle_curl", {"middle": (50.0, 65.0, 55.0)}, 0.0),
        ("ring_curl", {"ring": (50.0, 65.0, 55.0)}, 0.0),
        ("little_curl", {"little": (50.0, 65.0, 55.0)}, 0.0),
        ("thumb_flex", {}, 55.0),
    )
    records: list[dict[str, object]] = [{
        "type": "metadata",
        "schema_version": 1,
        "source": "mediapipe",
        "side": "right",
        "description": "Synthetic canonical fixture with seven right-hand calibration gestures.",
    }]
    feature_filter = FeatureFilter(_calibration())
    for index, (label, curls, thumb_curl) in enumerate(gestures):
        geometry = extract_geometry(synthetic_right_hand(curls, thumb_curl), _geometry_config())
        finger, spread, thumb = feature_filter.update(geometry)
        message = build_canonical_message(geometry, finger, spread, thumb, "right", "mediapipe", 1.0)
        records.append({
            "type": "frame",
            "label": label,
            "timestamp_monotonic_ns": index * 500_000_000,
            "canonical": canonical_to_dict(message),
        })
    return records


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate the Revo3 seven-gesture canonical JSONL fixture.")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    write_records(args.output, build_fixture_records(), overwrite=args.overwrite)
    print(args.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
