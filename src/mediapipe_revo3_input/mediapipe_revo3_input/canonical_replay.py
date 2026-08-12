#!/usr/bin/env python3
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import time

import rclpy
from rclpy.node import Node

from mediapipe_revo3_input.canonical_jsonl import canonical_from_dict, load_records
from revo3_retarget_msgs.msg import CanonicalHandState


@dataclass(frozen=True)
class Frame:
    timestamp_ns: int
    label: str
    message: CanonicalHandState


def load_frames(path: Path) -> list[Frame]:
    frames: list[Frame] = []
    for record in load_records(path):
        if record.get("type") != "frame":
            continue
        payload = record.get("canonical")
        if not isinstance(payload, dict):
            raise ValueError(f"frame without canonical payload in {path}")
        frames.append(Frame(
            int(record.get("timestamp_monotonic_ns", 0)),
            str(record.get("label", "")),
            canonical_from_dict(payload),
        ))
    if not frames:
        raise ValueError(f"no canonical frames found in {path}")
    base = frames[0].timestamp_ns
    return [Frame(max(0, frame.timestamp_ns - base), frame.label, frame.message) for frame in frames]


class ReplayNode(Node):
    def __init__(self, frames: list[Frame], topic: str, rate: float, loop: bool) -> None:
        super().__init__("mediapipe_canonical_replay")
        self.frames = frames
        self.publisher = self.create_publisher(CanonicalHandState, topic, 10)
        self.rate = max(rate, 1e-6)
        self.loop = loop
        self.index = 0
        self.start_s = time.monotonic()
        self.done = False
        self.timer = self.create_timer(0.001, self._tick)

    def _tick(self) -> None:
        elapsed_ns = int((time.monotonic() - self.start_s) * self.rate * 1_000_000_000)
        while self.index < len(self.frames) and self.frames[self.index].timestamp_ns <= elapsed_ns:
            frame = self.frames[self.index]
            frame.message.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(frame.message)
            self.get_logger().info(f"replayed label={frame.label or 'unlabelled'} index={self.index}")
            self.index += 1
        if self.index < len(self.frames):
            return
        if self.loop:
            self.index = 0
            self.start_s = time.monotonic()
        else:
            self.done = True


def main() -> int:
    parser = argparse.ArgumentParser(description="Replay canonical JSONL fixture frames onto a ROS topic.")
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--topic", default="/revo3_retarget/canonical_hand_state")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--loop", action="store_true")
    args = parser.parse_args()
    frames = load_frames(args.input)
    rclpy.init(args=None)
    node = ReplayNode(frames, args.topic, args.rate, args.loop)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
