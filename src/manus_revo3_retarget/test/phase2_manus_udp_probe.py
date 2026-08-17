#!/usr/bin/env python3
"""Hardware-free MANUS message -> named q[21] UDP contract probe."""

from __future__ import annotations

import json
import math
import socket
import time

import rclpy
from manus_ros2_msgs.msg import ManusErgonomics, ManusGlove, ManusRawNode


ERGONOMICS = (
    "IndexMCPStretch", "IndexPIPStretch", "IndexDIPStretch",
    "MiddleMCPStretch", "MiddlePIPStretch", "MiddleDIPStretch",
    "RingMCPStretch", "RingPIPStretch", "RingDIPStretch",
    "PinkyMCPStretch", "PinkyPIPStretch", "PinkyDIPStretch",
    "IndexSpread", "MiddleSpread", "RingSpread", "PinkySpread",
    "ThumbMCPSpread", "ThumbMCPStretch", "ThumbPIPStretch", "ThumbDIPStretch",
)
EXPECTED_FIELDS = {
    "schema_version", "timestamp_monotonic_ns", "joint_names", "position_rad", "source",
}


def make_glove() -> ManusGlove:
    glove = ManusGlove()
    glove.glove_id = 1
    glove.side = "right"
    for index, name in enumerate(ERGONOMICS, start=1):
        item = ManusErgonomics()
        item.type = name
        item.value = float(index)
        glove.ergonomics.append(item)
    glove.ergonomics_count = len(glove.ergonomics)
    for node_id in (0, 2, 3, 4, 9, 14, 19, 24):
        node = ManusRawNode()
        node.node_id = node_id
        node.pose.position.x = 1.0 + node_id
        node.pose.position.y = 2.0 + node_id
        node.pose.position.z = 3.0 + node_id
        node.pose.orientation.w = 1.0
        glove.raw_nodes.append(node)
    glove.raw_node_count = len(glove.raw_nodes)
    return glove


def main() -> None:
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 19021))
    receiver.settimeout(0.05)
    rclpy.init()
    node = rclpy.create_node("phase2_synthetic_manus_contract_probe")
    publisher = node.create_publisher(ManusGlove, "/manus_glove_1", 10)

    packet = None
    deadline = time.monotonic() + 5.0
    while packet is None and time.monotonic() < deadline:
        publisher.publish(make_glove())
        rclpy.spin_once(node, timeout_sec=0.02)
        try:
            packet = json.loads(receiver.recv(65536).decode("utf-8"))
        except socket.timeout:
            pass
    if packet is None:
        raise RuntimeError("no UDP target received from synthetic MANUS contract input")
    if set(packet) != EXPECTED_FIELDS:
        raise RuntimeError(f"unexpected UDP fields: {sorted(packet)}")
    if packet["source"] != "manus":
        raise RuntimeError(f"unexpected source: {packet['source']}")
    if len(packet["joint_names"]) != 21 or len(set(packet["joint_names"])) != 21:
        raise RuntimeError("joint_names is not a unique q[21]")
    if len(packet["position_rad"]) != 21 or not all(math.isfinite(value) for value in packet["position_rad"]):
        raise RuntimeError("position_rad is not finite q[21]")

    receiver.setblocking(False)
    drain_deadline = time.monotonic() + 0.1
    while time.monotonic() < drain_deadline:
        try:
            receiver.recv(65536)
        except BlockingIOError:
            time.sleep(0.005)
    quiet_deadline = time.monotonic() + 0.30
    packets_after_stop = 0
    while time.monotonic() < quiet_deadline:
        try:
            receiver.recv(65536)
            packets_after_stop += 1
        except BlockingIOError:
            time.sleep(0.005)
    if packets_after_stop:
        raise RuntimeError(f"UDP continued after MANUS input stopped: {packets_after_stop} packets")

    age_ms = (time.monotonic_ns() - int(packet["timestamp_monotonic_ns"])) / 1_000_000.0
    if age_ms < 250.0:
        raise RuntimeError(f"last UDP target did not age past stale deadline: {age_ms:.3f} ms")
    print(json.dumps({
        "fields": sorted(packet),
        "source": packet["source"],
        "joint_count": len(packet["joint_names"]),
        "finite_position_count": sum(math.isfinite(value) for value in packet["position_rad"]),
        "last_packet_age_ms": round(age_ms, 3),
        "udp_packets_after_stop": packets_after_stop,
    }, sort_keys=True))

    node.destroy_node()
    rclpy.shutdown()
    receiver.close()


if __name__ == "__main__":
    main()
