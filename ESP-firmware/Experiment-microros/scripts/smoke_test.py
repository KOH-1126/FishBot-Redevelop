#!/usr/bin/env python3
"""Verify real ESP32 heartbeat + command/echo via the running Agent."""
import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=25)
    parser.add_argument("--duration", type=float, default=0,
                        help="Minimum observation time in seconds (less than timeout)")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0 <= args.duration < args.timeout:
        parser.error("Require 0 <= duration < timeout")
    rclpy.init()
    node = rclpy.create_node("microros_smoke_test")
    heartbeats, echoes = [], []
    node.create_subscription(Int32, "/microros/heartbeat", lambda msg: heartbeats.append(msg.data),
                             qos_profile_sensor_data)
    node.create_subscription(Int32, "/microros/echo", lambda msg: echoes.append(msg.data), 10)
    publisher = node.create_publisher(Int32, "/microros/command", 10)
    # A new value per invocation prevents a stale result from passing the test.
    expected = int(time.time_ns() % 2_000_000_000)
    start = time.monotonic()
    next_send = start
    try:
        while time.monotonic() - start < args.timeout:
            now = time.monotonic()
            if now >= next_send and publisher.get_subscription_count():
                publisher.publish(Int32(data=expected))
                next_send = now + 0.5
            rclpy.spin_once(node, timeout_sec=0.1)
            if (len(heartbeats) >= 5 and expected in echoes
                    and time.monotonic() - start >= args.duration):
                break
        increasing = len(heartbeats) >= 5 and all(b > a for a, b in zip(heartbeats, heartbeats[1:]))
        result = {
            "time_utc": datetime.now(timezone.utc).isoformat(),
            "passed": increasing and expected in echoes,
            "elapsed_seconds": round(time.monotonic() - start, 3),
            "heartbeat_samples": heartbeats,
            "command_sent": expected,
            "echo_samples": echoes,
        }
        text = json.dumps(result, indent=2)
        print(text)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(text + "\n")
        return 0 if result["passed"] else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
