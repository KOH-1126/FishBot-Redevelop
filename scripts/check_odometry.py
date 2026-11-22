#!/usr/bin/env python3
"""Read-only ESP32 /odom check. Does not publish cmd_vel or move the robot."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=35)
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0 < args.duration < args.timeout:
        parser.error("Require 0 < duration < timeout")
    rclpy.init()
    node = rclpy.create_node("fishbot_odometry_check")
    samples = []

    def receive(msg):
        q = msg.pose.pose.orientation
        samples.append({
            "received": time.monotonic(),
            "stamp_ns": msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
            "age_s": (time.time_ns() - (msg.header.stamp.sec * 1_000_000_000
                                       + msg.header.stamp.nanosec)) / 1e9,
            "frame": msg.header.frame_id, "child": msg.child_frame_id,
            "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
            "v": msg.twist.twist.linear.x, "w": msg.twist.twist.angular.z,
            "quaternion_norm": math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w),
            "pose_variance_x": msg.pose.covariance[0],
            "twist_variance_x": msg.twist.covariance[0],
        })

    # Reliable publisher also supports Nav2/default reliable subscribers.
    node.create_subscription(Odometry, "/odom", receive, 10)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(samples) > 1 and samples[-1]["received"] - samples[0]["received"] >= args.duration:
                break
        observed = samples[-1]["received"] - samples[0]["received"] if len(samples) > 1 else 0
        hz = (len(samples) - 1) / observed if observed else 0
        increasing = len(samples) > 1 and all(
            b["stamp_ns"] > a["stamp_ns"] for a, b in zip(samples, samples[1:]))
        frames = bool(samples) and all(s["frame"] == "odom" and s["child"] == "base_footprint"
                                      for s in samples)
        valid = bool(samples) and all(
            all(math.isfinite(s[key]) for key in ("x", "y", "v", "w", "quaternion_norm"))
            and abs(s["quaternion_norm"] - 1) < 1e-6
            and s["pose_variance_x"] > 0 and s["twist_variance_x"] > 0 for s in samples)
        synchronized = bool(samples) and all(-0.05 <= s["age_s"] <= 1.0 for s in samples)
        result = {
            "passed": observed >= args.duration and 16 <= hz <= 24
                      and increasing and frames and valid and synchronized,
            "samples": len(samples), "observed_s": round(observed, 3),
            "received_hz": round(hz, 3), "timestamps_increasing": increasing,
            "frames_correct": frames, "values_valid": valid,
            "timestamps_match_host": synchronized,
            "min_age_ms": round(min(s["age_s"] for s in samples) * 1000, 3) if samples else None,
            "max_age_ms": round(max(s["age_s"] for s in samples) * 1000, 3) if samples else None,
            "max_gap_ms": round(max(b["received"] - a["received"]
                                     for a, b in zip(samples, samples[1:])) * 1000, 3)
                          if len(samples) > 1 else None,
            "max_abs_wheel_odom_speed": max(abs(s["v"]) for s in samples) if samples else None,
            "first": samples[0] if samples else None,
            "last": samples[-1] if samples else None,
        }
        output = json.dumps(result, indent=2)
        print(output)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(output + "\n")
        return 0 if result["passed"] else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
