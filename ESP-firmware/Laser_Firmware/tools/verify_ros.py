#!/usr/bin/env python3
"""Launch the real driver in an isolated ROS domain and measure real hardware scans."""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time
os.environ['ROS_DOMAIN_ID'] = '74'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=30)
    ap.add_argument('--warmup', type=float, default=15)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--device-ip', default='')
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    rclpy.init()
    node = rclpy.create_node('lidar_hardware_verifier')
    arrivals = []; periods = []; ages = []; valid = []; stamps = []; errors = []
    last_scan = None; status = {}; initial_status = None
    begin = time.monotonic(); measure = begin+args.warmup

    def on_scan(scan):
        nonlocal last_scan
        now = time.monotonic()
        if now < measure: return
        stamp = scan.header.stamp.sec*1000000000+scan.header.stamp.nanosec
        finite = [v for v in scan.ranges if math.isfinite(v)]
        if len(scan.ranges) != 720: errors.append('wrong bin count')
        if scan.header.frame_id != 'laser_link': errors.append('wrong frame')
        if scan.angle_increment <= 0 or abs(scan.angle_max-scan.angle_increment*719) > 1e-5:
            errors.append('angle metadata inconsistent')
        if scan.time_increment != 0 or not 0.05 <= scan.scan_time <= 0.5:
            errors.append('invalid scan timing')
        if len(scan.intensities): errors.append('unexpected intensity for legacy unit')
        if any(math.isnan(v) or v == -math.inf for v in scan.ranges): errors.append('invalid range encoding')
        if any(v < scan.range_min or v > scan.range_max for v in finite): errors.append('range outside limits')
        if stamps and stamp <= stamps[-1]: errors.append('nonmonotonic timestamp')
        arrivals.append(now); periods.append(scan.scan_time); stamps.append(stamp); valid.append(len(finite))
        ages.append((node.get_clock().now().nanoseconds-stamp)/1e6)
        last_scan = scan

    def on_status(msg):
        nonlocal status, initial_status
        status = json.loads(msg.data)
        if time.monotonic() >= measure and initial_status is None:
            initial_status = copy.deepcopy(status)

    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(String, '/lidar/status', on_status, 5)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    log = args.output.with_suffix('.driver.log').open('w')
    command = [str(root/'tools/run_lidar.sh')]
    if args.device_ip: command += ['--ros-args', '-p', 'device_ip:='+args.device_ip]
    child = subprocess.Popen(command, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
    try:
        while time.monotonic() < measure+args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
            if child.poll() is not None:
                raise RuntimeError('Driver exited: '+args.output.with_suffix('.driver.log').read_text())
        summary = dict(duration_s=args.seconds, warmup_s=args.warmup, scans=len(arrivals),
            arrival_hz=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else None,
            sensor_hz=1/statistics.mean(periods) if periods else None,
            mean_valid_bins=statistics.mean(valid) if valid else None,
            stamp_age_ms_mean=statistics.mean(ages) if ages else None,
            stamp_age_ms_min=min(ages) if ages else None, stamp_age_ms_max=max(ages) if ages else None,
            structural_errors=errors, initial_status=initial_status, final_status=status)
        if last_scan:
            summary['last_scan'] = dict(ranges=[v if math.isfinite(v) else None for v in last_scan.ranges],
                angle_min=last_scan.angle_min, angle_increment=last_scan.angle_increment,
                range_max=last_scan.range_max, frame=last_scan.header.frame_id)
        args.output.write_text(json.dumps(summary, indent=2)+'\n')
        print(json.dumps({k:v for k,v in summary.items() if k not in ('last_scan','initial_status','final_status')}, indent=2))
        if len(arrivals)<args.seconds*5 or errors: raise SystemExit('Hardware ROS verification failed')
    finally:
        child.send_signal(signal.SIGINT)
        try: child.wait(timeout=5)
        except subprocess.TimeoutExpired: child.kill(); child.wait()
        log.close(); node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
