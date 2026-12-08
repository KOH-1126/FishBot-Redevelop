#!/usr/bin/env python3
"""Finite USB/UDP wheel-speed trial. Always sends STOP on exit and records CSV.
Example: python3 tools/run_trial.py trials/ground_01.json --host <ESP32-IP>
Without --host, uses USB /dev/ttyUSB0. --dry-run validates without opening a link.
"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import time
from types import SimpleNamespace
from pid_client import CAPTURE_DIR, SerialClient, Client, Capture


def load_plan(path):
    data = json.loads(Path(path).read_text())
    plan = data.get('plan', data)
    if not plan.get('stages') or not plan.get('name'):
        raise ValueError('Plan needs a name and stages')
    if Path(plan['name']).name != plan['name'] or '.' in plan['name']:
        raise ValueError('Plan name must be a plain filename stem')
    for stage in plan['stages']:
        duration = stage['seconds']
        if not isinstance(duration, (int, float)) or not math.isfinite(duration) or not 0 < duration <= 60:
            raise ValueError('Each stage must have a duration in (0,60] seconds')
        if not stage.get('commands') or any('\n' in c or '\r' in c for c in stage['commands']):
            raise ValueError('Each stage needs single-line commands')
    for name, default in [('telemetry_timeout_s', .5), ('max_measured_speed_mps', .35)]:
        value = plan.get(name, default)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'Invalid {name}')
    return plan


def check_telemetry(capture, plan):
    if capture.error:
        raise RuntimeError(f'Capture failed: {capture.error}')
    if capture.last_packet_time is None or time.monotonic() - capture.last_packet_time > plan.get('telemetry_timeout_s', .5):
        raise RuntimeError('Telemetry missing/stale; stopping trial')
    values = capture.latest_values
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError('Non-finite telemetry; stopping trial')
    if values[10] != 0:
        raise RuntimeError(f'Controller fault {values[10]}; stopping trial')
    if max(abs(values[2]), abs(values[3])) > plan.get('max_measured_speed_mps', .35):
        raise RuntimeError('Measured speed exceeds trial limit; stopping trial')


def run(args, plan):
    base = args.output_dir / plan['name']
    if base.with_suffix('.csv').exists():
        base = base.with_name(base.name + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    serial_port = None if args.host else (args.serial or '/dev/ttyUSB0')
    capture = Capture(SimpleNamespace(serial=serial_port, listen_port=args.listen_port,
        forward_host='127.0.0.1', forward_port=1348, csv=str(base.with_suffix('.csv'))))
    client, log, active = None, [], False

    def command(text):
        reply = client.command(text)
        print(text, '=>', reply, flush=True)
        if not reply.startswith('OK '):
            raise RuntimeError(reply)
        return reply

    try:
        client = Client(args.host, args.port) if args.host else SerialClient(serial_port, 115200, capture.accept_packet)
        deadline = time.monotonic() + 5
        while True:
            try:
                command('STATUS')
                break
            except TimeoutError:
                if time.monotonic() >= deadline:
                    raise
        command('STOP')
        command(f'SUB {args.listen_port}' if args.host else 'STREAM 1')
        deadline = time.monotonic() + 2
        while capture.last_packet_time is None and time.monotonic() < deadline:
            time.sleep(.02)
        check_telemetry(capture, plan)  # Require actual feedback before any ENABLE.
        for text in plan.get('setup', []):
            command(text)
        for stage in plan['stages']:
            check_telemetry(capture, plan)
            entry = dict(stage, start_host_time_s=time.time())
            log.append(entry)
            print('STAGE', stage['label'], flush=True)
            for text in stage['commands']:
                command(text)
                if text == 'ENABLE':
                    active = True
                elif text == 'STOP':
                    active = False
            deadline = time.monotonic() + stage['seconds']
            while time.monotonic() < deadline:
                if getattr(client, 'error', None):
                    raise RuntimeError(client.error)
                check_telemetry(capture, plan)
                if active and client.command('PING') != 'OK PING':
                    raise RuntimeError('Heartbeat acknowledgement failed')
                time.sleep(min(.1, max(0, deadline - time.monotonic())))
            entry['end_host_time_s'] = time.time()
            command('STATUS')
    finally:
        try:
            if client:
                try:
                    command('STOP')
                    time.sleep(.15)
                    command('STATUS')
                    if not args.host:
                        command('STREAM 0')
                except OSError as exc:
                    print('STOP acknowledgement unavailable; firmware timeout remains active:', exc, flush=True)
                finally:
                    client.close()
        finally:
            capture.close()
            base.with_suffix('.json').write_text(json.dumps(dict(plan=plan, stages=log), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan')
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument('--host', help='ESP32 Wi-Fi address; enables UDP')
    transport.add_argument('--serial', help='USB serial device (default /dev/ttyUSB0)')
    parser.add_argument('--port', type=int, default=1347)
    parser.add_argument('--listen-port', type=int, default=1349)
    parser.add_argument('--output-dir', type=Path, default=CAPTURE_DIR, help='Directory for CSV and JSON recordings')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    plan = load_plan(args.plan)
    if args.dry_run:
        print(json.dumps(plan, indent=2))
        return
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    run(args, plan)


if __name__ == '__main__':
    main()
