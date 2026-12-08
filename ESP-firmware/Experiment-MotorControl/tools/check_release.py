#!/usr/bin/env python3
"""USB release preflight. Only enables at ZERO target; never requests powered motion."""
import argparse
from datetime import datetime
import json
import time
from types import SimpleNamespace
from pid_client import CAPTURE_DIR, SerialClient, Capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', default='/dev/ttyUSB0')
    args = parser.parse_args()
    base = CAPTURE_DIR / datetime.now().strftime('release_wifi_off_preflight_%Y-%m-%d_%H%M%S_%f')
    capture = Capture(SimpleNamespace(serial=args.serial, forward_host='127.0.0.1', forward_port=0,
                                     csv=str(base.with_suffix('.csv'))))
    client = None
    checks = []
    def command(text):
        reply = client.command(text)
        checks.append(dict(command=text, response=reply, host_time_s=time.time()))
        print(text, '=>', reply, flush=True)
        return reply
    try:
        client = SerialClient(args.serial, 115200, capture.accept_packet)
        time.sleep(.2)
        command('STOP')
        command('STREAM 1')
        time.sleep(.1)
        state = command('STATUS')
        for expected in ['enabled=0 fault=0', 'limit=95.0', 'PID_L=400.000,900.000,0.000',
                         'PID_R=400.000,900.000,0.000', 'ramp=0.300', 'wifi=off', 'duty=0,0']:
            assert expected in state, (expected, state)
        assert command('SPEED 0.12 -0.10') == 'OK SPEED'
        time.sleep(.08)
        state = command('STATUS')
        assert 'target=0.120,-0.100' in state and 'ref=0.0000,0.0000' in state and 'duty=0,0' in state
        for text in ['SPEED nan 0', 'SPEED 0.46 0', 'LIMIT 0', 'RAMP -1', 'RAMP 3', 'PID B -1 900 0', 'SUB 1349']:
            assert command(text).startswith('ERR ')
        command('STOP')
        time.sleep(.1)
        assert max(abs(capture.latest_values[i]) for i in [2,3]) < .005, 'Wheels must be stationary before zero-target enable'
        # Explicitly test lease expiration at zero target, with no SPEED/PING refresh.
        assert command('ENABLE') == 'OK ENABLE'
        assert command('ENABLE') == 'OK ENABLE'  # Idempotent running enable.
        time.sleep(1.15)
        state = command('STATUS')
        assert 'enabled=0 fault=1' in state and 'target=0.000,0.000' in state
        assert 'ref=0.0000,0.0000' in state and 'duty=0,0' in state
        command('ENABLE')  # Clear latched fault at zero target.
        command('STOP')
        time.sleep(.08)
        state = command('STATUS')
        assert 'enabled=0 fault=0' in state and 'duty=0,0' in state and 'wifi=off' in state
        assert capture.count > 50
    finally:
        try:
            if client:
                try:
                    command('STOP')
                    command('STREAM 0')
                finally:
                    client.close()
        finally:
            capture.close()
            base.with_suffix('.json').write_text(json.dumps(dict(
                purpose='Zero-output USB release preflight, intentional watchdog fault then cleared', checks=checks), indent=2))
    print('Release preflight passed; motors disabled, all requested powered outputs were zero.')


if __name__ == '__main__':
    main()
