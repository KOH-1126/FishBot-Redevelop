#!/usr/bin/env python3
"""USB/UDP PID console, CSV recorder and VOFA+ relay. USB requires pyserial."""
import argparse
import csv
import math
import queue
from datetime import datetime
from pathlib import Path
import socket
import struct
import threading
import time

CAPTURE_DIR = Path(__file__).resolve().parents[3] / 'data/local/motor_control/captures'

CHANNELS = (
    'target_left_mps', 'target_right_mps', 'speed_left_mps', 'speed_right_mps',
    'duty_left_pct', 'duty_right_pct', 'raw_left_mps', 'raw_right_mps',
    'dt_ms', 'enabled', 'fault', 'sequence', 'device_time_s', 'duty_limit_pct',
    'reference_left_mps', 'reference_right_mps', 'ramp_rate_mps2',
)
TAIL = bytes((0, 0, 0x80, 0x7f))


def decode_serial_frame(line):
    if not line.startswith(b'd:'):
        raise ValueError('not telemetry')
    values = tuple(float(value) for value in line[2:].strip().split(b','))
    if len(values) not in (14, len(CHANNELS)) or not all(math.isfinite(v) for v in values):
        raise ValueError('invalid FireWater packet')
    return struct.pack('<' + str(len(values)) + 'f', *values) + TAIL


def decode_frame(packet):
    if len(packet) not in (60, 72) or packet[-4:] != TAIL:
        raise ValueError('invalid JustFloat packet')
    return struct.unpack('<' + str((len(packet)-4)//4) + 'f', packet[:-4])


class Client:
    def __init__(self, host, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((socket.gethostbyname(host), port))
        self.sock.settimeout(0.4)
        self.lock = threading.Lock()

    def command(self, text):
        with self.lock:
            # Drain any late acknowledgement from a previous timed-out request.
            self.sock.setblocking(False)
            try:
                while True:
                    self.sock.recv(2048)
            except BlockingIOError:
                pass
            finally:
                self.sock.settimeout(0.4)
            self.sock.send(text.encode('ascii'))
            return self.sock.recv(2048).decode('ascii', errors='replace')

    def close(self):
        self.sock.close()


class SerialClient:
    """One reader demultiplexes ASCII replies and FireWater telemetry."""
    def __init__(self, port, baud, on_frame=None):
        import serial
        self.serial = serial.Serial()
        self.serial.port = port
        self.serial.baudrate = baud
        self.serial.timeout = 0.1
        self.serial.write_timeout = 0.4
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.exclusive = True
        self.serial.open()
        self.on_frame = on_frame
        self.replies = queue.Queue()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.error = None
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        pending = bytearray()
        try:
            while not self.stop.is_set():
                pending.extend(self.serial.read(self.serial.in_waiting or 1))
                while b'\n' in pending:
                    line, _, remainder = pending.partition(b'\n')
                    pending = bytearray(remainder)
                    line = bytes(line).strip()
                    if line.startswith(b'd:'):
                        try:
                            packet = decode_serial_frame(line)
                        except (ValueError, OverflowError):
                            continue
                        if self.on_frame:
                            self.on_frame(packet)
                    elif line.startswith((b'OK ', b'ERR ')):
                        self.replies.put(line.decode('ascii', errors='replace'))
                if len(pending) > 4096:
                    pending.clear()
        except Exception as exc:
            self.error = exc

    def command(self, text):
        with self.lock:
            if self.error:
                raise OSError(f'serial reader failed: {self.error}')
            while True:
                try:
                    self.replies.get_nowait()
                except queue.Empty:
                    break
            try:
                self.serial.write((text + '\n').encode('ascii'))
                return self.replies.get(timeout=0.8)
            except queue.Empty as exc:
                raise TimeoutError(f'no serial acknowledgement for {text}') from exc
            except Exception as exc:
                raise OSError(str(exc)) from exc

    def close(self):
        self.stop.set()
        self.thread.join()
        self.serial.close()


class Capture:
    def __init__(self, args):
        self.sock = None
        if not getattr(args, 'serial', None):
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(('0.0.0.0', args.listen_port))
            self.sock.settimeout(0.2)
        self.relay = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.forward = (args.forward_host, args.forward_port) if args.forward_port else None
        self.path = Path(args.csv) if args.csv else CAPTURE_DIR / datetime.now().strftime('%Y-%m-%d_%H%M%S_%f.csv')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open('w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(('host_time_s',) + CHANNELS)
        self.stop = threading.Event()
        self.count = 0
        self.last_packet_time = None
        self.latest_values = None
        self.error = None
        self.thread = None
        if self.sock:
            self.thread = threading.Thread(target=self.run, daemon=True)
            self.thread.start()

    def accept_packet(self, packet):
        values = decode_frame(packet)
        if len(values) == 14:
            # Legacy firmware used the raw command as its internal reference.
            values += (values[0], values[1], 0.0)
        self.writer.writerow((time.time(),) + values)
        self.count += 1
        self.latest_values = values
        self.last_packet_time = time.monotonic()
        if self.count % 50 == 0:
            self.file.flush()
        if self.forward:
            self.relay.sendto(packet, self.forward)

    def run(self):
        try:
            while not self.stop.is_set():
                try:
                    packet, _ = self.sock.recvfrom(2048)
                except socket.timeout:
                    continue
                try:
                    self.accept_packet(packet)
                except ValueError:
                    continue
        except Exception as exc:
            self.error = exc
        finally:
            self.file.flush()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join()
        if self.sock:
            self.sock.close()
        self.relay.close()
        self.file.close()
        print(f'Saved {self.count} frames to {self.path.resolve()}')
        if self.error:
            print(f'Capture error: {self.error}')
        if not self.count:
            print('No telemetry received: check USB/STREAM or Wi-Fi/SUB/firewall.')


def shell(client):
    quit_event = threading.Event()
    active = threading.Event()

    def heartbeat():
        while not quit_event.wait(0.2):
            if active.is_set():
                try:
                    client.command('PING')
                except OSError as exc:
                    active.clear()
                    print(f'\nHeartbeat failed ({exc}); automatic heartbeat stopped. Recheck STATUS before ENABLE.')

    thread = threading.Thread(target=heartbeat, daemon=True)
    thread.start()
    print('Commands: SPEED l r | TWIST v w | ODOM | PWM l r | PID L/R/B kp ki kd | LIMIT pct | RAMP m/s^2 | ENABLE | STOP | STATUS | quit')
    print('Units: m/s, rad/s and duty %. ENABLE starts heartbeat; quit/Ctrl-C sends STOP.')
    try:
        while True:
            try:
                text = input('pid> ').strip().upper()
            except EOFError:
                break
            if text in ('QUIT', 'EXIT'):
                break
            if not text:
                continue
            if text == 'STOP':
                active.clear()
            try:
                reply = client.command(text)
                print(reply)
                if text == 'ENABLE' and reply == 'OK ENABLE':
                    active.set()
            except OSError as exc:
                active.clear()
                print(f'Command failed: {exc}')
    finally:
        active.clear()
        quit_event.set()
        thread.join()
        try:
            print(client.command('STOP'))
        except OSError:
            print('STOP acknowledgement unavailable; firmware command timeout is 1 second.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', metavar='DEVICE', help='USB serial device, e.g. /dev/ttyUSB0; overrides UDP')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--host', default='192.168.4.1')
    parser.add_argument('--port', type=int, default=1347)
    parser.add_argument('--listen-port', type=int, default=1349)
    parser.add_argument('--forward-host', default='127.0.0.1')
    parser.add_argument('--forward-port', type=int, default=1348, help='VOFA+ UDP port; 0 disables relay')
    parser.add_argument('--csv', help='CSV path for shell/record')
    sub = parser.add_subparsers(dest='mode', required=True)
    sub.add_parser('shell', help='Interactive tuning, heartbeat, recording and VOFA+ relay')
    cmd = sub.add_parser('command', help='One command; does not maintain heartbeat')
    cmd.add_argument('text', nargs='+')
    record = sub.add_parser('record', help='Record and relay telemetry without enabling motors')
    record.add_argument('--seconds', type=float, default=30)
    args = parser.parse_args()
    client = None
    capture = None
    try:
        if args.mode != 'command':
            capture = Capture(args)
        if args.serial:
            client = SerialClient(args.serial, args.baud, capture.accept_packet if capture else None)
            # Opening a USB adapter can reset the ESP32; wait through startup.
            deadline = time.monotonic() + 5
            while True:
                try:
                    reply = client.command('STATUS')
                    if reply.startswith('OK '):
                        break
                except TimeoutError:
                    pass
                if time.monotonic() >= deadline:
                    raise TimeoutError('ESP32 did not become ready')
                time.sleep(0.1)
        else:
            client = Client(args.host, args.port)
        if args.mode == 'command':
            print(client.command(' '.join(args.text).upper()))
            return
        if args.serial:
            # Take ownership at zero output; starting the console never starts wheels.
            print(client.command('STOP'))
            print(client.command('STREAM 1'))
        else:
            print(client.command(f'SUB {args.listen_port}'))
        print(client.command('STATUS'))
        print(f'VOFA+ UDP listen port: {args.forward_port}; CSV: {capture.path}')
        if args.mode == 'shell':
            shell(client)
        else:
            time.sleep(max(0, args.seconds))
    except KeyboardInterrupt:
        pass
    except ImportError:
        parser.exit(1, 'USB requires pyserial: use ~/.platformio/penv/bin/python or install tools/requirements.txt\n')
    except OSError as exc:
        parser.exit(1, f'Communication error: {exc}\n')
    finally:
        if client and args.serial and capture:
            try:
                client.command('STREAM 0')
            except OSError:
                pass
        if client:
            client.close()  # stop serial callbacks before closing the capture file
        if capture:
            capture.close()


if __name__ == '__main__':
    main()
