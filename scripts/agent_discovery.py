#!/usr/bin/env python3
"""Run an Agent with a small LAN discovery responder, sharing its lifetime."""

import argparse
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys

REQUEST = struct.Struct('!4sBBI')
REPLY = struct.Struct('!4sBBIH')
VERSION = 1


def reply_for(data, agent_port, domain):
    if len(data) != REQUEST.size:
        return None
    magic, version, requested_domain, nonce = REQUEST.unpack(data)
    if magic != b'FBRQ' or version != VERSION or requested_domain != domain or nonce == 0:
        return None
    return REPLY.pack(b'FBRA', VERSION, domain, nonce, agent_port)


def process_identity(pid):
    """Distinguish a still-running Linux process from a reused PID or zombie."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return fields[19] if fields[0] != 'Z' else None
    except (FileNotFoundError, ProcessLookupError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8888)
    parser.add_argument('--discovery-port', type=int, default=8890)
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--attach-pid', type=int,
                        help='Advertise an already running Agent; never stop that process')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not (1024 <= args.port <= 65535 and 1024 <= args.discovery_port <= 65535
            and args.port != args.discovery_port and 0 <= args.domain <= 232):
        parser.error('Invalid Agent port, discovery port or ROS domain')
    if bool(command) == bool(args.attach_pid):
        parser.error('Provide either an Agent command or --attach-pid')
    identity = process_identity(args.attach_pid) if args.attach_pid else None
    if args.attach_pid and identity is None:
        parser.error('The Agent process is not running')

    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    child = None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            # Exclusive bind: two Agents must not compete to advertise this computer.
            sock.bind(('0.0.0.0', args.discovery_port))
            sock.settimeout(0.2)
            if command:
                child = subprocess.Popen(command)
            print(f'Agent discovery: UDP {args.discovery_port} -> Agent UDP {args.port}, '
                  f'domain {args.domain}', flush=True)
            clients = set()
            while not stopping:
                if child is not None:
                    status = child.poll()
                    if status is not None:
                        return status if status >= 0 else 128 - status
                elif process_identity(args.attach_pid) != identity:
                    return 0
                try:
                    data, peer = sock.recvfrom(64)
                except socket.timeout:
                    continue
                response = reply_for(data, args.port, args.domain)
                if response is not None:
                    try:
                        sock.sendto(response, peer)
                    except OSError as error:
                        print(f'Discovery reply failed: {error}', file=sys.stderr, flush=True)
                        continue
                    if peer[0] not in clients:
                        clients.add(peer[0])
                        print(f'Agent discovery reply to {peer[0]}', flush=True)
            return 0
    except (OSError, subprocess.SubprocessError) as error:
        print(f'Agent/discovery startup failed: {error}', file=sys.stderr, flush=True)
        return 1
    finally:
        if child is not None and child.poll() is None:
            # The supervisor may have signalled the whole process group already.
            for signum, timeout in ((signal.SIGINT, 3), (signal.SIGTERM, 1), (signal.SIGKILL, 1)):
                if child.poll() is not None:
                    break
                try:
                    child.send_signal(signum)
                    child.wait(timeout=timeout)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue


if __name__ == '__main__':
    sys.exit(main())
