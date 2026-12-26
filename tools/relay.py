#!/usr/bin/env python3
"""ROS end of sim/relay_io.py: publishes what Isaac Sim sends from Windows.

    relay.py                one simulator at a time on port 7043, in the network of the ROS containers
    relay.py --forward      from the published port of a second container to the first one: containers in
                            Docker's host network cannot publish ports
"""

import argparse
import json
from pathlib import Path
import socket
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'sim'))
import relay_io  # noqa: E402
import simconfig  # noqa: E402


# Foxglove and the feature manager. Two numbers each: publishing a port takes it away from the containers
OTHERS = {8766: 8765, 8080: 8081}


def gateway():
    """The Docker host as seen from a bridge network."""
    for line in Path('/proc/net/route').read_text().splitlines()[1:]:
        part = line.split()
        if part[1] == '00000000':
            return socket.inet_ntoa(int(part[2], 16).to_bytes(4, 'little'))
    raise RuntimeError('No default route')


def copy(source, target):
    try:
        while data := source.recv(1 << 20):
            target.sendall(data)
    except OSError:
        pass
    for s in (source, target):
        try:
            s.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass


def forward(port, inner):
    server = socket.create_server(('0.0.0.0', port))
    print(f'Forwarding {port} to {gateway()}:{inner}', flush=True)
    while True:
        client = server.accept()[0]
        try:
            relay = socket.create_connection((gateway(), inner), timeout=5.0)
        except OSError:
            client.close()
            continue
        for s in (client, relay):
            s.settimeout(None)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=copy, args=(client, relay), daemon=True).start()
        threading.Thread(target=copy, args=(relay, client), daemon=True).start()


def serve(link):
    """Until the simulator closes the connection."""
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from ros_io import RosIO

    class Relay(RosIO):
        def _on_command(self, msg):
            super()._on_command(msg)
            link.sendall((json.dumps([self.command_time, self.command]) + '\n').encode())

        def _on_color_profile(self, msg):
            link.sendall((json.dumps({'color_profile': msg.data}) + '\n').encode())

    stream = link.makefile('rb', buffering=1 << 20)
    method, values = relay_io.unpack(stream)
    if method != 'profile':
        raise ValueError(f'Unexpected first message {method}')
    io = Relay(simconfig.load_config(values[0]), 'isaac_sim')
    executor = SingleThreadedExecutor()
    executor.add_node(io.node)

    def spin():
        try:
            executor.spin()
        except (ExternalShutdownException, OSError):
            pass

    threading.Thread(target=spin, daemon=True).start()
    link.sendall(b'ready\n')
    print(f'Simulator connected, profile {values[0]}', flush=True)
    calls = {n: getattr(io, n) for n in ('clock', 'joint_states', 'imu', 'ground_truth', 'scan', 'image')}
    try:
        while True:
            method, values = relay_io.unpack(stream)
            calls[method](*values)
    except (EOFError, OSError):
        pass
    print(f'Simulator gone, {io.dropped} images dropped here', flush=True)
    executor.shutdown()
    io.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--forward', action='store_true')
    if parser.parse_args().forward:
        for port, inner in OTHERS.items():
            threading.Thread(target=forward, args=(port, inner), daemon=True).start()
        forward(relay_io.PORT, relay_io.INNER_PORT)
    server = socket.create_server(('0.0.0.0', relay_io.INNER_PORT))
    # After a restart of the simulator the time starts again: the robot software has to be restarted anyway,
    # so one connection is enough. The container restarts this script for the next one.
    link = server.accept()[0]
    server.close()
    link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    try:
        serve(link)
    except EOFError:
        pass


if __name__ == '__main__':
    main()
