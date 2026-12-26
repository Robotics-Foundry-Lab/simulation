"""Isaac Sim on Windows, ROS in Docker: sends the calls of RosIO over one TCP connection.

In the container tools/relay.py makes the same calls on the real RosIO. Needed because DDS does not find
its way from Windows into the virtual machine of Docker Desktop. No ROS needed here.
"""

import json
import queue
import socket
import threading
import time

import numpy as np

PORT = 7042           # published by Docker on Windows
INNER_PORT = 7043     # of the relay itself; Docker's proxy occupies the first one there


def pack(method, args) -> list:
    """One message: length of the JSON part (4 bytes), JSON, data of the arrays."""
    arrays, plain = [], []
    for a in args:
        if isinstance(a, np.ndarray):
            a = np.ascontiguousarray(a)
            arrays.append(a.tobytes())
            plain.append({'dtype': a.dtype.str, 'shape': a.shape})
        elif isinstance(a, dict):
            plain.append({'dict': {k: float(v) for k, v in a.items()}})
        else:
            plain.append(a if isinstance(a, (str, type(None))) else float(a))
    head = json.dumps([method, plain]).encode()
    return [len(head).to_bytes(4, 'little') + head, *arrays]


def read_exactly(stream, n):
    out = stream.read(n)
    if out is None or len(out) < n:
        raise EOFError
    return out


def unpack(stream) -> tuple:
    method, plain = json.loads(read_exactly(stream, int.from_bytes(read_exactly(stream, 4), 'little')))
    args = []
    for a in plain:
        if isinstance(a, dict) and 'dtype' in a:
            dtype = np.dtype(a['dtype'])
            n = int(np.prod(a['shape'])) * dtype.itemsize
            args.append(np.frombuffer(read_exactly(stream, n), dtype).reshape(a['shape']))
        else:
            args.append(a['dict'] if isinstance(a, dict) else a)
    return method, args


def connect(address, profile, wait=60.0):
    """(socket, reader) of a relay that is ready. The port answers before the relay behind it runs."""
    end = time.monotonic() + wait
    while True:
        try:
            link = socket.create_connection(address, timeout=5.0)
            link.sendall(b''.join(pack('profile', (profile,))))
            reader = link.makefile('rb')
            if reader.readline().strip() == b'ready':
                link.settimeout(None)
                link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                return link, reader
        except OSError:
            pass
        if time.monotonic() > end:
            raise RuntimeError(f'No relay at {address[0]}:{address[1]}. Is the ROS side running '
                               '(docker/sim.sh up --sim windows)?')
        time.sleep(1.0)


class RelayIO:
    """Same interface as RosIO."""

    MAX_IMAGES = 12

    def __init__(self, cfg, address):
        host, _, port = address.partition(':')
        self.link, self.reader = connect((host, int(port or PORT)), cfg['profile'])
        self.command, self.command_time, self.color_profile = {}, None, ''
        self.dropped, self.images, self.failed = 0, 0, False
        self._queue, self._lock = queue.Queue(), threading.Lock()
        threading.Thread(target=self._receive, daemon=True).start()
        self._writer = threading.Thread(target=self._write, daemon=True)
        self._writer.start()

    def _receive(self):
        try:
            for line in self.reader:
                message = json.loads(line)
                if isinstance(message, dict):
                    self.color_profile = message['color_profile']
                else:
                    self.command_time, self.command = message
        except OSError:
            pass
        self.failed = True

    def _write(self):
        pipe = self.link.makefile('wb', buffering=1 << 16)
        try:
            while True:
                item = self._queue.get()
                if item is None:
                    break
                method, args = item
                for part in pack(method, args):
                    pipe.write(part)
                if method == 'image':
                    with self._lock:
                        self.images -= 1
                if self._queue.empty():
                    pipe.flush()
            pipe.flush()
            self.link.shutdown(socket.SHUT_WR)
        except OSError:
            self.failed = True

    def _send(self, method, *args):
        if self.failed:
            raise RuntimeError('The ROS side has stopped')
        self._queue.put((method, args))

    def wheel_command(self, now, timeout=0.5):
        return {} if self.command_time is None or now - self.command_time > timeout else self.command

    def spin_once(self):
        pass

    def clock(self, t):
        self._send('clock', t)

    def joint_states(self, t, velocities, positions=None):
        self._send('joint_states', t, velocities, positions)

    def imu(self, t, accel, gyro):
        self._send('imu', t, np.array(accel, float), np.array(gyro, float))

    def ground_truth(self, t, position, quat_wxyz, linear, angular):
        self._send('ground_truth', t, *(np.array(a, float) for a in (position, quat_wxyz, linear, angular)))

    def scan(self, t, angle_min, angle_increment, ranges):
        self._send('scan', t, angle_min, angle_increment, ranges)

    def image(self, t, name, encoding, pixels):
        if self.images >= self.MAX_IMAGES:
            self.dropped += 1
            return
        with self._lock:
            self.images += 1
        self._send('image', t, name, encoding, pixels)

    def close(self):
        self._queue.put(None)
        self._writer.join(timeout=5.0)
        self.link.close()
