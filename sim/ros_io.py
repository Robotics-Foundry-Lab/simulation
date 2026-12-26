"""The /sim/... topics: the boundary between a simulator (Isaac Sim or mock_sim) and the ROS side.

Only standard messages cross it. Images are sent by a worker thread, so a slow subscriber costs no
simulation time; if it falls behind, frames are dropped and counted.
"""

import array
import queue
import threading

from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import String

ENCODING_DTYPE = {'mono8': np.uint8, 'rgb8': np.uint8, '32FC1': np.float32}


def as_bytes(values: np.ndarray) -> array.array:
    """uint8[] field without the slow per element check of rclpy."""
    return array.array('B', np.ascontiguousarray(values).tobytes())


class RosIO:

    def __init__(self, cfg: dict, node_name='simulator'):
        if not rclpy.ok():
            rclpy.init()
        self.cfg = cfg
        self.node = Node(node_name)
        camera = cfg['camera']['prefix']
        pub = self.node.create_publisher
        self.clock_pub = pub(Clock, '/clock', QoSProfile(depth=10))
        self.joint_pub = pub(JointState, '/sim/joint_states', 50)
        self.imu_pub = pub(Imu, '/sim/imu', 50)
        self.truth_pub = pub(Odometry, '/sim/ground_truth/odom', 10)
        self.scan_pub = pub(LaserScan, '/sim/scan', 5)
        self.image_pubs = {'tof_hits': pub(Image, '/sim/tof_hits', 5)}
        for name in ('infra_1', 'infra_2', 'depth', 'color'):
            self.image_pubs[name] = pub(Image, f'/sim/{camera}/{name}', 5)
        self.command = {}            # joint -> rad/s, robot forward positive
        self.command_time = None
        self.node.create_subscription(JointState, '/sim/joint_command', self._on_command, 10)
        self.color_profile = ''      # wanted by the navigation, e.g. 1280x720x15
        self.node.create_subscription(String, '/sim/color_profile', self._on_color_profile, 10)
        self.dropped = 0
        self._queue = queue.Queue(maxsize=8)
        self._worker = threading.Thread(target=self._send_images, daemon=True)
        self._worker.start()

    def _on_command(self, msg: JointState):
        self.command = dict(zip(msg.name, msg.velocity))
        self.command_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_color_profile(self, msg: String):
        self.color_profile = msg.data

    def wheel_command(self, now: float, timeout=0.5) -> dict:
        """Latest wheel speeds; nothing if the command node died."""
        if self.command_time is None or now - self.command_time > timeout:
            return {}
        return self.command

    def spin_once(self):
        """Handle what has arrived."""
        for _ in range(10):
            before = self.command_time
            rclpy.spin_once(self.node, timeout_sec=0.0)
            if self.command_time == before:
                return

    @staticmethod
    def stamp(msg, t: float):
        ns = int(round(t * 1e9))
        msg.sec, msg.nanosec = ns // 10**9, ns % 10**9

    def clock(self, t):
        msg = Clock()
        self.stamp(msg.clock, t)
        self.clock_pub.publish(msg)

    def joint_states(self, t, velocities: dict, positions: dict = None):
        msg = JointState()
        self.stamp(msg.header.stamp, t)
        msg.name = list(velocities)
        msg.velocity = [float(v) for v in velocities.values()]
        if positions:
            msg.position = [float(positions[n]) for n in msg.name]
        self.joint_pub.publish(msg)

    def imu(self, t, accel, gyro):
        """In the optical frame of the IMU; accel at rest = reaction to gravity."""
        msg = Imu()
        self.stamp(msg.header.stamp, t)
        msg.header.frame_id = f'{self.cfg["camera"]["prefix"]}_gyro_optical_frame'
        a, w = msg.linear_acceleration, msg.angular_velocity
        a.x, a.y, a.z = (float(v) for v in accel)
        w.x, w.y, w.z = (float(v) for v in gyro)
        msg.orientation_covariance[0] = -1.0
        self.imu_pub.publish(msg)

    def ground_truth(self, t, position, quat_wxyz, linear, angular):
        """Pose of base_link in the world, velocities in base_link. For evaluation only."""
        msg = Odometry()
        self.stamp(msg.header.stamp, t)
        msg.header.frame_id, msg.child_frame_id = 'world', 'base_link'
        p = msg.pose.pose.position
        p.x, p.y, p.z = (float(v) for v in position)
        w, x, y, z = (float(v) for v in quat_wxyz)
        msg.pose.pose.orientation = Quaternion(x=x, y=y, z=z, w=w)
        v, a = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = (float(c) for c in linear)
        a.x, a.y, a.z = (float(c) for c in angular)
        self.truth_pub.publish(msg)

    def scan(self, t, angle_min, angle_increment, ranges):
        """Any start angle and direction, in the laser frame; no return = inf."""
        msg = LaserScan()
        self.stamp(msg.header.stamp, t)
        msg.header.frame_id = self.cfg['lidar']['frame']
        n = len(ranges)
        msg.angle_min, msg.angle_increment = float(angle_min), float(angle_increment)
        msg.angle_max = float(angle_min + (n - 1) * angle_increment)
        msg.scan_time = 1.0 / self.cfg['rates']['lidar']
        msg.time_increment = msg.scan_time / n
        msg.range_min, msg.range_max = float(self.cfg['lidar']['near']), float(self.cfg['lidar']['far'])
        msg.ranges = array.array('f', np.asarray(ranges, np.float32).tobytes())
        self.scan_pub.publish(msg)

    def image(self, t, name, encoding, pixels: np.ndarray):
        """name: tof_hits, infra_1, infra_2, depth or color."""
        try:
            self._queue.put_nowait((t, name, encoding, pixels))
        except queue.Full:
            self.dropped += 1

    def _send_images(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            t, name, encoding, pixels = item
            pixels = np.asarray(pixels, ENCODING_DTYPE[encoding])
            msg = Image()
            self.stamp(msg.header.stamp, t)
            msg.height, msg.width = pixels.shape[:2]
            msg.encoding = encoding
            msg.step = pixels[0].nbytes
            msg.data = as_bytes(pixels)
            self.image_pubs[name].publish(msg)

    def close(self):
        self._queue.put(None)
        self._worker.join(timeout=2.0)
        self.node.destroy_node()
        rclpy.try_shutdown()
