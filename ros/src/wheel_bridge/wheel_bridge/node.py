"""Replacement of motor_control for first tests: /cmd_vel_mux -> /sim/joint_command, wheels -> /odom_wheel.

Uses the formulas of the robot's motor_control.py itself (from ROBOT_WS). Do not run it together with
motor_control: both publish /odom_wheel. No ramp, no battery, no bus: use ddsm210_emulator for those.
"""

import importlib.util
import math
import os
from pathlib import Path
import sys

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

RPM = 2 * math.pi / 60
LEFT, RIGHT = ('front_left', 'rear_left'), ('rear_right', 'front_right')
CMD_TIMEOUT = 0.5       # as in motor_control


def robot_formulas():
    """motor_control.py from the robot's repo. Its package has the same name as others: load by path."""
    src = Path(os.environ.get('ROBOT_WS', '/robot_ws')) / 'motor_control/src/roberta'
    sys.path.insert(0, str(src))        # for its own "from roberta.crc8 import"
    try:
        spec = importlib.util.spec_from_file_location('robot_motor_control', src / 'roberta/motor_control.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(src))


class WheelBridge(Node):

    def __init__(self):
        super().__init__('wheel_bridge')
        root = os.environ.get('SIM_ROOT', '/simulation')
        with open(self.declare_parameter('config', f'{root}/config/physics.yaml').value) as f:
            cfg = yaml.safe_load(f)
        self.mc = robot_formulas()
        r = cfg['robot']
        self.geometry = (r['half_wheelbase'], r['half_track'], r['wheel_radius'])
        self.limit = min(cfg['motor']['rpm_limit'],
                         cfg['motor']['rpm_per_volt'] * cfg['motor']['battery_voltage'])
        self.slip = cfg['motor']['odometry_yaw_slip']
        self.rpm = (0.0, 0.0)
        self.now = self.last_cmd = self.last_odom = self.due = None
        self.x = self.y = self.yaw = 0.0
        self.cmd_pub = self.create_publisher(JointState, '/sim/joint_command', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_wheel', 10)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', 10)
        self.create_subscription(Twist, '/cmd_vel_mux', self.on_cmd, 10)
        self.create_subscription(JointState, '/sim/joint_states', self.on_state, 50)
        self.get_logger().info('Wheel bridge started')

    def on_cmd(self, msg: Twist):
        l_x, l_y, radius = self.geometry
        self.rpm = self.mc.twist_to_rpm(msg.linear.x, msg.angular.z, l_x, l_y, radius, self.limit)
        self.last_cmd = self.now

    def on_state(self, msg: JointState):
        self.now = now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_cmd is None or not 0 <= now - self.last_cmd < CMD_TIMEOUT:
            self.rpm = (0.0, 0.0)
        cmd = JointState()
        cmd.header.stamp = msg.header.stamp
        cmd.name = [*LEFT, *RIGHT]
        cmd.velocity = [self.rpm[0] * RPM] * 2 + [self.rpm[1] * RPM] * 2
        self.cmd_pub.publish(cmd)
        if self.last_odom is None or now < self.last_odom:      # first message or simulator restarted
            self.last_odom = self.due = now
        if now < self.due - 1e-6:
            return
        self.due += 0.02                # 50 Hz on average, 180 Hz does not divide evenly
        dt = now - self.last_odom
        self.last_odom = now
        speed = dict(zip(msg.name, msg.velocity))
        left, right = (sum(speed[n] for n in side) / 2 / RPM for side in (LEFT, RIGHT))
        l_x, l_y, radius = self.geometry
        v, omega = self.mc.rpm_to_twist(left, right, radius, l_x, l_y)
        omega *= self.slip
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += omega * dt
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id, odom.child_frame_id = 'odom_wheel', 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.covariance[0], odom.twist.covariance[35] = 0.01, 10.0
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, omega
        self.odom_pub.publish(odom)
        wheels = JointState()
        wheels.header.stamp = msg.header.stamp
        wheels.name, wheels.velocity = list(msg.name), list(msg.velocity)
        self.wheel_pub.publish(wheels)


def main(args=None):
    rclpy.init(args=args)
    node = WheelBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
