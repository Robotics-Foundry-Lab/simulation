"""Emulated DDSM210 bus on a pseudo terminal, for the unmodified motor_control node.

    motor_control <-> pty <-> this node -> /sim/joint_command, <- /sim/joint_states

The pseudo terminal is linked to the parameter `link` (default /dev/ttyDDSM210); give this path to
motor_control as `uart_port`. Both have to run on the same computer and see the same /dev/pts.

Faults at runtime, id 0 = all motors (std_msgs/String on /sim/motor_fault):
    ros2 topic pub --once /sim/motor_fault std_msgs/String "data: '2 no_reply'"
    faults: none, no_reply, overcurrent, power_loss; "battery 8.5" sets the battery voltage
"""

import os
import select
import threading
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from .bus import Bus


class Ddsm210Emulator(Node):

    def __init__(self):
        super().__init__('ddsm210_emulator')
        root = os.environ.get('SIM_ROOT', '/simulation')
        config = self.declare_parameter('config', os.path.join(root, 'config', 'physics.yaml')).value
        self.link = self.declare_parameter('link', '/dev/ttyDDSM210').value
        with open(config) as f:
            self.bus = Bus.from_config(yaml.safe_load(f)['motor'])
        self.lock = threading.Lock()
        self.last = None

        self.master, self.slave = os.openpty()          # the slave stays open: no EIO between clients
        tty.setraw(self.slave)
        os.chmod(os.ttyname(self.slave), 0o666)         # motor_control runs as another user
        if os.path.islink(self.link):
            os.unlink(self.link)
        os.symlink(os.ttyname(self.slave), self.link)

        self.pub = self.create_publisher(JointState, '/sim/joint_command', 10)
        self.create_subscription(JointState, '/sim/joint_states', self.on_state, 50)
        self.create_subscription(String, '/sim/motor_fault', self.on_fault, 10)
        self.running = True
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()
        self.get_logger().info(f'Motor bus on {self.link} -> {os.ttyname(self.slave)}, '
                               f'battery {self.bus.voltage} V')

    def serve(self):
        while self.running:
            if not select.select([self.master], [], [], 0.1)[0]:
                continue
            data = os.read(self.master, 1024)
            with self.lock:
                reply = self.bus.receive(data)
            if reply:
                os.write(self.master, reply)

    def on_state(self, msg: JointState):
        """Runs at the physics rate: the ramps advance in simulated time."""
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = now - self.last if self.last is not None and 0 < now - self.last < 0.5 else 0.0
        self.last = now
        with self.lock:
            for name, velocity in zip(msg.name, msg.velocity):
                self.bus.measure(name, velocity, dt)
            command = self.bus.step(dt)
        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name, out.velocity = list(command), list(command.values())
        self.pub.publish(out)

    def on_fault(self, msg: String):
        try:
            what, value = msg.data.split()
            with self.lock:
                if what == 'battery':
                    self.bus.voltage = float(value)
                else:
                    self.bus.set_fault(int(what), value)
            self.get_logger().warning(f'Fault set: {msg.data}')
        except (ValueError, KeyError) as exc:
            self.get_logger().error(f'Bad fault {msg.data!r}: {exc}')

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        if os.path.islink(self.link):
            os.unlink(self.link)


def main(args=None):
    rclpy.init(args=args)
    node = Ddsm210Emulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
