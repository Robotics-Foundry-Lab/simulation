#!/usr/bin/env python3
"""Send the robot to goals or drive it with the keyboard. Start it with docker/sim.sh goal or docker/sim.sh drive.

    drive.py goal X Y [YAW]    position in m and direction in degrees in the map frame, whose origin is the
                               start of the robot (x forward, y left); waits until Nav2 has finished
    drive.py keys              w/s faster forward/backward, a/d turn left/right, space stop, g goal, c cancel, q quit
"""

import math
import os
import select
import sys
import termios
import time
import tty

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener

STEP = {'w': (0.1, 0.0), 's': (-0.1, 0.0), 'a': (0.0, 0.3), 'd': (0.0, -0.3)}
LIMIT = (0.5, 1.5)              # m/s, rad/s


class Driver(Node):

    def __init__(self):
        super().__init__('drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.canceler = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)     # joy_to_twist passes it on, like Nav2's
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def where(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except Exception:       # noqa: B902  several kinds of tf2 errors, all mean: not yet
            return 'position unknown'
        yaw = math.degrees(2 * math.atan2(t.rotation.z, t.rotation.w))
        yaw = (yaw + 180) % 360 - 180
        return f'at x {t.translation.x:.2f} y {t.translation.y:.2f}, {yaw:.0f} deg'

    def send(self, x, y, yaw=0.0):
        """Return the accepted goal or None."""
        if not self.client.wait_for_server(timeout_sec=10.0):
            print('Nav2 is not ready yet')
            return None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(math.radians(yaw) / 2)
        goal.pose.pose.orientation.w = math.cos(math.radians(yaw) / 2)
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or not future.result().accepted:
            print('Nav2 did not accept the goal; it may still be starting')
            return None
        return future.result()

    def cancel(self):
        if self.canceler.service_is_ready():
            self.canceler.call_async(CancelGoal.Request())          # an empty request cancels all goals

    def goal(self, x, y, yaw=0.0):
        handle = self.send(x, y, yaw)
        if handle is None:
            return False
        result, shown = handle.get_result_async(), 0.0
        try:
            while not result.done():
                rclpy.spin_once(self, timeout_sec=0.2)
                if time.monotonic() - shown > 2:
                    shown = time.monotonic()
                    print(self.where(), flush=True)
        except KeyboardInterrupt:
            rclpy.spin_until_future_complete(self, handle.cancel_goal_async(), timeout_sec=5.0)
            print('Canceled')
            return False
        reached = result.result().status == GoalStatus.STATUS_SUCCEEDED
        print('Reached,' if reached else 'NOT reached,', self.where())
        return reached

    def keys(self):
        print(__doc__.split('drive.py keys')[1].strip())
        v = w = 0.0
        sending, before, last = 0, termios.tcgetattr(sys.stdin), 0.0
        tty.setcbreak(sys.stdin)
        try:
            while True:
                rclpy.spin_once(self, timeout_sec=0.0)
                ready = select.select([sys.stdin], [], [], 0.05)[0]
                key = os.read(sys.stdin.fileno(), 1).decode(errors='replace') if ready else ''   # unbuffered
                if key in ('q', '\x04'):
                    break
                if key in STEP:
                    self.cancel()           # otherwise Nav2 and the keyboard would both steer
                    v = max(-LIMIT[0], min(LIMIT[0], round(v + STEP[key][0], 2)))
                    w = max(-LIMIT[1], min(LIMIT[1], round(w + STEP[key][1], 2)))
                    sending = 10
                elif key in (' ', 'c'):
                    self.cancel()
                    v = w = 0.0
                    sending = 10
                elif key == 'g':
                    v = w = 0.0
                    self.pub.publish(Twist())
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, before)
                    try:
                        self.send(*map(float, input('\nGoal, x y [direction in deg]: ').split()))
                    except (ValueError, TypeError):
                        print('Two or three numbers, e.g. 2 1 90')
                    tty.setcbreak(sys.stdin)
                    sending = 0
                if v or w:
                    sending = 10
                if sending:                 # stay quiet when standing, so that Nav2 can drive
                    sending -= 1
                    msg = Twist()
                    msg.linear.x, msg.angular.z = v, w
                    self.pub.publish(msg)
                if time.monotonic() - last > 0.5:
                    last = time.monotonic()
                    print(f'\r{v:+.1f} m/s {w:+.1f} rad/s   {self.where()}        ', end='', flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, before)
            self.pub.publish(Twist())
            print()


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('goal', 'keys') or (sys.argv[1] == 'goal' and len(sys.argv) not in (4, 5)):
        sys.exit(__doc__)
    rclpy.init()
    node = Driver()
    if sys.argv[1] == 'keys':
        node.keys()
    elif not node.goal(*map(float, sys.argv[2:])):
        sys.exit(1)


if __name__ == '__main__':
    main()
