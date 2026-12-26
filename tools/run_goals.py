#!/usr/bin/env python3
"""Send the goals of a world to Nav2 and score the run with the ground truth. Result as JSON.

    python3 tools/run_goals.py --world shoe [--json results/shoe.json]

Needs the middleware of the navigation container (RMW_IMPLEMENTATION=rmw_cyclonedds_cpp), because
actions do not work between Fast DDS and CycloneDDS. SLAM has to be freshly started with the robot at
the start pose of the world: the map frame is assumed to begin there. tools/run_scenario.sh does all that.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'sim'))
from geometry import clearance, surface_distance  # noqa: E402
import simconfig  # noqa: E402
import worlds  # noqa: E402


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def to_map(start, goal):
    """World pose -> pose in the map frame, whose origin is the start pose."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, goal[2] - start[2]


class Runner(Node):

    def __init__(self, world, robot):
        super().__init__('run_goals', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.world, self.robot = world, robot
        self.pose = None
        self.distance = 0.0
        self.nearest, self.nearest_name, self.contacts, self.touching = math.inf, None, [], set()
        self.ekf, self.max_jump = None, 0.0
        self.path = []           # [s, x, y, yaw, x of the EKF, y of the EKF], five times per second
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_truth, 50)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 50)
        self.map = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.pose:
            self.distance += math.dist(pose[:2], self.pose[:2])
        self.pose = pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.ekf and (not self.path or t - self.path[-1][0] >= 0.2):
            self.path.append([round(float(v), 3) for v in (t, *pose, *self.ekf)])
        gap, name = clearance(*pose, self.world.prims, self.robot['footprint'], self.robot['height'])
        if gap < self.nearest:
            self.nearest, self.nearest_name = gap, name
        if gap <= 0:
            if name not in self.touching:
                self.contacts.append({'object': name, 'x': round(pose[0], 3), 'y': round(pose[1], 3)})
            self.touching.add(name)
        else:
            self.touching.clear()

    def on_ekf(self, msg):
        p = msg.pose.pose.position
        if self.ekf:
            self.max_jump = max(self.max_jump, math.dist((p.x, p.y), self.ekf))
        self.ekf = (p.x, p.y)

    def on_map(self, msg):
        self.map = msg

    def map_error(self):
        """Median and 95 % distance of the occupied map cells to the true walls, or None."""
        if self.map is None:
            return None
        info, (x0, y0, yaw) = self.map.info, self.world.start
        cells = np.array(self.map.data, np.int8).reshape(info.height, info.width)
        row, column = np.nonzero(cells > 65)
        if not len(row):
            return None
        points = np.stack([column + 0.5, row + 0.5], -1) * info.resolution
        points += (info.origin.position.x, info.origin.position.y)
        c, s = math.cos(yaw), math.sin(yaw)
        points = points @ np.array([[c, s], [-s, c]]) + (x0, y0)
        error = surface_distance(points, self.world.prims, simconfig.urdf_joints()['base_to_laser'][2][2, 3])
        return [round(float(np.median(error)), 3), round(float(np.percentile(error, 95)), 3)]

    def wait(self, done, wall_limit, sim_limit=None):
        begin, wall = self.seconds(), time.monotonic()
        while not done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - wall > wall_limit or (sim_limit and self.seconds() - begin > sim_limit):
                return False
        return True

    def go(self, goal):
        x, y, yaw = to_map(self.world.start, goal)
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        begin = self.seconds()
        sent = self.client.send_goal_async(msg)
        limit = self.world.timeout
        if not self.wait(sent.done, 15) or not sent.result().accepted:
            return {'goal': goal, 'reached': False, 'why': 'not accepted', 'seconds': 0.0}
        result = sent.result().get_result_async()
        if not self.wait(result.done, 5 * limit, limit):
            cancel = sent.result().cancel_goal_async()
            self.wait(cancel.done, 5)
            why = 'timeout'
        else:
            why = {GoalStatus.STATUS_SUCCEEDED: '', GoalStatus.STATUS_ABORTED: 'aborted'}.get(
                result.result().status, 'canceled')
        off = math.dist(self.pose[:2], goal[:2])
        if not why and off > 0.35:          # Nav2 is content, but the robot is somewhere else
            why = 'localization error'
        return {'goal': goal, 'reached': not why, 'why': why, 'seconds': round(self.seconds() - begin, 1),
                'error_m': round(off, 3)}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--world', required=True)
    parser.add_argument('--gap', type=float)
    parser.add_argument('--goals', type=int, help='only the first N goals')
    parser.add_argument('--json')
    parser.add_argument('--startup', type=float, default=90.0, help='s of real time to wait for Nav2')
    args = parser.parse_args()
    world = worlds.make_world(args.world, **({'gap': args.gap} if args.gap else {}))
    rclpy.init()
    node = Runner(world, simconfig.load_config()['robot'])
    result = {'world': world.name, 'description': world.description, 'goals': []}
    try:
        if not node.wait(lambda: node.pose is not None, args.startup):
            raise RuntimeError('No /sim/ground_truth/odom: is the simulator running?')
        if not node.wait(lambda: node.client.server_is_ready() and node.ekf is not None, args.startup):
            raise RuntimeError('Nav2 or the EKF is not ready')
        # Nav2's lifecycle becomes active some seconds after the action server appears
        for goal in world.goals[:args.goals]:
            for _ in range(10):
                entry = node.go(goal)
                if entry['why'] != 'not accepted' or result['goals']:
                    break
                node.wait(lambda: False, 2)
            result['goals'].append(entry)
            print(f'{"ok  " if entry["reached"] else "FAIL"} goal {goal}: {entry["seconds"]} s, '
                  f'{entry.get("error_m", "-")} m off {entry["why"]}', flush=True)
    except RuntimeError as exc:
        result['error'] = str(exc)
        print(f'FAIL {exc}')
    reached = sum(g['reached'] for g in result['goals'])
    problems = [] if 'error' not in result else [result['error']]
    if reached < len(result['goals']) or not result['goals']:
        problems.append(f'{reached} of {len(result["goals"])} goals reached')
    if node.contacts:
        problems.append(f'{len(node.contacts)} contacts')
    if node.nearest < world.min_clearance:
        problems.append(f'clearance {node.nearest:.3f} m below {world.min_clearance} m')
    if world.max_ekf_jump and node.max_jump > world.max_ekf_jump:
        problems.append(f'EKF jumped {node.max_jump:.2f} m')
    result['map_error_m'] = node.map_error()
    if world.max_map_error and not (result['map_error_m'] and result['map_error_m'][1] < world.max_map_error):
        problems.append(f'map error {result["map_error_m"]} m')
    result.update(passed=not problems, problems=problems, goals_reached=reached, contacts=node.contacts,
                  min_clearance_m=round(node.nearest, 3) if math.isfinite(node.nearest) else None,
                  nearest_object=node.nearest_name, distance_m=round(node.distance, 2),
                  max_ekf_jump_m=round(node.max_jump, 3),
                  seconds=round(sum(g['seconds'] for g in result['goals']), 1), path=node.path)
    print(f'{"PASSED" if result["passed"] else "FAILED"} {world.name}: {"; ".join(problems) or "no problems"}; '
          f'min. clearance {result["min_clearance_m"]} m ({node.nearest_name})')
    print(f'map error (median, 95 %): {result["map_error_m"]} m')
    if args.json:
        Path(args.json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json).write_text(json.dumps(result))
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(not result['passed'])


if __name__ == '__main__':
    main()
