"""Simulation only: a person walks across the road in front of TUAH, at random places."""
import json
import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

STEPS = np.linspace(0, 1, 10)       # where the ground height is looked up along the way


class RandomPeople(Node):

    def __init__(self):
        super().__init__('random_people', automatically_declare_parameters_from_overrides=True)
        folder = os.path.join(get_package_share_directory('tuah_patrol'), 'config')
        with open(os.path.join(folder, self.p('route_file'))) as f:
            data = json.load(f)
        self.route = np.array(data['route'])
        self.stops = np.array([self.route[s[1]] for s in data['stops']])
        mesh = os.path.join(get_package_share_directory('tuah_gazebo'), 'models/umpsa_pekan/meshes/ground.stl')
        triangle = np.dtype([('normal', '<3f4'), ('corners', '<9f4'), ('extra', '<u2')])
        self.ground = np.fromfile(mesh, offset=84, dtype=triangle)['corners'].reshape(-1, 3)

        self.scan = None
        self.state = ''
        self.last = None            # TUAH's last position
        self.wait = random.uniform(*self.p('walker_gap'))    # m to drive until the next person
        self.walk = None            # the person on the road now
        self.count = 0
        self.move = self.create_client(SetEntityPose, '/world/umpsa_campus/set_pose')
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/patrol_status', self.on_status, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def on_scan(self, msg):
        self.scan = msg

    def on_status(self, msg):
        self.state = msg.data

    def height(self, x, y):
        """Height of the road at (x, y), from the nearest corners of the ground mesh."""
        d = np.hypot(self.ground[:, 0] - x, self.ground[:, 1] - y)
        near = np.argpartition(d, 24)[:24]
        weight = 1 / (d[near] + 0.1) ** 2
        return float((self.ground[near, 2] * weight).sum() / weight.sum()) + 0.08    # the road lies 8 cm higher

    def plan(self, x, y, yaw):
        """Return start, end of a walk across the lane in front of TUAH, or None if this is not a good place."""
        i = int(np.hypot(*(self.route - (x, y)).T).argmin())
        ahead = self.route[i:i + 40]
        far = np.hypot(*(ahead - (x, y)).T)
        k = int(np.argmax(far > self.p('walker_ahead')))
        if k == 0 or np.hypot(*(self.stops - ahead[k]).T).min() < self.p('walker_stop_gap'):
            return None             # the end of the route, or close to a checkpoint
        dx, dy = ahead[k] - (x, y)
        turn = math.atan2(dy, dx) - yaw
        if abs(math.atan2(math.sin(turn), math.cos(turn))) > 0.15:
            return None             # a bend
        side = random.choice((1, -1)) * self.p('walker_side') * np.array((-dy, dx)) / math.hypot(dx, dy)
        start, end = ahead[k] + side, ahead[k] - side
        if self.blocked(start, end, x, y, yaw):
            return None             # a wall or a tree there
        return start, end

    def blocked(self, start, end, x, y, yaw):
        """Check if the mast LiDAR sees something within 1 m of the walk."""
        r = np.array(self.scan.ranges)
        a = yaw + self.scan.angle_min + np.arange(len(r)) * self.scan.angle_increment
        ok = np.isfinite(r)
        points = np.stack((x + self.p('lidar_x') * math.cos(yaw) + r[ok] * np.cos(a[ok]),
                           y + self.p('lidar_x') * math.sin(yaw) + r[ok] * np.sin(a[ok])), 1)
        way = end - start
        t = np.clip((points - start) @ way / (way @ way), 0, 1)
        return bool((np.hypot(*(points - start - t[:, None] * way).T) < 1.0).any())

    def on_odom(self, msg):
        """Odom frame -> world coordinates, then start or continue a walk."""
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        x, y = self.p('spawn_x') + p.x * c - p.y * s, self.p('spawn_y') + p.x * s + p.y * c
        yaw = self.p('spawn_yaw') + 2 * math.atan2(q.z, q.w)
        now = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9      # simulation time
        if self.walk is not None:
            self.step(now)
            return
        if self.last is not None:
            self.wait -= math.dist(self.last, (x, y))
        self.last = (x, y)
        if self.wait > 0 or self.scan is None or 'DRIVING' not in self.state or not self.move.service_is_ready():
            return
        way = self.plan(x, y, yaw)
        if way is None:
            return
        self.count += 1
        start, end = way
        self.walk = {'start': start, 'way': end - start, 'time': now, 'sent': 0.0,
                     'speed': random.uniform(*self.p('walker_speed')),
                     'z': [self.height(*(start + t * (end - start))) for t in STEPS]}
        self.get_logger().info(f'person {self.count} walks across the road at ({start[0]:.1f}, {start[1]:.1f})')

    def step(self, now):
        w = self.walk
        if now - w['sent'] < 0.05:
            return
        w['sent'] = now
        done = (now - w['time']) * w['speed'] / math.hypot(*w['way'])
        x, y = w['start'] + min(done, 1) * w['way']
        z = float(np.interp(done, STEPS, w['z']))
        if done >= 1:                       # across: hide the person under the ground until the next walk
            z = -50.0
            self.walk = None
            self.wait = random.uniform(*self.p('walker_gap'))
        request = SetEntityPose.Request()
        request.entity.name, request.entity.type = 'walker', Entity.MODEL
        request.pose.position.x, request.pose.position.y, request.pose.position.z = float(x), float(y), z
        half = math.atan2(w['way'][1], w['way'][0]) / 2
        request.pose.orientation.z, request.pose.orientation.w = math.sin(half), math.cos(half)
        self.move.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = RandomPeople()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
