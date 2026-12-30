"""TUAH patrol alerts: warns when the road is blocked, TUAH leaves the route, or the ground is steep."""
import json
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class PatrolAlerts(Node):

    def __init__(self):
        super().__init__('patrol_alerts', automatically_declare_parameters_from_overrides=True)
        path = os.path.join(get_package_share_directory('tuah_patrol'), 'config', self.p('route_file'))
        with open(path) as f:
            self.route = json.load(f)['route']      # world coordinates
        self.position = None        # (x, y) in world coordinates, from the EKF
        self.yaw = 0.0              # rad, from the EKF
        self.state = None           # from /patrol_status
        self.anchor = None          # (position, yaw) of TUAH when it last moved ...
        self.moved_time = None      # ... and when; None until TUAH drives for the first time
        self.last_alert = {}        # alert name -> when it was last sent

        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, '/patrol_status', self.on_status, 10)
        self.alert_pub = self.create_publisher(String, '/patrol_alert', 10)
        self.create_timer(1.0, self.check)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def on_odom(self, msg):
        """Odom frame -> world coordinates."""
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        self.position = (self.p('spawn_x') + x * c - y * s, self.p('spawn_y') + x * s + y * c)

    def on_status(self, msg):
        self.state = msg.data.split(' | ')[2]       # lap 1/5 | to NAME | STATE | N m left

    def on_imu(self, msg):
        """TILT: the angle between TUAH's up direction and straight up (roll and pitch together)."""
        q = msg.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2)))))
        if tilt > self.p('tilt_limit'):
            self.alert('TILT', f'steep terrain, TUAH leans {tilt:.0f} degrees')

    def check(self):
        """Check once a second whether TUAH is stuck or away from the route."""
        if self.position is None or self.state is None:
            return
        now = time.monotonic()
        # BLOCKED: TUAH should be driving but stands still. Works in both modes
        if self.anchor is None:
            self.anchor = self.position, self.yaw
        # turning on the spot is moving too: 0.5 m or 0.5 rad
        turned = abs(math.remainder(self.yaw - self.anchor[1], math.tau))
        if math.dist(self.position, self.anchor[0]) > 0.5 or turned > 0.5:
            self.anchor, self.moved_time = (self.position, self.yaw), now
        elif self.state in ('AT_CHECKPOINT', 'DONE', 'MANUAL') and self.moved_time is not None:
            self.moved_time = now                   # standing still is right here
        if self.moved_time is not None and now - self.moved_time > self.p('blocked_time'):
            self.alert('BLOCKED', f'TUAH cannot move for {now - self.moved_time:.0f} s')
        # OFF_ROUTE: only in follow_route mode, because Nav2 plans its own path
        if self.p('mode') == 'follow_route':
            off = min(math.dist(self.position, point) for point in self.route)
            if off > self.p('off_route_limit'):
                self.alert('OFF_ROUTE', f'{off:.1f} m from the route')

    def alert(self, name, text):
        """Send an alert, but the same one only every alert_cooldown seconds."""
        now = time.monotonic()
        if now - self.last_alert.get(name, -math.inf) < self.p('alert_cooldown'):
            return
        self.last_alert[name] = now
        where = 'position unknown' if self.position is None else 'at ({:.1f}, {:.1f})'.format(*self.position)
        self.alert_pub.publish(String(data=f'{name} | {text} | {where}'))
        self.get_logger().warning(f'{name}: {text}, {where}')


def main(args=None):
    # we handle Ctrl+C ourselves, so the node closes without an error
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolAlerts()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
