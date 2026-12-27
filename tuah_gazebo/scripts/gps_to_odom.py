#!/usr/bin/env python3
"""Turn GPS latitude/longitude into x, y in TUAH's odom frame, so the EKF can use it. Also switches the EKF on."""
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix


class GpsToOdom(Node):

    def __init__(self):
        super().__init__('gps_to_odom')
        # world origin (beside Pusat Keselamatan) and spawn pose: see gazebo.launch.py
        for name in ('origin_lat', 'origin_lon', 'spawn_x', 'spawn_y', 'spawn_yaw', 'stddev'):
            self.declare_parameter(name, 0.0)
            setattr(self, name, self.get_parameter(name).value)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/gps/pose', 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_fix, qos_profile_sensor_data)

        # On Lyrical the EKF waits to be configured and activated. Ask again until it publishes, because
        # a lost reply used to leave it off. On Jazzy it starts by itself and this service does not exist
        self.ekf = self.create_client(ChangeState, '/ekf_filter_node/change_state')
        self.ekf_sub = self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 10)
        self.ekf_timer = self.create_timer(1.0, self.start_ekf)

    def start_ekf(self):
        if self.ekf.service_is_ready():
            for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                self.ekf.call_async(ChangeState.Request(transition=Transition(id=step)))    # refused if already done

    def on_ekf(self, _):
        self.ekf_timer.cancel()
        self.destroy_subscription(self.ekf_sub)
        self.get_logger().info('EKF is running')

    def on_fix(self, fix):
        # degrees -> metres east/north of the world origin (WGS84 radii at this latitude)
        lat = math.radians(self.origin_lat)
        a, e2 = 6378137.0, 0.00669437999
        n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        m = n * (1 - e2) / (1 - e2 * math.sin(lat) ** 2)
        east = math.radians(fix.longitude - self.origin_lon) * n * math.cos(lat)
        north = math.radians(fix.latitude - self.origin_lat) * m

        # world -> odom: the same formula as in the patrol node
        dx, dy = east - self.spawn_x, north - self.spawn_y
        c, s = math.cos(self.spawn_yaw), math.sin(self.spawn_yaw)
        out = PoseWithCovarianceStamped()
        out.header.stamp = fix.header.stamp
        out.header.frame_id = 'odom'
        out.pose.pose.position.x = dx * c + dy * s
        out.pose.pose.position.y = -dx * s + dy * c
        out.pose.pose.orientation.w = 1.0
        out.pose.covariance[0] = out.pose.covariance[7] = self.stddev ** 2
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(GpsToOdom())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
