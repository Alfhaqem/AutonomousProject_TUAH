#!/usr/bin/env python3
"""Turn GPS latitude/longitude into x, y in TUAH's odom frame, so the EKF can use it."""
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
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
