"""TUAH route markers: shows the checkpoints and the trail TUAH has driven in RViz."""
import json
import math
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray


class RouteMarkers(Node):

    def __init__(self):
        super().__init__('route_markers', automatically_declare_parameters_from_overrides=True)
        # transient local = RViz still gets the last message if it subscribes late
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/patrol_markers', latched)
        self.trail_pub = self.create_publisher(Path, '/patrol_trail', latched)
        self.trail = Path()
        self.trail.header.frame_id = 'odom'
        self.publish_markers()
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def world_to_odom(self, x, y):
        dx, dy = x - self.p('spawn_x'), y - self.p('spawn_y')
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        return dx * c + dy * s, -dx * s + dy * c

    def publish_markers(self):
        """Publish a green disc and a name at every checkpoint, once."""
        path = os.path.join(get_package_share_directory('tuah_patrol'), 'config', self.p('route_file'))
        with open(path) as f:
            data = json.load(f)
        msg = MarkerArray()
        for n, (name, i) in enumerate(data['stops'], 1):
            x, y = self.world_to_odom(*data['route'][i])
            disc = self.marker('disc', n, Marker.CYLINDER, x, y, 0.05)
            disc.scale.x = disc.scale.y = 2.0       # 1 m radius: TUAH must stop inside it
            disc.scale.z = 0.1
            disc.color.g, disc.color.a = 1.0, 0.6
            text = self.marker('name', n, Marker.TEXT_VIEW_FACING, x, y, self.p('name_height'))
            text.text = f'{n}. {name}'.replace(' ', ' ' * 8)     # RViz draws spaces very narrow
            text.scale.z = self.p('name_size')
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            msg.markers += [disc, text]
        self.marker_pub.publish(msg)
        self.get_logger().info(f"{len(data['stops'])} checkpoints on /patrol_markers")

    def marker(self, group, number, shape, x, y, z):
        m = Marker(ns=group, id=number, type=shape, action=Marker.ADD)
        m.header.frame_id = 'odom'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.w = 1.0
        return m

    def on_truth(self, msg):
        """Add a point to the trail for every metre driven."""
        x, y = self.world_to_odom(msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.trail.poses:
            last = self.trail.poses[-1].pose.position
            if math.dist((x, y), (last.x, last.y)) < 1.0:
                return
        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, 0.05    # just above the route line
        ps.pose.orientation.w = 1.0
        self.trail.poses.append(ps)
        self.trail_pub.publish(self.trail)


def main(args=None):
    # we handle Ctrl+C ourselves, so the node closes without an error
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = RouteMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
