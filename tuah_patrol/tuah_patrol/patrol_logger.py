"""TUAH patrol logger: writes one CSV row and saves photos at every checkpoint."""
import csv
import json
import math
import os
import signal
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64, String


class PatrolLogger(Node):

    def __init__(self):
        super().__init__('patrol_logger', automatically_declare_parameters_from_overrides=True)
        path = os.path.join(get_package_share_directory('tuah_patrol'), 'config', self.p('route_file'))
        with open(path) as f:
            data = json.load(f)
        # name -> (checkpoint number, x, y) in world coordinates
        self.targets = {name: (n, *data['route'][i]) for n, (name, i) in enumerate(data['stops'], 1)}
        self.folder = os.path.join(os.path.expanduser(self.p('log_dir')), time.strftime('%Y-%m-%d_%H-%M-%S'))
        self.bridge = CvBridge()
        self.odom = {}          # topic -> its last message
        self.pan = None         # where the camera should point
        self.camera = None      # where the camera points now
        self.row = None         # the CSV row of the stop TUAH is at; None while driving
        self.photos = {}        # left / right / ahead / behind -> file name
        self.state = ''
        self.arm = None         # (turn, shoulder, elbow) now
        self.blocked_photo = False      # one photo from above per time the road is blocked

        for topic in ('/ground_truth', '/odometry/filtered', '/odom'):
            self.create_subscription(Odometry, topic, lambda msg, t=topic: self.odom.update({t: msg}), 10)
        self.create_subscription(Float64, '/camera_pan', self.on_pan, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Image, '/arm_camera/image_raw', self.on_arm_image, qos_profile_sensor_data)
        self.create_subscription(String, '/patrol_status', self.on_status, 10)
        self.get_logger().info(f'logging to {self.folder}')

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def on_pan(self, msg):
        self.pan = msg.data

    def on_joints(self, msg):
        if 'camera_pan_joint' in msg.name:
            self.camera = msg.position[msg.name.index('camera_pan_joint')]
            self.arm = [msg.position[msg.name.index(f'arm_{j}_joint')] for j in ('turn', 'shoulder', 'elbow')]

    def on_status(self, msg):
        """Start a row when TUAH arrives, save it when TUAH leaves."""
        lap, name, state, _ = msg.data.split(' | ')     # lap 1/5 | to NAME | STATE | N m left
        self.state = state
        if state != 'BLOCKED':
            self.blocked_photo = False
        if state != 'AT_CHECKPOINT':
            self.save_row()
        elif self.row is None:
            if len(self.odom) < 3:
                self.get_logger().warning(f'no row yet, only have {list(self.odom)}')
                return
            self.start_row(lap.removeprefix('lap ').split('/')[0], name.removeprefix('to '))

    def start_row(self, lap, name):
        number, tx, ty = self.targets[name]
        truth = self.odom['/ground_truth']
        x, y = truth.pose.pose.position.x, truth.pose.pose.position.y   # already world coordinates
        ekf = self.to_world(self.odom['/odometry/filtered'])
        stamp = truth.header.stamp
        self.photos = {}
        self.row = {
            'time_sim': round(stamp.sec + stamp.nanosec / 1e9, 1),
            'time_wall': time.strftime('%Y-%m-%d %H:%M:%S'),
            'lap': lap, 'checkpoint': number, 'name': name,
            'target_x': round(tx, 2), 'target_y': round(ty, 2),
            'true_x': round(x, 3), 'true_y': round(y, 3),
            'ekf_x': round(ekf[0], 3), 'ekf_y': round(ekf[1], 3),
            'error_true_m': round(math.dist((x, y), (tx, ty)), 3),
            'ekf_error_m': round(math.dist((x, y), ekf), 3),
            'wheel_drift_m': round(math.dist((x, y), self.to_world(self.odom['/odom'])), 3),
        }

    def to_world(self, msg):
        """Odom frame -> world coordinates."""
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        return self.p('spawn_x') + x * c - y * s, self.p('spawn_y') + x * s + y * c

    def on_image(self, msg):
        """Take one photo per look angle, once the camera has finished turning."""
        if self.row is None or self.pan is None or self.camera is None or abs(self.camera - self.pan) > 0.05:
            return
        side = 'left' if self.pan > 0.1 else 'right' if self.pan < -0.1 else 'ahead'
        self.checkpoint_photo(side, msg)

    def checkpoint_photo(self, side, msg):
        file = f"lap{self.row['lap']}_cp{self.row['checkpoint']}_{side}.png"
        if side not in self.photos and self.save_photo(file, msg):
            self.photos[side] = file

    def save_photo(self, file, msg):
        os.makedirs(os.path.join(self.folder, 'photos'), exist_ok=True)
        return cv2.imwrite(os.path.join(self.folder, 'photos', file), self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def on_arm_image(self, msg):
        """Take a photo from above once the arm is up: behind TUAH at a stop, over the obstacle when blocked."""
        if self.arm is None or self.arm[1] < 1.35 or self.arm[2] < 3.09:
            return
        if self.row is not None and abs(self.arm[0]) < 0.05:
            self.checkpoint_photo('behind', msg)
        elif self.state == 'BLOCKED' and self.arm[0] > 3.09 and not self.blocked_photo:
            file = time.strftime('blocked_%H-%M-%S.png')
            self.blocked_photo = self.save_photo(file, msg)
            self.get_logger().info(f'photo over the obstacle: {file}')

    def save_row(self):
        if self.row is None:
            return
        row = {**self.row, 'photos': ';'.join(self.photos.values())}
        self.row = None
        os.makedirs(self.folder, exist_ok=True)
        with open(os.path.join(self.folder, 'checkpoints.csv'), 'a', newline='') as f:
            writer = csv.DictWriter(f, row)
            if f.tell() == 0:       # new file: column names first
                writer.writeheader()
            writer.writerow(row)
        self.get_logger().info(f"saved {row['name']}: {row['error_true_m']} m off, {len(self.photos)} photos")


def main(args=None):
    # we handle Ctrl+C ourselves, so a row that is not saved yet is not lost
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # ros2 launch sends Ctrl+C twice: finish the first
        node.save_row()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
