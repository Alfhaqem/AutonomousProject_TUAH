"""TUAH people detector: looks for people in the camera image, sends an alert and saves a photo."""
import math
import os
import time

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import String


class PeopleDetector(Node):

    def __init__(self):
        super().__init__('people_detector', automatically_declare_parameters_from_overrides=True)
        cv2.setNumThreads(1)                    # leave the other cores to Gazebo
        self.hog = cv2.HOGDescriptor()          # HOG + SVM, trained on pedestrians, comes with OpenCV
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.bridge = CvBridge()
        self.image = None           # the newest camera image, None once it is checked
        self.position = None        # (x, y) in world coordinates, from the EKF
        self.hits = 0               # images in a row with a person
        self.last_alert = -math.inf
        self.folder = os.path.join(os.path.expanduser(self.p('log_dir')), 'people')

        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.alert_pub = self.create_publisher(String, '/patrol_alert', 10)
        self.image_pub = self.create_publisher(Image, '/camera/people', 1)
        self.create_timer(self.p('people_period'), self.check)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def on_image(self, msg):
        self.image = msg

    def on_odom(self, msg):
        """Odom frame -> world coordinates."""
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        self.position = (self.p('spawn_x') + x * c - y * s, self.p('spawn_y') + x * s + y * c)

    def find(self, image):
        """Return the boxes (x, y, width, height) of the people in the image."""
        zoom = self.p('people_zoom')            # the detector needs people of about 100 pixels
        boxes, scores = self.hog.detectMultiScale(
            cv2.resize(image, None, fx=zoom, fy=zoom), winStride=(8, 8), padding=(16, 16), scale=1.05)
        people = [[int(v / zoom) for v in box] for box, score in zip(boxes, scores) if score > self.p('people_score')]
        return [box for box in people if self.height(box, image) > self.p('people_height')]

    def height(self, box, image):
        """Real height in metres of something that stands on the road, from where its feet are in the image."""
        _, y, _, h = box
        below = y + h - image.shape[0] / 2      # pixels from the horizon (the middle of the image) to the feet
        # shortcut: a flat road and a level TUAH, add the lean from the IMU if people are missed on hills
        return self.p('camera_height') * h / below if below > 0 else math.inf

    def check(self):
        """Check the newest image; a person must be in people_images images in a row."""
        if self.image is None:
            return
        header, image = self.image.header, self.bridge.imgmsg_to_cv2(self.image, 'bgr8').copy()
        self.image = None
        people = self.find(image)
        for x, y, w, h in people:
            cv2.rectangle(image, (x, y), (x + w, y + h), (0, 0, 255), 2)
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(image, 'bgr8', header))
        self.hits = self.hits + 1 if people else 0
        now = time.monotonic()
        if self.hits < self.p('people_images') or now - self.last_alert < self.p('alert_cooldown'):
            return
        self.last_alert = now
        os.makedirs(self.folder, exist_ok=True)
        file = os.path.join(self.folder, time.strftime('%Y-%m-%d_%H-%M-%S.png'))
        cv2.imwrite(file, image)
        where = 'position unknown' if self.position is None else 'at ({:.1f}, {:.1f})'.format(*self.position)
        self.alert_pub.publish(String(data=f'PERSON | the camera sees {len(people)} | {where}'))
        self.get_logger().warning(f'PERSON: the camera sees {len(people)}, {where}, photo {file}')


def main(args=None):
    # we handle Ctrl+C ourselves, so the node closes without an error
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PeopleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
