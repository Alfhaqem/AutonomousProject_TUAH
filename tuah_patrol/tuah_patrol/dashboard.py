"""TUAH dashboard: a web page with the sensors, the alerts and manual driving."""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, Imu, JointState, LaserScan, NavSatFix
from std_msgs.msg import Float64, String

ARM = ['arm_turn', 'arm_shoulder', 'arm_elbow']       # all at 0 = folded
ARM_POSES = {'fold': (0.0, 0.0, 0.0), 'behind': (0.0, 1.4, 3.14), 'front': (3.14, 1.4, 3.14)}
SENSORS = {     # name on the page: topic, message type
    'LiDAR': ('/scan', LaserScan),
    'Depth camera': ('/depth/image_raw', Image),
    'Camera': ('/camera/image_raw', Image),
    'Arm camera': ('/arm_camera/image_raw', Image),
    'IMU': ('/imu', Imu),
    'GPS': ('/gps/fix', NavSatFix),
    'Wheels': ('/odom', Odometry),
    'Position (EKF)': ('/odometry/filtered', Odometry),
    'Joints': ('/joint_states', JointState),
}
SILENT = 4.0        # s without a message before a sensor counts as silent; a busy computer can pause a camera for 2 s


def limit(value, most):
    """Return the value as a number between -most and most; anything strange becomes an error."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('not a number')
    return max(-most, min(most, value))


class Dashboard(Node):

    def __init__(self):
        super().__init__('dashboard', automatically_declare_parameters_from_overrides=True)
        share = get_package_share_directory('tuah_patrol')
        with open(os.path.join(share, 'web', 'dashboard.html'), 'rb') as f:
            self.page = f.read()
        with open(os.path.join(share, 'config', self.p('route_file'))) as f:
            data = json.load(f)
        self.route = json.dumps({'route': data['route'], 'max_speed': self.p('cruise_speed'), 'stops': [
            [name.split(' (')[0], *data['route'][i]] for name, i in data['stops']]}).encode()

        # the messages stay packed until the page asks for them, so the fast sensors cost almost nothing
        self.last, self.when = {}, {}           # name -> newest packed message, and when it came
        self.count, self.hz = dict.fromkeys(SENSORS, 0), dict.fromkeys(SENSORS, 0)
        for name, (topic, kind) in SENSORS.items():
            self.create_subscription(
                kind, topic, lambda raw, n=name: self.on_sensor(n, raw), qos_profile_sensor_data, raw=True)
        self.create_subscription(
            LaserScan, '/low_obstacles', lambda raw: self.on_sensor('low', raw), qos_profile_sensor_data, raw=True)
        self.create_subscription(String, '/patrol_status', self.on_status, 10)
        self.create_subscription(String, '/patrol_alert', self.on_alert, 10)
        self.status = None                      # [lap, stop, state, metres left] from the patrol node
        self.alerts = deque(maxlen=30)
        self.lost = set()                       # sensors that went silent
        self.bridge = CvBridge()

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/patrol_mode', 10)
        self.pan_pub = self.create_publisher(Float64, '/camera_pan', 10)
        self.arm_pubs = [self.create_publisher(Float64, f'/{j}', 10) for j in ARM]
        self.lock = threading.Lock()            # the page's requests come from other threads
        self.driving = False                    # a drive command from the page is active
        self.drive_time = 0.0
        self.create_timer(0.1, self.watch)
        self.create_timer(1.0, self.count_up)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    # --- from ROS ---
    def on_sensor(self, name, raw):
        self.last[name], self.when[name] = raw, time.monotonic()
        if name in self.count:
            self.count[name] += 1

    def on_status(self, msg):
        self.status = msg.data.split(' | ')     # lap 1/5 | to NAME | STATE | N m left

    def on_alert(self, msg):
        self.add_alert(*(msg.data.split(' | ') + [''])[:3])

    def add_alert(self, kind, text, where=''):
        self.alerts.appendleft({'time': time.strftime('%H:%M:%S'), 'kind': kind, 'text': text, 'where': where})

    def count_up(self):
        """Once a second: messages per second, and an alert when a sensor goes silent."""
        for name in SENSORS:
            self.hz[name], self.count[name] = self.count[name], 0
            if name not in self.when:
                continue
            if self.age(name) > SILENT and name not in self.lost:
                self.lost.add(name)
                self.add_alert('SENSOR', f'{name} sends nothing')
            elif self.age(name) < 1.0 and name in self.lost:
                self.lost.remove(name)
                self.add_alert('SENSOR_OK', f'{name} works again')

    def age(self, name):
        return time.monotonic() - self.when.get(name, -math.inf)

    def read(self, name, kind):
        """Unpack the newest message, or None if the sensor is silent."""
        return deserialize_message(self.last[name], kind) if self.age(name) < SILENT else None

    # --- driving ---
    def patrol_state(self):
        """State of the patrol node, or None when no patrol node runs."""
        if not self.count_publishers('/patrol_status'):
            return None
        return self.status[2] if self.status else 'STARTING'

    def arm_out(self):
        msg = self.read('Joints', JointState)
        at = dict(zip(msg.name, msg.position)) if msg else {}
        return max(abs(at.get(f'{j}_joint', 0.0)) for j in ARM) > 0.1

    def halt(self):
        self.driving = False
        self.cmd_pub.publish(Twist())

    def watch(self):
        """Stop TUAH when the page is silent: closed, crashed, or the key was let go."""
        with self.lock:
            if self.driving and time.monotonic() - self.drive_time > self.p('manual_timeout'):
                self.halt()

    def command(self, msg):
        """Do what the page asks. Return why not, or an empty string."""
        kind, manual = msg['do'], self.patrol_state() in (None, 'MANUAL')
        with self.lock:
            if kind == 'stop':
                self.mode_pub.publish(String(data='manual'))    # else the patrol drives on at once
                self.halt()
            elif kind == 'mode' and msg['mode'] in ('manual', 'auto'):
                self.halt()
                self.mode_pub.publish(String(data=msg['mode']))
            elif not manual:
                return 'Switch to Manual first'
            elif kind == 'drive':
                cmd = Twist()
                cmd.linear.x = limit(msg['speed'], self.p('cruise_speed'))
                cmd.angular.z = limit(msg['turn'], self.p('turn_rate'))
                if (cmd.linear.x or cmd.angular.z) and self.arm_out():
                    self.halt()
                    return 'Fold the arm before you drive'
                self.driving, self.drive_time = bool(cmd.linear.x or cmd.angular.z), time.monotonic()
                self.cmd_pub.publish(cmd)
            elif kind == 'look':
                self.pan_pub.publish(Float64(data=limit(msg['angle'], 1.57)))
            elif kind == 'arm':
                self.halt()                                     # the arm only moves while TUAH stands still
                for pub, angle in zip(self.arm_pubs, ARM_POSES[msg['pose']]):
                    pub.publish(Float64(data=angle))
            else:
                raise ValueError('unknown command')
        return ''

    # --- for the page ---
    def state(self):
        """Everything the page shows, as one JSON text."""
        text, out = dict.fromkeys(SENSORS, ''), {}
        scan, low = self.read('LiDAR', LaserScan), self.read('low', LaserScan)
        points, low_points = self.points(scan, self.p('lidar_x')), self.points(
            low, self.p('lidar_x') + self.p('low_from_lidar'))
        bumper, side = self.p('lidar_x') + self.p('bumper_from_lidar'), self.p('half_width') + self.p('side_margin')
        ahead = [x - bumper for x, y in points + low_points if x > bumper and abs(y) < side]
        out['ahead'] = round(min(ahead), 1) if ahead else None
        if scan:
            text['LiDAR'] = f'nearest thing ahead {min(ahead):.1f} m' if ahead else 'nothing ahead'
        for name in ('Depth camera', 'Camera', 'Arm camera'):
            if image := self.read(name, Image):
                text[name] = f'{image.width} x {image.height}'
        if low and self.age('Depth camera') < SILENT:
            text['Depth camera'] = f'low things: {len(low_points)} points' if low_points else 'nothing low ahead'
        if imu := self.read('IMU', Imu):
            q = imu.orientation
            lean = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2)))))
            out['lean'] = round(lean, 1)
            text['IMU'] = f'leans {lean:.1f}°, limit {self.p("tilt_limit"):.0f}°'
        if gps := self.read('GPS', NavSatFix):
            text['GPS'] = f'{gps.latitude:.6f}, {gps.longitude:.6f}'
        if odom := self.read('Wheels', Odometry):
            out['speed'] = round(odom.twist.twist.linear.x, 2)
            text['Wheels'] = f'{out["speed"]:.2f} m/s'
        if odom := self.read('Position (EKF)', Odometry):
            pos, q, turn = odom.pose.pose.position, odom.pose.pose.orientation, self.p('spawn_yaw')
            c, s = math.cos(turn), math.sin(turn)
            x, y = self.p('spawn_x') + pos.x * c - pos.y * s, self.p('spawn_y') + pos.x * s + pos.y * c
            yaw = turn + math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            out['pose'] = [round(x, 1), round(y, 1), round(yaw, 3)]
            text['Position (EKF)'] = f'x {x:.1f} m, y {y:.1f} m'
        if self.age('Joints') < SILENT:
            out['arm_out'] = self.arm_out()
            text['Joints'] = 'arm is up' if out['arm_out'] else 'arm is folded'
        out['sensors'] = [{
            'name': name, 'hz': self.hz[name], 'ok': self.age(name) < SILENT, 'text': text[name]} for name in SENSORS]
        out['state'], out['patrol'] = self.patrol_state(), self.status
        out['alerts'] = list(self.alerts)
        out['scan'], out['low'] = points[::2], low_points
        return json.dumps(out)

    @staticmethod
    def points(scan, x0):
        """Laser distances -> (x, y) from TUAH's centre, up to 15 m away."""
        if scan is None:
            return []
        angles = [scan.angle_min + i * scan.angle_increment for i in range(len(scan.ranges))]
        return [(round(x0 + r * math.cos(a), 2), round(r * math.sin(a), 2))
                for r, a in zip(scan.ranges, angles) if scan.range_min < r < min(scan.range_max, 15.0)]

    def picture(self, name):
        """Newest picture of a camera as JPEG, or None."""
        image = self.read(name, Image)
        if image is None:
            return None
        return cv2.imencode('.jpg', self.bridge.imgmsg_to_cv2(image, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 75])[1]


def handler(node):
    class Handler(BaseHTTPRequestHandler):

        def answer(self, body, kind='application/json', code=200):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                self.answer(node.page, 'text/html; charset=utf-8')
            elif path == '/route':
                self.answer(node.route)
            elif path == '/state':
                self.answer(node.state().encode())
            elif path in ('/camera', '/arm_camera'):
                jpg = node.picture('Camera' if path == '/camera' else 'Arm camera')
                self.answer(b'' if jpg is None else jpg.tobytes(), 'image/jpeg', 404 if jpg is None else 200)
            else:
                self.answer(b'{}', code=404)

        def do_POST(self):
            # a page of another site cannot send this type without asking first, and we never allow it
            if self.path != '/command' or self.headers.get('Content-Type') != 'application/json':
                self.answer(b'{}', code=403)
                return
            try:
                size = min(int(self.headers.get('Content-Length', 0)), 1000)
                why = node.command(json.loads(self.rfile.read(size)))
            except (ValueError, KeyError, TypeError):
                self.answer(b'{"why": "bad command"}', code=400)
                return
            self.answer(json.dumps({'why': why}).encode())

        def log_message(self, *args):
            pass                                # one line per picture would fill the terminal

    return Handler


def main(args=None):
    # we handle Ctrl+C ourselves, so there is still time to stop TUAH
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Dashboard()
    host, port = node.p('dashboard_host'), node.p('dashboard_port')
    server = ThreadingHTTPServer((host, port), handler(node))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'dashboard: open http://localhost:{port} in the browser')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if node.driving:
            node.halt()
            time.sleep(0.2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
