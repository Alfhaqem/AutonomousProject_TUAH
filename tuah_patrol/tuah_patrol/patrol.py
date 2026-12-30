"""TUAH patrol node: drives the checkpoint loop and looks around at each stop."""
from collections import deque
import json
import math
import os
import signal
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Float64, String

ARM = ['arm_turn', 'arm_shoulder', 'arm_elbow']       # all at 0 = folded


def upright(depth, view, look, height, step=0.1):
    """Return for every column of a depth image how far the nearest upright thing is (inf = nothing)."""
    rows, cols = depth.shape
    up = (rows / 2 - 0.5 - np.arange(rows)) * math.tan(view / 2) / (cols / 2)
    v, u = np.nonzero((depth > 0.2) & (depth < look))       # also drops inf and nan
    d = depth[v, u]
    z, k = d * up[v], (d / step).astype(int)
    shape = (int(look / step) + 2, cols)
    top, bottom, first = (np.full(shape, x) for x in (-np.inf, np.inf, np.inf))
    np.maximum.at(top, (k, u), z)
    np.minimum.at(bottom, (k, u), z)
    np.minimum.at(first, (k, u), d)
    # two steps together, so a thing on the border between two steps is not missed
    tall = np.maximum(top[:-1], top[1:]) - np.minimum(bottom[:-1], bottom[1:]) > height
    return np.where(tall, np.minimum(first[:-1], first[1:]), np.inf).min(0)


class PatrolNode(Node):

    def __init__(self):
        # every value in patrol.yaml becomes a parameter, so there are no numbers in the code
        super().__init__('patrol', automatically_declare_parameters_from_overrides=True)
        self.load_route()
        self.half_strip = self.p('half_width') + self.p('side_margin')
        self.pose = None    # (x, y, yaw) in the odom frame; None until the first message
        self.index = 0      # how far along the route TUAH is
        self.leg = 0        # which stop TUAH is driving to
        self.turning = False
        self.state = 'DRIVING'
        self.scan_time = None
        self.ahead = deque([math.inf] * 3, maxlen=3)    # nearest obstacle ahead, last 3 scans
        self.blocked_time = -math.inf                   # when the road was last blocked
        self.low = []           # low things: (x, y) seen from the LiDAR, like its own points
        self.low_time = None
        self.things = []        # everything the LiDAR and depth camera see in front, in the odom frame
        self.seen_time = None   # since when something stands in the lane ahead
        self.seen_at = None     # where it was then: if it moves, TUAH waits instead of going around it
        self.pass_end = -1      # route index where TUAH is back in its lane

        # mode nav2: Nav2 drives, this node only sends it the stops as goals
        self.nav2 = self.p('mode') == 'nav2'
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_sent = False
        self.goal = None        # the goal Nav2 is driving to now
        self.goal_left = 0.0    # metres left, from Nav2
        self.retry_time = 0.0

        self.manual_done = False    # the patrol was already finished when a person took over
        self.resume = False         # the person gave TUAH back, but the arm may still have to fold
        self.create_subscription(String, '/patrol_mode', self.on_mode, 10)
        self.alert_pub = self.create_publisher(String, '/patrol_alert', 10)

        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        # the low things in the depth image, for Nav2's costmaps and RViz
        self.low_pub = self.create_publisher(LaserScan, '/low_obstacles', 10)
        # transient local = RViz still gets the route if it subscribes late (like /map)
        self.route_pub = self.create_publisher(
            Path, '/patrol_route', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_route()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pan_pub = self.create_publisher(Float64, '/camera_pan', 10)
        self.arm_pubs = [self.create_publisher(Float64, f'/{j}', 10) for j in ARM]
        self.arm = [0.0] * len(ARM)             # where the arm really is
        self.stopped_time = 0.0                 # when TUAH became BLOCKED
        self.arm_start = None                   # when the arm went up to look over an obstacle, once per block
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/patrol_status', 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.report)

    def p(self, name):
        """Read one parameter."""
        return self.get_parameter(name).value

    def load_route(self):
        path = os.path.join(get_package_share_directory('tuah_patrol'), 'config', self.p('route_file'))
        with open(path) as f:
            data = json.load(f)
        one_lap = [self.world_to_odom(x, y) for x, y in data['route']]
        start, end = data['loop']       # the same place on the big roundabout, on the way in and out
        # all laps as one long route: every lap but the last goes back to 'start' instead of the gate
        laps = self.p('laps')
        self.route, self.stops = [], []         # a stop = (name, route index, lap)
        self.right_room = []                    # m TUAH can move to the right at every route point
        for lap in range(1, laps + 1):
            first = 0 if lap == 1 else start
            last = len(one_lap) if lap == laps else end
            shift = len(self.route) - first
            self.stops += [(name, i + shift, lap) for name, i in data['stops'] if first <= i < last]
            self.route += one_lap[first:last]
            self.right_room += data['room'][first:last]
        self.lane = list(self.route)            # stays the same; self.route moves when TUAH goes around something
        # metres driven when TUAH reaches each route point
        self.metres = [0.0]
        for a, b in zip(self.route, self.route[1:]):
            self.metres.append(self.metres[-1] + math.dist(a, b))
        self.get_logger().info(f'{laps} laps, {self.metres[-1] / 1000:.1f} km, {len(self.stops)} stops')

    def world_to_odom(self, x, y):
        dx, dy = x - self.p('spawn_x'), y - self.p('spawn_y')
        c, s = math.cos(self.p('spawn_yaw')), math.sin(self.p('spawn_yaw'))
        return dx * c + dy * s, -dx * s + dy * c

    def publish_route(self):
        msg = Path()
        msg.header.frame_id = 'odom'
        for x, y in self.route:
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.route_pub.publish(msg)

    def on_odom(self, msg):
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.pose = (pos.x, pos.y, yaw)
        self.pose_time = time.monotonic()
        if self.state != 'MANUAL':
            self.update_index()

    def on_depth(self, image):
        """Keep what stands upright: the same distance over low_height of height. The road never looks like that."""
        look, view = self.p('low_look'), self.p('low_view')
        depth = np.frombuffer(image.data, np.float32).reshape(image.height, image.width)
        near = upright(depth, view, look, self.p('low_height'))     # per column, inf = nothing
        f = image.width / 2 / math.tan(view / 2)
        side = (image.width / 2 - 0.5 - np.arange(image.width)) / f                 # + = left
        self.low = [(self.p('low_from_lidar') + d, d * s) for d, s in zip(near, side) if d < look]
        self.low_time = time.monotonic()

        scan = LaserScan(header=image.header, angle_min=-view / 2, angle_max=view / 2, range_min=0.1, range_max=look)
        scan.angle_increment = view / (image.width - 1)
        angles = scan.angle_min + np.arange(image.width) * scan.angle_increment
        ranges = near[np.abs(side[:, None] - np.tan(angles)).argmin(0)] / np.cos(angles)
        scan.ranges = np.where(ranges < look, ranges, math.inf).astype(np.float32).tolist()
        self.low_pub.publish(scan)

    def at_road_edge(self, point):
        """Say whether this is a divider or kerb beside the road. Only the depth camera sees those."""
        ks = range(max(self.index - 2, 0), min(self.index + 12, len(self.lane) - 1))
        k = min(ks, key=lambda k: math.dist(point, self.lane[k]))
        a, b = self.lane[max(k - 1, 0)], self.lane[k + 1]
        right = ((point[0] - a[0]) * (b[1] - a[1]) - (point[1] - a[1]) * (b[0] - a[0])) / (math.dist(a, b) or 1)
        return not -self.p('road_edge') < right < self.right_room[k] + self.p('road_edge')

    def on_scan(self, scan):
        """Save the distance to the nearest thing on the strip of road TUAH is about to drive."""
        if self.pose is None:
            return
        x0, y0, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        reach = self.p('bumper_from_lidar') + self.p('pass_look')       # farther away does not matter yet
        # the strip follows the route, so a wall beside a curve does not stop TUAH
        path = [(x0, y0)] + self.look_ahead(reach + 2.0)[1:]
        bumper, lidar_x = self.p('bumper_from_lidar'), self.p('lidar_x')
        nearest = math.inf
        things = []
        in_way = []                                         # (x, odom point) of everything in the strip
        points = []                                         # x ahead of the LiDAR, y to the left, half the strip
        for i, r in enumerate(scan.ranges):
            if scan.range_min < r < scan.range_max:         # inf = nothing there
                a = scan.angle_min + i * scan.angle_increment
                points.append((r * math.cos(a), r * math.sin(a), self.half_strip))
        low_strip = self.p('half_width') + self.p('low_side')
        for x, y, half in points + [(*p, low_strip) for p in self.low]:
            fx = x + lidar_x                                # LiDAR -> TUAH -> odom frame
            point = (x0 + fx * c - y * s, y0 + fx * s + y * c)
            if half == low_strip and self.at_road_edge(point):
                continue
            if x > -bumper:                                 # go_around also needs what is beside TUAH
                things.append(point)
            if not bumper < x < min(reach, nearest + 1.0):  # beside or behind TUAH is not in the way
                continue
            if any(self.distance(point, p, q) < half for p, q in zip(path, path[1:])):
                nearest = min(nearest, x)
                in_way.append((x, point))
        self.ahead.append(nearest)
        self.things = things
        self.scan_time = time.monotonic()
        if max(self.ahead) == math.inf:
            self.seen_time = None
        elif in_way:
            front = [p for x, p in in_way if x < nearest + 1.0]
            middle = [sum(v) / len(front) for v in zip(*front)]
            if self.seen_time is None or math.dist(middle, self.seen_at) > self.p('pass_still'):
                self.seen_time, self.seen_at = self.scan_time, middle

    @staticmethod
    def distance(point, a, b):
        """Distance from a point to the line piece a-b."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / ((dx * dx + dy * dy) or 1)
        t = max(0.0, min(1.0, t))
        return math.dist(point, (a[0] + t * dx, a[1] + t * dy))

    def room(self, speed):
        """Distance from the LiDAR that must be free at this speed: bumper + gap + braking."""
        return self.p('bumper_from_lidar') + self.p('stop_gap') + speed ** 2 / (2 * self.p('braking'))

    def road_blocked(self, speed):
        """Say whether something is too close ahead for this speed, or was less than resume_after ago."""
        # max = all 3 scans must see it, so one bad scan does not stop TUAH
        # shortcut: not checked while turning on the spot (speed 0), add a circle check if people stand that close
        if speed > 0 and max(self.ahead) < self.room(speed):
            self.blocked_time = time.monotonic()
        return time.monotonic() - self.blocked_time < self.p('resume_after')

    def go_around(self):
        """Move the route to the right around the things in the lane. Return False if there is no room."""
        first, stop = self.index, self.stops[self.leg][1]
        last = first
        while last < stop and self.metres[last] - self.metres[first] < 40.0:
            last += 1
        if last - first < 2:
            return False
        ks = range(first, last + 1)
        right = {}                                      # direction to the right of the lane at every point
        for k in ks:
            a, b = self.lane[max(k - 1, first)], self.lane[min(k + 1, last)]
            d = math.dist(a, b)
            if d < 1.0:                                 # a U-turn: there is no "beside the lane" here
                return False
            right[k] = ((b[1] - a[1]) / d, (a[0] - b[0]) / d)
        t = {k: self.metres[k] - self.metres[first] for k in ks}
        here = self.pose[:2]
        start = sum((p - q) * n for p, q, n in zip(here, self.lane[first], right[first]))   # m right of the lane now
        ramps = self.p('pass_ramps')

        for gap in (self.p('pass_gap'), self.p('side_margin') + 0.1):       # the wide gap first
            keep = self.p('half_width') + gap
            lane = [self.lane[k] for k in ks]
            in_lane = [q for q in self.things if any(self.distance(q, a, b) < keep for a, b in zip(lane, lane[1:]))]
            if not in_lane:
                return False
            end = max(t[min(ks, key=lambda k: math.dist(q, self.lane[k]))] for q in in_lane) + self.p('pass_after')
            if end + ramps[0] > t[last]:                # it must be back in the lane before the stop
                continue
            for ramp in ramps:
                for side in range(1, 21):
                    side *= 0.2
                    route, ok = [here], True
                    for k in ks[1:]:
                        out, back = min(t[k] / ramp, 1.0), min(max(t[k] - end, 0.0) / ramps[0], 1.0)
                        out, back = (u * u * (3 - 2 * u) for u in (out, back))      # smooth start and end
                        move = (start + (side - start) * out) * (1 - back)
                        # note: the right side is the lane of oncoming cars on two-way roads; TUAH only
                        # knows it is empty as far as the LiDAR sees (25 m). Needs a speed check with real traffic
                        if move > max(self.right_room[k], start):
                            ok = False
                            break
                        (x, y), (rx, ry) = self.lane[k], right[k]
                        route.append((x + move * rx, y + move * ry))
                    if ok and all(self.distance(q, a, b) > keep for q in self.things
                                  for a, b in zip(route, route[1:])):
                        self.route = list(self.lane)
                        self.route[first + 1:last + 1] = route[1:]
                        self.pass_end = next(k for k in ks if t[k] >= end + ramps[0])
                        self.publish_route()
                        self.get_logger().info(f'going around something in the lane: {side:.1f} m to the right')
                        return True
        return False

    def update_index(self):
        """Nearest route point, only forwards and not past the next stop (the way back is beside the way in)."""
        ahead = range(self.index, min(self.index + 10, self.stops[self.leg][1] + 1))
        self.index = min(ahead, key=lambda i: math.dist(self.pose[:2], self.route[i]))

    def look_ahead(self, distance):
        """Return the route points within this distance along the route, up to the next stop."""
        points, total = [self.route[self.index]], 0.0
        for i in range(self.index + 1, self.stops[self.leg][1] + 1):
            total += math.dist(self.route[i - 1], self.route[i])
            points.append(self.route[i])
            if total >= distance:
                break
        return points

    def angle_to(self, point):
        """Angle from TUAH's nose to a point: + is left, - is right."""
        x, y, yaw = self.pose
        a = math.atan2(point[1] - y, point[0] - x) - yaw
        return math.atan2(math.sin(a), math.cos(a))     # wrap to -pi .. pi

    def bend_ahead(self):
        """Largest change of the route's direction in the next bend_distance metres."""
        pts = self.look_ahead(self.p('bend_distance'))
        dirs = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:])]
        return max((abs(math.atan2(math.sin(d - dirs[0]), math.cos(d - dirs[0]))) for d in dirs), default=0.0)

    def arrived(self):
        stop = self.route[self.stops[self.leg][1]]
        if self.index < self.stops[self.leg][1]:
            return False
        passed = abs(self.angle_to(stop)) > math.pi / 2 and not self.turning
        return math.dist(self.pose[:2], stop) < self.p('arrive_tolerance') or passed

    def pursuit_cmd(self):
        """Pure pursuit: steer along the arc that passes through a point lookahead metres ahead."""
        # after the bend point the route is straight again, but TUAH itself still has to finish the turn
        here = self.look_ahead(0.1)
        off = self.angle_to((self.pose[0] + here[-1][0] - here[0][0], self.pose[1] + here[-1][1] - here[0][1]))
        turning_yet = len(here) > 1 and self.index >= self.pass_end and abs(off) > self.p('bend_done')
        bend = turning_yet or self.bend_ahead() > self.p('bend_angle')
        # in a bend look less far ahead, so TUAH does not cut the corner over the kerb
        passing = self.index < self.pass_end
        look = self.p('pass_lookahead' if passing else 'lookahead_bend' if bend else 'lookahead')
        target = self.look_ahead(look)[-1]
        alpha = self.angle_to(target)
        cmd = Twist()

        # target far to the side or behind: stop and turn on the spot until TUAH faces it
        # in an unfinished bend do that sooner, else TUAH swings wide into the divider
        if abs(alpha) > self.p('turn_start_bend' if turning_yet else 'turn_start'):
            self.turning = True
        elif abs(alpha) < self.p('turn_end'):
            self.turning = False
        if self.turning:
            cmd.angular.z = math.copysign(self.p('turn_rate'), alpha)
            return cmd

        v = self.p('turn_speed' if bend else 'pass_speed' if passing else 'cruise_speed')
        to_stop = math.dist(self.pose[:2], self.route[self.stops[self.leg][1]])
        v = min(v, max(self.p('creep_speed'), self.p('cruise_speed') * to_stop / self.p('slow_distance')))
        cmd.linear.x = v
        w = 2 * v * math.sin(alpha) / max(math.dist(self.pose[:2], target), 1.0)
        cmd.angular.z = max(-1.0, min(1.0, w))      # DiffDrive's limit
        return cmd

    def tick(self):
        """Run 10 times a second: decide what to do now."""
        if self.state == 'MANUAL':
            if self.resume:
                self.take_over()
            return                              # the person sends /cmd_vel now
        if self.nav2:
            self.tick_nav2()
            return
        if self.pose is None or self.scan_time is None or self.low_time is None:
            return
        if time.monotonic() - min(self.pose_time, self.scan_time, self.low_time) > self.p('data_timeout'):
            self.get_logger().warning('no position, LiDAR or depth image: stopping', throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())       # never drive blind
            return
        if self.state in ('DRIVING', 'BLOCKED') and self.arrived():
            self.check_in()
        if self.state == 'AT_CHECKPOINT':
            self.look_around()
        cmd = Twist()                           # zero = stand still
        if self.state in ('DRIVING', 'BLOCKED'):
            arm_busy = self.look_over()
            if not arm_busy and self.seen_time is not None and time.monotonic() - self.seen_time > self.p('pass_wait'):
                self.seen_time = time.monotonic()       # if there is no room, look again after pass_wait
                # too close = it came to TUAH by itself: wait until it leaves
                far_enough = min(self.ahead) - self.p('bumper_from_lidar') > self.p('pass_min')
                if far_enough and self.go_around():
                    self.seen_time = None
                    self.ahead.extend([math.inf] * 3)   # the old distances were for the old route
            wanted = self.pursuit_cmd()
            state = 'BLOCKED' if self.road_blocked(wanted.linear.x) or arm_busy else 'DRIVING'
            if state != self.state:
                self.stopped_time, self.arm_start = time.monotonic(), None
                gap = self.ahead[-1] - self.p('bumper_from_lidar')
                self.get_logger().info(f'{state}: nearest thing ahead is {gap:.1f} m from the bumper')
                self.state = state
            if state == 'DRIVING':
                cmd = wanted
        self.cmd_pub.publish(cmd)

    def on_mode(self, msg):
        """Handle /patrol_mode: manual = a person drives, auto = back to the patrol."""
        self.resume = msg.data == 'auto' and self.state == 'MANUAL'
        if msg.data != 'manual' or self.state == 'MANUAL':
            return
        self.manual_done = self.state == 'DONE'
        self.state = 'MANUAL'
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.cmd_pub.publish(Twist())
        self.pan_pub.publish(Float64())
        self.move_arm([0.0] * len(ARM))
        self.get_logger().info('MANUAL: a person drives TUAH')
        self.report()

    def take_over(self):
        """Go back to the patrol, from the nearest route point before the next stop."""
        if max(map(abs, self.arm)) > 0.1:       # never drive with the arm out
            self.move_arm([0.0] * len(ARM))
            return
        self.resume = False
        self.pan_pub.publish(Float64())
        if not (self.nav2 or self.manual_done or self.pose is None):
            first = self.stops[self.leg - 1][1] if self.leg else 0
            off = {k: math.dist(self.pose[:2], self.lane[k]) for k in range(first, self.stops[self.leg][1] + 1)}
            near = min(off.values())
            if near > self.p('resume_limit'):   # the way back could go over a kerb or divider
                text = f"drive TUAH to less than {self.p('resume_limit'):.0f} m from the route, now {near:.1f} m"
                self.alert_pub.publish(String(data=f'CANNOT_RESUME | {text}'))
                self.get_logger().warning(text)
                return
            # the way in and out of a stop can be side by side: stay close to where the patrol was
            self.index = min((k for k in off if off[k] < near + 1.0), key=lambda k: abs(k - self.index))
            self.route, self.pass_end = list(self.lane), -1
            self.publish_route()
            self.turning, self.seen_time, self.arm_start = False, None, None
            self.ahead.extend([math.inf] * 3)   # the old distances were for the old place
        self.state = 'DONE' if self.manual_done else 'DRIVING'
        self.get_logger().info('back to the patrol')
        self.report()

    def check_in(self):
        """TUAH is at a checkpoint: start looking around."""
        self.state = 'AT_CHECKPOINT'
        self.look_start = time.monotonic()
        name, i, _ = self.stops[self.leg]
        self.get_logger().info(f'arrived at {name}, {math.dist(self.pose[:2], self.route[i]):.2f} m off')

    def tick_nav2(self):
        """Send the next stop to Nav2 when TUAH has no goal; Nav2 plans, steers and avoids obstacles."""
        if self.state == 'AT_CHECKPOINT':
            self.look_around()
        elif (self.state == 'DRIVING' and not self.goal_sent and self.pose is not None
                and time.monotonic() > self.retry_time and self.nav_client.server_is_ready()):
            i = self.stops[self.leg][1]
            (x0, y0), (x, y) = self.route[i - 1], self.route[i]
            yaw = math.atan2(y - y0, x - x0)            # face along the route
            msg = NavigateToPose.Goal()
            msg.pose.header.frame_id = 'map'            # map = odom (nav2.launch.py)
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.goal_sent = True
            self.nav_client.send_goal_async(msg, self.on_feedback).add_done_callback(self.on_goal_answer)

    def on_feedback(self, msg):
        self.goal_left = msg.feedback.distance_remaining

    def on_goal_answer(self, future):
        """Nav2 accepted or refused the goal (it refuses while it is still starting)."""
        goal = future.result()
        if not goal.accepted:
            self.try_again('refused the goal')
            return
        self.goal = goal
        if self.state == 'MANUAL':              # a person took over while Nav2 was still answering
            goal.cancel_goal_async()
        self.get_logger().info(f'Nav2 drives to {self.stops[self.leg][0]}')
        goal.get_result_async().add_done_callback(self.on_goal_done)

    def on_goal_done(self, future):
        self.goal = None
        if self.state == 'MANUAL':
            self.goal_sent = False              # sent again when the patrol goes on
        elif future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.goal_sent = False
            self.check_in()
        else:
            self.try_again('could not reach the goal')

    def try_again(self, why):
        self.get_logger().warning(f"Nav2 {why}: trying again in {self.p('nav2_retry'):.0f} s")
        self.retry_time = time.monotonic() + self.p('nav2_retry')
        self.goal_sent = False

    def stop(self):
        """Stop TUAH when the node is closed."""
        if self.goal is not None:
            rclpy.spin_until_future_complete(self, self.goal.cancel_goal_async(), timeout_sec=1.0)
        self.cmd_pub.publish(Twist())           # DiffDrive keeps the last command: send a stop
        self.pan_pub.publish(Float64())         # camera ahead
        self.move_arm([0.0] * len(ARM))
        time.sleep(0.2)

    def on_joints(self, msg):
        if 'arm_turn_joint' in msg.name:
            self.arm = [msg.position[msg.name.index(f'{j}_joint')] for j in ARM]

    def move_arm(self, angles):
        for pub, a in zip(self.arm_pubs, angles):
            pub.publish(Float64(data=a))

    def look_over(self):
        """Road blocked for a while: lift the arm and look over the obstacle. True = the arm is not folded yet."""
        poses, n = self.p('arm_over'), len(ARM)
        now = time.monotonic()
        if self.arm_start is None:
            if self.state != 'BLOCKED' or now - self.stopped_time < self.p('arm_over_after'):
                return False
            self.arm_start = now
            self.get_logger().info('the arm looks over the obstacle')
        i = int((now - self.arm_start) / self.p('look_time'))
        last = len(poses) // n - 1
        self.move_arm(poses[n * min(i, last):n * (min(i, last) + 1)])
        # never drive with the arm out
        return i < last or max(map(abs, self.arm)) > 0.1 and i < last + self.p('arm_timeout') / self.p('look_time')

    def look_around(self):
        """Hold each camera angle and arm pose for look_time seconds, then go to the next stop."""
        angles, poses, n = self.p('look_angles'), self.p('arm_poses'), len(ARM)
        waited = time.monotonic() - self.look_start
        i = int(waited / self.p('look_time'))
        if i < len(angles):
            self.pan_pub.publish(Float64(data=angles[i]))
            self.move_arm(poses[n * i:n * (i + 1)])
        elif max(map(abs, self.arm)) > 0.1 and waited < self.p('look_time') * len(angles) + self.p('arm_timeout'):
            self.move_arm([0.0] * n)            # never drive with the arm out
        elif self.leg + 1 < len(self.stops):
            self.leg += 1
            self.state = 'DRIVING'
            self.get_logger().info(f'next stop: {self.stops[self.leg][0]}')
        else:
            self.state = 'DONE'
            self.get_logger().info('patrol finished')

    def report(self):
        if self.pose is None or self.scan_time is None or self.low_time is None:
            self.get_logger().info('waiting for /odometry/filtered, /scan and /depth/image_raw ...')
            return
        name, i, lap = self.stops[self.leg]
        left = self.goal_left if self.nav2 else self.metres[i] - self.metres[self.index]
        status = f"lap {lap}/{self.p('laps')} | to {name} | {self.state} | {left:.0f} m left"
        self.status_pub.publish(String(data=status))
        if not self.nav2:       # Nav2 plans its own path, so it is not on the route
            status += f' | {math.dist(self.pose[:2], self.route[self.index]):.1f} m from the route'
        self.get_logger().info(status)


def main(args=None):
    # we handle Ctrl+C ourselves, so there is still time to stop TUAH
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # ros2 launch sends Ctrl+C twice: finish the first
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
