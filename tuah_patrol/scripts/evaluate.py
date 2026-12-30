"""Turn one recorded patrol into numbers and plots for the report.

Usage: python3 evaluate.py ~/tuah_ws/bags/<run> ~/tuah_ws/logs/<run> ~/tuah_ws/results/<name>
Writes results.csv and four PNG plots into the results folder.
"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')       # draw to files, no window
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

BAG, LOG, OUT = sys.argv[1:4]
SPAWN, YAW = (-973.2, -617.4), 0.393        # same as patrol.yaml
FRONT, SIDE, LIDAR_X = 1.51, 0.85, -0.142   # m, TUAH's outline and LiDAR position
ROUTE = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'patrol_route.json')
BLUE, ORANGE, INK, GREY = '#257de0', '#f47230', '#191919', '#666666'


# --- 1. read the bag ---
def lean(q):
    """Angle from upright in degrees (roll and pitch together)."""
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2)))))


def gap(scan):
    """Distance from TUAH's outline to the nearest thing the LiDAR sees."""
    r = np.array(scan.ranges)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = (r > scan.range_min) & (r < scan.range_max)
    x, y = r[ok] * np.cos(a[ok]) + LIDAR_X, r[ok] * np.sin(a[ok])
    d = np.hypot(np.maximum(abs(x) - FRONT, 0), np.maximum(abs(y) - SIDE, 0))
    d = d[d > 0]        # points inside the outline are TUAH's own arm when it is up
    return d.min() if len(d) else np.nan


# topic -> (message type, keep every n-th message, what to keep)
TOPICS = {
    '/ground_truth': (Odometry, 1, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y)),
    '/odometry/filtered': (Odometry, 5, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y)),
    '/odom': (Odometry, 5, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y)),
    '/imu': (Imu, 5, lambda m: (lean(m.orientation),)),
    '/scan': (LaserScan, 1, lambda m: (gap(m),)),
}
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=BAG, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=[*TOPICS, '/patrol_status', '/patrol_alert']))
count = dict.fromkeys(TOPICS, 0)
rows = {t: [] for t in TOPICS}      # (sim time, values ...)
wall, status, alerts = [], [], []   # wall = arrival time of each /ground_truth message
while reader.has_next():
    topic, data, arrived = reader.read_next()
    if topic in TOPICS:
        kind, every, keep = TOPICS[topic]
        count[topic] += 1
        if count[topic] % every:
            continue
        msg = deserialize_message(data, kind)
        rows[topic].append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, *keep(msg)))
        if topic == '/ground_truth':
            wall.append(arrived / 1e9)
    else:
        text = deserialize_message(data, String).data
        (status if topic == '/patrol_status' else alerts).append((arrived / 1e9, text))
        if ' | DONE' in text:       # parked after the last lap: would dilute the averages
            break
rows = {t: np.array(r) for t, r in rows.items()}

# --- 2. put everything on the /ground_truth times, in world coordinates ---
t = rows['/ground_truth'][:, 0]
truth = rows['/ground_truth'][:, 1:]


def path(topic):
    r = rows[topic]
    x, y = np.interp(t, r[:, 0], r[:, 1]), np.interp(t, r[:, 0], r[:, 2])
    c, s = math.cos(YAW), math.sin(YAW)
    return np.column_stack([SPAWN[0] + x * c - y * s, SPAWN[1] + x * s + y * c])


# /patrol_status has no time stamp: use its arrival time. DRIVING and BLOCKED = 1, standing still on purpose = 0
state = [text.split(' | ')[2] for _, text in status]
driving = np.interp(wall, [w for w, _ in status], [s in ('DRIVING', 'BLOCKED') for s in state], left=0) > 0.99
step = np.hypot(*np.diff(truth, axis=0, prepend=truth[:1]).T)
km = np.cumsum(step) / 1000
back = np.searchsorted(t, t - 1.0)      # the sample 1 s earlier
speed = np.hypot(*(truth - truth[back]).T) / np.maximum(t - t[back], 0.1)
ekf_error = np.hypot(*(path('/odometry/filtered') - truth).T)
ekf_error[t < rows['/odometry/filtered'][0, 0]] = np.nan      # nothing recorded from the filter yet
# no messages for a while (the laptop was asleep): nothing is known about that time
gaps_at = np.flatnonzero(np.diff(t) > 1.0)
for i in gaps_at:
    ekf_error[(t > t[i] - 0.5) & (t < t[i + 1] + 0.5)] = np.nan
wheels = path('/odom')
wheel_error = np.hypot(*(wheels - truth).T)
tilt = np.interp(t, *rows['/imu'].T)

with open(os.path.join(LOG, 'checkpoints.csv')) as f:
    stops = list(csv.DictReader(f))
with open(ROUTE) as f:
    plan = json.load(f)
route = np.array(plan['route'])
off_route = np.array([np.hypot(*(route - p).T).min() for p in truth[driving]])
errors = [float(s['error_true_m']) for s in stops]
laps = max(int(s['lap']) for s in stops)

# longest time TUAH stood still although it should be driving
still = longest = 0.0
for d, v, dt in zip(driving, speed, np.diff(t, prepend=t[0])):
    still = still + dt if d and v < 0.05 and dt < 1.0 else 0.0
    longest = max(longest, still)

# where TUAH came closest to something
gaps = rows['/scan']
closest = np.nanargmin(gaps[:, 1])
tight = truth[np.argmin(abs(t - gaps[closest, 0]))]

# --- 3. results table ---
start = t[np.argmax(km > 0.001)]
minutes = (float(stops[-1]['time_sim']) - start) / 60
results = [
    ('Finished the patrol', '', 'yes' if state[-1] == 'DONE' else 'NO'),
    ('Laps', '', laps),
    ('Distance', 'km', f'{km[-1]:.2f}'),
    ('Time per lap (simulation time)', 'min', f'{minutes / laps:.1f}'),
    ('Checkpoint error, mean', 'm', f'{np.mean(errors):.2f}'),
    ('Checkpoint error, largest', 'm', f'{max(errors):.2f}'),
    ('Smallest gap to anything the LiDAR sees', 'm', f'{gaps[closest, 1]:.2f}'),
    ('Longest standstill while driving', 's', f'{longest:.0f}'),
    ('Largest lean', 'deg', f"{rows['/imu'][:, 1].max():.1f}"),
    ('Distance from the route, mean', 'm', f'{off_route.mean():.2f}'),
    ('Distance from the route, 95 %', 'm', f'{np.percentile(off_route, 95):.2f}'),
    ('Distance from the route, largest', 'm', f'{off_route.max():.2f}'),
    ('EKF error, mean', 'm', f'{np.nanmean(ekf_error):.3f}'),
    ('EKF error, largest', 'm', f'{np.nanmax(ekf_error):.3f}'),
    ('Wheels-only error at the end', 'm', f'{wheel_error[-1]:.1f}'),
    ('Alerts', '', len(alerts)),
    ('Real-time factor', '', f'{(t[-1] - t[0]) / (wall[-1] - wall[0]):.2f}'),
]
os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, 'results.csv'), 'w', newline='') as f:
    csv.writer(f).writerows([('metric', 'unit', 'value'), *results])
print('| Metric | Value |\n|---|---|')
for name, unit, value in results:
    print(f'| {name} | {value} {unit} |')
print(f'smallest gap at ({tight[0]:.1f}, {tight[1]:.1f})')
for when, text in alerts:
    print(f'alert after {when - wall[0]:.0f} s: {text}')

# --- 4. plots ---
plt.rcParams.update({
    'font.size': 11, 'text.color': INK, 'axes.titlesize': 13, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
    'axes.labelcolor': GREY, 'xtick.color': GREY, 'ytick.color': GREY, 'axes.edgecolor': '#c2c2c2',
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': '#e7e7e7',
    'axes.axisbelow': True, 'legend.frameon': False, 'lines.solid_capstyle': 'round'})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=150, bbox_inches='tight')
    plt.close(fig)


fig, ax = plt.subplots(figsize=(9, 7))
ax.plot(*route.T, color='#c2c2c2', lw=6, label='Planned route')
ax.plot(*truth.T, color=BLUE, lw=2, label='Where TUAH really drove')
ax.plot(*wheels.T, color=ORANGE, lw=2, label='Where the wheels alone say it drove')
for name, i in plan['stops']:
    ax.plot(*route[i], 'o', color=INK, ms=9, mec='white', mew=2)
    ax.annotate(name, route[i], xytext=(8, -16), textcoords='offset points')
ax.set(title='TUAH follows the route; wheel odometry alone does not' if off_route.max() < 4     # 4 m = off_route_limit
       else 'TUAH leaves the planned route in places', xlabel='East (m)', ylabel='North (m)', aspect='equal')
ax.margins(0.08)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncols=3)
save(fig, 'route_vs_driven.png')

fig, ax = plt.subplots(figsize=(9, 4.5))
for error, colour, name in ((wheel_error, ORANGE, 'Wheels only'), (ekf_error, BLUE, 'Wheels + IMU + GPS (EKF)')):
    ax.plot(km[::10], np.maximum(error[::10], 0.001), color=colour, lw=1.5, label=name)
ax.set(title='Position error along the patrol', xlabel='Distance driven (km)', ylabel='Position error (m), log scale',
       yscale='log', yticks=[0.001, 0.01, 0.1, 1, 10, 100], yticklabels=['0.001', '0.01', '0.1', '1', '10', '100'])
ax.minorticks_off()
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.17), ncols=2)
save(fig, 'error_vs_distance.png')

fig, ax = plt.subplots(figsize=(max(6, 1.2 * len(errors)), 4.5))
names = [s['name'].split(' (')[0].replace(' ', '\n') + (f"\nlap {s['lap']}" if laps > 1 else '') for s in stops]
bars = ax.bar(range(len(errors)), errors, width=0.35, color=BLUE)
ax.bar_label(bars, fmt='%.2f', padding=3, color=INK)
ax.axhline(1.0, color=GREY, lw=1.5, ls=(0, (6, 4)))
ax.annotate('Target: 1 m', (1, 1.0), xycoords=('axes fraction', 'data'), xytext=(0, 4), textcoords='offset points',
            ha='right', color=GREY)
ax.set(title='TUAH stops within 1 m of every checkpoint' if max(errors) < 1 else 'Distance from the checkpoints',
       ylabel='Distance from the checkpoint (m)', xticks=range(len(errors)), xticklabels=names,
       ylim=(0, max(1.2, 1.15 * max(errors))))
ax.grid(axis='x', visible=False)
save(fig, 'checkpoint_error.png')

fig, (top, low) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
top.plot(km[::10], speed[::10], color=BLUE, lw=1)
top.set(title='Speed and lean along the patrol', ylabel='Speed (m/s)', ylim=(0, None))
low.plot(km[::10], tilt[::10], color=BLUE, lw=1)
low.set(xlabel='Distance driven (km)', ylabel='Lean from upright (degrees)', ylim=(0, None))
save(fig, 'speed_and_lean.png')
print('saved in', OUT)
