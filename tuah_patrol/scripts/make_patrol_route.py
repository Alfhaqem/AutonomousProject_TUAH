"""Build a patrol route: gate -> checkpoints -> gate, in the left lane.

Usage: python3 make_patrol_route.py north ../config/patrol_route_north.json
       python3 make_patrol_route.py south ../config/patrol_route_south.json
A* on the OSM road graph (one-way rules respected). Each checkpoint is a real point on the route.
At the gate a divider separates the two carriageways, so extra laps repeat the part between the
two 'loop' indices (it starts and ends at the same point of the big roundabout).
"""
import heapq
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

ROUTES = {      # checkpoint -> the building in world coordinates; the stop is on the nearest road
    'north': [('Pusat Canselori', (-583.3, -380.0)), ('Perpustakaan', (-308.9, -560.4))],
    'south': [('Dewan Serbaguna', (-417, -732)), ('FTKEE', (-379, -932)), ('FTKMA', (-306, -1138)),
              ('FTKPM', (-113, -1036)), ('Pusat Keselamatan', (-7, 20.5))],     # not beside the building: no room to turn
}
STOPS, OUT = ROUTES[sys.argv[1]], sys.argv[2]
REPO = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
OSM = os.path.join(REPO, 'map_campus.osm')
FEATURES = os.path.join(REPO, 'blender', 'road_features.json')      # roads, dividers, islands, kerbs
BUILDINGS = os.path.join(REPO, 'tuah_gazebo', 'models', 'umpsa_pekan', 'meshes', 'buildings.stl')
WIDTH = {'tertiary': 8, 'unclassified': 7, 'residential': 6, 'service': 5}   # same as build_campus.py
SPAWN = (-973.2, -617.4)
YAW = 0.393
STEP = 2.0          # m between route points
CLEARANCE = 1.2     # m from the route to the nearest kerb (TUAH's half width is 0.85)
TURN_ROOM = 2.3     # m from a stop to a wall: half TUAH's diagonal (1.73) + arrive_tolerance, to turn on the spot
WALL_CLEARANCE = 1.5    # m to a wall: outside the strip where the patrol node stops (1.15 m)
MAX_SHIFT = 3.5     # m, farthest TUAH may move to the right of its lane to pass an obstacle
RES = 0.2           # m per pixel of the road picture

# --- OSM road graph in world coordinates (origin = road beside Pusat Keselamatan) ---
root = ET.parse(OSM).getroot()
b = root.find('bounds')
lat0 = (float(b.get('minlat')) + float(b.get('maxlat'))) / 2
lon0 = (float(b.get('minlon')) + float(b.get('maxlon'))) / 2
kx, ky = 111320 * math.cos(math.radians(lat0)), 110574
P = {n.get('id'): ((float(n.get('lon')) - lon0) * kx, (float(n.get('lat')) - lat0) * ky) for n in root.findall('node')}
ways = [({t.get('k'): t.get('v') for t in w.findall('tag')}, [n.get('ref') for n in w.findall('nd')])
        for w in root.findall('way')]
guard = next(nd for t, nd in ways if t.get('name') == 'Pusat Keselamatan')[:-1]
g = [sum(P[i][k] for i in guard) / len(guard) for k in (0, 1)]
anyroad = set(WIDTH) | {'track', 'footway', 'path'}
o = min((P[i] for t, nd in ways if t.get('highway') in anyroad for i in nd), key=lambda p: math.dist(p, g))
P = {i: (p[0] - o[0], p[1] - o[1]) for i, p in P.items()}

E = {}              # node -> {neighbour: road width}
for t, nd in ways:
    if t.get('highway') not in WIDTH or t.get('access') == 'no' or t.get('service') == 'parking_aisle':
        continue
    oneway = t.get('oneway') == 'yes' or t.get('junction') in ('roundabout', 'circular')
    for a, c in zip(nd, nd[1:]):
        E.setdefault(a, {})[c] = WIDTH[t['highway']]
        E.setdefault(c, {})
        if not oneway:
            E[c][a] = WIDTH[t['highway']]


def on_segment(p, a, c):
    """Return the point of segment a-c closest to p."""
    d = (c[0] - a[0], c[1] - a[1])
    t = max(0, min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / ((d[0] ** 2 + d[1] ** 2) or 1)))
    return (a[0] + t * d[0], a[1] + t * d[1])


def insert(name, p, heading=None):
    """Split the road nearest to p and put a node called name there."""
    def ok(a, c):
        return heading is None or math.cos(math.atan2(P[c][1] - P[a][1], P[c][0] - P[a][0]) - heading) > 0.9
    a, c = min(((a, c) for a in E for c in E[a] if ok(a, c)), key=lambda e: math.dist(p, on_segment(p, P[e[0]], P[e[1]])))
    P[name] = on_segment(p, P[a], P[c])
    E[name] = {}
    for u, v in ((a, c), (c, a)):
        if v in E[u]:
            w = E[u].pop(v)
            E[u][name], E[name][v] = w, w


def astar(s, goal):
    best, prev, q = {s: 0}, {}, [(0, s)]
    while q:
        _, u = heapq.heappop(q)
        if u == goal:
            path = [u]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return path[::-1]
        for v in E[u]:
            d = best[u] + math.dist(P[u], P[v])
            if d < best.get(v, 1e18):
                best[v], prev[v] = d, u
                heapq.heappush(q, (d + math.dist(P[v], P[goal]), v))
    sys.exit(f'no road from {s} to {goal}')


insert('gate_in', SPAWN, YAW)
insert('gate_out', SPAWN, YAW + math.pi)
for name, p in STOPS:
    insert(name, p)
names = ['gate_in', *(name for name, _ in STOPS), 'gate_out']
legs = [astar(a, c) for a, c in zip(names, names[1:])]
join = next(n for n in legs[-1] if n in legs[0])    # where the way home meets the way out: the roundabout
nodes, at = legs[0][:1], []                         # at = position of every stop in nodes
for leg in legs:
    nodes += leg[1:]
    at.append(len(nodes) - 1)
loop = [legs[0].index(join), at[-2] + legs[-1].index(join)]

# --- a point every STEP metres, with the offset to the left lane ---
pts, off, idx = [P[nodes[0]]], [0.0], {0: 0}
for k, (u, v) in enumerate(zip(nodes, nodes[1:])):
    a, c, w = P[u], P[v], E[u][v]
    n = max(1, round(math.dist(a, c) / STEP))
    for i in range(1, n + 1):
        pts.append((a[0] + (c[0] - a[0]) * i / n, a[1] + (c[1] - a[1]) * i / n))
        off.append(min(w / 4, w / 2 - 1.3))
    idx[k + 1] = len(pts) - 1
at, loop = [idx[k] for k in at], [idx[k] for k in loop]

pts, off, N = np.array(pts), np.array(off), len(pts)
stops = [0, *at]
turns = [i for i in range(1, N - 1) if np.dot(pts[i] - pts[i - 1], pts[i + 1] - pts[i]) < 0]    # U-turns

# Drive in the middle of the road at checkpoints (error < 1 m) and U-turns (room to turn on the spot).
for s in stops + turns:
    off = np.minimum(off, np.abs(np.arange(N) - s) * STEP * 0.1)

seg = np.gradient(pts, axis=0)
for s in turns:     # the direction jumps by 180 deg here: use one side only
    seg[s], seg[s - 1], seg[s + 1] = pts[s] - pts[s - 1], pts[s - 1] - pts[s - 2], pts[s + 2] - pts[s + 1]
length = np.hypot(seg[:, 0], seg[:, 1])
left = np.stack([-seg[:, 1], seg[:, 0]], 1) / np.where(length > 0, length, 1)[:, None]

cy, cx = np.mgrid[-10:11, -10:11]
radius = np.hypot(cx, cy) * RES


def to_odom(p):
    dx, dy = p[0] - SPAWN[0], p[1] - SPAWN[1]
    return math.cos(YAW) * dx + math.sin(YAW) * dy, -math.sin(YAW) * dx + math.cos(YAW) * dy


# picture of the roads around the route: white = road, black = off the road, dividers, islands and kerbs
odom = np.array([to_odom(p) for p in pts])
ORIGIN = np.array([-12.662, -209.301])              # same pixel grid as campus_nav.png
ORIGIN += np.floor((odom.min(0) - 20 - ORIGIN) / RES) * RES
W, H = (np.ceil((odom.max(0) + 20 - ORIGIN) / RES)).astype(int)


def pixel(p):
    x, y = to_odom(p)
    return int((x - ORIGIN[0]) / RES), int(H - (y - ORIGIN[1]) / RES)


def exact(p):
    x, y = to_odom(p)
    return (x - ORIGIN[0]) / RES, H - (y - ORIGIN[1]) / RES


with open(FEATURES) as f:
    features = json.load(f)
img = Image.new('L', (int(W), int(H)), 0)
draw = ImageDraw.Draw(img)
for road in features['roads']:
    px, w = [exact(p) for p in road['pts']], road['w'] / RES
    draw.line(px, fill=255, width=round(w))
    for x, y in px:                                 # round joints so bends have no gaps
        draw.ellipse((x - w / 2, y - w / 2, x + w / 2, y + w / 2), fill=255)
for kind in ('dividers', 'islands', 'kerbs'):
    for poly in features[kind]:
        draw.polygon([exact(p) for p in poly], fill=0, outline=0)
img = np.array(img) > 0


def clearance(p, free=img):
    u, v = pixel(p)
    blocked = ~free[v - 10:v + 11, u - 10:u + 11]
    return radius[blocked].min() if blocked.any() else 2.0


for _ in range(20):     # shrink the offset where the lane is too close to a kerb, then smooth it
    lane = pts + left * off[:, None]
    bad = [i for i in range(N) if clearance(lane[i]) < CLEARANCE and off[i] > 0]
    if not bad:
        break
    for i in bad:
        off = np.minimum(off, np.maximum(off[i] - 0.3, 0) + np.abs(np.arange(N) - i) * STEP * 0.1)

# Some building outlines overlap the road (satellite outlines are a few metres off), and the map does not show it.
# Walls = tall triangles of the building mesh (skips kerbs, dividers and the gate beams overhead).
tri = np.fromfile(BUILDINGS, offset=84, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3, 3)
walls = Image.new('L', img.shape[::-1], 255)
draw = ImageDraw.Draw(walls)
for t in tri[np.ptp(tri[:, :, 2], axis=1) > 1.5]:
    draw.line([pixel(p) for p in (t[0], t[1], t[2], t[0])], fill=0)
walls = np.array(walls) > 0
for _ in range(40):     # move right, past the middle of the road if needed, until the wall is far enough
    lane = pts + left * off[:, None]
    bad = [i for i in range(N) if clearance(lane[i], walls) < WALL_CLEARANCE and off[i] > -1.3
           and clearance(lane[i] - 0.4 * left[i], walls) > clearance(lane[i], walls)]     # only if right is better
    if not bad:
        break
    print('wall beside the lane at points', bad)
    for i in bad:
        off = np.minimum(off, off[i] - 0.1 + np.abs(np.arange(N) - i) * STEP * 0.1)
lane = pts + left * off[:, None]

clear = np.array([clearance(p) for p in lane])
total = np.hypot(*np.diff(lane, axis=0).T).sum()
print(f'{N} points, {total:.0f} m, U-turns at {turns}, stops at {stops[1:]}, loop {loop}')
print(f'offset {off.min():.2f}-{off.max():.2f} m, clearance min {clear.min():.2f} m, '
      f'{(clear < 1.0).sum()} points under 1 m')
print(f'walls: {min(clearance(p, walls) for p in lane):.2f} m or more away')
wall_px = np.argwhere(~walls)[:, ::-1]
for name, i in zip(names[1:], at):
    room = np.hypot(*(wall_px - pixel(lane[i])).T).min() * RES
    assert room > TURN_ROOM, f'{name}: wall {room:.1f} m away, no room to turn. Move the stop in ROUTES'


def right_room(i):
    """How far TUAH can move to the right at point i and still keep CLEARANCE to kerbs and walls."""
    d = 0.0
    while d < MAX_SHIFT:
        p = lane[i] - left[i] * (d + RES)
        if clearance(p) < CLEARANCE or clearance(p, walls) < WALL_CLEARANCE:
            break
        d += RES
    return round(d, 1)


json.dump({'route': [[round(float(x), 2), round(float(y), 2)] for x, y in lane],
           'stops': [[name, i] for name, i in zip([*names[1:-1], 'Main gate (exit side)'], at)],
           'loop': loop, 'room': [right_room(i) for i in range(N)]}, open(OUT, 'w'))
