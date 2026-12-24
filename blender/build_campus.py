"""Build the UMPSA Pekan campus in Blender from OpenStreetMap + Overture building outlines, then export it for Gazebo.

Run (from TUAH_Project):
    blender -b --python blender/build_campus.py
Makes blender/umpsa_campus.blend (open it to edit) and exports the meshes with export_campus.py.

World frame: x = east, y = north (metres, ROS convention), z = up.
Origin = the road point nearest Pusat Keselamatan (security centre), where TUAH starts its patrol.
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import bmesh
import bpy
import mathutils
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import export_campus  # noqa: E402

OSM = os.path.join(HERE, '..', 'map_campus.osm')  # whole campus; map.osm (old) misses the south part
BLEND = os.path.join(HERE, 'umpsa_campus.blend')
OVERTURE = os.path.join(HERE, 'overture_buildings.geojson')  # from fetch_overture.py

# --- settings you may want to change ---------------------------------------------------------------
TERRAIN_AMPLITUDE = 0.5   # m. Uneven-terrain bump height (brief Task 5). 0 = flat.
GRID = 10.0               # m. Terrain mesh spacing (smaller = smoother bumps, heavier mesh; 5 m ran slowly).
CROP_MARGIN = 60          # m of ground kept around the university boundary
ROAD_WIDTH = {'tertiary': 8, 'unclassified': 7, 'residential': 6, 'service': 5,
              'track': 3, 'footway': 2, 'path': 2}
BUILDING_HEIGHT = {'university': 16, 'mosque': 14, 'school': 10}
HOSTEL_HEIGHT = 18        # KK5 blocks
DIVIDER_H = 0.6           # m. Road divider (kerb + shrubs). Above TUAH's 0.3 m axle; 0.3 m was climbable
DEFAULT_HEIGHT = 8
# Named places that OSM has only as a point: (name contains, footprint x, y in m). Placeholders to trace.
PLACEHOLDERS = {'FTKEE': (60, 35), 'FTKMA': (60, 35), 'FTKPM': (60, 35), 'PERPUSTAKAAN': (50, 40),
                'DEWAN SERBAGUNA': (50, 30), 'CHANSELERI': (45, 30), 'BLOK': (55, 15)}
# ---------------------------------------------------------------------------------------------------


def height(x, y):
    """Smooth bumps, wavelengths ~30-90 m, zero at the origin so TUAH spawns at z = 0."""
    def raw(x, y):
        return TERRAIN_AMPLITUDE * (0.5 * math.sin(x / 5.0) * math.cos(y / 6.0)
                                    + 0.3 * math.sin((x + y) / 9.0 + 1.3)
                                    + 0.2 * math.cos((x - 2 * y) / 14.0))
    return raw(x, y) - raw(0, 0)


# --- read OSM and project to metres (equirectangular; error < 1 cm over 2 km) ----------------------
root = ET.parse(OSM).getroot()
b = root.find('bounds')
LAT0 = (float(b.get('minlat')) + float(b.get('maxlat'))) / 2
LON0 = (float(b.get('minlon')) + float(b.get('maxlon'))) / 2
KX = 111320 * math.cos(math.radians(LAT0))
KY = 110574
nodes = {n.get('id'): ((float(n.get('lon')) - LON0) * KX, (float(n.get('lat')) - LAT0) * KY)
         for n in root.findall('node')}
node_tags = {n.get('id'): {t.get('k'): t.get('v') for t in n.findall('tag')} for n in root.findall('node')}
ways = [({t.get('k'): t.get('v') for t in w.findall('tag')}, [nodes[n.get('ref')] for n in w.findall('nd')])
        for w in root.findall('way')]

roads = [(t['highway'], pts) for t, pts in ways if t.get('highway') in ROAD_WIDTH]
buildings = [(t, pts) for t, pts in ways if 'building' in t and pts[0] == pts[-1]]
water = [pts for t, pts in ways if t.get('natural') == 'water' and pts[0] == pts[-1]]

# Origin: road vertex nearest the security centre
guard = next(pts for t, pts in buildings if t.get('name') == 'Pusat Keselamatan')
gx = sum(p[0] for p in guard[:-1]) / (len(guard) - 1)
gy = sum(p[1] for p in guard[:-1]) / (len(guard) - 1)
OX, OY = min((p for _, pts in roads for p in pts), key=lambda p: (p[0] - gx) ** 2 + (p[1] - gy) ** 2)

# Ground = the university boundary (OSM amenity=university) plus a margin, in local coordinates
campus = next(pts for t, pts in ways if t.get('amenity') == 'university')
CROP = (min(p[0] for p in campus) - OX - CROP_MARGIN, min(p[1] for p in campus) - OY - CROP_MARGIN,
        max(p[0] for p in campus) - OX + CROP_MARGIN, max(p[1] for p in campus) - OY + CROP_MARGIN)


def local(p):
    return p[0] - OX, p[1] - OY


def in_crop(p):
    return CROP[0] <= p[0] <= CROP[2] and CROP[1] <= p[1] <= CROP[3]


def point_in(p, poly):
    x, y = p
    c = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


CAMPUS = [local(p) for p in campus][:-1]  # university boundary polygon, local coordinates


# --- Blender helpers ---------------------------------------------------------------------------------
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'


def material(name, rgb):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*rgb, 1)
    m.use_nodes = True
    m.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (*rgb, 1)
    m.node_tree.nodes['Principled BSDF'].inputs['Roughness'].default_value = 0.9
    return m


def collection(name):
    c = bpy.data.collections.new(name)
    scene.collection.children.link(c)
    return c


def add_object(name, bm, coll, mat):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    return ob


MAT = {'ground': material('ground', (0.33, 0.48, 0.22)), 'road': material('road', (0.18, 0.18, 0.19)),
       'building': material('building', (0.82, 0.78, 0.68)), 'placeholder': material('placeholder', (0.95, 0.55, 0.15)),
       'water': material('water', (0.2, 0.45, 0.7)), 'outside': material('outside', (0.45, 0.42, 0.30)),
       'fence': material('fence', (0.30, 0.32, 0.30)), 'gate': material('gate', (0.90, 0.88, 0.82)),
       'boom': material('boom', (0.85, 0.12, 0.10)), 'tank': material('tank', (0.75, 0.77, 0.80)),
       'kerb_white': material('kerb_white', (0.88, 0.88, 0.85)), 'kerb_black': material('kerb_black', (0.06, 0.06, 0.06)),
       'grass': material('grass', (0.25, 0.52, 0.20)), 'paint': material('paint', (0.95, 0.95, 0.93))}
C = {k: collection(k) for k in ('Ground', 'Roads', 'Buildings', 'Placeholders', 'Water', 'Fence', 'Gates', 'Landmarks', 'Dividers', 'Markings')}

# --- ground: displaced grid ------------------------------------------------------------------------
bm = bmesh.new()
nx = int((CROP[2] - CROP[0]) / GRID) + 1
ny = int((CROP[3] - CROP[1]) / GRID) + 1
H = [[height(CROP[0] + i * GRID, CROP[1] + j * GRID) for j in range(ny)] for i in range(nx)]
verts = [[bm.verts.new((CROP[0] + i * GRID, CROP[1] + j * GRID, H[i][j])) for j in range(ny)] for i in range(nx)]
for i in range(nx - 1):
    for j in range(ny - 1):
        a, b, c, d = verts[i][j], verts[i + 1][j], verts[i + 1][j + 1], verts[i][j + 1]
        # Outside the campus boundary gets a different colour, so the campus area is obvious
        mat = 0 if point_in((CROP[0] + (i + 0.5) * GRID, CROP[1] + (j + 0.5) * GRID), CAMPUS) else 1
        for tri in ((a, b, c), (a, c, d)):  # fixed diagonal, so ground_z() below matches the mesh exactly
            bm.faces.new(tri).material_index = mat
add_object('ground', bm, C['Ground'], MAT['ground']).data.materials.append(MAT['outside'])


def ground_z(x, y):
    """Height of the ground mesh itself (not the smooth formula), so things placed on it sit flush."""
    u = min(max((x - CROP[0]) / GRID, 0), nx - 1.000001)
    v = min(max((y - CROP[1]) / GRID, 0), ny - 1.000001)
    i, j = int(u), int(v)
    u, v = u - i, v - j
    za, zb, zc, zd = H[i][j], H[i + 1][j], H[i + 1][j + 1], H[i][j + 1]
    if u >= v:  # triangle a-b-c
        return za + u * (zb - za) + v * (zc - zb)
    return za + v * (zd - za) + u * (zc - zd)  # triangle a-c-d


assert abs(ground_z(0, 0) - height(0, 0)) < 0.3 and ground_z(CROP[0] + GRID, CROP[1] + GRID) == H[1][1]

# --- roads: strips draped on the terrain (visual only; wheels drive on the ground collision) ---------
LIFT = 0.08  # road surface above the ground mesh (0.05 let the bumps show through in places)
bm = bmesh.new()
for kind, pts in roads:
    w = ROAD_WIDTH[kind] / 2
    n_across = max(2, round(2 * w / 2))   # 3 points across (edges + centre) left ridges of the ground poking through
    ACROSS = [1 - 2 * i / n_across for i in range(n_across + 1)]
    pts = [local(p) for p in pts]
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 0.01:
            continue
        nxv, nyv = -(y2 - y1) / L * w, (x2 - x1) / L * w
        steps = max(1, int(L / 2))  # a vertex pair every ~2 m so the strip follows the bumps
        row = []  # None where the road leaves the ground mesh: the road is cut off there
        for s in range(steps + 1):
            cx, cy = x1 + (x2 - x1) * s / steps, y1 + (y2 - y1) * s / steps
            if not all(in_crop((cx + k * nxv, cy + k * nyv)) for k in (1, -1)):
                row.append(None)
                continue
            row.append([bm.verts.new((cx + k * nxv, cy + k * nyv, ground_z(cx + k * nxv, cy + k * nyv) + LIFT))
                        for k in ACROSS])  # a vertex every ~2 m across, so the asphalt follows the bumps
        for r1, r2 in zip(row, row[1:]):
            if r1 is None or r2 is None:
                continue
            for k in range(len(ACROSS) - 1):
                bm.faces.new((r1[k], r1[k + 1], r2[k + 1], r2[k]))
    for x, y in pts:  # round joints so corners have no gaps
        if in_crop((x, y)):
            ring = [(x + w * math.cos(k * math.pi / 6), y + w * math.sin(k * math.pi / 6)) for k in range(12)]
            ring = [bm.verts.new((px, py, ground_z(px, py) + LIFT + 0.002)) for px, py in ring]
            mid = bm.verts.new((x, y, ground_z(x, y) + LIFT + 0.002))
            for k in range(12):  # fan from the centre so the joint follows the ground too
                bm.faces.new((mid, ring[k], ring[(k + 1) % 12]))
ROAD_BVH = BVHTree.FromBMesh(bm)  # the finished road surface, so markings can be laid exactly on it
add_object('roads', bm, C['Roads'], MAT['road'])


# --- buildings: footprint extruded from below the lowest ground point --------------------------------
def prism(bm, poly, h):
    if poly[0] == poly[-1]:
        poly = poly[:-1]
    if sum(a[0] * b_[1] - b_[0] * a[1] for a, b_ in zip(poly, poly[1:] + poly[:1])) < 0:
        poly = poly[::-1]  # counter-clockwise so normals point outwards
    base = min(ground_z(x, y) for x, y in poly) - 0.5
    bot = [bm.verts.new((x, y, base)) for x, y in poly]
    top = [bm.verts.new((x, y, base + 0.5 + h)) for x, y in poly]
    bm.faces.new(top)
    bm.faces.new(bot[::-1])
    for k in range(len(poly)):
        bm.faces.new((bot[k], bot[(k + 1) % len(poly)], top[(k + 1) % len(poly)], top[k]))


bm = bmesh.new()
count = 0
osm_centres = []
for t, pts in buildings:
    pts = [local(p) for p in pts]
    if not all(in_crop(p) for p in pts):
        continue
    name = t.get('name', '')
    h = HOSTEL_HEIGHT if 'KK5' in name.upper() else BUILDING_HEIGHT.get(t['building'], DEFAULT_HEIGHT)
    prism(bm, pts, h)
    osm_centres.append((sum(p[0] for p in pts[:-1]) / (len(pts) - 1), sum(p[1] for p in pts[:-1]) / (len(pts) - 1)))
    count += 1
add_object('buildings_osm', bm, C['Buildings'], MAT['building'])


# --- Overture outlines (Google/Microsoft satellite-traced) for buildings OSM lacks ---------------------
def area(poly):
    return abs(sum(a[0] * b_[1] - b_[0] * a[1] for a, b_ in zip(poly, poly[1:] + poly[:1]))) / 2


osm_polys = [[local(p) for p in pts][:-1] for t, pts in buildings]
named = [(t['name'], local(nodes[nid])) for nid, t in node_tags.items()
         if 'name' in t and in_crop(local(nodes[nid])) and not t.get('highway')]
ov_polys = []
for f in json.load(open(OVERTURE))['features']:
    ring = f['geometry']['coordinates'][0]
    poly = [local(((lon - LON0) * KX, (lat - LAT0) * KY)) for lon, lat in ring][:-1]
    if not all(in_crop(p) for p in poly) or area(poly) < 15:
        continue  # outside the ground, or too small to matter (sheds)
    cx, cy = sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)
    if any(point_in((cx, cy), op) for op in osm_polys):
        continue  # same building as an OSM outline
    ov_polys.append((poly, cx, cy))


def edge_dist(p, poly):
    """Distance from point p to the polygon outline (0 if inside)."""
    if point_in(p, poly):
        return 0.0
    best = 1e9
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(0, min(1, ((p[0] - x1) * dx + (p[1] - y1) * dy) / (dx * dx + dy * dy or 1)))
        best = min(best, math.hypot(p[0] - x1 - t * dx, p[1] - y1 - t * dy))
    return best


# A named point (often at the entrance) labels the nearest outline within 45 m, the biggest one if tied
names_of = {}
for n, p in named:
    near = [(edge_dist(p, poly), -area(poly), i) for i, (poly, cx, cy) in enumerate(ov_polys)
            if area(poly) >= 400]  # named campus buildings are big; skip sheds and kiosks
    d, _, i = min(near) if near else (1e9, 0, -1)
    if d < 45 and i not in names_of:
        names_of[i] = n

claimed = set()  # named places that got a real outline
ov = 0
bm_ov = bmesh.new()
for i, (poly, cx, cy) in enumerate(ov_polys):
    name = names_of.get(i)
    a = area(poly)
    if name and ('BLOK' in name.upper() or 'BLOCK' in name.upper()):
        h = HOSTEL_HEIGHT
    elif name:
        h = 16  # faculty, library, hall: main campus buildings
    else:
        h = 4 if a < 100 else 8 if a < 600 else 12
    if name:  # named buildings get their own object, so you can find them in Blender's outliner
        b1 = bmesh.new()
        prism(b1, poly, h)
        add_object(name[:50], b1, C['Buildings'], MAT['building'])
        claimed.add(name)
    else:
        prism(bm_ov, poly, h)
    ov += 1
add_object('buildings_overture', bm_ov, C['Buildings'], MAT['building'])

# --- placeholders only for named places that still have no outline ------------------------------------
ph = 0
for nid, t in node_tags.items():
    name = t.get('name', '')
    key = next((k for k in PLACEHOLDERS if k in name.upper()), None)
    if not key or 'KOOP' in name.upper() or name in claimed:
        continue
    x, y = local(nodes[nid])
    if not in_crop((x, y)) or any(math.hypot(x - bx, y - by) < 80 for bx, by in osm_centres):
        continue  # outside, or OSM already has a real outline right here
    print('  no outline found for:', name)
    sx, sy = PLACEHOLDERS[key]
    bm = bmesh.new()
    prism(bm, [(x - sx / 2, y - sy / 2), (x + sx / 2, y - sy / 2), (x + sx / 2, y + sy / 2), (x - sx / 2, y + sy / 2)],
          HOSTEL_HEIGHT if 'BLOK' in key else 12)
    add_object('PLACEHOLDER ' + name[:40], bm, C['Placeholders'], MAT['placeholder'])
    ph += 1

# --- water: flat patches above the highest bump, clipped to the ground (visual only) -------------------
def clip(poly):
    """Sutherland-Hodgman clip of a polygon to the CROP rectangle."""
    for axis, lim, keep_greater in ((0, CROP[0], True), (0, CROP[2], False), (1, CROP[1], True), (1, CROP[3], False)):
        inside = (lambda p: p[axis] >= lim) if keep_greater else (lambda p: p[axis] <= lim)
        out = []
        for a, b_ in zip(poly, poly[1:] + poly[:1]):
            if inside(b_):
                if not inside(a):
                    out.append(cut(a, b_, axis, lim))
                out.append(b_)
            elif inside(a):
                out.append(cut(a, b_, axis, lim))
        poly = out
        if not poly:
            break
    return poly


def cut(a, b_, axis, lim):
    t = (lim - a[axis]) / (b_[axis] - a[axis])
    return (a[0] + t * (b_[0] - a[0]), a[1] + t * (b_[1] - a[1]))


WATER_Z = max(height(x, y) for x in range(int(CROP[0]), int(CROP[2]), 7) for y in range(int(CROP[1]), int(CROP[3]), 7)) + 0.05
bm = bmesh.new()
for pts in water:
    poly = clip([local(p) for p in pts][:-1])
    if len(poly) >= 3:
        bm.faces.new([bm.verts.new((x, y, WATER_Z)) for x, y in poly])
add_object('water', bm, C['Water'], MAT['water'])

# --- perimeter fence, gateways and landmarks (all have collision, exported with the buildings) ----------
FENCE_H, FENCE_T = 2.0, 0.15        # fence height and thickness (m)
GATE_H, PILLAR = 5.5, 1.0           # gateway beam height and pillar size (m)


def box(bm, cx, cy, ux, uy, length, width, z0, z1):
    """Box centred on (cx, cy), long side along unit vector (ux, uy), from z0 to z1."""
    vx, vy = -uy, ux
    corners = [(cx + sa * ux * length / 2 + sb * vx * width / 2, cy + sa * uy * length / 2 + sb * vy * width / 2)
               for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    bot = [bm.verts.new((x, y, z0)) for x, y in corners]
    top = [bm.verts.new((x, y, z1)) for x, y in corners]
    bm.faces.new(top)
    bm.faces.new(bot[::-1])
    for k in range(4):
        bm.faces.new((bot[k], bot[(k + 1) % 4], top[(k + 1) % 4], top[k]))


def crossing(p1, p2, p3, p4):
    d = (p2[0] - p1[0]) * (p4[1] - p3[1]) - (p2[1] - p1[1]) * (p4[0] - p3[0])
    if abs(d) < 1e-9:
        return None
    t = ((p3[0] - p1[0]) * (p4[1] - p3[1]) - (p3[1] - p1[1]) * (p4[0] - p3[0])) / d
    u = ((p3[0] - p1[0]) * (p2[1] - p1[1]) - (p3[1] - p1[1]) * (p2[0] - p1[0])) / d
    return (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1])) if 0 <= t <= 1 and 0 <= u <= 1 else None


# Entrances = where a road crosses the boundary. Each crossing needs an opening of half-width `half`
# measured along the fence (wider when the road crosses at an angle).
ring = CAMPUS + CAMPUS[:1]
openings = []  # (x, y, fence ux, uy, half-width)
for kind, pts in roads:
    if kind in ('footway', 'path'):
        continue
    pts = [local(p) for p in pts]
    for a, c in zip(pts, pts[1:]):
        for q1, q2 in zip(ring, ring[1:]):
            x = crossing(a, c, q1, q2)
            if x:
                fl, rl = math.hypot(q2[0] - q1[0], q2[1] - q1[1]), math.hypot(c[0] - a[0], c[1] - a[1])
                ux, uy = (q2[0] - q1[0]) / fl, (q2[1] - q1[1]) / fl
                sin = abs(ux * (c[1] - a[1]) - uy * (c[0] - a[0])) / rl
                openings.append((x[0], x[1], ux, uy, (ROAD_WIDTH[kind] / 2 + 1.0) / max(sin, 0.3)))

# Merge crossings closer than 25 m (dual carriageways) into one gateway
gates = []
for o in openings:
    g = next((g for g in gates if math.hypot(g[0][0] - o[0], g[0][1] - o[1]) < 25), None)
    (g.append(o) if g else gates.append([o]))
gate_spans = []  # (cx, cy, ux, uy, half-span)
for g in gates:
    ux, uy = g[0][2], g[0][3]
    cx, cy = sum(o[0] for o in g) / len(g), sum(o[1] for o in g) / len(g)
    half = max(abs((o[0] - cx) * ux + (o[1] - cy) * uy) + o[4] for o in g)
    gate_spans.append((cx, cy, ux, uy, half))

# Fence: 4 m pieces along the boundary, following the bumps, skipped inside gate openings
bm = bmesh.new()
for q1, q2 in zip(ring, ring[1:]):
    L = math.hypot(q2[0] - q1[0], q2[1] - q1[1])
    ux, uy = (q2[0] - q1[0]) / L, (q2[1] - q1[1]) / L
    n = max(1, int(L / 4))
    for k in range(n):
        mx, my = q1[0] + ux * L * (k + 0.5) / n, q1[1] + uy * L * (k + 0.5) / n
        if not in_crop((mx, my)) or any(math.hypot(mx - gx_, my - gy_) < h_ + PILLAR for gx_, gy_, _, _, h_ in gate_spans):
            continue
        z = ground_z(mx, my)
        box(bm, mx, my, ux, uy, L / n + 0.02, FENCE_T, z - 0.5, z + FENCE_H)
add_object('fence', bm, C['Fence'], MAT['fence'])

# Gateways: two pillars + an overhead beam (well above TUAH's 1.645 m roof)
lift_gates = [local(nodes[i]) for i, t in node_tags.items() if t.get('barrier') == 'lift_gate']
for n_, (cx, cy, ux, uy, half) in enumerate(gate_spans):
    zc = ground_z(cx, cy)
    bm = bmesh.new()
    for s_ in (-1, 1):
        px, py = cx + s_ * ux * (half + PILLAR / 2), cy + s_ * uy * (half + PILLAR / 2)
        box(bm, px, py, ux, uy, PILLAR, PILLAR, ground_z(px, py) - 0.5, zc + GATE_H + 0.6)
    box(bm, cx, cy, ux, uy, 2 * half + 2 * PILLAR, 0.6, zc + GATE_H, zc + GATE_H + 0.6)
    add_object(f'gate {n_ + 1}', bm, C['Gates'], MAT['gate'])
    # Boom barrier (raised, so the road stays open) where OSM marks a lift_gate
    if any(math.hypot(lx - cx, ly - cy) < 30 for lx, ly in lift_gates):
        bm = bmesh.new()
        for s_ in (-1, 1):
            px, py = cx + s_ * ux * (half - 0.4), cy + s_ * uy * (half - 0.4)
            box(bm, px, py, ux, uy, 0.15, 0.15, ground_z(px, py), ground_z(px, py) + 4.0)
        add_object(f'gate {n_ + 1} boom', bm, C['Gates'], MAT['boom'])

# Landmarks from OSM: water towers (tank on a column) and storage tanks
for nid, t in node_tags.items():
    kind = t.get('man_made')
    if kind not in ('water_tower', 'storage_tank'):
        continue
    x, y = local(nodes[nid])
    if not in_crop((x, y)):
        continue
    z = ground_z(x, y)
    bm = bmesh.new()
    if kind == 'water_tower':
        box(bm, x, y, 1, 0, 2.0, 2.0, z - 0.5, z + 16)
        bmesh.ops.create_cone(bm, cap_ends=True, segments=20, radius1=4.5, radius2=4.5, depth=6,
                              matrix=mathutils.Matrix.Translation((x, y, z + 19)))
    else:
        bmesh.ops.create_cone(bm, cap_ends=True, segments=20, radius1=5, radius2=5, depth=7.5,
                              matrix=mathutils.Matrix.Translation((x, y, z + 3.25)))
    add_object(kind.replace('_', ' '), bm, C['Landmarks'], MAT['tank'])

# --- road furniture: dividers, roundabout islands, side kerbs and road markings ----------------------------
# Dual roads: OSM draws them as two one-way ways in opposite directions, 5-30 m apart; the divider is the
# strip between them, one continuous piece wherever the two carriageways run side by side. Roundabouts get a
# raised centre island. Every road gets a kerb along both edges and white markings. Gaps are left wherever
# another road joins (junctions, U-turn openings). Dividers and islands are 0.6 m high (TUAH cannot climb
# them); side kerbs are 0.15 m like real ones.
def seg_near(px, py, s_):
    ax, ay, bx, by = s_[:4]
    dx, dy = bx - ax, by - ay
    t_ = max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t_ * dx, py - ay - t_ * dy), ax + t_ * dx, ay + t_ * dy


RING = ('roundabout', 'circular')
dsegs = []  # (ax, ay, bx, by, ux, uy, half-width, way number, one-way carriageway, roundabout)
dways = {}  # way number -> (tags, local points)
for n_, (t, pts) in enumerate(ways):
    if t.get('highway') not in ROAD_WIDTH or t['highway'] in ('footway', 'path', 'track'):
        continue
    pts = [local(p) for p in pts]
    dways[n_] = (t, pts)
    one = t.get('oneway') == 'yes' and t.get('junction') not in RING
    for a, c in zip(pts, pts[1:]):
        L = math.hypot(c[0] - a[0], c[1] - a[1])
        if L > 0.01:
            dsegs.append((a[0], a[1], c[0], c[1], (c[0] - a[0]) / L, (c[1] - a[1]) / L,
                          ROAD_WIDTH[t['highway']] / 2, n_, one, t.get('junction') in RING))
cells = {}  # 20 m grid -> segments, so the searches stay fast
for k, s_ in enumerate(dsegs):
    for i in range(int(min(s_[0], s_[2]) // 20) - 1, int(max(s_[0], s_[2]) // 20) + 2):
        for j in range(int(min(s_[1], s_[3]) // 20) - 1, int(max(s_[1], s_[3]) // 20) + 2):
            cells.setdefault((i, j), []).append(k)


def near_segs(x, y):
    return cells.get((int(x // 20), int(y // 20)), [])


def on_other_road(x, y, own, cx, cy, margin):
    """(x, y) lies on another road's surface (a junction). (cx, cy) is the own centre-line point, used to
    recognise the same road carrying on in the next OSM way (that is not a junction)."""
    for k in near_segs(x, y):
        o = dsegs[k]
        if o[7] == own[7]:
            continue
        if abs(o[4] * own[4] + o[5] * own[5]) > 0.8 and seg_near(cx, cy, o)[0] < 1.0:
            continue
        if seg_near(x, y, o)[0] < o[6] + margin:
            return True
    return False


def samples(pts, step):
    """Points every ~step m along a polyline, with the local direction (bisector at the corners)."""
    out = []
    for k, (a, c) in enumerate(zip(pts, pts[1:])):
        L = math.hypot(c[0] - a[0], c[1] - a[1])
        if L < 0.01:
            continue
        ux, uy = (c[0] - a[0]) / L, (c[1] - a[1]) / L
        n = max(1, round(L / step))
        for j in range(0 if not out else 1, n + 1):
            out.append([a[0] + (c[0] - a[0]) * j / n, a[1] + (c[1] - a[1]) * j / n, ux, uy, L * j / n])
        if len(out) > n + 1:  # corner: average the directions of the two segments
            i = len(out) - n - 1
            bx, by = out[i - 1][2] + ux, out[i - 1][3] + uy
            bl = math.hypot(bx, by) or 1
            out[i][2], out[i][3] = bx / bl, by / bl
    s = 0
    for k in range(len(out)):  # distance along the whole polyline (for dashes)
        if k:
            s += math.hypot(out[k][0] - out[k - 1][0], out[k][1] - out[k - 1][1])
        out[k][4] = s
    return out


def band(bm, run, z_bot, z_top, closed=False, top_mat=2, ends=True):
    """Continuous raised band along run = [(x, y, ux, uy, half-width)], following the ground: a top face
    (material top_mat) and two sides that alternate materials 0/1 every piece (black-and-white kerb)."""
    L_, R_ = [], []
    for x, y, ux, uy, hw in run:
        nx, ny = -uy, ux
        for side, lst in ((1, L_), (-1, R_)):
            px, py = x + side * nx * hw, y + side * ny * hw
            g = ground_z(px, py)
            lst.append((bm.verts.new((px, py, g + z_bot)), bm.verts.new((px, py, g + z_top))))
    n = len(run)
    pairs = [(i, (i + 1) % n) for i in range(n if closed else n - 1)]
    for k, (i, j) in enumerate(pairs):
        bm.faces.new((R_[i][1], R_[j][1], L_[j][1], L_[i][1])).material_index = top_mat
        bm.faces.new((L_[i][0], L_[i][1], L_[j][1], L_[j][0])).material_index = k % 2
        bm.faces.new((R_[i][0], R_[j][0], R_[j][1], R_[i][1])).material_index = k % 2
    if ends and not closed:
        bm.faces.new((R_[0][0], R_[0][1], L_[0][1], L_[0][0])).material_index = 0
        bm.faces.new((L_[-1][0], L_[-1][1], R_[-1][1], R_[-1][0])).material_index = 0


def add_object_mats(name, bm, coll, mats):
    ob = add_object(name, bm, coll, mats[0])
    for m in mats[1:]:
        ob.data.materials.append(m)
    return ob


def outline(run):
    """Footprint polygon of a band (for the Nav2 map)."""
    left = [(x - uy * hw, y + ux * hw) for x, y, ux, uy, hw in run]
    right = [(x + uy * hw, y - ux * hw) for x, y, ux, uy, hw in run]
    return [[round(v, 2) for v in p] for p in left + right[::-1]]


def smooth(run, keys=(0, 1, 4), r=2):
    out = []
    for i in range(len(run)):
        win = run[max(0, i - r):i + r + 1]
        p = list(run[i])
        for k in keys:
            p[k] = sum(q[k] for q in win) / len(win)
        out.append(p)
    return out


def run_length(run):
    return sum(math.hypot(b_[0] - a[0], b_[1] - a[1]) for a, b_ in zip(run, run[1:]))


features = {'dividers': [], 'islands': [], 'kerbs': []}  # footprints in world coordinates, for Nav2

# 1) Dividers: walk each one-way carriageway; every 2 m find the opposite carriageway beside it. Each pair is
#    built once, from the way with the lower number. A sample that fails ends the piece (an opening).
div_runs = []
for n_, (t, pts) in dways.items():
    if t.get('oneway') != 'yes' or t.get('junction') in RING:
        continue
    run = []
    for x, y, ux, uy, _ in samples(pts, 2.0):
        own = (0, 0, 0, 0, ux, uy, ROAD_WIDTH[t['highway']] / 2, n_)
        best = None
        for k in near_segs(x, y):
            o = dsegs[k]
            if o[8] and o[7] != n_ and ux * o[4] + uy * o[5] < -0.95:  # opposite carriageway (within 18 deg)
                d, qx, qy = seg_near(x, y, o)
                if 5 < d < 30 and (best is None or d < best[0]):
                    best = (d, qx, qy, o[6], o[7])
        ok = False
        if best and n_ < best[4]:
            d, qx, qy, w2, way2 = best
            w1 = own[6]
            gap = d - w1 - w2                     # space between the two road edges
            mx = (x + w1 / d * (qx - x) + qx + w2 / d * (x - qx)) / 2  # midway between the road edges
            my = (y + w1 / d * (qy - y) + qy + w2 / d * (y - qy)) / 2
            if gap <= 12 and in_crop((mx, my)):
                room = 99
                crossed = False
                for k in near_segs(mx, my):
                    o = dsegs[k]
                    if o[7] in (n_, way2):
                        continue
                    dd = seg_near(mx, my, o)[0] - o[6]
                    if o[8] and abs(o[4] * ux + o[5] * uy) > 0.85:
                        room = min(room, dd)              # a parallel slip road: stay clear of it
                    elif dd < 1.5:
                        crossed = True                    # a road crosses here: leave an opening
                    else:
                        room = min(room, dd)
                hw = min(max(gap - 0.4, 0.6), 11.6, 2 * (room - 0.3)) / 2
                if not crossed and hw >= 0.3:
                    run.append((mx, my, ux, uy, hw))
                    ok = True
        if not ok:
            if len(run) > 1:
                div_runs.append(run)
            run = []
    if len(run) > 1:
        div_runs.append(run)
div_runs = [smooth(r_) for r_ in div_runs if run_length(r_) >= 8]
bm = bmesh.new()
for r_ in div_runs:
    band(bm, r_, -0.3, DIVIDER_H)
    features['dividers'].append(outline(r_))
add_object_mats('dividers', bm, C['Dividers'], [MAT['kerb_white'], MAT['kerb_black'], MAT['grass']])


def near_divider(x, y, extra):
    return any(abs(p[0] - x) < 15 and abs(p[1] - y) < 15 and math.hypot(p[0] - x, p[1] - y) < p[4] + extra
               for r_ in div_runs for p in r_[::2])


# 2) Roundabout centre islands: join the roundabout ways into closed rings, shrink by the road half-width
rings, pieces = [], [pts for t, pts in dways.values() if t.get('junction') in RING]
while pieces:
    ring_ = list(pieces.pop())
    grown = True
    while grown and math.dist(ring_[0], ring_[-1]) > 0.5:
        grown = False
        for q in pieces:
            if math.dist(q[0], ring_[-1]) < 0.5:
                ring_ += q[1:]; pieces.remove(q); grown = True; break
    if math.dist(ring_[0], ring_[-1]) < 0.5 and len(ring_) > 4:
        rings.append(ring_[:-1])
islands = []
bm = bmesh.new()
for ring_ in rings:
    cx_ = sum(p[0] for p in ring_) / len(ring_)
    cy_ = sum(p[1] for p in ring_) / len(ring_)
    hw_ring = max(dsegs[k][6] for k in near_segs(*ring_[0]) if dsegs[k][9])
    inset = []
    for x, y in ring_:
        d = math.hypot(x - cx_, y - cy_)
        k = max(0.0, (d - hw_ring - 0.4)) / d
        inset.append((cx_ + (x - cx_) * k, cy_ + (y - cy_) * k))
    rad = sum(math.hypot(x - cx_, y - cy_) for x, y in inset) / len(inset)
    if rad < 1.5 or not in_crop((cx_, cy_)):
        continue
    islands.append((cx_, cy_, rad + 0.6, hw_ring))
    zt = ground_z(cx_, cy_) + DIVIDER_H
    top = [bm.verts.new((x, y, zt)) for x, y in inset]
    bot = [bm.verts.new((x, y, ground_z(x, y) - 0.3)) for x, y in inset]
    mid = bm.verts.new((cx_, cy_, zt + 0.3))  # slightly domed grass top
    n = len(inset)
    if sum(inset[i][0] * inset[(i + 1) % n][1] - inset[(i + 1) % n][0] * inset[i][1] for i in range(n)) < 0:
        top, bot = top[::-1], bot[::-1]       # counter-clockwise so the faces point outwards
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((mid, top[i], top[j])).material_index = 2
        bm.faces.new((bot[i], bot[j], top[j], top[i])).material_index = i % 2
    features['islands'].append([[round(v, 2) for v in p] for p in inset])
add_object_mats('roundabout islands', bm, C['Dividers'], [MAT['kerb_white'], MAT['kerb_black'], MAT['grass']])


def in_island(x, y, extra):
    return any(math.hypot(x - a, y - b_) < r + extra for a, b_, r, _ in islands)


# 3) Side kerbs: along both edges of every road, broken where another road joins. Roundabouts get only the
#    outer kerb (the island is inside); the inner edge of a dual road has the divider instead.
KERB_H, KERB_W = 0.15, 0.25
bm = bmesh.new()
kerb_len = 0
for n_, (t, pts) in dways.items():
    w = ROAD_WIDTH[t['highway']] / 2
    ring_way = t.get('junction') in RING
    sm = samples(pts, 2.0)
    for side in (1, -1):
        run = []
        for p in sm:
            x, y, ux, uy, _ = p
            nx, ny = -uy * side, ux * side
            ex, ey = x + nx * (w + KERB_W / 2), y + ny * (w + KERB_W / 2)
            own = (0, 0, 0, 0, ux, uy, w, n_)
            good = (in_crop((ex, ey)) and not on_other_road(ex, ey, own, x, y, 0.2)
                    and not near_divider(ex, ey, 1.0) and not in_island(ex, ey, 0.5))
            if good and ring_way:  # roundabout: outer edge only
                rc = min(islands, key=lambda i_: math.hypot(i_[0] - x, i_[1] - y), default=None)
                good = rc is None or math.hypot(ex - rc[0], ey - rc[1]) > math.hypot(x - rc[0], y - rc[1])
            if good:
                run.append((ex, ey, ux, uy, KERB_W / 2))
            if not good or p is sm[-1]:
                if len(run) > 1 and run_length(run) >= 3:
                    band(bm, run, -0.1, KERB_H)
                    features['kerbs'].append(outline(run))
                    kerb_len += run_length(run)
                run = []
add_object_mats('side kerbs', bm, C['Dividers'], [MAT['kerb_white'], MAT['kerb_black'], MAT['kerb_white']])

# 4) Road markings (visual only, white paint 3 cm above the road): edge lines, a dashed centre line on
#    two-way roads, a dashed lane line on two-lane one-way roads and roundabouts, give-way lines at entries.
PAINT = 0.015  # paint thickness above the asphalt


def road_z(x, y):
    """Height of the road surface itself (not the ground): markings drop straight down onto it.
    The asphalt is a coarser mesh than the ground under it, so ground height + offset made paint float."""
    g = ground_z(x, y)
    hit = ROAD_BVH.ray_cast(mathutils.Vector((x, y, g + 5)), mathutils.Vector((0, 0, -1)), 10)
    return None if hit[0] is None else hit[0].z + PAINT   # None: no asphalt here
bm = bmesh.new()


def paint(run):
    """Flat painted strip along run = [(x, y, ux, uy, half-width)]."""
    vs = []
    for x, y, ux, uy, hw in run:
        zl, zr = road_z(x - uy * hw, y + ux * hw), road_z(x + uy * hw, y - ux * hw)
        vs.append(None if zl is None or zr is None else
                  (bm.verts.new((x - uy * hw, y + ux * hw, zl)), bm.verts.new((x + uy * hw, y - ux * hw, zr))))
    for a_, b_ in zip(vs, vs[1:]):
        if a_ and b_:                      # no paint where there is no asphalt underneath
            bm.faces.new((a_[1], b_[1], b_[0], a_[0]))


MAIN = ('tertiary', 'unclassified', 'residential')
paint_len = 0
for n_, (t, pts) in dways.items():
    kind = t['highway']
    if kind not in MAIN:
        continue
    w = ROAD_WIDTH[kind] / 2
    ring_way = t.get('junction') in RING
    one = t.get('oneway') == 'yes' or ring_way
    sm = samples(pts, 1.0)
    lines = [(w - 0.35, 0.075, None), (-(w - 0.35), 0.075, None)]          # solid edge lines
    if not one or 2 * w >= 7:
        # two-way road: solid centre line; two-lane one-way road or roundabout: dashed lane line
        lines.append((0.0, 0.06, None if not one else (3.0, 6.0)))
    for off, hw, dash in lines:
        run = []
        for p in sm:
            x, y, ux, uy, s = p
            px, py = x - uy * off, y + ux * off
            own = (0, 0, 0, 0, ux, uy, w, n_)
            good = (in_crop((px, py)) and not on_other_road(px, py, own, x, y, 0.5 if off == 0 else 0.0)
                    and road_z(px - uy * hw, py + ux * hw) is not None and road_z(px + uy * hw, py - ux * hw) is not None)
            if good and dash:
                good = (s % (dash[0] + dash[1])) < dash[0]
            if good:
                run.append((px, py, ux, uy, hw))
            if not good or p is sm[-1]:
                if len(run) > 1:
                    paint(run)
                    paint_len += run_length(run)
                run = []
# give-way lines: where a road enters a roundabout, a dashed line across the lane(s) coming in
for n_, (t, pts) in dways.items():
    if t.get('junction') in RING or t['highway'] not in ROAD_WIDTH:
        continue
    w = ROAD_WIDTH[t['highway']] / 2
    for end, nxt in ((pts[-1], pts[-2]), (pts[0], pts[1])):
        if end is pts[0] and t.get('oneway') == 'yes':
            continue                                    # one-way leaving the roundabout: no line
        # the end node is on a roundabout ring (ring centre line = island radius - 0.6 + 0.4 + ring half-width)
        isl = [i_ for i_ in islands if abs(math.hypot(end[0] - i_[0], end[1] - i_[1]) - (i_[2] - 0.2 + i_[3])) < 2.5]
        if not isl:
            continue
        L = math.dist(end, nxt)
        if L < 0.1:
            continue
        ux, uy = (end[0] - nxt[0]) / L, (end[1] - nxt[1]) / L  # direction into the roundabout
        # line just outside the ring's outer edge
        cx_, cy_, r, hw_ring = isl[0]
        back = (r - 0.2 + 2 * hw_ring + 0.5) - math.hypot(end[0] - cx_, end[1] - cy_)  # 0.5 m outside the ring
        bx, by = end[0] - ux * back, end[1] - uy * back
        lanes = (-w + 0.3, w - 0.3) if t.get('oneway') == 'yes' else (0.15, w - 0.3)   # left-hand traffic
        nx, ny = -uy, ux
        a = lanes[0]
        while a < lanes[1]:
            b_ = min(a + 0.6, lanes[1])
            q1, q2 = (bx + nx * a, by + ny * a), (bx + nx * b_, by + ny * b_)
            paint([(q1[0], q1[1], nx, ny, 0.15), (q2[0], q2[1], nx, ny, 0.15)])
            a += 1.2
add_object('road markings', bm, C['Markings'], MAT['paint'])

# drivable roads (centre line + width) for the Nav2 map: the LiDAR rarely sees the open road surface
features['roads'] = [{'w': ROAD_WIDTH[kind], 'pts': [[round(v, 2) for v in local(p)] for p in pts]}
                     for kind, pts in roads if kind not in ('track', 'footway', 'path')]
with open(os.path.join(HERE, 'road_features.json'), 'w') as f:  # for the Nav2 map: all below the LiDAR
    json.dump(features, f)

# Text labels for every named place (Blender only, not exported), handy when tracing
labels = collection('Labels')
for nid, t in node_tags.items():
    if 'name' in t and in_crop(local(nodes[nid])):
        cu = bpy.data.curves.new(t['name'][:40], 'FONT')
        cu.body = t['name'][:40]
        cu.size = 8
        ob = bpy.data.objects.new('label ' + t['name'][:30], cu)
        x, y = local(nodes[nid])
        ob.location = (x, y, 25)
        labels.objects.link(ob)

print(f'origin lat/lon offset (m from bounds centre): {OX:.1f}, {OY:.1f}')
print('ground x %.0f..%.0f  y %.0f..%.0f m' % (CROP[0], CROP[2], CROP[1], CROP[3]))
print(f'dividers: {len(div_runs)} pieces, {sum(run_length(r_) for r_ in div_runs):.0f} m; roundabout islands: {len(islands)}; '
      f'side kerbs: {kerb_len:.0f} m; road markings: {paint_len:.0f} m')
print(f'gates: {len(gate_spans)}, buildings from OSM: {count}, from Overture: {ov}, placeholders: {ph}, road ways: {len(roads)}, water: {len(water)}')

bpy.ops.wm.save_as_mainfile(filepath=BLEND)
export_campus.export()
