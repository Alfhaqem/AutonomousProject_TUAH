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
       'boom': material('boom', (0.85, 0.12, 0.10)), 'tank': material('tank', (0.75, 0.77, 0.80))}
C = {k: collection(k) for k in ('Ground', 'Roads', 'Buildings', 'Placeholders', 'Water', 'Fence', 'Gates', 'Landmarks')}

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
LIFT = 0.05  # road surface above the ground mesh (roads follow the mesh, so a small lift is enough)
bm = bmesh.new()
for kind, pts in roads:
    w = ROAD_WIDTH[kind] / 2
    pts = [local(p) for p in pts]
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        if not (in_crop((x1, y1)) and in_crop((x2, y2))):
            continue  # shortcut: drops edge segments instead of clipping them
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 0.01:
            continue
        nxv, nyv = -(y2 - y1) / L * w, (x2 - x1) / L * w
        steps = max(1, int(L / 2))  # a vertex pair every ~2 m so the strip follows the bumps
        row = []
        for s in range(steps + 1):
            cx, cy = x1 + (x2 - x1) * s / steps, y1 + (y2 - y1) * s / steps
            row.append([bm.verts.new((cx + k * nxv, cy + k * nyv, ground_z(cx + k * nxv, cy + k * nyv) + LIFT))
                        for k in (1, 0, -1)])  # left edge, centre line, right edge
        for r1, r2 in zip(row, row[1:]):
            for k in range(2):
                bm.faces.new((r1[k], r1[k + 1], r2[k + 1], r2[k]))
    for x, y in pts:  # round joints so corners have no gaps
        if in_crop((x, y)):
            ring = [(x + w * math.cos(k * math.pi / 6), y + w * math.sin(k * math.pi / 6)) for k in range(12)]
            ring = [bm.verts.new((px, py, ground_z(px, py) + LIFT + 0.002)) for px, py in ring]
            mid = bm.verts.new((x, y, ground_z(x, y) + LIFT + 0.002))
            for k in range(12):  # fan from the centre so the joint follows the ground too
                bm.faces.new((mid, ring[k], ring[(k + 1) % 12]))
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
print(f'gates: {len(gate_spans)}, buildings from OSM: {count}, from Overture: {ov}, placeholders: {ph}, road ways: {len(roads)}, water: {len(water)}')

bpy.ops.wm.save_as_mainfile(filepath=BLEND)
export_campus.export()
