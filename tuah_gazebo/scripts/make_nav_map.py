#!/usr/bin/env python3
"""Turn the SLAM map into the map Nav2 plans on: roads free, off-road unknown, dividers/islands/kerbs occupied.

Why: the LiDAR is 1.7 m up with 25 m range, so on the open campus most beams hit nothing and slam_toolbox
leaves most of the road surface "unknown". The campus build knows every road (centre line + width), so we
paint the roads free, like the lane maps self-driving cars use. Free cells off the road become unknown,
so Nav2 (allow_unknown: false) never cuts across the grass. The dividers (0.6 m), roundabout islands and
side kerbs (0.15 m) are below the LiDAR, so SLAM cannot see them either: they are painted in as obstacles.
Obstacles SLAM saw off the road (buildings, walls) are kept. We only mapped about half of the campus with SLAM, so the picture is
made larger to cover the whole patrol route, and the walls there come from the building model of the campus.

    python3 make_nav_map.py maps/campus.yaml blender/road_features.json maps/campus_nav.yaml [--no-kerbs]

The SLAM map frame starts at TUAH's spawn pose, so world coordinates are turned into map coordinates first.
"""
import json
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw

REPO = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
ROUTE = os.path.join(REPO, 'tuah_patrol', 'config', 'patrol_route.json')
BUILDINGS = os.path.join(REPO, 'tuah_gazebo', 'models', 'umpsa_pekan', 'meshes', 'buildings.stl')
MARGIN = 60.0                     # m of map around the route
SPAWN = (-973.2, -617.4, 0.393)   # x, y, yaw in the world, same as gazebo.launch.py
FREE, UNKNOWN, OCCUPIED = 254, 205, 0  # pixel values in a map_server (trinary) image

src_yaml, features_json, out_yaml = sys.argv[1:4]
kinds = ['dividers', 'islands'] + ([] if '--no-kerbs' in sys.argv else ['kerbs'])
meta = yaml.safe_load(open(src_yaml))
img = Image.open(os.path.join(os.path.dirname(os.path.abspath(src_yaml)), meta['image'])).convert('L')
res, (ox, oy, _) = meta['resolution'], meta['origin']
c, s = math.cos(SPAWN[2]), math.sin(SPAWN[2])


def to_map(wx, wy):
    dx, dy = wx - SPAWN[0], wy - SPAWN[1]
    return c * dx + s * dy, -s * dx + c * dy            # world -> map (undo the spawn pose)


# make the picture large enough for the SLAM map and the whole route, in whole pixels
route = np.array([to_map(x, y) for x, y in json.load(open(ROUTE))['route']])
left, down = [max(0, math.ceil((o - v + MARGIN) / res)) for o, v in zip((ox, oy), route.min(0))]
right, up = [max(0, math.ceil((v + MARGIN - o) / res) - n) for o, v, n in zip((ox, oy), route.max(0), img.size)]
slam = img
img = Image.new('L', (slam.width + left + right, slam.height + down + up), UNKNOWN)
img.paste(slam, (left, up))
ox, oy = ox - left * res, oy - down * res
meta['origin'] = [round(ox, 3), round(oy, 3), 0]


def to_pixel(wx, wy):
    mx, my = to_map(wx, wy)
    return (mx - ox) / res, img.height - (my - oy) / res  # map -> image (row 0 is the top)


features = json.load(open(features_json))

# 1. road mask: 255 on every road, 0 elsewhere
mask = Image.new('L', img.size, 0)
mdraw = ImageDraw.Draw(mask)
for road in features['roads']:
    px = [to_pixel(x, y) for x, y in road['pts']]
    wpx = road['w'] / res
    mdraw.line(px, fill=255, width=round(wpx))
    for x, y in px:                                       # round joints so bends have no gaps
        mdraw.ellipse((x - wpx / 2, y - wpx / 2, x + wpx / 2, y + wpx / 2), fill=255)

# 2. off the road: keep SLAM's obstacles (buildings, walls), everything else unknown.
#    on the road: free. SLAM's "obstacles" on the road are ghost hits (the LiDAR beam touching the ground on a
#    bump) and would block the lane; real obstacles on the road are seen live by the costmap's obstacle layer.
occupied = img.point(lambda v: 255 if v < 100 else 0)    # SLAM obstacles (black)
img = Image.new('L', img.size, UNKNOWN)
img.paste(OCCUPIED, mask=occupied)
img.paste(FREE, mask=mask)
draw = ImageDraw.Draw(img)
# walls = tall triangles of the building model. Drawn over the road too: some outlines overlap it
tri = np.fromfile(BUILDINGS, offset=84, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3, 3)
for t in tri[np.ptp(tri[:, :, 2], axis=1) > 1.5]:
    draw.line([to_pixel(p[0], p[1]) for p in (t[0], t[1], t[2], t[0])], fill=OCCUPIED)

# 3. features below the LiDAR
for kind in kinds:
    n = 0
    for poly in features[kind]:
        px = [to_pixel(x, y) for x, y in poly]
        if any(0 <= x < img.width and 0 <= y < img.height for x, y in px):
            draw.polygon(px, fill=OCCUPIED, outline=OCCUPIED)
            n += 1
    print(f'{kind}: {n} drawn')
print(f"roads: {len(features['roads'])} drawn, {mask.histogram()[255] * res * res / 1e4:.1f} ha of road")

out_img = os.path.splitext(os.path.basename(out_yaml))[0] + '.png'  # lossless, much smaller than .pgm
img.save(os.path.join(os.path.dirname(os.path.abspath(out_yaml)), out_img))
meta['image'] = out_img
yaml.safe_dump(meta, open(out_yaml, 'w'), sort_keys=False)
print('saved', out_yaml)
