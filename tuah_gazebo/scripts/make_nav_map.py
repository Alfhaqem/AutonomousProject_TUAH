#!/usr/bin/env python3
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
MARGIN = 60.0
SPAWN = (-973.2, -617.4, 0.393)
FREE, UNKNOWN, OCCUPIED = 254, 205, 0

src_yaml, features_json, out_yaml = sys.argv[1:4]
kinds = ['dividers', 'islands'] + ([] if '--no-kerbs' in sys.argv else ['kerbs'])
meta = yaml.safe_load(open(src_yaml))
img = Image.open(os.path.join(os.path.dirname(os.path.abspath(src_yaml)), meta['image'])).convert('L')
res, (ox, oy, _) = meta['resolution'], meta['origin']
c, s = math.cos(SPAWN[2]), math.sin(SPAWN[2])


def to_map(wx, wy):
    dx, dy = wx - SPAWN[0], wy - SPAWN[1]
    return c * dx + s * dy, -s * dx + c * dy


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
    return (mx - ox) / res, img.height - (my - oy) / res


features = json.load(open(features_json))

mask = Image.new('L', img.size, 0)
mdraw = ImageDraw.Draw(mask)
for road in features['roads']:
    px = [to_pixel(x, y) for x, y in road['pts']]
    wpx = road['w'] / res
    mdraw.line(px, fill=255, width=round(wpx))
    for x, y in px:
        mdraw.ellipse((x - wpx / 2, y - wpx / 2, x + wpx / 2, y + wpx / 2), fill=255)

occupied = img.point(lambda v: 255 if v < 100 else 0)
img = Image.new('L', img.size, UNKNOWN)
img.paste(OCCUPIED, mask=occupied)
img.paste(FREE, mask=mask)
draw = ImageDraw.Draw(img)
tri = np.fromfile(BUILDINGS, offset=84, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3, 3)
for t in tri[np.ptp(tri[:, :, 2], axis=1) > 1.5]:
    draw.line([to_pixel(p[0], p[1]) for p in (t[0], t[1], t[2], t[0])], fill=OCCUPIED)

for kind in kinds:
    n = 0
    for poly in features[kind]:
        px = [to_pixel(x, y) for x, y in poly]
        if any(0 <= x < img.width and 0 <= y < img.height for x, y in px):
            draw.polygon(px, fill=OCCUPIED, outline=OCCUPIED)
            n += 1
    print(f'{kind}: {n} drawn')
print(f"roads: {len(features['roads'])} drawn, {mask.histogram()[255] * res * res / 1e4:.1f} ha of road")

out_img = os.path.splitext(os.path.basename(out_yaml))[0] + '.png'
img.save(os.path.join(os.path.dirname(os.path.abspath(out_yaml)), out_img))
meta['image'] = out_img
yaml.safe_dump(meta, open(out_yaml, 'w'), sort_keys=False)
print('saved', out_yaml)
