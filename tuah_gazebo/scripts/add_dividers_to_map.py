#!/usr/bin/env python3
"""Draw the road dividers, roundabout islands and side kerbs into a saved map, so Nav2 stays on the roads.

The LiDAR (1.7 m up) scans over them (0.6 m and 0.15 m high), so SLAM cannot see them. Their exact outlines
are known from the campus build (blender/road_features.json, world coordinates), so we paint them in.

    python3 add_dividers_to_map.py maps/campus.yaml blender/road_features.json maps/campus_nav.yaml [--no-kerbs]

The SLAM map frame starts at TUAH's spawn pose, so world coordinates are turned into map coordinates first.
"""
import json
import math
import os
import sys

import yaml
from PIL import Image, ImageDraw

SPAWN = (-973.2, -617.4, 0.393)   # x, y, yaw in the world, same as gazebo.launch.py

src_yaml, features_json, out_yaml = sys.argv[1:4]
kinds = ['dividers', 'islands'] + ([] if '--no-kerbs' in sys.argv else ['kerbs'])
meta = yaml.safe_load(open(src_yaml))
img = Image.open(os.path.join(os.path.dirname(os.path.abspath(src_yaml)), meta['image'])).convert('L')
res, (ox, oy, _) = meta['resolution'], meta['origin']
c, s = math.cos(SPAWN[2]), math.sin(SPAWN[2])


def to_pixel(wx, wy):
    dx, dy = wx - SPAWN[0], wy - SPAWN[1]
    mx, my = c * dx + s * dy, -s * dx + c * dy          # world -> map (undo the spawn pose)
    return (mx - ox) / res, img.height - (my - oy) / res  # map -> image (row 0 is the top)


features = json.load(open(features_json))
draw = ImageDraw.Draw(img)
for kind in kinds:
    n = 0
    for poly in features[kind]:
        px = [to_pixel(x, y) for x, y in poly]
        if any(0 <= x < img.width and 0 <= y < img.height for x, y in px):
            draw.polygon(px, fill=0, outline=0)           # 0 = black = occupied
            n += 1
    print(f'{kind}: {n} drawn')

out_img = os.path.splitext(os.path.basename(out_yaml))[0] + '.png'  # lossless, much smaller than .pgm
img.save(os.path.join(os.path.dirname(os.path.abspath(out_yaml)), out_img))
meta['image'] = out_img
yaml.safe_dump(meta, open(out_yaml, 'w'), sort_keys=False)
print('saved', out_yaml)
