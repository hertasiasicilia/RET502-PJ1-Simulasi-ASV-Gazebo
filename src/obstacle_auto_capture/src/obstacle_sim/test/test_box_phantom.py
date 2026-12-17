"""Kotak hijau tidak boleh dianggap bola. Tanpa peta: terbaca sebagai bola (bug lama); dengan peta: tidak.
Jalankan: python3 test/test_box_phantom.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from sim_offline import render, world_to_base                       # noqa: E402
from obstacle_sim import field_layout as fl                          # noqa: E402
from obstacle_sim.avoider_core import Avoider, Cam, Params, detect_balls   # noqa: E402

np.random.seed(0)
cam = Cam()
fails = {}
for side in ("left", "right"):
    gs = fl.gates(side)
    balls = [(c, g[c]) for g in gs for c in ("green", "red")]
    tags = []
    for name, col, p, (sx, sy) in fl.TAGS:
        x, y = fl.px(p)
        tags.append((col, fl.FIELD_W - x if side == "right" else x, y, sx, sy, name))
    rects = [t[:5] for t in tags]
    gx, gy = [(t[1], t[2]) for t in tags if t[5] == "tag_hijau_1"][0]
    x0, y0, yaw0 = fl.start_pose(side)
    c0, s0 = math.cos(-yaw0), math.sin(-yaw0)
    for use_hints in (False, True):
        hints = fl.hints_odom(side) if use_hints else None
        av = Avoider(Params(green_side=fl.green_side(side)), hints)
        bad = total = 0
        for ang in np.linspace(0, 2 * math.pi, 24, endpoint=False):
            for dist in (0.12, 0.2, 0.3, 0.45):
                pose = [gx + dist * math.cos(ang), gy + dist * math.sin(ang), ang + math.pi + np.random.uniform(-0.4, 0.4)]
                dets = []
                for d in detect_balls(render(pose, balls, rects, cam), cam):
                    wx = pose[0] + math.cos(pose[2]) * d.x - math.sin(pose[2]) * d.y
                    wy = pose[1] + math.sin(pose[2]) * d.x + math.cos(pose[2]) * d.y
                    near_box = min(math.dist((wx, wy), (t_[1], t_[2])) for t_ in tags if t_[0] in ("green", "blue")) < 0.35
                    near_ball = min(math.dist((wx, wy), b[1]) for b in balls) < 0.25
                    if near_box and not near_ball:            # blob di kotak yang tidak cocok dengan bola asli
                        dets.append(d)
                dx, dy = pose[0] - x0, pose[1] - y0
                od = (c0 * dx - s0 * dy, s0 * dx + c0 * dy, pose[2] - yaw0)
                _, keep = av._pairs(dets, od)
                bad += bool(keep)
                total += 1
        fails[(side, use_hints)] = (bad, total)
        print(f"sisi={side:5s} peta={'ya ' if use_hints else 'tdk'} pose dengan bola palsu dari kotak: {bad}/{total}")
ok = all(fails[(s, True)][0] == 0 for s in ("left", "right"))
print("LULUS" if ok else "GAGAL")
sys.exit(0 if ok else 1)
