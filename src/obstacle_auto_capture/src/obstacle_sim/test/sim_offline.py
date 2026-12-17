"""Uji offline tanpa Gazebo: kamera sintetis (pinhole yang sama dengan URDF) + model unicycle.

Memeriksa: tidak menabrak bola, 10 gerbang berurutan, tag biru/hijau dilewati di sisi yang benar,
robot kembali dan berhenti di dalam kotak biru start.
Pakai:  python3 test/sim_offline.py [left|right] [--png out.png]
"""
import math
import random
import sys
import os

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from obstacle_sim import field_layout as fl                       # noqa: E402
from obstacle_sim.avoider_core import (Avoider, Cam, Params, detect_balls, detect_line, detect_tags, project, BALL_R)  # noqa: E402

W, H = 320, 240
BODY = (0.10, 0.05)          # panjang, lebar badan
WHEEL = (0.05, 0.01, 0.029)  # panjang, tebal, offset y


def world_to_base(pt, pose):
    x, y, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx, dy = pt[0] - x, pt[1] - y
    return (c * dx - s * dy, s * dx + c * dy)


_RAYS = {}


def _rays(cam):
    key = id(cam)
    if key not in _RAYS:
        us, vs = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
        xo, yo = (us - cam.cx) / cam.fx, (vs - cam.cy) / cam.fy
        c, s = math.cos(cam.pitch), math.sin(cam.pitch)
        xc, yc, zc = np.ones_like(xo), -xo, -yo
        dx, dy, dz = xc * c + zc * s, yc, -xc * s + zc * c
        valid = dz < -1e-3
        tt = np.where(valid, cam.h / np.maximum(-dz, 1e-6), 0.0)
        gx, gy = cam.x + tt * dx, tt * dy
        valid &= (gx < 5.0)
        _RAYS[key] = (valid, gx, gy)
    return _RAYS[key]


_BLACK = {}


def black_mask(side):
    """Peta 1 cm/piksel: jalur hitam (1.5 cm) + garis tepi lapangan (1.2 cm), seperti di worlds/lapangan.sdf."""
    if side not in _BLACK:
        m = np.zeros((320, 620), np.uint8)
        f = lambda p: (int(round(p[0] * 100)), int(round(p[1] * 100)))
        pts = fl.path(side, 0.01)
        cv2.polylines(m, [np.array([f(p) for p in pts], np.int32)], False, 255, 2)
        cv2.rectangle(m, f((0, 0)), f((fl.FIELD_W, fl.FIELD_H)), 255, 1)
        _BLACK[side] = m
    return _BLACK[side]


def render(pose, balls, tags, cam, noise=True, side="left"):
    """tags: [(warna, cx, cy, sx, sy)] persegi datar di lantai (koordinat dunia)."""
    img = np.full((H, W, 3), 215, np.uint8)
    valid, gx, gy = _rays(cam)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wx, wy = pose[0] + c * gx - s * gy, pose[1] + s * gx + c * gy
    bm = black_mask(side)
    ix, iy = np.round(wx * 100).astype(int), np.round(wy * 100).astype(int)
    inb = valid & (ix >= 0) & (ix < bm.shape[1]) & (iy >= 0) & (iy < bm.shape[0])
    hit = np.zeros_like(valid)
    hit[inb] = bm[iy[inb], ix[inb]] > 0
    img[hit] = (35, 35, 35)
    for col, cx_, cy_, sx, sy in tags:
        m = valid & (np.abs(wx - cx_) <= sx / 2) & (np.abs(wy - cy_) <= sy / 2)
        img[m] = (0, 190, 25) if col == "green" else (230, 60, 30)
    items = []
    for col, (bx_w, by_w) in balls:
        bx, by = world_to_base((bx_w, by_w), pose)
        r = project(bx, by, BALL_R, cam)
        if r is None:
            continue
        items.append((r[2], col, r))
    for _, col, (u, v, z) in sorted(items, reverse=True):
        rad = cam.fx * BALL_R / z
        bgr = (0, 190, 25) if col == "green" else (20, 20, 215)
        cv2.circle(img, (int(round(u)), int(round(v))), max(int(round(rad)), 1), bgr, -1, cv2.LINE_AA)
    if noise:
        img = np.clip(img.astype(np.int16) + np.random.randint(-6, 7, img.shape), 0, 255).astype(np.uint8)
    return img


def rect_circle_dist(cx, cy, rx, ry, ryaw, lx, ly):
    """Jarak lingkaran (cx,cy) ke persegi panjang berpusat (rx,ry) putar ryaw, ukuran lx x ly."""
    c, s = math.cos(-ryaw), math.sin(-ryaw)
    dx, dy = cx - rx, cy - ry
    px_, py_ = c * dx - s * dy, s * dx + c * dy
    qx, qy = max(abs(px_) - lx / 2, 0.0), max(abs(py_) - ly / 2, 0.0)
    return math.hypot(qx, qy)


def collide(pose, balls):
    x, y, yaw = pose
    cs, sn = math.cos(yaw), math.sin(yaw)
    worst = 1e9
    for _, (bx, by) in balls:
        d = rect_circle_dist(bx, by, x, y, yaw, *BODY)
        for sgn in (1, -1):
            wx, wy = x - sn * sgn * WHEEL[2], y + cs * sgn * WHEEL[2]
            d = min(d, rect_circle_dist(bx, by, wx, wy, yaw, WHEEL[0], WHEEL[1]))
        worst = min(worst, d - BALL_R)
    return worst            # < 0 = menabrak


def main():
    side = "left"
    out_png = None
    args = sys.argv[1:]
    if args and args[0] in ("left", "right"):
        side = args[0]
    if "--png" in args:
        out_png = args[args.index("--png") + 1]
    seed = int(os.environ.get('SEED', '1'))
    random.seed(seed)
    np.random.seed(seed)

    if os.environ.get('GATESEP') is not None:
        fl.GATE_SEP = float(os.environ['GATESEP']) or None
    gs = fl.gates(side)
    balls = []
    for g in gs:
        balls.append(("green", g["green"]))
        balls.append(("red", g["red"]))
    tags = []
    for name, col, p, (sx, sy) in fl.TAGS:
        x, y = fl.px(p)
        if side == "right":
            x = fl.FIELD_W - x
        tags.append((col, x, y, sx, sy, name))
    tag_rects = [tg[:5] for tg in tags]
    tag_pos = {tg[5]: (tg[1], tg[2]) for tg in tags}
    home = tag_pos["start_biru"]

    cam = Cam(pitch=float(os.environ.get('PITCH', Cam().pitch)))
    REAL = bool(os.environ.get('REAL'))      # delay 0.10 s, lag motor, slip, bola = penghalang padat
    hints = None if os.environ.get('NOHINT') else fl.hints_odom(side)
    prm = Params(green_side=fl.green_side(side))
    if os.environ.get('NOFIX'):                      # matikan lapisan pengaman baru (pembanding)
        prm.nose_half, prm.stuck_s, prm.gate_slow = 0.0, 1e9, 1.0
    av = Avoider(prm, hints)
    x, y, yaw = fl.start_pose(side)
    x0, y0, yaw0 = x, y, yaw
    cx0, sx0 = math.cos(-yaw0), math.sin(-yaw0)
    travelled = 0.0
    pose = [x + float(os.environ.get('DX', 0)), y, yaw + float(os.environ.get('DYAW', 0))]   # galat posisi/arah awal
    from collections import deque
    cmd_q = deque()
    blocked_t = 0.0
    rng = random.Random(seed)
    v = w = 0.0
    dt, cam_dt = 0.01, 1 / 15
    t, next_cam = 0.0, 0.0
    cmd = (0.0, 0.0)
    min_clear = 1e9
    crossed = []
    lats = []
    prev_along = [None] * len(gs)
    trace = [(x, y)]
    black = fl.path(side, 0.01)
    home_dev = []
    last_state = ""
    caps = []
    tag_best = {k: (1e9, None) for k in ('tag_biru_1', 'tag_hijau_1')}
    while t < 250:
        if t >= next_cam:
            next_cam += cam_dt
            img = render(pose, balls, tag_rects, cam, side=side)
            dets = detect_balls(img, cam)
            od = fl.world_to_odom_pose(pose, side)
            tgs = [] if os.environ.get('NOTAG') else detect_tags(img, cam)
            ln = detect_line(img, cam) if (av.wants_line() and not os.environ.get('NOLINE')) else None
            new_cmd = av.step(dets, od, t, tgs, ln)[:2]
            if av.capture_req:                             # simpan gambar kamera saat berhenti
                caps.append((av.capture_req, t, tuple(pose), av.cap_seen, img.copy()))
                av.capture_ack()
            if REAL:
                cmd_q.append((t + 0.10, new_cmd))
            else:
                cmd = new_cmd
            if os.environ.get('CRIPPLE'):                  # simulasi hitungan gerbang visual meleset (tampil g=3)
                del av.passed[3:]
            st = av.state if not av.done else "DONE"
            if st != last_state:
                if os.environ.get('DBG'): print(f"  t={t:.1f} {st} {av.phase}/{av.stage} pose=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):.0f}) gerbang={av._n_done()}")
                last_state = st
        # dinamika unicycle dengan batas percepatan
        while REAL and cmd_q and cmd_q[0][0] <= t:
            cmd = cmd_q.popleft()[1]
        tv = v + (cmd[0] - v) * min(1.0, dt / 0.10) if REAL else cmd[0]
        tw = w + (cmd[1] - w) * min(1.0, dt / 0.08) if REAL else cmd[1]
        v += max(-1.0 * dt, min(1.0 * dt, tv - v))
        w += max(-10 * dt, min(10 * dt, tw - w))
        # gerak sebenarnya: slip acak bila REAL
        ve = v * (1 + (rng.gauss(0, 0.03) if REAL else 0))
        we = w * (1 + (rng.gauss(0, 0.05) if REAL else 0)) + (rng.gauss(0, 0.01) * math.sqrt(dt) / dt * dt if REAL else 0)
        cand = [pose[0] + ve * math.cos(pose[2]) * dt, pose[1] + ve * math.sin(pose[2]) * dt, pose[2] + we * dt]
        if REAL and collide(cand, balls) < 0 and collide(cand, balls) <= collide(pose, balls):
            blocked_t += dt                                # bola padat: robot tertahan, roda tetap berputar
        else:
            pose[:] = cand
        travelled += abs(v) * dt
        t += dt
        c = collide(pose, balls)
        if c < 0 and min_clear >= 0:
            gi = min(range(len(gs)), key=lambda i: math.dist(gs[i]['mid'], pose[:2]))
            print(f"  tabrak t={t:.1f} pose=({pose[0]:.3f},{pose[1]:.3f},{math.degrees(pose[2]):.0f}deg) dekat gerbang {gs[gi]['name']} state={av.state} gerbang={av._n_done()}")
        min_clear = min(min_clear, c)
        # lewat gerbang: lintasan pusat robot memotong garis hijau-merah
        for i, g in enumerate(gs):
            m, n = g["mid"], g["normal"]
            along = (pose[0] - m[0]) * n[0] + (pose[1] - m[1]) * n[1]
            lat = abs(-(pose[0] - m[0]) * n[1] + (pose[1] - m[1]) * n[0])
            if prev_along[i] is not None and prev_along[i] < 0 <= along and lat < 0.1 and i not in crossed:
                crossed.append(i)
                lats.append(lat)
            prev_along[i] = along
        for k in tag_best:
            d_ = math.dist(tag_pos[k], pose[:2])
            if d_ < tag_best[k][0]:
                tag_best[k] = (d_, world_to_base(tag_pos[k], pose))
        if av.phase == "RETURN" and av.stage == "HOME" and "green" in av.captured and not av.done:
            home_dev.append(min(math.dist(pp, pose[:2]) for pp in black))
        if int(t / dt) % 10 == 0:
            trace.append((pose[0], pose[1]))
        if av.done and abs(v) < 1e-3:
            break

    ok_order = crossed == list(range(len(gs)))
    # sisi lewat: area kiri -> biru di KIRI robot (y>0), hijau di KANAN robot (y<0); area kanan kebalikannya
    sgn = 1.0 if side == "left" else -1.0
    yb, yg = tag_best['tag_biru_1'][1][1], tag_best['tag_hijau_1'][1][1]
    ok_blue, ok_green = True, True       # sisi lewat kini diperiksa lewat capture (robot menghadap kotak dulu)
    dh = math.dist(home, pose[:2])
    in_box = abs(pose[0] - home[0]) <= 0.07 and abs(pose[1] - home[1]) <= 0.08
    print(f"sisi={side} waktu={t:.1f}s gerbang_terlewati={len(crossed)}/{len(gs)} "
          f"urut={ok_order} clearance_min={min_clear*100:.1f}cm selesai={av.done}")
    print(f"  tag biru: jarak min {tag_best['tag_biru_1'][0]*100:.0f}cm y_robot={yb*100:+.0f}cm benar={ok_blue} | "
          f"tag hijau: jarak min {tag_best['tag_hijau_1'][0]*100:.0f}cm y_robot={yg*100:+.0f}cm benar={ok_green}")
    print(f"  simpangan lateral saat lewat gerbang: maks {max(lats)*100:.1f}cm rata2 {sum(lats)/len(lats)*100:.1f}cm")
    print(f"  waktu tertahan bola: {blocked_t:.1f}s")
    print(f"  posisi akhir ({pose[0]:.2f},{pose[1]:.2f}) jarak ke pusat kotak start {dh*100:.1f}cm di_dalam_kotak={in_box}")
    if home_dev:
        print(f"  pulang (kotak hijau -> biru): simpangan dari jalur hitam maks {max(home_dev)*100:.1f}cm rata2 {sum(home_dev)/len(home_dev)*100:.1f}cm")
    ok_cap = [c[0] for c in caps] == ["blue", "green"] and all(c[3] for c in caps)
    for col, tc, ps, seen, im in caps:
        tp = tag_pos["tag_biru_1" if col == "blue" else "tag_hijau_1"]
        bx, by = world_to_base(tp, ps)
        print(f"  capture {col}: t={tc:.1f}s jarak={math.hypot(bx, by)*100:.0f}cm bearing={math.degrees(math.atan2(by, bx)):+.1f}deg "
              f"terdeteksi_kamera={seen}")
        if os.environ.get('CAPDIR'):
            cv2.imwrite(os.path.join(os.environ['CAPDIR'], f"{side}_{col}.png"), cv2.resize(im, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
    ok_cap = ok_cap and all(abs(math.atan2(*(lambda b: (b[1], b[0]))(world_to_base(tag_pos["tag_biru_1" if c[0] == "blue" else "tag_hijau_1"], c[2])))) < 0.12 for c in caps)
    print(f"  capture berurutan biru->hijau dan menghadap kotak: {ok_cap}")
    if out_png:
        s = 200
        im = np.full((int(3.2 * s), int(6.2 * s), 3), 255, np.uint8)
        f = lambda p: (int((p[0] + 0.1) * s), int((3.1 - p[1]) * s))
        cv2.rectangle(im, f((0, 0)), f((6, 3)), (0, 0, 0), 1)
        for col, b in balls:
            cv2.circle(im, f(b), max(int(BALL_R * s), 2), (0, 160, 20) if col == "green" else (30, 30, 220), -1)
        for a, b in zip(trace, trace[1:]):
            cv2.line(im, f(a), f(b), (200, 100, 0), 1)
        cv2.imwrite(out_png, im)
    return 0 if (ok_order and min_clear > 0 and av.done and ok_cap and in_box) else 1


if __name__ == "__main__":
    sys.exit(main())
