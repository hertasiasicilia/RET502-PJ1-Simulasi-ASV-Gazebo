"""Layout lapangan (meter), diturunkan dari gambar denah.

Gambar: tiap area berukuran 30 x 30 dm (= 3 m x 3 m).
Area kiri = lintasan berlawanan jarum jam (CCW), area kanan = cerminnya (CW).
Koordinat dunia: x ke kanan, y ke atas, titik (0,0) = pojok kiri-bawah lapangan.

Posisi bola/jalur diukur dari piksel gambar (skala 3 m = 369 px), jadi kira-kira
(+-2 cm). Ubah angka di sini kalau denah resmi berbeda, lalu jalankan:
    python3 -m obstacle_sim.field_layout left  > worlds/lapangan.sdf
    python3 -m obstacle_sim.field_layout right > worlds/lapangan_right.sdf
"""
import math
import sys

S = 3.0 / 369.0            # meter per piksel
X0, YB = 73.0, 457.0       # pojok kiri-bawah area kiri di gambar
FIELD_W, FIELD_H = 3.0, 3.0
BALL_R = 0.02              # bola pimpong 40 mm
TAG_H = 2 * BALL_R         # box checkpoint setinggi diameter bola
TOP_GAP = 0.20             # jarak baris hijau-merah di atas ("2" dm)
GATE_SEP = 0.20            # jarak hijau-merah semua gerbang = 2 dm (angka di denah); None = ukuran piksel apa adanya


def px(p):
    return ((p[0] - X0) * S, (YB - p[1]) * S)


def _top_gates():
    ymid = px((0, 173))[1]
    out = []
    for name, xp in (("T4", 297), ("T3", 275), ("T2", 252), ("T1", 229)):
        x = px((xp, 0))[0]
        out.append((name, (x, ymid + TOP_GAP / 2), (x, ymid - TOP_GAP / 2)))
    return out


def _norm_pair(green, red):
    """Samakan jarak hijau-merah dengan GATE_SEP (denah tidak persis berskala), tengah dan arah tetap."""
    if not GATE_SEP:
        return green, red
    mx, my = (green[0] + red[0]) / 2, (green[1] + red[1]) / 2
    dx, dy = green[0] - red[0], green[1] - red[1]
    L = math.hypot(dx, dy)
    dx, dy = dx / L * GATE_SEP / 2, dy / L * GATE_SEP / 2
    return (mx + dx, my + dy), (mx - dx, my - dy)


def _gates_left():
    g = []
    for name, green, red in (
        ("R3", (395, 338), (373, 337)),
        ("R2", (383, 297), (361, 297)),
        ("R1", (399, 263), (377, 259)),
    ):
        g.append((name,) + _norm_pair(px(green), px(red)))
    g += _top_gates()
    for name, green, red in (
        ("L1", (119, 230), (141, 235)),
        ("L2", (101, 272), (122, 272)),
        ("L3", (98, 311), (120, 308)),
    ):
        g.append((name,) + _norm_pair(px(green), px(red)))
    return g          # urutan lewat (CCW)


PATH_PX = [
    (385, 432), (388, 400), (384, 337.5), (372, 297), (388, 261), (392, 235),
    (385, 208), (360, 188), (297, 173), (275, 173), (252, 173), (229, 173),
    (190, 178), (155, 195), (138, 215), (130, 232), (111.5, 272), (109, 309.5),
    (108, 350), (113, 380), (135, 398), (175, 408), (215, 418), (250, 432),
    (300, 441), (350, 441), (378, 436),
]

# penanda lantai (nama, warna, pusat px, ukuran m)
TAGS = [
    ("tag_biru_1", "blue", (138, 379), (0.12, 0.05)),
    ("tag_hijau_1", "green", (171, 416), (0.12, 0.05)),
    ("start_biru", "blue", (385, 428), (0.14, 0.16)),
]
START_PX = (385, 428)


def mirror(p):
    return (FIELD_W - p[0], p[1])


def gates(side="left"):
    """Daftar gerbang berurutan. normal = arah lewat. hijau di kanan (left) / kiri (right)."""
    out = []
    for name, g, r in _gates_left():
        if side == "right":
            g, r = mirror(g), mirror(r)
        dx, dy = g[0] - r[0], g[1] - r[1]
        if side == "left":
            nx, ny = -dy, dx          # rot +90
        else:
            nx, ny = dy, -dx          # rot -90
        L = math.hypot(nx, ny)
        out.append(dict(name=name, green=g, red=r,
                        mid=((g[0] + r[0]) / 2, (g[1] + r[1]) / 2),
                        normal=(nx / L, ny / L)))
    return out


def green_side(side="left"):
    return "right" if side == "left" else "left"


def start_pose(side="left"):
    x, y = px(START_PX)
    if side == "right":
        x = FIELD_W - x
    return (x, y, math.pi / 2)


def world_to_odom_pose(pose, side="left"):
    """Convert a world pose into the local odom frame whose origin is the selected start."""
    x, y, yaw = pose
    x0, y0, yaw0 = start_pose(side)
    dx, dy = x - x0, y - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return (c * dx + s * dy, -s * dx + c * dy,
            math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))


def path(side="left", step=0.03):
    """Garis jalur (Catmull-Rom) dalam meter, untuk visual."""
    pts = [px(p) for p in PATH_PX]
    pts = [pts[0]] + pts + [pts[-1]]
    out = []
    for i in range(1, len(pts) - 2):
        p0, p1, p2, p3 = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
        n = max(2, int(math.dist(p1, p2) / step))
        for k in range(n):
            t = k / n
            t2, t3 = t * t, t * t * t
            out.append(tuple(
                0.5 * ((2 * p1[j]) + (-p0[j] + p2[j]) * t
                       + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t2
                       + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t3)
                for j in (0, 1)))
    out.append(px(PATH_PX[-1]))
    if side == "right":
        out = [mirror(p) for p in out]
    return out


def hints_odom(side="left"):
    """Posisi kotak/gerbang di frame odom (odom = pose start robot: titik awal, hadap +x robot).
    Dipakai avoider sebagai peta: menyaring deteksi palsu dan sebagai cadangan bila kamera tidak melihat."""
    x0, y0, yaw0 = start_pose(side)
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    conv = lambda p: (c * (p[0] - x0) - s * (p[1] - y0), s * (p[0] - x0) + c * (p[1] - y0))
    rot = lambda v: (c * v[0] - s * v[1], s * v[0] + c * v[1])
    tag = {}
    for name, _col, p, _size in TAGS:
        x, y = px(p)
        tag[name] = conv((FIELD_W - x if side == "right" else x, y))
    # jalur hitam dari kotak hijau sampai kotak biru start (dipakai fase pulang)
    gx, gy = px(next(p for n, _c, p, _s in TAGS if n == "tag_hijau_1"))
    if side == "right":
        gx = FIELD_W - gx
    pts = path(side)
    lo = len(pts) // 2
    i0 = min(range(lo, len(pts)), key=lambda i: math.dist(pts[i], (gx, gy)))
    home_path = [conv(p) for p in pts[i0:]] + [(0.0, 0.0)]      # berakhir di pusat kotak start (= titik 0,0 odom)
    return dict(blue=tag["tag_biru_1"], green=tag["tag_hijau_1"], home=tag["start_biru"], home_path=home_path,
                gates=[dict(mid=conv(g["mid"]), normal=rot(g["normal"])) for g in gates(side)])


# ------------------------------------------------------------------ SDF
COL = {"green": (0.0, 0.75, 0.1), "red": (0.9, 0.05, 0.05), "blue": (0.1, 0.2, 0.9)}


def _mat(c, emissive=0.0):
    r, g, b = c
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular></material>")


def _box_visual(name, x, y, z, yaw, sx, sy, sz, color):
    return (f"<visual name='{name}'><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>"
            f"<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>"
            f"{_mat(color)}</visual>")


def build_world_sdf(side="left"):
    """Generate one 3 x 3 m arena, reflected for `right` when requested."""
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    m = []
    for g in gates(side):
        for col, key in (("green", "green"), ("red", "red")):
            x, y = g[key]
            m.append(
                f"<model name='ball_{side}_{g['name']}_{col}'><static>true</static>"
                f"<pose>{x:.4f} {y:.4f} {BALL_R}  0 0 0</pose><link name='l'>"
                f"<collision name='c'><geometry><sphere><radius>{BALL_R}</radius></sphere></geometry></collision>"
                f"<visual name='v'><geometry><sphere><radius>{BALL_R}</radius></sphere></geometry>"
                f"{_mat(COL[col])}</visual></link></model>")
    # Dua checkpoint yang dicapture harus menjadi obstacle 3D, bukan hanya
    # gambar tipis di lantai. start_biru tetap marker lantai karena robot spawn
    # di atasnya.
    for name, col, p, (sx, sy) in TAGS:
        if name == "start_biru":
            continue
        x, y = px(p)
        if side == "right":
            x = FIELD_W - x
        m.append(
            f"<model name='{name}_{side}'><static>true</static>"
            f"<pose>{x:.4f} {y:.4f} {TAG_H / 2:.4f} 0 0 0</pose><link name='l'>"
            f"<collision name='c'><geometry><box><size>{sx:.4f} {sy:.4f} {TAG_H:.4f}</size></box></geometry></collision>"
            f"<visual name='v'><geometry><box><size>{sx:.4f} {sy:.4f} {TAG_H:.4f}</size></box></geometry>"
            f"{_mat(COL[col])}</visual></link></model>")
    cx = FIELD_W / 2
    # lantai
    m.append(f"<model name='ground'><static>true</static><link name='l'>"
             f"<collision name='c'><pose>{cx} 1.5 -0.02 0 0 0</pose><geometry><box><size>5 5 0.02</size></box></geometry></collision>"
             f"<visual name='v'><pose>{cx} 1.5 -0.02 0 0 0</pose><geometry><box><size>5 5 0.02</size></box></geometry>"
             "<material><ambient>0.2 0.22 0.25 1</ambient><diffuse>0.2 0.22 0.25 1</diffuse></material></visual>"
             "</link></model>")
    m.append("<model name='field'><static>true</static><link name='l'>"
             f"<collision name='c'><pose>{cx} 1.5 -0.005 0 0 0</pose><geometry><box><size>{FIELD_W} {FIELD_H} 0.01</size></box></geometry></collision>"
             f"<visual name='v'><pose>{cx} 1.5 -0.005 0 0 0</pose><geometry><box><size>{FIELD_W} {FIELD_H} 0.01</size></box></geometry>"
             "<material><ambient>0.9 0.9 0.88 1</ambient><diffuse>0.9 0.9 0.88 1</diffuse></material></visual>"
             "</link></model>")
    # garis batas + pembagi + jalur hitam (visual saja)
    black = (0.03, 0.03, 0.03)
    vis = []
    w = 0.012
    vis.append(_box_visual("b_bawah", cx, w / 2, 0.0008, 0, FIELD_W, w, 0.0016, black))
    vis.append(_box_visual("b_atas", cx, FIELD_H - w / 2, 0.0008, 0, FIELD_W, w, 0.0016, black))
    vis.append(_box_visual("b_kiri", w / 2, 1.5, 0.0008, 0, w, FIELD_H, 0.0016, black))
    vis.append(_box_visual("b_kanan", FIELD_W - w / 2, 1.5, 0.0008, 0, w, FIELD_H, 0.0016, black))
    pts = path(side)
    for i in range(len(pts) - 1):
        (x1, y1), (x2, y2) = pts[i], pts[i + 1]
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 1e-4:
            continue
        vis.append(_box_visual(f"j_{side}_{i}", (x1 + x2) / 2, (y1 + y2) / 2, 0.0008,
                               math.atan2(y2 - y1, x2 - x1), L + 0.004, 0.015, 0.0016, black))
    for name, col, p, (sx, sy) in TAGS:
        x, y = px(p)
        if side == "right":
            x = FIELD_W - x
        if name == "start_biru":
            vis.append(_box_visual(f"{name}_{side}", x, y, 0.0009, 0, sx, sy, 0.0018, COL[col]))
    m.append("<model name='marka_lantai'><static>true</static><link name='l'>" + "".join(vis) + "</link></model>")

    return f"""<?xml version="1.0"?>
<!-- DIHASILKAN oleh obstacle_sim/field_layout.py - jangan diedit manual -->
<sdf version="1.9">
  <world name="lapangan">
    <physics name="fisika" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.5 0.55 0.6 1</background><shadows>false</shadows></scene>
    <light type="directional" name="matahari"><cast_shadows>false</cast_shadows><pose>3 1.5 6 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -1</direction></light>
    {''.join(m)}
  </world>
</sdf>
"""


if __name__ == "__main__":
    side = sys.argv[1] if len(sys.argv) > 1 else "left"
    sys.stdout.write(build_world_sdf(side))
