"""Logika penghindar rintangan berbasis kamera (tanpa ROS, bisa diuji offline).

Alur: gambar BGR -> deteksi bola hijau/merah (HSV) -> posisi bola di frame base_link
(bidang lantai + ukuran bola) -> cari pasangan (merah, hijau) = gerbang -> arahkan robot
lewat TENGAH gerbang searah normalnya (pure pursuit ke titik carrot di garis normal).

Aturan sisi: hijau di KANAN robot (green_side='right', lintasan CCW / area kiri) atau
hijau di KIRI (green_side='left', lintasan CW / area kanan).

Frame base_link: x maju, y kiri. Pose odom = (x, y, yaw).
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

BALL_D = 0.04
BALL_R = BALL_D / 2


@dataclass
class Cam:
    fx: float = 134.3          # = 160 / tan(100deg / 2) untuk lebar 320 px
    fy: float = 134.3
    cx: float = 160.0
    cy: float = 120.0
    x: float = 0.045           # posisi kamera terhadap base_link (maju)
    h: float = 0.09            # tinggi kamera dari lantai
    pitch: float = 0.45        # miring ke bawah (rad)


@dataclass
class Ball:
    color: str                 # 'green' | 'red'
    u: float
    v: float
    diam: float
    x: float                   # frame base_link
    y: float


@dataclass
class Tag:
    color: str                 # 'blue' | 'green' (penanda datar di lantai)
    x: float                   # pusat blob di lantai, frame base_link
    y: float
    near_x: object             # jarak tepi terdekat blob (dari base_link) atau None
    touch: bool                # blob menyentuh tepi bawah gambar
    area: float


@dataclass
class Params:
    green_side: str = "right"
    v_max: float = 0.15
    w_max: float = 1.6
    kp: float = 2.6
    gate_min: float = 0.12     # jarak min hijau-merah agar dianggap gerbang
    gate_max: float = 0.235  # diagonal antar-gerbang (~0.27 m) ditolak
    carrot_past: float = 0.12  # titik arah dibuat sedikit melewati gerbang
    pass_x: float = 0.07       # gerbang dianggap terlewati bila mid.x < -ini (pusat robot lewat 7 cm)
    exclude_r: float = 0.13    # abaikan bola dekat gerbang yang sudah lewat
    memory_s: float = 3.0      # ingat gerbang terakhir bila sesaat tak terlihat
    coast_dist: float = 0.30
    search_w: float = 0.6
    expected_gates: int = 10
    min_gates_done: int = 6    # setelah >= ini gerbang terlewati dan tidak ada bola lagi -> fase KEMBALI
    finish_s: float = 1.5
    tag_off: float = 0.11      # jarak pusat robot dari pusat box saat melewati sisi box
    tag_half_width: float = 0.025   # setengah lebar box fisik (0.05 m)
    robot_half_width: float = 0.029 # setengah lebar robot sampai sisi luar roda
    tag_clearance: float = 0.03     # margin bebas tambahan dari collision box
    tag_pass_ahead: float = 0.14    # jarak lewat sisi depan-belakang box sebelum lanjut stage
    tag_excl: float = 0.20     # blob 'bola' dalam radius ini dari kotak biru/hijau = kotak, bukan bola
    tag_gate: float = 0.30     # deteksi kotak hanya diterima bila dekat posisi petanya
    home_tol: float = 0.03     # toleransi jarak saat berhenti di kotak start
    gate_cross_lat: float = 0.12   # toleransi lateral saat menghitung gerbang lewat odometri
    nose_half: float = 0.075   # koridor depan robot: bola dengan |y| < ini dan x < 0.22 -> carrot digeser menjauh
    stuck_s: float = 15.0      # target gerbang sama > ini detik tanpa lewat (tertahan bola) -> mundur, cari ulang
    gate_slow_dist: float = 0.35   # lebih pelan dalam jarak ini sebelum garis gerbang
    gate_slow: float = 0.75
    min_range: float = 0.06
    max_range: float = 1.3
    cap_dist: float = 0.20     # berhenti sejauh ini (dari pusat robot) di depan kotak biru/hijau untuk capture
    cap_tol: float = 0.05      # rad: toleransi hadap ke pusat kotak
    cap_w_min: float = 0.30    # rad/s: putaran minimum saat menghadap (supaya roda tidak macet)
    cap_settle: float = 0.6    # detik diam sebelum ambil gambar (gambar tidak goyang / delay motor)
    cap_timeout: float = 8.0   # gagal menghadap sebegitu lama -> capture saja
    path_look: float = 0.08    # jarak titik tuju di depan, sepanjang jalur hitam (fase pulang)
    home_v_max: float = 0.04   # kecepatan maksimum pendekatan terakhir ke kotak start
    home_align_tol: float = 0.55 # bila bearing lebih besar, putar di tempat dulu
    home_w_min: float = 0.25   # kecepatan putar minimum saat menyelaraskan arah
    line_thr: int = 50         # piksel abu-abu < ini = garis hitam
    line_gate_acq: float = 0.17    # jarak maks titik gelap ke jalur peta saat pertama menemukan garis
    line_gate: float = 0.07        # setelah terkunci (garis tepi lapangan 13 cm dari jalur tidak ikut)
    line_gain: float = 0.3
    path_end: float = 0.15     # sisa jalur < ini -> pendekatan akhir ke kotak biru (visual)
    use_line_correction: bool = False  # jalur pulang default berbasis peta/pose, tanpa marka lantai


def ray_to_base(u, v, cam: Cam):
    """Arah sinar piksel di frame base_link (vektor satuan)."""
    xo, yo = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
    xc, yc, zc = 1.0, -xo, -yo               # optik -> camera_link (x maju, y kiri, z atas)
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)
    d = np.array([xc * c + zc * s, yc, -xc * s + zc * c])
    return d / np.linalg.norm(d)


def project(px_, py_, pz_, cam: Cam):
    """Titik base_link (x, y, z dari lantai) -> piksel (u, v) atau None bila di belakang kamera."""
    p = np.array([px_ - cam.x, py_, pz_ - cam.h])
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)
    xc = p[0] * c - p[2] * s
    zc = p[0] * s + p[2] * c
    yc = p[1]
    if xc <= 0.01:
        return None
    return (cam.cx - cam.fx * yc / xc, cam.cy - cam.fy * zc / xc, xc)


def locate(u, v, diam, cam: Cam):
    d = ray_to_base(u, v, cam)
    if -d[2] > 0.05:                                      # sinar menunjuk cukup ke bawah
        t = (cam.h - BALL_R) / -d[2]
        if t * math.hypot(d[0], d[1]) < 2.0:
            return cam.x + t * d[0], t * d[1]
    # cadangan: dari ukuran bola
    zc = cam.fx * BALL_D / max(diam, 1.0)
    t = zc / max(ray_to_axis(u, v, cam), 1e-3)
    return cam.x + t * d[0], t * d[1]


def ray_to_axis(u, v, cam: Cam):
    """cos sudut antara sinar piksel dan sumbu optik."""
    xo, yo = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
    return 1.0 / math.sqrt(1 + xo * xo + yo * yo)


def detect_balls(bgr, cam: Cam, min_area=6, debug=None):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (35, 90, 50), (85, 255, 255))
    red = cv2.bitwise_or(cv2.inRange(hsv, (0, 110, 50), (9, 255, 255)),
                         cv2.inRange(hsv, (171, 110, 50), (180, 255, 255)))
    k = np.ones((3, 3), np.uint8)
    balls = []
    for color, mask in (("green", green), ("red", red)):
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            a = cv2.contourArea(c)
            x, y, w, h = cv2.boundingRect(c)
            if max(w, h) < 3 or a < min_area * 0.5 and w * h < min_area:
                continue
            if not (0.6 <= w / max(h, 1) <= 1.7):                # tag lantai gepeng -> tolak
                continue
            if w * h > 0 and (w * h) and (cv2.countNonZero(mask[y:y + h, x:x + w]) / (w * h)) < 0.55:
                continue
            (u, v), r = cv2.minEnclosingCircle(c)
            if r >= 3.0 and a / (math.pi * r * r) < 0.62:
                # beberapa bola tumpang-tindih di garis pandang: pakai titik sentuh lantai paling bawah
                # (= bola terdekat). Blob gepeng/lebar (tag lantai) tetap ditolak.
                if h / max(w, 1) > 1.9 or w / max(h, 1) > 1.3:
                    continue
                ys, xs = np.nonzero(mask[y:y + h, x:x + w])
                sel = ys >= ys.max() - 1
                ub, vb = x + xs[sel].mean(), y + ys.max() + 1.0
                d = ray_to_base(ub, vb, cam)
                if -d[2] < 0.05:
                    continue
                t_ = cam.h / -d[2]
                bx, by = cam.x + t_ * d[0], t_ * d[1]
                if math.hypot(bx, by) > 2.0:
                    continue
                balls.append(Ball(color, ub, vb - w / 2, w, bx, by))
                continue
            diam = max(2 * r, 0.5 * (w + h))
            bx, by = locate(u, v, diam, cam)
            balls.append(Ball(color, u, v, diam, bx, by))
            if debug is not None:
                col = (0, 255, 0) if color == "green" else (0, 0, 255)
                cv2.circle(debug, (int(u), int(v)), int(max(diam / 2, 2) + 3), col, 1)
    return balls


def _ground(u, v, cam: Cam):
    d = ray_to_base(u, v, cam)
    if -d[2] < 0.02:
        return None
    t = cam.h / -d[2]
    return cam.x + t * d[0], t * d[1]


def detect_tags(bgr, cam: Cam, min_area=12, debug=None):
    """Penanda lantai biru/hijau; bentuk hijau miring tetap diterima, blob bola bulat ditolak."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    masks = (("blue", cv2.inRange(hsv, (100, 100, 40), (130, 255, 255))),
             ("green", cv2.inRange(hsv, (35, 90, 50), (85, 255, 255))))
    k = np.ones((3, 3), np.uint8)
    out = []
    for color, mask in masks:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            a = cv2.contourArea(c)
            x, y, w, h = cv2.boundingRect(c)
            if a < min_area:
                continue
            if color == "green" and w / max(h, 1) < 1.3:
                continue
            m = cv2.moments(c)
            if m["m00"] <= 0:
                continue
            u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
            g = _ground(u, v, cam)
            if g is None:
                continue
            nb = _ground(u, y + h, cam)
            out.append(Tag(color, g[0], g[1], nb[0] if nb else None, (y + h) >= bgr.shape[0] - 2, a))
            if debug is not None:
                cv2.rectangle(debug, (x, y), (x + w, y + h), (255, 120, 0) if color == "blue" else (0, 200, 200), 1)
    return out


def detect_line(bgr, cam: Cam, thr=50, step=4, rmin=0.08, rmax=0.8, max_pts=400):
    """Piksel gelap (garis hitam di lantai) -> titik lantai di frame base_link, array Nx2."""
    g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ys, xs = np.nonzero(g[::step, ::step] < thr)
    if len(ys) > max_pts:
        sel = np.linspace(0, len(ys) - 1, max_pts).astype(int)
        ys, xs = ys[sel], xs[sel]
    out = []
    for y, x in zip(ys * step, xs * step):
        gp = _ground(x + 0.5, y + 0.5, cam)
        if gp is not None and rmin < math.hypot(*gp) < rmax:
            out.append(gp)
    return np.array(out, float).reshape(-1, 2)


def _rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class Avoider:
    def __init__(self, params: Params = None, hints: dict = None):
        """hints (frame odom, opsional): blue/green/home = posisi kotak; gates = [{mid, normal}].
        Dengan hints: kotak palsu di sekitar penanda tidak dianggap bola, gerbang dihitung juga lewat
        odometri, dan fase kembali tidak macet bila kamera tidak melihat kotak."""
        self.p = params or Params()
        self.hints = None
        if hints:
            self.hints = {k: (np.asarray(v, float) if k != "gates" else
                              [dict(mid=np.asarray(g["mid"], float), normal=np.asarray(g["normal"], float))
                               for g in v]) for k, v in hints.items()}
        self.crossed = set()
        self.prev_xy = None
        self.recover_until = -1.0
        self.last_tgt = None
        self.tgt_since = 0.0
        self.sgn = -1.0 if self.p.green_side == "right" else 1.0   # tanda silang gerbang
        self.passed = []        # tengah gerbang (odom) yang sudah dilewati
        self.target = None      # dict(mid, n, t) di frame odom
        self.coast_from = None
        self.state = "SEARCH"
        self.done = False
        self.t0 = None
        self.search_since = None
        self.start_xy = np.zeros(2)
        self.phase = "GATES"        # GATES -> RETURN (biru -> hijau -> kotak start)
        self.stage = "BLUE"
        self.passed_tags = []
        self.ret_target = None
        self.tag_bypass = None   # waypoint aman untuk mengitari box 3D setelah capture
        self.captured = set()       # warna kotak yang sudah di-capture: 'blue', 'green'
        self.cap_phase = None       # None -> ALIGN -> SETTLE -> WAIT (-> capture_ack)
        self.cap_t0 = self.cap_t = 0.0
        self.capture_req = None     # diisi core saat siap capture; node menyimpan gambar lalu panggil capture_ack()
        self.cap_seen = False       # kotak benar-benar terdeteksi kamera pada frame capture
        self.home_seen = False      # tag start pernah terkonfirmasi visual untuk pendekatan pusat
        hp = self._hint("home_path")
        self.path_off = np.zeros(2)  # koreksi jalur peta -> garis hitam yang terlihat kamera (frame odom)
        self.line_lock = False
        self.path_idx = 0           # kemajuan di jalur hitam menuju kotak biru (fase pulang)
        self.path_s = None
        if hp is not None and len(hp) > 1:
            self.path_s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(hp, axis=0), axis=1))])

    def capture_ack(self):
        """Dipanggil node setelah gambar disimpan -> robot lanjut lewat kotak."""
        if self.capture_req:
            self.captured.add(self.capture_req)
        self.capture_req = None
        self.cap_phase = None

    def _start_straight_home_path(self, start_xy):
        """Buat jalur pulang lurus dari titik aman setelah bypass box hijau.

        `field_layout.home_path` berasal dari kurva marka lama. Setelah box hijau
        dilewati, robot sudah berada di sisi aman sehingga jalur yang paling
        sederhana dan tidak mengarah ke batas arena adalah garis lurus menuju
        pusat box start.
        """
        if not self.hints:
            return
        target = self._hint("home")
        if target is None:
            target = self.start_xy
        start = np.asarray(start_xy, float).copy()
        target = np.asarray(target, float).copy()
        dist = float(np.linalg.norm(target - start))
        count = max(2, int(math.ceil(dist / 0.03)) + 1)
        self.hints["home_path"] = np.linspace(start, target, count)
        hp = self.hints["home_path"]
        self.path_s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(hp, axis=0), axis=1))])
        self.path_idx = 0
        self.path_off = np.zeros(2)
        self.line_lock = False

    # --- util frame
    @staticmethod
    def to_odom(pt, pose):
        x, y, yaw = pose
        return np.array([x, y]) + _rot(yaw) @ np.asarray(pt)

    @staticmethod
    def to_base(pt, pose):
        x, y, yaw = pose
        return _rot(-yaw) @ (np.asarray(pt) - np.array([x, y]))

    # --- hint peta
    def _hint(self, key):
        return None if not self.hints else self.hints.get(key)

    def _n_done(self):
        return max(len(self.passed), len(self.crossed))

    def _update_crossings(self, pose):
        xy = np.array(pose[:2], float)
        if self.hints and self.prev_xy is not None:
            for i, g in enumerate(self.hints.get("gates", [])):
                if i in self.crossed:
                    continue
                a0 = float((self.prev_xy - g["mid"]) @ g["normal"])
                a1 = float((xy - g["mid"]) @ g["normal"])
                if a0 < 0.0 <= a1:
                    v = xy - g["mid"]
                    lat = abs(float(g["normal"][0] * v[1] - g["normal"][1] * v[0]))
                    if lat < self.p.gate_cross_lat:
                        self.crossed.add(i)
        self.prev_xy = xy

    def _repel(self, carrot, keep):
        """Bola di koridor depan hidung robot: geser titik arah menjauh supaya roda/badan tidak menyenggolnya."""
        p = self.p
        push = 0.0
        for b in keep:
            if 0.03 < b.x < 0.22 and abs(b.y) < p.nose_half:
                d = p.nose_half - abs(b.y)
                if abs(b.y) >= 0.01:
                    side = -1.0 if b.y > 0 else 1.0
                else:                                           # tepat di depan: menjauh ke sisi yang benar
                    side = -1.0 if (b.color == "red") == (p.green_side == "right") else 1.0
                push += side * (d + 0.01) * (1.0 if b.x < 0.12 else 0.5)
        if push:
            carrot = carrot.copy()
            carrot[1] += max(-0.08, min(0.08, 2.0 * push))
        return carrot

    def _near_box(self, pt_odom):
        for key in ("green", "blue"):
            h = self._hint(key)
            if h is not None and np.linalg.norm(pt_odom - h) < self.p.tag_excl:
                return True
        return False

    def _gated_tags(self, tags, color, pose, key):
        """Kotak berwarna `color` yang belum dilewati; bila ada peta, harus dekat posisi petanya."""
        out = []
        h = self._hint(key)
        for tg in tags:
            if tg.color != color:
                continue
            to = self.to_odom((tg.x, tg.y), pose)
            if any(np.linalg.norm(to - m) < 0.15 for m in self.passed_tags):
                continue
            gate = self.p.tag_gate * (5.0 if key == "home" and self.path_s is not None else 1.0)   # odom boleh drift
            if h is not None and np.linalg.norm(to - h) > gate:
                continue
            out.append(tg)
        return sorted(out, key=lambda q: math.hypot(q.x, q.y))

    # --- inti
    def _pairs(self, balls, pose):
        p = self.p
        keep = []
        for b in balls:
            r = math.hypot(b.x, b.y)
            if not (p.min_range < r < p.max_range):
                continue
            bo = self.to_odom((b.x, b.y), pose)
            if any(np.linalg.norm(bo - m) < p.exclude_r for m in self.passed):
                continue
            if self._near_box(bo):                           # kotak biru/hijau terbaca sebagai bola
                continue
            keep.append(b)
        reds = [b for b in keep if b.color == "red"]
        greens = [b for b in keep if b.color == "green"]
        pairs = []
        for r in reds:
            for g in greens:
                d = np.array([g.x - r.x, g.y - r.y])
                sep = np.linalg.norm(d)
                if not (p.gate_min < sep < p.gate_max):
                    continue
                mid = np.array([(g.x + r.x) / 2, (g.y + r.y) / 2])
                if mid[0] < 0.03:
                    continue
                cross = mid[0] * d[1] - mid[1] * d[0]
                if cross * self.sgn < 0:                       # sisi warna salah
                    continue
                n = np.array([-d[1], d[0]]) / sep
                if self.sgn > 0:                               # hijau di kiri
                    n = -n
                pairs.append((np.linalg.norm(mid), mid, n, r, g))
        pairs.sort(key=lambda t: t[0])
        self.last_keep = keep
        return pairs, keep

    def step(self, balls, pose, t, tags=None, line=None):
        """-> (v, w, state)."""
        p = self.p
        if self.t0 is None:
            self.t0 = t
            self.start_xy = np.array(pose[:2], float)   # odom dimulai di kotak start
        if self.done:
            return 0.0, 0.0, "DONE"
        self._update_crossings(pose)
        if t < self.recover_until:                            # tertahan: mundur lurus sebentar
            return -0.07, 0.0, "RECOVER"
        if self.phase == "GATES" and self.hints and len(self.crossed) >= p.expected_gates:
            self.phase = "RETURN"                              # semua gerbang terhitung lewat odometri
            self.target = None
            self.coast_from = np.array(pose[:2], float)
        if self.phase == "RETURN":
            return self._return_step(tags or [], pose, t, line, balls)
        pairs, keep = self._pairs(balls, pose)
        mid_b = n_b = None
        if pairs or keep:
            self.search_since = None
        if self.target is not None and t - self.target["t"] > p.memory_s:
            self.target = None                                  # kedaluwarsa
        if self.target is not None:
            # tetap pada gerbang yang sedang dituju; perbarui bila terlihat lagi
            for _, mb, nb, _r, _g in pairs:
                mo = self.to_odom(mb, pose)
                if np.linalg.norm(self.target["mid"] - mo) < 0.15:
                    no = _rot(pose[2]) @ nb
                    no = no + self.target["n"]
                    self.target = dict(mid=0.5 * mo + 0.5 * self.target["mid"],
                                       n=no / np.linalg.norm(no), t=t)
                    self.state = "GATE"
                    break
            else:
                self.state = "GATE_MEM"
        elif pairs:
            _, mb, nb, _r, _g = pairs[0]
            # ada bola lajang yang jauh lebih dekat dari gerbang terdekat? (pasangannya belum terlihat)
            used = {id(b) for q in pairs for b in (q[3], q[4])}
            lone = [b for b in keep if id(b) not in used and b.x > 0.03]
            if lone and min(math.hypot(b.x, b.y) for b in lone) < 0.7 * pairs[0][0]:
                pairs = []
            else:
                self.target = dict(mid=self.to_odom(mb, pose), n=_rot(pose[2]) @ nb, t=t)
                self.state = "GATE"
        if self.target is not None:
            if self.last_tgt is None or np.linalg.norm(self.target["mid"] - self.last_tgt) > 0.15:
                self.last_tgt = self.target["mid"].copy()
                self.tgt_since = t
            elif t - self.tgt_since > p.stuck_s:                 # gerbang sama terlalu lama: kemungkinan tertahan
                self.recover_until = t + 1.5
                self.target = None
                self.last_tgt = None
                return -0.07, 0.0, "RECOVER"
        else:
            self.last_tgt = None
        if self.target is not None:
            mid_b = self.to_base(self.target["mid"], pose)
            n_b = _rot(-pose[2]) @ self.target["n"]

        if mid_b is not None and mid_b[0] < -p.pass_x:     # badan robot sudah melewati gerbang
            self.passed.append(self.target["mid"].copy())
            self.target = None
            self.coast_from = np.array(pose[:2])
            mid_b = None

        if mid_b is not None:
            along = -float(mid_b @ n_b)                    # posisi robot sepanjang normal (<0: sebelum gerbang)
            ld = min(max(0.6 * abs(along), 0.15), 0.4)
            s_c = min(along + ld, p.carrot_past)
            carrot = self._repel(mid_b + n_b * s_c, keep)
            e = math.atan2(carrot[1], carrot[0])
            w = max(-p.w_max, min(p.w_max, p.kp * e))
            v = p.v_max * (1 - 0.75 * min(abs(e) / 0.9, 1.0))
            if abs(e) > 1.2:
                v = 0.0
            if along > -p.gate_slow_dist:
                v *= p.gate_slow
            return v, w, self.state

        # satu bola saja: jaga bola di sisi yang benar
        near = [b for b in keep if b.x > 0.03 and math.hypot(b.x, b.y) < 0.8]
        if near:
            b = min(near, key=lambda q: math.hypot(q.x, q.y))
            u = np.array([b.x, b.y]) / math.hypot(b.x, b.y)
            left = np.array([-u[1], u[0]])
            on_left = (b.color == "red") == (self.p.green_side == "right")
            P = np.array([b.x, b.y]) + (-0.09 if on_left else 0.09) * left
            e = math.atan2(P[1], P[0])
            w = max(-p.w_max, min(p.w_max, p.kp * e))
            v = 0.6 * p.v_max * (1 - 0.75 * min(abs(e) / 0.9, 1.0))
            return v, w, "SINGLE"

        # lanjut lurus sesaat setelah lewat gerbang
        if self.coast_from is not None:
            if np.linalg.norm(np.array(pose[:2]) - self.coast_from) < p.coast_dist:
                return 0.6 * p.v_max, 0.0, "COAST"
            self.coast_from = None
        if self._n_done() >= p.expected_gates:
            self.phase = "RETURN"
            return self._return_step(tags or [], pose, t, line, balls)
        if self._n_done() == 0 and t - self.t0 < 1.5:               # awal: maju lurus dulu
            return 0.06, 0.0, "SEARCH"
        if self.search_since is None:
            self.search_since = t
        blue_seen = bool(self._gated_tags(tags or [], "blue", pose, "blue"))
        if self._n_done() >= p.min_gates_done and (blue_seen or t - self.search_since > p.finish_s):
            self.phase = "RETURN"                              # semua gerbang selesai -> kembali ke start
            return self._return_step(tags or [], pose, t, balls=balls)
        w = p.search_w * (1.0 if p.green_side == "right" else -1.0)
        return 0.02, w, "SEARCH"

    # ---------------------------------------------------------------- fase KEMBALI
    def _pursuit(self, P, v_scale):
        p = self.p
        e = math.atan2(P[1], P[0])
        w = max(-p.w_max, min(p.w_max, p.kp * e))
        v = v_scale * p.v_max * (1 - 0.75 * min(abs(e) / 0.9, 1.0))
        if abs(e) > 1.2:
            v = 0.0
        return v, w

    def wants_line(self):
        return (self.p.use_line_correction and self.phase == "RETURN"
                and self.stage == "HOME" and self.path_s is not None)

    def _track_line(self, line, pose, hp):
        """Garis hitam terlihat kamera -> geser jalur peta supaya menempel (tahan drift odom)."""
        p = self.p
        if line is None or len(line) < 8:
            return
        xy = np.array(pose[:2], float)
        P = xy + np.asarray(line) @ _rot(pose[2]).T
        C = hp + self.path_off
        D = np.linalg.norm(P[:, None, :] - C[None, :, :], axis=2)
        i = D.argmin(axis=1)
        gate = p.line_gate if self.line_lock else p.line_gate_acq
        ok = (D[np.arange(len(P)), i] < gate) & (i >= self.path_idx - 3)
        if ok.sum() < 8:
            return
        i, P = i[ok], P[ok]
        tan = C[np.minimum(i + 1, len(C) - 1)] - C[np.maximum(i - 1, 0)]
        tan /= np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-9)
        nrm = np.stack([-tan[:, 1], tan[:, 0]], axis=1)
        lat = np.einsum("ij,ij->i", P - C[i], nrm)
        k = int(np.argmin(np.abs(lat - np.median(lat))))
        self.path_off = self.path_off + p.line_gain * float(np.median(lat)) * nrm[k]
        self.line_lock = True

    def _capture_step(self, color, T, seen, t):
        """Dekati kotak sampai cap_dist -> berhenti -> putar menghadap pusat kotak -> diam -> minta capture."""
        p = self.p
        dist = float(np.hypot(*T))
        e = math.atan2(T[1], T[0])
        if self.cap_phase is None:
            if dist > p.cap_dist:                                 # mendekat lurus ke kotak, melambat di ujung
                v, w = self._pursuit(T, 0.7)
                v *= min(1.0, 0.3 + (dist - p.cap_dist) / 0.15)
                return v, w, f"TAG_{color}"
            self.cap_phase, self.cap_t0 = "ALIGN", t
        if self.cap_phase == "ALIGN":
            if abs(e) < p.cap_tol or t - self.cap_t0 > p.cap_timeout:
                self.cap_phase, self.cap_t = "SETTLE", t
                return 0.0, 0.0, f"CAP_SETTLE_{color}"
            w = max(-0.9, min(0.9, p.kp * e))
            if abs(w) < p.cap_w_min:
                w = math.copysign(p.cap_w_min, e)
            return 0.0, w, f"CAP_ALIGN_{color}"
        if self.cap_phase == "SETTLE":
            if abs(e) > 2 * p.cap_tol and t - self.cap_t0 <= p.cap_timeout:
                self.cap_phase = "ALIGN"                           # bergeser saat berhenti -> hadapkan lagi
                return 0.0, 0.0, f"CAP_ALIGN_{color}"
            if t - self.cap_t < p.cap_settle:
                return 0.0, 0.0, f"CAP_SETTLE_{color}"
            self.capture_req, self.cap_phase, self.cap_t = color, "WAIT", t
            self.cap_seen = seen
            return 0.0, 0.0, f"CAPTURE_{color}"
        if t - self.cap_t > 1.0:                                  # node tidak menjawab: lanjut saja
            self.capture_ack()
        return 0.0, 0.0, f"CAPTURE_{color}"

    def _home_final_step(self, pose, balls=None):
        """Pendekatan akhir ke pusat kotak start tanpa bergantung pada garis lantai.

        Posisi `home` dari peta menjadi target absolut. Saat bearing masih besar,
        robot harus berputar di tempat agar tidak membuat lintasan melengkung
        keluar arena. Setelah sejajar, robot maju perlahan dan mengurangi
        kecepatannya saat mendekati pusat target.
        """
        p = self.p
        target_odom = self._hint("home")
        if target_odom is None:
            target_odom = self.start_xy
        target = self.to_base(target_odom, pose)
        dist = float(np.linalg.norm(target))
        if dist <= p.home_tol:
            self.done = True
            return 0.0, 0.0, "DONE"

        e = math.atan2(float(target[1]), float(target[0]))
        if abs(e) > p.home_align_tol:
            w = max(-p.w_max, min(p.w_max, p.kp * e))
            if abs(w) < p.home_w_min:
                w = math.copysign(p.home_w_min, e)
            return 0.0, w, "HOME_FINAL"

        target = self._repel(target, balls or [])
        e = math.atan2(float(target[1]), float(target[0]))
        w = max(-p.w_max, min(p.w_max, p.kp * e))
        v = min(p.home_v_max, 0.35 * dist)
        if abs(e) > 0.12:
            v *= 0.5
        return v, w, "HOME_FINAL"

    def _return_step(self, tags, pose, t, line=None, balls=None):
        """Biru: robot lewat di sisi KANAN tag (area kiri) / kiri (area kanan). Hijau: kebalikannya.
        Lalu menuju kotak biru start dan berhenti di tengahnya."""
        p = self.p
        kb = -1.0 if p.green_side == "right" else 1.0      # biru: titik arah di (kb * kiri) dari tag
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        xy = np.array(pose[:2])

        if self.coast_from is not None:                           # lurus sebentar setelah gerbang terakhir
            if np.linalg.norm(xy - self.coast_from) < p.coast_dist:
                return 0.6 * p.v_max, 0.0, "RET_COAST0"
            self.coast_from = None

        if self.stage in ("BLUE", "GREEN"):
            color = "blue" if self.stage == "BLUE" else "green"
            k = kb if color == "blue" else -kb
            cands = self._gated_tags(tags, color, pose, color)
            hint = self._hint(color)
            if hint is not None:
                # Box sekarang memiliki tinggi 3D. Pusat blob kamera berasal dari
                # sisi/permukaan atas box, sedangkan _ground() menganggap z=0.
                # Karena posisi box sudah diketahui dari layout, gunakan map sebagai
                # target navigasi dan pakai cands hanya sebagai konfirmasi visual.
                self.ret_target = dict(pos=hint.copy(), t=t)
            elif cands:
                pos = self.to_odom((cands[0].x, cands[0].y), pose)
                if self.ret_target is not None:
                    pos = 0.5 * pos + 0.5 * self.ret_target["pos"]
                self.ret_target = dict(pos=pos, t=t)
            elif self.ret_target is None or (hint is None and t - self.ret_target["t"] > p.memory_s):
                self.ret_target = None
                w = p.search_w * (1.0 if p.green_side == "right" else -1.0)
                return 0.02, w, f"RET_SEARCH_{color}"
            T = self.to_base(self.ret_target["pos"], pose)
            if color not in self.captured:                        # berhenti, hadap kotak, capture dulu
                return self._capture_step(color, T, bool(cands), t)

            # Setelah capture, buat jalur dua tahap: keluar dulu ke sisi box yang
            # sudah di-inflate dengan footprint robot, kemudian lewati box sampai
            # benar-benar berada di belakangnya. Ini mencegah diagonal langsung
            # menuju target berikutnya memotong collision box.
            center = self.ret_target["pos"]
            if self.tag_bypass is None or self.tag_bypass["color"] != color:
                approach = center - xy
                n = float(np.linalg.norm(approach))
                if n < 1e-6:
                    approach = heading.copy()
                    n = float(np.linalg.norm(approach))
                approach /= n
                left = np.array([-approach[1], approach[0]])
                side = k * left
                offset = max(p.tag_off, p.tag_half_width + p.robot_half_width + p.tag_clearance)
                self.tag_bypass = {
                    "color": color,
                    "center": center.copy(),
                    "approach": approach,
                    "side": side,
                    "offset": offset,
                    "phase": "OFFSET",
                }

            bypass = self.tag_bypass
            side_target = bypass["center"] + bypass["side"] * bypass["offset"]
            if bypass["phase"] == "OFFSET":
                P = self.to_base(side_target, pose)
                if float(np.linalg.norm(P)) <= 0.035:
                    bypass["phase"] = "CROSS"
                else:
                    v, w = self._pursuit(P, 0.7)
                    return v, w, f"TAG_{color}_BYPASS"

            # Target ini berada di sisi seberang box, tetap pada jarak lateral
            # aman. Setelah tercapai box dianggap sudah dilewati.
            cross_target = (bypass["center"] + bypass["approach"] * p.tag_pass_ahead
                            + bypass["side"] * bypass["offset"])
            P = self.to_base(cross_target, pose)
            progress = float(np.dot(xy - bypass["center"], bypass["approach"]))
            if progress >= p.tag_pass_ahead - 0.035 or float(np.linalg.norm(P)) <= 0.04:
                self.passed_tags.append(bypass["center"].copy())
                self.ret_target = None
                self.tag_bypass = None
                next_stage = "GREEN" if self.stage == "BLUE" else "HOME"
                if next_stage == "HOME":
                    # Setelah box hijau aman dilewati, ganti kurva marka lama
                    # dengan jalur lurus dari posisi aktual robot ke start.
                    self._start_straight_home_path(xy)
                self.stage = next_stage
                return 0.6 * p.v_max, 0.0, "RET_COAST"
            v, w = self._pursuit(P, 0.8)
            return v, w, f"TAG_{color}_BYPASS"

        # stage HOME: ikuti jalur virtual dari kotak hijau ke kotak biru start,
        # lalu berhenti di tengahnya; marka lantai tidak diperlukan.
        cands = self._gated_tags(tags, "blue", pose, "home")
        if self.path_s is not None:
            hp = self.hints["home_path"]
            n = len(hp)
            j = min(range(self.path_idx, min(n, self.path_idx + 30)), key=lambda i: float(np.linalg.norm(hp[i] - xy)))
            self.path_idx = j
            self._track_line(line, pose, hp)
            if self.path_s[-1] - self.path_s[j] > p.path_end:
                k = int(np.searchsorted(self.path_s, self.path_s[j] + p.path_look))
                P = self.to_base(hp[min(k, n - 1)] + self.path_off, pose)
                P = self._repel(P, balls or [])
                v, w = self._pursuit(P, 0.8)
                return v, w, "HOME_PATH"
        if cands:                                                # pastikan tag start terlihat sebelum pendekatan pusat
            self.home_seen = True
        if cands or self.home_seen:
            return self._home_final_step(pose, balls)
        if self.path_s is not None:                              # kotak belum terlihat: peta/pose
            home_b = self.to_base(self.start_xy, pose)
            if float(np.hypot(*home_b)) < p.home_tol:
                w = p.search_w * (1.0 if p.green_side == "right" else -1.0)
                return 0.0, w, "HOME_SEARCH"
            home_b = self._repel(home_b, balls or [])
            v, w = self._pursuit(home_b, 0.4)
            return v, w, "HOME_ODOM"
        home_b = self.to_base(self.start_xy, pose)
        d = float(np.hypot(*home_b))
        if d < p.home_tol:
            w = p.search_w * (1.0 if p.green_side == "right" else -1.0)
            return 0.0, w, "HOME_SEARCH"
        home_b = self._repel(home_b, balls or [])
        v, w = self._pursuit(home_b, 0.9 if d > 0.5 else 0.5)
        return v, w, "HOME_ODOM"
