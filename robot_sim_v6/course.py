"""Data arena + rute (satuan meter).

Koordinat lokal (u, v) untuk sisi KIRI: u 0..30 (kiri->kanan), v 0..30 (bawah->atas).
Sisi KANAN = cermin sisi kiri terhadap x = 0.
Koordinat dunia: kiri  x = u-30, y = v-15 ; kanan x = 30-u, y = v-15.
"""
import math

BALL_R = 0.25
WALL_H, WALL_T = 1.2, 0.3

# ((hijau u,v), (merah u,v)) -> hijau di luar loop, merah di dalam loop
PAIRS = [
    *[((x, 24.0), (x, 22.0)) for x in (12.5, 14.5, 16.5, 18.5)],   # baris atas
    ((3.7, 18.7), (5.5, 17.9)), ((2.2, 15.1), (4.2, 15.1)), ((1.9, 12.0), (3.9, 12.0)),  # kiri
    ((26.7, 15.9), (24.7, 15.9)), ((25.4, 13.1), (23.4, 13.1)), ((26.4, 9.8), (24.4, 9.8)),  # kanan (berkelok)
]

# titik tengah rute (dilalui robot), P0 = posisi start
ROUTE = [
    (25.7, 2.2), (25.5, 6.5), (25.4, 9.8), (24.4, 13.1), (25.7, 15.9), (25.5, 19.0),
    (23.8, 21.8), (21.0, 23.0), (18.5, 23.0), (16.5, 23.0), (14.5, 23.0), (12.5, 23.0),
    (9.5, 22.6), (6.5, 20.8), (4.6, 18.3), (3.2, 15.1), (2.9, 12.0), (3.0, 8.5),
    (3.8, 6.0), (5.2, 4.7), (6.8, 3.85), (8.5, 3.2), (12.4, 2.5), (16.0, 1.9), (20.0, 1.7),
    (21.6, 2.1), (22.4, 2.3),     # berhenti di depan 3 bola biru
]
START = ROUTE[0]
START_YAW = math.pi / 2          # menghadap +y (atas)
BLUE_BALL_R = BALL_R
BOX_SIZE = (0.8, 0.5, 0.5)       # kotak objek biru/hijau (untuk UAS: ditangkap)
BOX_ALONG = 1.1                  # geser sepanjang rute: biru agak ke kiri (mundur), hijau agak ke kanan (maju)
BOX_OFFSET = 1.0                 # jarak tiap kotak dari garis rute (rute lewat di sela-selanya)
BLUE_BALLS = [(24.65, 1.65), (24.65, 2.4), (24.65, 3.15)]   # 3 bola biru menempel di dinding kiri gubuk
PAD = (25.7, 2.3, 1.5, 2.0)      # lantai papan di dalam gubuk (u, v, lebar, panjang)
# Gubuk start (terbuka di sisi depan/atas): dinding (u, v, lebar_u, panjang_v), tinggi 1.0 m
HUT_H = 1.0
HUT_WALLS = [(24.95, 2.3, 0.1, 2.0), (26.45, 2.3, 0.1, 2.0), (25.7, 1.35, 1.6, 0.1)]
HUT_ROOF = (25.7, 2.3, 2.4)      # pusat u, v dan panjang atap (sepanjang v)

# (cx, cy, sx, sy) dunia
WALLS = [(0, 15.15, 60.6, WALL_T), (0, -15.15, 60.6, WALL_T),
         (30.15, 0, WALL_T, 30.0), (-30.15, 0, WALL_T, 30.0), (0, 0, WALL_T, 30.0)]
# (cx, cy, radius, tinggi)
TOWERS = [(sx * 30.15, sy * 15.15, 1.6, 3.5) for sx in (-1, 1) for sy in (-1, 1)]
STATUE = (0.0, 0.0)              # ornamen patung manusia di tengah map


def world_xy(u, v, side="left"):
    return ((u - 30.0) if side == "left" else (30.0 - u)), v - 15.0


def route_world(side="left"):
    return [world_xy(u, v, side) for u, v in ROUTE]


def balls(side="left"):
    out = []
    for g, r in PAIRS:
        out.append((*world_xy(*g, side), "green"))
        out.append((*world_xy(*r, side), "red"))
    return out


def hut_walls(side="left"):
    return [(*world_xy(u, v, side), su, sv) for u, v, su, sv in HUT_WALLS]


ROAD_W = 2.8                     # lebar jalan aspal (m), menutupi pasangan bola kiri-kanan rute
ROAD_EXTRA = [(22.4, 2.3), (24.3, 2.3)]   # aspal lanjutan menuju gubuk start


def road_points(side="left"):
    """Titik tengah jalan aspal (dunia) = rute halus + lanjutan ke gubuk."""
    pts = catmull_rom(route_world(side), step=0.3)
    ext = [world_xy(u, v, side) for u, v in ROAD_EXTRA]
    for a, b in zip(ext[:-1], ext[1:]):
        n = max(1, int(math.dist(a, b) / 0.3))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return pts


def blue_balls(side="left"):
    return [world_xy(u, v, side) for u, v in BLUE_BALLS]


def catmull_rom(points, step=0.2, alpha=0.5):
    """Spline centripetal Catmull-Rom -> rute halus."""
    pts = [points[0]] + list(points) + [points[-1]]
    out = []
    for i in range(1, len(pts) - 2):
        p0, p1, p2, p3 = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
        t0 = 0.0
        t1 = t0 + max(math.dist(p0, p1), 1e-6) ** alpha
        t2 = t1 + max(math.dist(p1, p2), 1e-6) ** alpha
        t3 = t2 + max(math.dist(p2, p3), 1e-6) ** alpha
        n = max(2, int(math.dist(p1, p2) / step))
        for k in range(n):
            t = t1 + (t2 - t1) * k / n

            def lerp(a, b, ta, tb):
                return tuple(((tb - t) * a[j] + (t - ta) * b[j]) / (tb - ta) for j in range(2))
            a1, a2, a3 = lerp(p0, p1, t0, t1), lerp(p1, p2, t1, t2), lerp(p2, p3, t2, t3)
            b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
            out.append(lerp(b1, b2, t1, t2))
    out.append(tuple(points[-1]))
    return out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pursuit_cmd(route, idx, x, y, yaw, speed=0.5, look=0.9, w_max=1.5):
    """Pure pursuit. return (v, w, idx_baru, selesai)."""
    hi = min(idx + 40, len(route) - 1)
    idx = min(range(idx, hi + 1), key=lambda i: (route[i][0] - x) ** 2 + (route[i][1] - y) ** 2)
    if idx > len(route) // 2 and math.dist(route[-1], (x, y)) < 0.3:
        return 0.0, 0.0, idx, True
    tgt = route[-1]
    for i in range(idx, len(route)):
        if math.dist(route[i], (x, y)) >= look:
            tgt = route[i]
            break
    d = max(math.dist(tgt, (x, y)), 0.3)
    alpha = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
    v = speed * max(0.35, 1.0 - abs(alpha) / 1.0)
    if idx > len(route) // 2:     # melambat saat mendekati titik akhir
        v = min(v, max(0.15, 0.6 * math.dist(route[-1], (x, y))))
    w = max(-w_max, min(w_max, 2.0 * v * math.sin(alpha) / d))
    return v, w, idx, False


def _boxes(anchor=(6.8, 3.85)):
    """Kotak biru (di dalam loop) dan hijau (di luar loop) di kiri/kanan rute -> rute lewat di sela-selanya."""
    r = catmull_rom(ROUTE)
    i = min(range(1, len(r) - 1), key=lambda k: math.dist(r[k], anchor))
    tx, ty = r[i + 1][0] - r[i - 1][0], r[i + 1][1] - r[i - 1][1]
    n = math.hypot(tx, ty)
    lx, ly = -ty / n, tx / n          # normal kiri arah jalan = sisi dalam loop (rute berlawanan jarak jarum jam)
    m = r[i]
    dx, dy = tx / n, ty / n
    return ((m[0] + BOX_OFFSET * lx - BOX_ALONG * dx, m[1] + BOX_OFFSET * ly - BOX_ALONG * dy),
            (m[0] - BOX_OFFSET * lx + BOX_ALONG * dx, m[1] - BOX_OFFSET * ly + BOX_ALONG * dy))


BLUE_BOX, GREEN_BOX = _boxes()
