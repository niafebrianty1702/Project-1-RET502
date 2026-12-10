"""Deteksi objek berbasis warna+bentuk dan proyeksi piksel -> lantai.
Murni numpy/OpenCV (tanpa ROS) supaya bisa dites di PC biasa."""
import math
from dataclasses import dataclass

import cv2
import numpy as np

# Rentang HSV OpenCV (H 0-179), dihitung dari warna di gen_world.py:
#   bola hijau (0.1,0.85,0.1) H=60 S=224 | kotak hijau 'bgreen' (0.2,0.7,0.3) H=66 S=182
#   latar kerikil abu-abu (tidak masuk threshold hijau).
# Kalau render Gazebo-mu menggeser warna, jalankan `ros2 run robot_sim_v6 hsv_probe` lalu ubah di config/detect.yaml.
DEFAULT_HSV = {
    "green": [((35, 60, 35), (30, 255, 255))],     # bola hijau, toleransi hue diperlebar
    "gbox": [((63, 125, 35), (78, 255, 255))],      # kotak hijau, toleransi render Gazebo
    "red": [((0, 150, 35), (6, 255, 255)), ((174, 150, 35), (179, 255, 255))],
    "blue": [((108, 150, 35), (118, 255, 255))],    # bola biru & kotak biru
}
# Prior dari isi map: merah & hijau-terang = bola, hijau-gelap(gbox) = kotak, biru = bisa keduanya (dibedakan bentuk)
BALL_ONLY = {"red", "green"}
BOX_ONLY = {"gbox"}
DISPLAY = {"gbox": "green"}

BGR = {"green": (0, 200, 0), "gbox": (0, 200, 0), "red": (0, 0, 230), "blue": (230, 80, 0)}


@dataclass
class Det:
    label: str      # "ball" | "box" | "unknown"
    color: str
    u: float        # pusat bbox (piksel)
    v: float
    x1: int
    y1: int
    x2: int
    y2: int
    area: float
    touches_border: bool


def parse_hsv(values):
    """[Hlo,Slo,Vlo,Hhi,Shi,Vhi, ...(boleh beberapa rentang)] -> [((lo),(hi)), ...]; None kalau kosong/tidak valid.
    Angka int/float/bytes dari parameter ROS sama-sama diterima."""
    try:
        v = [int(round(float(x if not isinstance(x, bytes) else x[0]))) for x in values]
    except (TypeError, ValueError):
        return None
    if not v or len(v) % 6:
        return None
    if any(not 0 <= x <= 255 for x in v):
        return None
    return [(tuple(v[i:i + 3]), tuple(v[i + 3:i + 6])) for i in range(0, len(v), 6)]


def classify_shape(contour, w, h, color):
    """Bola: kontur bulat (banyak sudut, isi bbox ~0.785). Kotak: sedikit sudut / isi bbox besar."""
    area = cv2.contourArea(contour)
    per = cv2.arcLength(contour, True)
    fill = area / float(max(w * h, 1))
    circ = 4 * math.pi * area / (per * per + 1e-9)
    verts = len(cv2.approxPolyDP(contour, 0.025 * per, True))
    ar = w / float(max(h, 1))
    if color in BALL_ONLY:
        return "ball"
    if color in BOX_ONLY:
        return "box"
    if fill >= 0.88 or verts <= 6:
        return "box"
    if circ > 0.75 and verts >= 7 and 0.6 < ar < 1.7 and 0.65 < fill < 0.88:
        return "ball"
    return "unknown"


def detect(bgr, hsv_ranges=None, min_area=120):
    hsv_ranges = hsv_ranges or DEFAULT_HSV
    H, W = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    out = []
    for color, rngs in hsv_ranges.items():
        mask = np.zeros((H, W), np.uint8)
        for lo, hi in rngs:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            border = x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1
            label = classify_shape(c, w, h, color)
            out.append(Det(label, DISPLAY.get(color, color), x + w / 2.0, y + h / 2.0, x, y, x + w, y + h, area, border))
    return out


def annotate(bgr, dets, ranges=None):
    img = bgr.copy()
    for i, d in enumerate(dets):
        col = BGR.get(d.color, (255, 255, 255))
        cv2.rectangle(img, (d.x1, d.y1), (d.x2, d.y2), col, 2)
        txt = f"{d.label} ({d.color})"
        if ranges and ranges.get(i) is not None:
            txt += f" {ranges[i]:.1f}m"
        ty = d.y1 - 6 if d.y1 > 18 else d.y2 + 16
        cv2.putText(img, txt, (d.x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (d.x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def quat_to_R(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def intrinsics(width, height, hfov_rad):
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return fx, fx, width / 2.0, height / 2.0


def pixel_to_ground(u, v, K, R, t, z0=0.0, optical=False):
    """Sinar kamera lewat piksel (u,v) dipotongkan ke bidang z=z0 (frame dunia).
    R,t = pose frame kamera di frame dunia. optical=False: sumbu x kamera ke depan (konvensi link Gazebo)."""
    fx, fy, cx, cy = K
    a, b = (u - cx) / fx, (v - cy) / fy
    d = np.array([a, b, 1.0]) if optical else np.array([1.0, -a, -b])
    rw = R @ d
    if abs(rw[2]) < 1e-6:
        return None
    s = (z0 - t[2]) / rw[2]
    if s <= 0:
        return None
    return t + s * rw


def project_by_size(u, v, h_px, real_h, K, R, t, optical=False):
    """Posisi 3D objek di frame dunia dari tinggi bbox (piksel) dan tinggi asli objek (m).
    Kedalaman Zc = f * H / h_px, lalu titik = Zc * arah-sinar. Kembalikan (titik_dunia, jarak_mendatar_dari_kamera)."""
    fx, fy, cx, cy = K
    Zc = fy * real_h / max(h_px, 1.0)
    a, b = (u - cx) / fx, (v - cy) / fy
    d = np.array([a, b, 1.0]) if optical else np.array([1.0, -a, -b])
    p_cam = Zc * d if optical else Zc * d
    pw = R @ p_cam + t
    return pw, float(np.linalg.norm(pw[:2] - t[:2]))


class ObjectMemory:
    """Ingat objek yang sudah dilihat; pengamatan berulang digabung jadi satu objek."""

    def __init__(self, assoc_dist=0.45, confirm_n=3):
        self.assoc = assoc_dist
        self.confirm_n = confirm_n
        self.items = []
        self._next = 1

    def update(self, label, color, x, y):
        best, bd = None, 1e9
        for it in self.items:
            if it["label"] == label and it["color"] == color:
                d = math.hypot(it["x"] - x, it["y"] - y)
                if d < bd:
                    best, bd = it, d
        if best is not None and bd < self.assoc:
            n = best["n"]
            best["x"] = (best["x"] * n + x) / (n + 1)
            best["y"] = (best["y"] * n + y) / (n + 1)
            best["n"] = n + 1
            return best, False
        it = {"id": self._next, "label": label, "color": color, "x": x, "y": y, "n": 1}
        self._next += 1
        self.items.append(it)
        return it, True

    def confirmed(self):
        return [it for it in self.items if it["n"] >= self.confirm_n]
