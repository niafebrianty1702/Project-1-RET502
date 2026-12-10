#!/usr/bin/env python3
"""Node deteksi: /camera/image_raw -> gambar beranotasi (untuk panel Camera RViz),
posisi objek di frame dunia (TF), marker RViz, dan daftar objek terkonfirmasi (JSON)."""
import json
import math

import cv2
import numpy as np
import rclpy
import tf2_ros
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from . import course
from . import detect_core as dc

RGBA = {"green": (0.1, 0.9, 0.1), "red": (0.95, 0.1, 0.1), "blue": (0.15, 0.35, 0.95)}


def img_to_bgr(msg):
    ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f"encoding {msg.encoding} belum didukung")
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch) if ch > 1 else a
    if msg.encoding == "rgb8":
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if msg.encoding == "rgba8":
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    if msg.encoding == "bgra8":
        return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if msg.encoding == "mono8":
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    return a.copy()


def bgr_to_img(bgr, header):
    m = Image()
    m.header = header
    m.height, m.width = bgr.shape[:2]
    m.encoding = "bgr8"
    m.step = m.width * 3
    m.data = bgr.tobytes()
    return m


class Detector(Node):
    def __init__(self):
        super().__init__("detector")
        P = self.declare_parameter
        self.image_topic = P("image_topic", "/camera/image_raw").value
        self.world_frame = P("world_frame", "map").value
        self.camera_frame = P("camera_frame", "camera_link").value
        self.optical = P("camera_optical_convention", False).value
        self.hfov = math.radians(P("hfov_deg", 103.0).value)
        self.ball_radius = P("ball_radius", course.BALL_R).value
        self.ball_h = 2 * self.ball_radius                      # tinggi nyata bola
        self.box_h = P("box_height", course.BOX_SIZE[2]).value  # tinggi nyata kotak (m)
        self.box_push = P("box_push", 0.3).value                # geser dari muka kotak ke pusatnya
        self.max_range = P("max_range", 4.5).value
        self.min_range = P("min_range", 0.7).value
        self.min_area = P("min_area", 150).value
        self.every_n = int(P("every_n_frames", 2).value)
        self.assoc = P("assoc_dist", 0.5).value
        self.confirm_n = int(P("confirm_n", 3).value)
        # HSV [hlo,slo,vlo,hhi,shi,vhi] (boleh beberapa rentang berurutan). PENTING: default [] bisa dianggap "byte array" oleh rclpy,
        # sehingga nilai angka dari detect.yaml berpotensi ditolak dan node langsung mati. dynamic_typing=True mengatasinya;
        # try/except menjaga node tetap hidup (pakai HSV bawaan) kalau ada nilai yang salah.
        self.hsv = dict(dc.DEFAULT_HSV)
        for name in dc.DEFAULT_HSV:
            try:
                raw = list(self.declare_parameter("hsv_" + name, [], ParameterDescriptor(dynamic_typing=True)).value)
            except Exception as e:
                self.get_logger().warn(f"parameter hsv_{name} dilewati ({e}); pakai HSV bawaan")
                continue
            if not raw:
                continue
            rngs = dc.parse_hsv(raw)
            if rngs:
                self.hsv[name] = rngs
                self.get_logger().info(f"hsv_{name} dari config: {raw}")
            else:
                self.get_logger().warn(f"hsv_{name} tidak valid ({raw}); pakai HSV bawaan")

        self.mem = dc.ObjectMemory(self.assoc, self.confirm_n)
        self.K = None
        self.n = 0
        self.n_pub = 0
        self.last_dets = 0
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)

        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, "/detect/image_annotated", 1)
        self.pub_obj = self.create_publisher(String, "/detect/objects", 1)
        self.pub_mk = self.create_publisher(MarkerArray, "/detect/markers", 1)
        self.create_timer(0.5, self.publish_memory)
        self.create_timer(5.0, self.heartbeat)
        self.get_logger().info(f"detector siap: {self.image_topic}, frame dunia '{self.world_frame}', kamera '{self.camera_frame}'")

    def on_info(self, m):
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def cam_pose(self, stamp):
        for t in (Time.from_msg(stamp), Time()):
            try:
                tr = self.tfbuf.lookup_transform(self.world_frame, self.camera_frame, t, Duration(seconds=0.05))
                q, p = tr.transform.rotation, tr.transform.translation
                return dc.quat_to_R(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])
            except Exception:
                continue
        return None

    def on_image(self, msg):
        self.n += 1
        if self.n % self.every_n:
            return
        try:
            bgr = img_to_bgr(msg)
        except Exception as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        dets = dc.detect(bgr, self.hsv, self.min_area)
        K = self.K or dc.intrinsics(msg.width, msg.height, self.hfov)
        pose = self.cam_pose(msg.header.stamp)
        ranges = {}
        if pose is not None:
            R, t = pose
            for i, d in enumerate(dets):
                if d.label == "unknown" or d.touches_border:
                    continue
                h_px = float(d.y2 - d.y1)
                real_h = self.ball_h if d.label == "ball" else self.box_h
                pt, r = dc.project_by_size(d.u, d.v, h_px, real_h, K, R, t, self.optical)
                ranges[i] = r
                if r > self.max_range or r < self.min_range:
                    continue
                if d.label == "box":        # titik hasil ada di muka kotak -> geser ke pusat
                    u_dir = (pt[:2] - t[:2]) / max(r, 1e-6)
                    pt = pt.copy()
                    pt[:2] += self.box_push * u_dir
                it, new = self.mem.update(d.label, d.color, float(pt[0]), float(pt[1]))
                if new:
                    self.get_logger().info(f"objek baru: {d.label} {d.color} #{it['id']} di ({pt[0]:.2f}, {pt[1]:.2f})")
        else:
            self.get_logger().warn(f"TF {self.world_frame}->{self.camera_frame} belum ada", throttle_duration_sec=5.0)
        self.pub_img.publish(bgr_to_img(dc.annotate(bgr, dets, ranges), msg.header))
        self.n_pub += 1
        self.last_dets = len(dets)

    def heartbeat(self):
        """Tiap 5 detik: bukti detektor hidup. frame=0 -> kamera tidak mengirim gambar; tf=ya/tidak -> TF map->kamera."""
        tf_ok = self.cam_pose(self.get_clock().now().to_msg()) is not None
        self.get_logger().info(f"[hidup] frame masuk={self.n} diterbitkan={self.n_pub} deteksi terakhir={self.last_dets} "
                               f"terkonfirmasi={len(self.mem.confirmed())} TF={'ya' if tf_ok else 'BELUM'}")

    def publish_memory(self):
        conf = self.mem.confirmed()
        s = String()
        s.data = json.dumps(conf)
        self.pub_obj.publish(s)
        arr = MarkerArray()
        clr = Marker()
        clr.header.frame_id = self.world_frame
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)
        for it in conf:
            rgb = RGBA.get(it["color"], (1, 1, 1))
            m = Marker()
            m.header.frame_id = self.world_frame
            m.ns, m.id = "obj", it["id"]
            m.type = Marker.SPHERE if it["label"] == "ball" else Marker.CUBE
            m.pose.position.x, m.pose.position.y = it["x"], it["y"]
            if it["label"] == "ball":
                m.pose.position.z = self.ball_radius
                m.scale.x = m.scale.y = m.scale.z = 2.2 * self.ball_radius
            else:
                m.pose.position.z = course.BOX_SIZE[2] / 2
                m.scale.x, m.scale.y, m.scale.z = course.BOX_SIZE
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 0.85)
            arr.markers.append(m)
            t = Marker()
            t.header.frame_id = self.world_frame
            t.ns, t.id = "txt", it["id"]
            t.type = Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = it["x"], it["y"], 1.0
            t.scale.z = 0.35
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"{'bola' if it['label'] == 'ball' else 'kotak'} {it['color']} #{it['id']}"
            arr.markers.append(t)
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(Detector())


if __name__ == "__main__":
    main()
