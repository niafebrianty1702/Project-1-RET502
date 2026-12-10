#!/usr/bin/env python3
"""Bantu kalibrasi warna: ambil satu frame kamera, simpan ke /tmp/frame.png, lalu cetak klaster warna dominan
(H S V dalam skala OpenCV). Cocokkan dengan rentang di config/detect.yaml.
Jalankan:  ros2 run robot_sim_v6 hsv_probe   (robot sebaiknya menghadap bola/kotak)"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .detector_node import img_to_bgr


class Probe(Node):
    def __init__(self):
        super().__init__("hsv_probe")
        self.create_subscription(Image, "/camera/image_raw", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        bgr = img_to_bgr(m)
        cv2.imwrite("/tmp/frame.png", bgr)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(np.float32)
        hsv = hsv[(hsv[:, 1] > 60) & (hsv[:, 2] > 30)]          # buang abu-abu/langit/gelap
        if len(hsv) < 50:
            print("hampir tidak ada piksel berwarna di frame ini")
        else:
            k = min(8, len(hsv))
            crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5)
            _, lab, cen = cv2.kmeans(hsv, k, None, crit, 3, cv2.KMEANS_PP_CENTERS)
            share = np.bincount(lab.ravel(), minlength=k) / len(hsv)
            print("frame disimpan di /tmp/frame.png. Klaster warna (H S V | porsi):")
            for i in np.argsort(-share):
                print("  H=%5.1f  S=%5.1f  V=%5.1f | %4.1f%%" % (*cen[i], 100 * share[i]))
            print("Harapan kasar: bola hijau H~60 S~224 | kotak hijau H~66 S~182 | rumput H~56 S~166 | merah H~0 | biru H~111")
        raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(Probe())
    except SystemExit:
        pass


if __name__ == "__main__":
    main()
