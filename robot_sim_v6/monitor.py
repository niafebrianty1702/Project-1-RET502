#!/usr/bin/env python3
"""Monitor terminal: posisi sebenarnya (x,y,z) dari Gazebo, odometri roda + galatnya, IMU, encoder, /cmd_vel.
Jalankan:  ros2 run robot_sim_v6 monitor --ros-args -p use_sim_time:=true -p side:=left
Opsi: -p plain:=true (satu baris CSV per update) | -p csv_file:=log.csv (dashboard + simpan CSV)."""
import math
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

from . import course

TWO_PI = 2 * math.pi


def q_to_rpy(q):
    sr = 2 * (q.w * q.x + q.y * q.z)
    cr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    sy = 2 * (q.w * q.z + q.x * q.y)
    cy = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(sr, cr), math.asin(sp), math.atan2(sy, cy)


class Monitor(Node):
    def __init__(self):
        super().__init__("monitor")
        P = self.declare_parameter
        self.side = P("side", "left").value
        self.tpr = float(P("ticks_per_rev", 1320).value)
        self.plain = P("plain", False).value
        self.csv_path = P("csv_file", "").value
        self.model = P("model_name", "ferrari_bot").value
        rate = float(P("rate_hz", 5.0).value)
        self.x0, self.y0 = course.world_xy(*course.START, self.side)
        self.yaw0 = course.START_YAW

        self.truth = None      # (x,y,z,roll,pitch,yaw) dunia
        self.odom = None       # (x,y,yaw,v,w) frame odom
        self.imu = None
        self.enc0, self.enc = None, {}
        self.vel = {}
        self.cmd = (0.0, 0.0)
        self.t_start, self.n = None, 0
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)

        self.create_subscription(TFMessage, f"/model/{self.model}/pose", self.on_truth, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Imu, "/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd", (m.linear.x, m.angular.z)), 10)
        self.csv = open(self.csv_path, "w") if self.csv_path else None
        header = "t,x,y,z,yaw_deg,odom_x,odom_y,odom_yaw_deg,err_xy,gyro_z,acc_x,acc_y,acc_z,imu_yaw_deg,tick_L,tick_R,v_cmd,w_cmd"
        if self.csv:
            self.csv.write(header + "\n")
        if self.plain:
            print(header, flush=True)
        self.create_timer(1.0 / rate, self.show)

    def on_truth(self, m):
        tr = None
        for t in m.transforms:
            if t.child_frame_id.split("::")[-1] == self.model:
                tr = t
        tr = tr or (m.transforms[0] if m.transforms else None)
        if tr is None:
            return
        p, q = tr.transform.translation, tr.transform.rotation
        r, pi, y = q_to_rpy(q)
        self.truth = (p.x, p.y, p.z, r, pi, y)

    def on_odom(self, m):
        o = m.pose.pose
        _, _, yaw = q_to_rpy(o.orientation)
        self.odom = (o.position.x, o.position.y, yaw, m.twist.twist.linear.x, m.twist.twist.angular.z)

    def on_imu(self, m):
        self.imu = m

    def on_js(self, m):
        for n, p, v in zip(m.name, m.position, m.velocity if m.velocity else [0.0] * len(m.name)):
            if n in ("left_wheel_joint", "right_wheel_joint"):
                if self.enc0 is None:
                    self.enc0 = {}
                self.enc0.setdefault(n, p)
                self.enc[n] = p - self.enc0[n]
                self.vel[n] = v

    def truth_xy(self):
        if self.truth:
            return self.truth
        try:   # cadangan kalau topik pose Gazebo belum masuk: dari TF (z tidak tersedia)
            t = self.tfbuf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            q = t.transform.rotation
            _, _, y = q_to_rpy(q)
            return (t.transform.translation.x, t.transform.translation.y, float("nan"), 0.0, 0.0, y)
        except Exception:
            return None

    def odom_in_map(self):
        if not self.odom:
            return None
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        o = self.odom
        return (self.x0 + c * o[0] - s * o[1], self.y0 + s * o[0] + c * o[1], self.yaw0 + o[2])

    def show(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.t_start = self.t_start or now
        t = now - self.t_start
        tr, om = self.truth_xy(), self.odom_in_map()
        err = math.hypot(tr[0] - om[0], tr[1] - om[1]) if (tr and om) else float("nan")
        imu = self.imu
        if imu:
            rr, pp, yy = q_to_rpy(imu.orientation)
            g, a = imu.angular_velocity, imu.linear_acceleration
            iv = (g.x, g.y, g.z, a.x, a.y, a.z, math.degrees(rr), math.degrees(pp), math.degrees(yy))
        else:
            iv = (float("nan"),) * 9
        tl = round(self.enc.get("left_wheel_joint", 0.0) / TWO_PI * self.tpr)
        trr = round(self.enc.get("right_wheel_joint", 0.0) / TWO_PI * self.tpr)
        vl = self.vel.get("left_wheel_joint", 0.0) / TWO_PI * self.tpr
        vr = self.vel.get("right_wheel_joint", 0.0) / TWO_PI * self.tpr
        row = [t, *(tr[:3] if tr else (float("nan"),) * 3), math.degrees(tr[5]) if tr else float("nan"),
               *(om[:2] if om else (float("nan"),) * 2), math.degrees(om[2]) if om else float("nan"), err,
               iv[2], iv[3], iv[4], iv[5], iv[8], tl, trr, self.cmd[0], self.cmd[1]]
        if self.csv:
            self.csv.write(",".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in row) + "\n")
            self.csv.flush()
        if self.plain:
            print(",".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in row), flush=True)
            return
        f = lambda v, w=8, d=3: f"{v:{w}.{d}f}"
        L = ["\033[H\033[J=== robot_sim_v6 monitor  (t=%.1f s, Ctrl+C keluar) ===" % t]
        if tr:
            L.append("POSISI SEBENARNYA (Gazebo/map)  x=%s y=%s z=%s | roll=%s pitch=%s yaw=%s deg" % (
                f(tr[0]), f(tr[1]), f(tr[2]), f(math.degrees(tr[3]), 7, 1), f(math.degrees(tr[4]), 7, 1), f(math.degrees(tr[5]), 7, 1)))
            if self.truth is None:
                L.append("   (topik pose Gazebo belum masuk -> x,y dari TF, z tidak tersedia)")
        else:
            L.append("POSISI SEBENARNYA: belum ada data")
        if om:
            L.append("ODOMETRI RODA (dlm map)         x=%s y=%s            yaw=%s deg | galat xy=%s m" % (
                f(om[0]), f(om[1]), f(math.degrees(om[2]), 7, 1), f(err)))
            L.append("   kecepatan odom: v=%s m/s  w=%s rad/s" % (f(self.odom[3]), f(self.odom[4])))
        else:
            L.append("ODOMETRI RODA: belum ada data")
        if imu:
            L.append("IMU gyro  [rad/s]  x=%s y=%s z=%s" % (f(iv[0], 8, 4), f(iv[1], 8, 4), f(iv[2], 8, 4)))
            L.append("IMU accel [m/s^2]  x=%s y=%s z=%s" % (f(iv[3], 8, 3), f(iv[4], 8, 3), f(iv[5], 8, 3)))
            L.append("IMU orientasi      roll=%s pitch=%s yaw=%s deg" % (f(iv[6], 7, 1), f(iv[7], 7, 1), f(iv[8], 7, 1)))
        else:
            L.append("IMU: belum ada data (cek bridge /imu)")
        L.append("ENCODER  kiri: %7d tick (%8.1f tick/s) | kanan: %7d tick (%8.1f tick/s)  [%d tick/putaran]" % (tl, vl, trr, vr, int(self.tpr)))
        L.append("PERINTAH /cmd_vel   v=%s m/s  w=%s rad/s" % (f(self.cmd[0]), f(self.cmd[1])))
        sys.stdout.write("\n".join(L) + "\n")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
