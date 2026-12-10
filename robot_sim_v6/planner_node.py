#!/usr/bin/env python3
"""Logic + path planning berbasis deteksi kamera.

Alur: /detect/objects (bola/kotak yang SUDAH dilihat kamera) -> grid rintangan -> A* (biaya naik dekat rintangan,
jadi jalur otomatis di tengah sela bola) -> pure pursuit -> /cmd_vel.
Tujuan (goal) berurutan diambil dari titik rute di course.py, dirapatkan tiap `goal_spacing` meter.
State: WAIT -> NAVIGATING -> (NO_PATH) -> DONE. Status teks di /detect/status."""
import json
import math

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from . import course
from . import planner_core as pc

WAIT, NAV, NOPATH, DONE = "WAIT", "NAVIGATING", "NO_PATH", "DONE"


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        P = self.declare_parameter
        self.side = P("side", "left").value
        self.world = P("world_frame", "map").value
        self.base = P("base_frame", "base_footprint").value
        self.speed = P("speed", 0.5).value
        self.w_max = P("w_max", 1.5).value
        self.look = P("lookahead", 0.9).value
        self.delay = P("start_delay", 3.0).value
        self.spacing = P("goal_spacing", 2.0).value
        self.reach = P("goal_reach", 0.7).value
        self.horizon = int(P("horizon_goals", 4).value)
        self.robot_r = P("robot_radius", 0.5).value       # jarak aman titik robot ke TEPI rintangan
        self.safe_d = P("safe_distance", 1.5).value
        self.weight = P("clearance_weight", 8.0).value
        self.res = P("resolution", 0.25).value
        self.replan_s = P("replan_period", 1.0).value
        self.use_prior = P("use_course_prior", False).value   # true = anggap semua bola/kotak sudah diketahui
        self.use_scan = P("use_scan_safety", False).value
        self.stop_d = P("scan_stop_distance", 0.75).value
        self.box_half = (course.BOX_SIZE[0] / 2 + 0.05, course.BOX_SIZE[1] / 2 + 0.05)
        cmd_topic = P("cmd_vel_topic", "/cmd_vel").value

        # arena sisi ini (dunia): kiri x -30..0, kanan x 0..30; y -15..15
        x0, x1 = (-30.15, 0.15) if self.side == "left" else (-0.15, 30.15)
        self.grid = pc.Grid(x0, x1, -15.15, 15.15, self.res)
        self.goals = pc.densify(course.route_world(self.side), self.spacing, course.catmull_rom)
        self.walls = [(x - su / 2, y - sv / 2, x + su / 2, y + sv / 2) for x, y, su, sv in course.hut_walls(self.side)]
        self.prior_c, self.prior_r = [], []
        if self.use_prior:
            for x, y, c in course.balls(self.side):
                self.prior_c.append((x, y, course.BALL_R))
            for x, y in course.blue_balls(self.side):
                self.prior_c.append((x, y, course.BLUE_BALL_R))
            for (u, v) in (course.BLUE_BOX, course.GREEN_BOX):
                x, y = course.world_xy(u, v, self.side)
                self.prior_r.append((x - self.box_half[0], y - self.box_half[1], x + self.box_half[0], y + self.box_half[1]))

        self.objs, self.gi, self.state = [], 1, WAIT
        self.path, self.front_min, self.sig, self.t0, self.done_logged = [], 99.0, None, None, False
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)

        self.create_subscription(String, "/detect/objects", self.on_objs, 1)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 1)
        if self.use_scan:
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.pub_path = self.create_publisher(Path, "/plan", 1)
        self.pub_cmd = self.create_publisher(Twist, cmd_topic, 10)
        self.pub_status = self.create_publisher(String, "/detect/status", 1)
        self.pub_map = self.create_publisher(OccupancyGrid, "/detect/costmap",
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.control)
        self.create_timer(self.replan_s, self.replan)
        self.get_logger().info(f"planner sisi {self.side}: {len(self.goals)} goal, prior={self.use_prior}")

    # ---------- input ----------
    def on_objs(self, m):
        try:
            self.objs = json.loads(m.data)
        except Exception:
            pass

    def on_goal(self, m):
        """Klik '2D Goal Pose' di RViz: robot menuju titik itu saja (menggantikan rute)."""
        self.goals = [self.pose()[:2] if self.pose() else (0.0, 0.0), (m.pose.position.x, m.pose.position.y)]
        self.gi, self.state, self.path, self.sig = 1, NAV, [], None
        self.get_logger().info(f"goal manual: ({m.pose.position.x:.2f}, {m.pose.position.y:.2f})")
        self.replan()

    def on_scan(self, s):
        a = np.array(s.ranges, float)
        ang = s.angle_min + np.arange(len(a)) * s.angle_increment
        ang = (ang + math.pi) % (2 * math.pi) - math.pi
        sel = a[(np.abs(ang) < math.radians(20)) & np.isfinite(a) & (a > s.range_min)]
        self.front_min = float(sel.min()) if sel.size else 99.0

    def pose(self):
        try:
            t = self.tfbuf.lookup_transform(self.world, self.base, rclpy.time.Time())
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw
        except Exception:
            return None

    # ---------- planning ----------
    def raw_grid(self):
        circ, rect = list(self.prior_c), list(self.prior_r) + list(self.walls)
        for o in self.objs:
            if o["label"] == "ball":
                circ.append((o["x"], o["y"], course.BALL_R))
            elif o["label"] == "box":
                hx, hy = self.box_half
                rect.append((o["x"] - hx, o["y"] - hy, o["x"] + hx, o["y"] + hy))
        return pc.build_raw(self.grid, circ, rect)

    def replan(self):
        if self.state not in (NAV, NOPATH):
            return
        p = self.pose()
        if p is None:
            return
        raw = self.raw_grid()
        self.publish_costmap(raw)
        # maju-kan goal yang sudah dicapai / terlewati
        while self.gi < len(self.goals) - 1 and math.dist(self.goals[self.gi], p[:2]) < self.reach:
            self.gi += 1
        # rantai A*: posisi robot -> goal_i -> goal_i+1 ... (maks `horizon` goal ke depan)
        full, cur = [], (p[0], p[1])
        last = min(len(self.goals), self.gi + self.horizon)
        for k in range(self.gi, last):
            seg, info = pc.plan(self.grid, raw, cur, self.goals[k], self.robot_r, self.safe_d, self.weight)
            if seg is None:
                if k == self.gi:
                    if self.state != NOPATH:
                        self.get_logger().warn(f"jalur ke goal {k}/{len(self.goals) - 1} tidak ketemu: {info}")
                    self.state, self.path = NOPATH, []
                    return
                break
            full += seg if not full else seg[1:]
            cur = seg[-1]
        self.state, self.path = NAV, full
        msg = Path()
        msg.header.frame_id, msg.header.stamp = self.world, self.get_clock().now().to_msg()
        for x, y in full:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.orientation.w = x, y, 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)

    def publish_costmap(self, raw):
        dist = pc.clearance(self.grid, raw)
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = self.world, self.get_clock().now().to_msg()
        g.info.resolution, g.info.width, g.info.height = self.grid.res, self.grid.w, self.grid.h
        g.info.origin.position.x, g.info.origin.position.y, g.info.origin.orientation.w = self.grid.xmin, self.grid.ymin, 1.0
        val = np.where(dist < self.robot_r, 100, np.clip((self.safe_d - dist) / self.safe_d * 60, 0, 60)).astype(np.int8)
        g.data = val.ravel().tolist()
        self.pub_map.publish(g)

    # ---------- kontrol ----------
    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        p = self.pose()
        if self.state == WAIT and p is not None:
            if self.t0 is None:
                self.t0 = now
            if now - self.t0 >= self.delay:
                self.state = NAV
                self.get_logger().info("mulai bernavigasi")
                self.replan()
        st = String()
        st.data = f"{self.state} goal {self.gi}/{len(self.goals) - 1} objek-terdeteksi:{len(self.objs)}"
        self.pub_status.publish(st)
        if self.state == WAIT:
            return
        if self.state == DONE and self.done_logged:
            return
        cmd = Twist()
        if self.state == NAV and p is not None and self.path:
            end = self.goals[-1]
            d_end = math.dist(end, p[:2])
            if self.gi >= len(self.goals) - 1 and d_end < 0.3:
                self.state, self.path = DONE, []
                self.get_logger().info("rute selesai")
            elif self.use_scan and self.front_min < self.stop_d:
                self.get_logger().warn("LiDAR: ada rintangan dekat di depan -> berhenti", throttle_duration_sec=2.0)
            else:
                v, w = pc.pure_pursuit(self.path, p, self.speed, self.look, self.w_max,
                                       slow_to=end if self.gi >= len(self.goals) - 1 else None)
                cmd.linear.x, cmd.angular.z = v, w
        self.pub_cmd.publish(cmd)
        if self.state == DONE:
            self.done_logged = True


def main():
    rclpy.init()
    rclpy.spin(Planner())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
