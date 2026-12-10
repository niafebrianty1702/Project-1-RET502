#!/usr/bin/env python3
"""Encoder roda virtual. Robot ferrari_bot tidak punya sensor encoder terpisah di Gazebo: sudut kedua roda penggerak
datang dari plugin JointStatePublisher (/joint_states). Node ini mengubahnya menjadi keluaran ala encoder asli:

  /encoder/ticks  std_msgs/Int64MultiArray    data = [tick_kiri, tick_kanan]  (relatif terhadap posisi awal, bisa negatif)
  /encoder/rpm    std_msgs/Float32MultiArray  data = [rpm_kiri,  rpm_kanan]

Jalankan sendiri:  ros2 run robot_sim_v6 encoder --ros-args -p use_sim_time:=true
Parameter: ticks_per_rev (default 1320, sama dengan monitor), left_joint, right_joint, rate_hz."""
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Int64MultiArray

from . import encoder_core as ec


class Encoder(Node):
    def __init__(self):
        super().__init__("encoder")
        dyn = ParameterDescriptor(dynamic_typing=True)   # angka int/float dari command line sama-sama diterima
        self.tpr = float(self.declare_parameter("ticks_per_rev", 1320.0, dyn).value)
        self.left = str(self.declare_parameter("left_joint", "left_wheel_joint").value)
        self.right = str(self.declare_parameter("right_joint", "right_wheel_joint").value)
        rate = float(self.declare_parameter("rate_hz", 20.0, dyn).value)
        self.pos0 = {}
        self.pos = {}
        self.vel = {}
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.pub_t = self.create_publisher(Int64MultiArray, "/encoder/ticks", 10)
        self.pub_r = self.create_publisher(Float32MultiArray, "/encoder/rpm", 10)
        self.create_timer(1.0 / max(rate, 1.0), self.publish)
        self.get_logger().info(f"encoder siap: {self.left}/{self.right}, {self.tpr:.0f} tick/putaran")

    def on_js(self, m):
        vel = list(m.velocity) if m.velocity else [0.0] * len(m.name)
        for n, p, v in zip(m.name, m.position, vel):
            if n in (self.left, self.right):
                self.pos0.setdefault(n, p)
                self.pos[n] = p - self.pos0[n]
                self.vel[n] = v

    def publish(self):
        if not self.pos:
            return
        names = (self.left, self.right)
        t = Int64MultiArray()
        t.data = [ec.rad_to_ticks(self.pos.get(n, 0.0), self.tpr) for n in names]
        r = Float32MultiArray()
        r.data = [float(ec.rad_s_to_rpm(self.vel.get(n, 0.0))) for n in names]
        self.pub_t.publish(t)
        self.pub_r.publish(r)


def main():
    rclpy.init()
    rclpy.spin(Encoder())


if __name__ == "__main__":
    main()
