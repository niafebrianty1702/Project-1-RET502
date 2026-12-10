import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from . import course


class RouteFollower(Node):
    def __init__(self):
        super().__init__('route_follower')
        self.declare_parameter('side', 'left')
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('lookahead', 0.9)
        self.declare_parameter('start_delay', 3.0)
        side = self.get_parameter('side').value
        self.speed = self.get_parameter('speed').value
        self.look = self.get_parameter('lookahead').value
        self.delay = self.get_parameter('start_delay').value

        self.route = course.catmull_rom(course.route_world(side))
        self.x0, self.y0 = course.world_xy(*course.START, side)
        self.yaw0 = course.START_YAW
        self.idx, self.pose, self.t0, self.done = 0, None, None, False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/route', qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(0.05, self.loop)
        self.publish_path()
        self.get_logger().info(f'Rute sisi {side}: {len(self.route)} titik, menunggu odom...')

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'map'
        for x, y in self.route:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)

    def on_odom(self, m):
        o = m.pose.pose
        q = o.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        self.pose = (self.x0 + c * o.position.x - s * o.position.y,
                     self.y0 + s * o.position.x + c * o.position.y,
                     self.yaw0 + oyaw)

    def loop(self):
        if self.pose is None or self.done:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 < self.delay:
            return
        v, w, self.idx, fin = course.pursuit_cmd(self.route, self.idx, *self.pose,
                                                 speed=self.speed, look=self.look)
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd_pub.publish(t)
        if fin:
            self.done = True
            self.get_logger().info('Rute selesai, robot berhenti di start.')


def main():
    rclpy.init()
    rclpy.spin(RouteFollower())
    rclpy.shutdown()
