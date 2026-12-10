import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from . import course

COL = {'green': (0.1, 0.9, 0.1), 'red': (0.9, 0.1, 0.1), 'blue': (0.1, 0.3, 0.9),
       'wall': (0.65, 0.45, 0.25), 'stone': (0.6, 0.6, 0.62), 'gold': (0.85, 0.68, 0.15),
       'floor': (0.34, 0.34, 0.36), 'asphalt': (0.17, 0.17, 0.19), 'wood': (0.50, 0.34, 0.18), 'thatch': (0.78, 0.62, 0.25)}


class ArenaMarkers(Node):
    def __init__(self):
        super().__init__('arena_markers')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = self.create_publisher(MarkerArray, '/arena_markers', qos)
        arr, self.n = MarkerArray(), 0
        for side in ('left', 'right'):
            for x, y, c in course.balls(side):
                arr.markers.append(self.mk(Marker.SPHERE, x, y, 0.25, 0.5, 0.5, 0.5, c))
            for (u, v), c in ((course.BLUE_BOX, 'blue'), (course.GREEN_BOX, 'green')):
                x, y = course.world_xy(u, v, side)
                sx, sy, sz = course.BOX_SIZE
                arr.markers.append(self.mk(Marker.CUBE, x, y, sz / 2, sx, sy, sz, c))
            for u, v in course.BLUE_BALLS:
                x, y = course.world_xy(u, v, side)
                d = 2 * course.BLUE_BALL_R
                arr.markers.append(self.mk(Marker.SPHERE, x, y, course.BLUE_BALL_R, d, d, d, 'blue'))
        for cx, cy, sx, sy in course.WALLS:
            arr.markers.append(self.mk(Marker.CUBE, cx, cy, course.WALL_H / 2, sx, sy, course.WALL_H, 'wall'))
        for cx, cy, r, h in course.TOWERS:
            arr.markers.append(self.mk(Marker.CYLINDER, cx, cy, h / 2, 2 * r, 2 * r, h, 'stone'))
        arr.markers.append(self.mk(Marker.CUBE, 0, 0, -0.011, 60, 30, 0.02, 'floor'))
        for side in ('left', 'right'):
            m = self.mk(Marker.LINE_STRIP, 0, 0, 0.002, course.ROAD_W, 0, 0, 'asphalt')
            from geometry_msgs.msg import Point
            m.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in course.road_points(side)]
            arr.markers.append(m)
        for side in ('left', 'right'):
            for wx, wy, su, sv in course.hut_walls(side):
                arr.markers.append(self.mk(Marker.CUBE, wx, wy, course.HUT_H / 2, su, sv, course.HUT_H, 'wood'))
            rx, ry = course.world_xy(course.HUT_ROOF[0], course.HUT_ROOF[1], side)
            arr.markers.append(self.mk(Marker.CUBE, rx, ry, 1.4, 2.2, course.HUT_ROOF[2], 0.06, 'thatch'))
        sx0, sy0 = course.STATUE
        arr.markers.append(self.mk(Marker.CUBE, sx0, sy0, 0.4, 1.8, 1.8, 0.8, 'stone'))
        arr.markers.append(self.mk(Marker.CYLINDER, sx0, sy0, 2.2, 0.7, 0.7, 2.4, 'gold'))
        arr.markers.append(self.mk(Marker.SPHERE, sx0, sy0, 2.95, 0.44, 0.44, 0.44, 'gold'))
        pub.publish(arr)

    def mk(self, typ, x, y, z, sx, sy, sz, color):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, self.n = 'arena', self.n, self.n + 1
        m.type, m.action = typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.r, m.color.g, m.color.b = COL[color]
        m.color.a = 1.0
        return m


def main():
    rclpy.init()
    rclpy.spin(ArenaMarkers())
    rclpy.shutdown()
