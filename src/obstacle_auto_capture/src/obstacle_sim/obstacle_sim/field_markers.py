#!/usr/bin/env python3
"""Publikasi MarkerArray lapangan (bola hijau/merah, jalur, batas) untuk RViz, frame 'world'."""
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from obstacle_sim import field_layout as fl

COL = {"green": (0.0, 0.75, 0.1), "red": (0.9, 0.05, 0.05), "black": (0.05, 0.05, 0.05),
       "floor": (0.92, 0.92, 0.9)}


def _f(v):
    return float(v)


def _pt(x, y, z):
    p = Point()
    p.x = _f(x)
    p.y = _f(y)
    p.z = _f(z)
    return p


def _m(mid, ns, typ, rgb, a=1.0):
    m = Marker()
    m.header.frame_id = "world"
    m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
    m.color.r, m.color.g, m.color.b, m.color.a = (_f(rgb[0]), _f(rgb[1]), _f(rgb[2]), _f(a))
    m.pose.orientation.w = 1.0
    return m


class FieldMarkers(Node):
    def __init__(self):
        super().__init__("field_markers")
        self.declare_parameter("side", "left")
        self.side = self.get_parameter("side").value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, "field_markers", qos)
        self.create_timer(2.0, self.publish)
        self.publish()

    def publish(self):
        arr = MarkerArray()
        i = 0
        floor = _m(i, "lantai", Marker.CUBE, COL["floor"], 1.0)
        floor.pose.position.x = _f(fl.FIELD_W / 2)
        floor.pose.position.y = _f(1.5)
        floor.pose.position.z = _f(-0.01)
        floor.scale.x = _f(fl.FIELD_W)
        floor.scale.y = _f(fl.FIELD_H)
        floor.scale.z = _f(0.005)
        arr.markers.append(floor)
        for g in fl.gates(self.side):
            for key in ("green", "red"):
                i += 1
                m = _m(i, "bola", Marker.SPHERE, COL[key])
                m.pose.position.x = _f(g[key][0])
                m.pose.position.y = _f(g[key][1])
                m.pose.position.z = _f(fl.BALL_R)
                m.scale.x = m.scale.y = m.scale.z = _f(2 * fl.BALL_R)
                arr.markers.append(m)
            i += 1
            a = _m(i, "arah_gerbang", Marker.ARROW, (0.2, 0.4, 0.9), 0.8)
            p0 = _pt(g["mid"][0] - 0.08 * g["normal"][0], g["mid"][1] - 0.08 * g["normal"][1], 0.01)
            p1 = _pt(g["mid"][0] + 0.08 * g["normal"][0], g["mid"][1] + 0.08 * g["normal"][1], 0.01)
            a.points = [p0, p1]
            a.scale.x = _f(0.006)
            a.scale.y = _f(0.014)
            a.scale.z = _f(0.02)
            arr.markers.append(a)
            i += 1
            t = _m(i, "nama_gerbang", Marker.TEXT_VIEW_FACING, (0.1, 0.1, 0.1))
            t.pose.position.x = _f(g["mid"][0])
            t.pose.position.y = _f(g["mid"][1])
            t.pose.position.z = _f(0.09)
            t.scale.z = _f(0.05)
            t.text = g["name"]
            arr.markers.append(t)
        i += 1
        line = _m(i, "jalur", Marker.LINE_STRIP, COL["black"])
        line.scale.x = _f(0.012)
        line.points = [_pt(p[0], p[1], 0.003) for p in fl.path(self.side)]
        arr.markers.append(line)
        i += 1
        border = _m(i, "batas", Marker.LINE_STRIP, COL["black"])
        border.scale.x = _f(0.012)
        border.points = [_pt(x, y, 0.003) for x, y in
                         ((0, 0), (fl.FIELD_W, 0), (fl.FIELD_W, fl.FIELD_H),
                          (0, fl.FIELD_H), (0, 0))]
        arr.markers.append(border)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = FieldMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
