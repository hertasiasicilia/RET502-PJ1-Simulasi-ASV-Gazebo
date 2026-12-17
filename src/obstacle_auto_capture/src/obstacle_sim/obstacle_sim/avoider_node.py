#!/usr/bin/env python3
"""Node ROS 2: kamera -> deteksi bola -> /cmd_vel. Logika ada di avoider_core.py."""
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty, String

from obstacle_sim import field_layout as fl
from obstacle_sim.avoider_core import Avoider, Cam, Params, detect_balls, detect_line, detect_tags


def img_to_bgr(msg: Image):
    arr = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ("rgb8", "bgr8"):
        arr = arr.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else arr.copy()
    raise ValueError(f"encoding {msg.encoding} belum didukung")


def bgr_to_msg(img, header):
    m = Image()
    m.header = header
    m.height, m.width = img.shape[:2]
    m.encoding = "bgr8"
    m.step = m.width * 3
    m.data = img.tobytes()
    return m


class AvoiderNode(Node):
    def __init__(self):
        super().__init__("avoider")
        d = self.declare_parameter
        d("green_side", "right")        # right = area kiri (CCW), left = area kanan (CW)
        d("autostart", True)
        d("v_max", 0.15)
        d("w_max", 1.6)
        d("expected_gates", 10)
        d("cam_x", 0.045)
        d("cam_h", 0.09)
        d("cam_pitch", 0.45)
        d("capture_dir", os.path.expanduser("~/Downloads/asv_ws/asv_ws/captures"))   # hasil capture kotak biru/hijau
        d("use_map_hints", True)        # pakai posisi kotak/gerbang dari field_layout (frame odom)
        d("use_gazebo_truth", True)     # pose aktual Gazebo, dipetakan ke odom lokal titik start
        gp = lambda k: self.get_parameter(k).value
        self.params = Params(green_side=gp("green_side"), v_max=gp("v_max"), w_max=gp("w_max"),
                             expected_gates=gp("expected_gates"))
        self.cam = Cam(x=gp("cam_x"), h=gp("cam_h"), pitch=gp("cam_pitch"))
        self.have_info = False
        side = "left" if self.params.green_side == "right" else "right"
        self.side = side
        self.use_gazebo_truth = bool(gp("use_gazebo_truth"))
        self.hints = fl.hints_odom(side) if gp("use_map_hints") else None
        self.avoider = Avoider(self.params, self.hints)
        self.last_log = ""
        self.enabled = bool(gp("autostart"))
        self.pose = None
        self.last_img_t = None
        self.capture_images = {}
        self.capture_images_sent = set()

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.dbg_pub = self.create_publisher(Image, "avoider/debug_image", 1)
        self.cap_pub = self.create_publisher(Image, "avoider/capture", 1)
        self.capture_image_pubs = {
            color: self.create_publisher(Image, f"avoider/capture/{color}", 1)
            for color in ("blue", "green")
        }
        self.state_pub = self.create_publisher(String, "avoider/state", 10)
        self.create_subscription(Image, "camera/image_raw", self.on_image, 1)
        self.create_subscription(CameraInfo, "camera/camera_info", self.on_info, 1)
        if self.use_gazebo_truth:
            self.create_subscription(Odometry, "gazebo/odom_truth", self.on_truth_odom, 10)
        else:
            self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(Bool, "avoider/enable", self.on_enable, 1)
        self.create_subscription(Empty, "avoider/reset", self.on_reset, 1)
        self.create_timer(0.2, self.watchdog)
        self.create_timer(0.5, self.publish_pending_captures)
        source = "gazebo_truth" if self.use_gazebo_truth else "wheel_odom"
        self.get_logger().info(
            f"avoider siap (green_side={self.params.green_side}, pose_source={source}, enabled={self.enabled})")

    def on_enable(self, msg):
        self.enabled = msg.data
        if not self.enabled:
            self.cmd_pub.publish(Twist())
        self.get_logger().info(f"enabled={self.enabled}")

    def on_reset(self, _msg):
        """Dipakai reset_robot: berhenti, lupakan gerbang/tag lama, tunggu odom baru (mulai dari 0)."""
        self.enabled = False
        self.avoider = Avoider(self.params, self.hints)
        self.pose = None
        self.last_log = ""
        self.cmd_pub.publish(Twist())
        self.get_logger().info("avoider di-reset; menunggu /avoider/enable")

    def on_info(self, msg):
        if self.have_info:
            return
        self.cam.fx, self.cam.fy, self.cam.cx, self.cam.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        self.have_info = True
        self.get_logger().info(f"intrinsik kamera: fx={self.cam.fx:.1f} cx={self.cam.cx:.1f} cy={self.cam.cy:.1f}")

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_truth_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = fl.world_to_odom_pose(
            (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw), self.side)

    def on_image(self, msg):
        self.last_img_t = self.get_clock().now()
        if not (self.enabled and self.have_info and self.pose is not None):
            return
        bgr = img_to_bgr(msg)
        dbg = bgr.copy()
        balls = detect_balls(bgr, self.cam, debug=dbg)
        tags = detect_tags(bgr, self.cam, debug=dbg)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        line = detect_line(bgr, self.cam, self.params.line_thr) if self.avoider.wants_line() else None
        v, w, state = self.avoider.step(balls, self.pose, t, tags, line)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)
        if self.avoider.capture_req:
            self.save_capture(self.avoider.capture_req, bgr, msg.header)
            self.avoider.capture_ack()
        info = f"{state} fase={self.avoider.phase}/{self.avoider.stage} gerbang={self.avoider._n_done()}"
        self.state_pub.publish(String(data=info))
        key = f"{state}|{self.avoider.phase}|{self.avoider.stage}"
        if key != self.last_log:                                  # log tiap perubahan state, untuk diagnosa
            self.last_log = key
            p_ = self.pose
            self.get_logger().info(f"{info} v={v:.2f} w={w:.2f} pose=({p_[0]:.2f},{p_[1]:.2f},{math.degrees(p_[2]):.0f})")
        if balls:                                                 # log berkala untuk diagnosa (tiap 2 detik)
            near = min(balls, key=lambda b: math.hypot(b.x, b.y))
            near_s = f"{near.color[0]}({near.x:.2f},{near.y:.2f})"
        else:
            near_s = "-"
        nr = sum(b.color == "red" for b in balls)
        p2 = self.pose
        self.get_logger().info(
            f"{info} v={v:.2f} w={w:.2f} pose=({p2[0]:.2f},{p2[1]:.2f},{math.degrees(p2[2]):.0f}) "
            f"bola m={nr} h={len(balls) - nr} terdekat={near_s}", throttle_duration_sec=2.0)
        cv2.putText(dbg, f"{state} v={v:.2f} w={w:.2f} g={len(self.avoider.passed)}", (4, 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1, cv2.LINE_AA)
        self.dbg_pub.publish(bgr_to_msg(dbg, msg.header))

    def save_capture(self, color, bgr, header):
        d = self.get_parameter("capture_dir").value
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, f"{color}_{time.strftime('%Y%m%d_%H%M%S')}.png")
        ok = cv2.imwrite(path, bgr)
        capture_msg = bgr_to_msg(bgr, header)
        self.cap_pub.publish(capture_msg)
        if color in self.capture_image_pubs:
            self.capture_images[color] = capture_msg
            self.capture_images_sent.discard(color)
        seen = "terdeteksi" if self.avoider.cap_seen else "TIDAK terdeteksi kamera (hanya dari peta)"
        self.get_logger().info(f"CAPTURE kotak {color}: {'tersimpan ' + path if ok else 'GAGAL simpan ' + path}; kotak {seen}")

    def publish_pending_captures(self):
        for color, image in self.capture_images.items():
            publisher = self.capture_image_pubs[color]
            if color not in self.capture_images_sent and publisher.get_subscription_count() > 0:
                publisher.publish(image)
                self.capture_images_sent.add(color)

    def watchdog(self):
        if self.enabled and self.last_img_t is not None:
            if (self.get_clock().now() - self.last_img_t).nanoseconds > 0.7e9:
                self.cmd_pub.publish(Twist())          # kamera mati -> berhenti


def main():
    rclpy.init()
    node = AvoiderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
