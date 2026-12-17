#!/usr/bin/env python3
"""Restart robot TANPA menjalankan ulang Gazebo/launch.

    ros2 run obstacle_sim reset_robot                 # reset ke start area kiri, langsung jalan lagi
    ros2 run obstacle_sim reset_robot --side right    # (samakan dengan side saat launch)
    ros2 run obstacle_sim reset_robot --hold          # reset tapi robot diam (aktifkan manual)

Urutan: hentikan avoider + reset state-nya -> hapus model robot di Gazebo -> spawn ulang di kotak
start (odom ikut mulai dari 0 lagi) -> aktifkan avoider.
Tombol Reset/Retry bawaan Gazebo tidak dipakai karena robot di-spawn lewat ROS dan odom/plugin
ikut perlu dibuat ulang.
"""
import argparse
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import Bool, Empty

from obstacle_sim import field_layout as fl

WORLD = "lapangan"
MODEL = "robot_kotak"


def run(cmd, check=True):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if check and r.returncode != 0:
        print(f"GAGAL: {' '.join(cmd)}\n{r.stdout}{r.stderr}", file=sys.stderr)
        sys.exit(1)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", default="left", choices=["left", "right"])
    ap.add_argument("--hold", action="store_true", help="jangan langsung jalan setelah reset")
    args = ap.parse_args()
    x, y, yaw = fl.start_pose(args.side)

    rclpy.init()
    node = rclpy.create_node("reset_robot", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, False)])
    reset_pub = node.create_publisher(Empty, "avoider/reset", 1)
    enable_pub = node.create_publisher(Bool, "avoider/enable", 1)
    t_end = time.time() + 3.0
    while time.time() < t_end and reset_pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    print("1/4 hentikan avoider dan reset state...")
    reset_pub.publish(Empty())
    rclpy.spin_once(node, timeout_sec=0.2)

    print("2/4 hapus robot lama di Gazebo...")
    run(["gz", "service", "-s", f"/world/{WORLD}/remove", "--reqtype", "gz.msgs.Entity",
         "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", f'name: "{MODEL}" type: MODEL'],
        check=False)
    time.sleep(1.0)

    print("3/4 spawn ulang di kotak start...")
    run(["ros2", "run", "ros_gz_sim", "create", "-world", WORLD, "-name", MODEL, "-topic", "robot_description",
         "-x", str(x), "-y", str(y), "-z", "0.01", "-Y", str(yaw)])
    time.sleep(2.0)                                           # tunggu plugin diff-drive + bridge aktif lagi

    if args.hold:
        print("4/4 selesai (diam). Jalankan: ros2 topic pub --once /avoider/enable std_msgs/msg/Bool '{data: true}'")
    else:
        print("4/4 aktifkan avoider...")
        enable_pub.publish(Bool(data=True))
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
