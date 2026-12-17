"""Gazebo Harmonic + RViz2: robot kotak berkamera menghindari bola hijau/merah.

ros2 launch obstacle_sim sim.launch.py                # area kiri (lintasan CCW), GUI + RViz
ros2 launch obstacle_sim sim.launch.py side:=right    # area kanan (lintasan CW)
ros2 launch obstacle_sim sim.launch.py autostart:=false   # robot diam; aktifkan:
    ros2 topic pub --once /avoider/enable std_msgs/msg/Bool "{data: true}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from obstacle_sim import field_layout as fl


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory("obstacle_sim")
    side = LaunchConfiguration("side").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    autostart = LaunchConfiguration("autostart").perform(context).lower() == "true"
    map_hints = LaunchConfiguration("map_hints").perform(context).lower() == "true"
    x, y, yaw = fl.start_pose(side)

    world_file = "lapangan.sdf" if side == "left" else "lapangan_right.sdf"
    world_path = os.path.join(pkg, "worlds", world_file)

    with open(os.path.join(pkg, "urdf", "robot_kotak.urdf")) as f:
        robot_description = f.read()

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={
                "gz_args": f"-r {'' if gui else '-s '}{world_path}",
            "on_exit_shutdown": "true",
        }.items())

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-name", "robot_kotak", "-topic", "robot_description",
                            "-x", str(x), "-y", str(y), "-z", "0.01", "-Y", str(yaw)])

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml")}])

    truth_tf = Node(package="obstacle_sim", executable="gazebo_truth_tf", output="screen",
                    parameters=[{"use_sim_time": True}])

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    # odom dimulai di (0,0) saat spawn -> hubungkan ke 'world' lewat pose awal robot
    world_tf = Node(package="tf2_ros", executable="static_transform_publisher",
                    arguments=["--x", str(x), "--y", str(y), "--z", "0", "--yaw", str(yaw),
                               "--pitch", "0", "--roll", "0",
                               "--frame-id", "world", "--child-frame-id", "odom"],
                    parameters=[{"use_sim_time": True}])

    markers = Node(package="obstacle_sim", executable="field_markers", output="screen",
                   parameters=[{"use_sim_time": True, "side": side}])

    avoider = Node(package="obstacle_sim", executable="avoider_node", output="screen",
                   parameters=[{"use_sim_time": True, "green_side": fl.green_side(side),
                                "autostart": autostart, "use_map_hints": map_hints}])

    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                arguments=["-d", os.path.join(pkg, "rviz", "sim.rviz")],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))

    return [gz, rsp, spawn, bridge, world_tf, truth_tf, markers, avoider, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("side", default_value="left", description="left (CCW) | right (CW)"),
        DeclareLaunchArgument("gui", default_value="true", description="false = Gazebo headless"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("map_hints", default_value="true",
                              description="pakai posisi kotak/gerbang dari field_layout sebagai peta (frame odom)"),
        OpaqueFunction(function=_setup),
    ])
