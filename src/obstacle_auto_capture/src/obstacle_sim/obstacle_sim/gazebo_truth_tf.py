"""Publish Gazebo's model pose as world -> base_footprint for RViz."""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


class GazeboTruthTf(Node):
    def __init__(self):
        super().__init__("gazebo_truth_tf")
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "gazebo/odom_truth", 10)
        self.create_subscription(TFMessage, "gazebo/dynamic_pose", self.on_pose, 10)

    def on_pose(self, msg):
        if not msg.transforms:
            self.get_logger().warning("Gazebo dynamic pose message contains no poses")
            return

        # Pose_V -> TFMessage drops names; this world has one dynamic model, listed first.
        pose = msg.transforms[0].transform
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "world"
        tf.child_frame_id = "base_footprint"
        tf.transform = pose
        self.broadcaster.sendTransform(tf)

        odom = Odometry()
        odom.header = tf.header
        odom.child_frame_id = tf.child_frame_id
        odom.pose.pose.position.x = pose.translation.x
        odom.pose.pose.position.y = pose.translation.y
        odom.pose.pose.position.z = pose.translation.z
        odom.pose.pose.orientation = pose.rotation
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboTruthTf()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
