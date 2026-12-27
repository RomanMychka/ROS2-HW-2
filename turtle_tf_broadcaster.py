#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from turtlesim.msg import Pose
from tf2_ros import TransformBroadcaster


class TurtleTfBroadcasterNode(Node):
    def __init__(self):
        super().__init__("turtle_tf_broadcaster")
        self.declare_parameter("child_frame_id", "base_link")
        self.child_frame_id_ = self.get_parameter("child_frame_id").value

        # publish відправляємо transform у топік /tf 
        self.tf_broadcaster_ = TransformBroadcaster(self)

        # subscribe отримуємо Pose черепахи з топіка turtle1/pose 
        self.pose_subscriber_ = self.create_subscription(
            Pose, "turtle1/pose", self.callback_pose, 10)
        self.get_logger().info("Turtle TF broadcaster has been started.")

    def callback_pose(self, pose: Pose):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"          # від якої системи координат
        t.child_frame_id = self.child_frame_id_  # до якої системи координат
        t.transform.translation.x = pose.x
        t.transform.translation.y = pose.y
        t.transform.translation.z = 0.0
        # yaw -> quaternion: z = sin(yaw/2), w = cos(yaw/2)
        t.transform.rotation.z = math.sin(pose.theta / 2.0)
        t.transform.rotation.w = math.cos(pose.theta / 2.0)
        # publish відправляємо transform у /tf 
        self.tf_broadcaster_.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleTfBroadcasterNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
