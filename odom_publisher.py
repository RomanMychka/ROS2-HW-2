#!/usr/bin/env python3
import math
import random
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from turtlesim.msg import Pose


class OdomPublisherNode(Node):

    def __init__(self):
        super().__init__("odom_publisher")
        self.declare_parameter("gyro_bias", 0.02)  # rad/s, gyro always over-reads a bit
        self.declare_parameter("speed_noise", 0.02)  # m/s, encoder noise
        self.gyro_bias_ = self.get_parameter("gyro_bias").value
        self.speed_noise_ = self.get_parameter("speed_noise").value

        # Position estimate in odom frame
        self.x_, self.y_, self.theta_ = 0.0, 0.0, 0.0
        self.last_time_ = None

        # publish відправляємо Odometry у топік /odom 
        self.odom_publisher_ = self.create_publisher(Odometry, "odom", 10)
        # subscribe - отримуємо позицію робота (беремо значення з "енкодерів")
        self.pose_subscriber_ = self.create_subscription(
            Pose, "turtle1/pose", self.callback_pose, 10)
        self.get_logger().info("Odometry publisher has been started.")

    def callback_pose(self, pose: Pose):
        now = self.get_clock().now()
        if self.last_time_ is None:  # first message: only remember time
            self.last_time_ = now
            return
        dt = (now - self.last_time_).nanoseconds / 1e9
        self.last_time_ = now

        # "Sensors": take only speeds from Pose, ignore x, y, theta
        v = pose.linear_velocity + random.gauss(0.0, self.speed_noise_)
        w = pose.angular_velocity + self.gyro_bias_

        # Dead reckoning: new state = old state + small step
        self.x_ += v * math.cos(self.theta_) * dt
        self.y_ += v * math.sin(self.theta_) * dt
        self.theta_ += w * dt

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = self.x_
        msg.pose.pose.position.y = self.y_
        msg.pose.pose.orientation.z = math.sin(self.theta_ / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.theta_ / 2.0)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        # --- ПУБЛІКАЦІЯ: відправляємо Odometry у /odom ---
        self.odom_publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomPublisherNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
