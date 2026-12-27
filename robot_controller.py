#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from example_interfaces.msg import Float64
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class RobotControllerNode(Node):
    def __init__(self):
        super().__init__("robot_controller")
        self.declare_parameter("charger_names", ["charger_1", "charger_2"])
        self.declare_parameter("low_battery", 20.0)     # % threshold
        self.declare_parameter("drain_per_meter", 2.0)  # % per meter
        self.declare_parameter("drain_idle", 0.1)       # % per second 
        self.declare_parameter("charge_rate", 10.0)     # % per second charging

        self.charger_names_ = self.get_parameter("charger_names").value
        self.low_battery_ = self.get_parameter("low_battery").value
        self.drain_per_meter_ = self.get_parameter("drain_per_meter").value
        self.drain_idle_ = self.get_parameter("drain_idle").value
        self.charge_rate_ = self.get_parameter("charge_rate").value

        self.battery_ = 100.0
        self.mode = "MANUAL"  
        self.target = None
        self.speed = 0.0
        self.dt = 0.05


        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # publish відправляємо команди руху у turtlesim 
        self.cmd_publisher_ = self.create_publisher(Twist, "turtle1/cmd_vel", 10)
        self.battery_publisher_ = self.create_publisher(Float64, "battery_level", 10)

        self.teleop_subscriber_ = self.create_subscription(
            Twist, "teleop_cmd_vel", self.callback_teleop, 10)

        self.pose_subscriber_ = self.create_subscription(
            Pose, "turtle1/pose", self.callback_pose, 10)

        self.battery_subscriber_ = self.create_subscription(
            Float64, "set_battery", self.callback_set_battery, 10)
        
        self.timer_ = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Robot controller started. Battery 100%, mode MANUAL.")


    def callback_pose(self, pose: Pose):
        self.speed = abs(pose.linear_velocity)

    def callback_teleop(self, msg: Twist):

        if self.mode == "MANUAL":
            self.cmd_publisher_.publish(msg)

    def callback_set_battery(self, msg: Float64):
        self.battery_ = max(0.0, min(100.0, msg.data))
        self.get_logger().info(f"Battery set to {self.battery_:.0f}%")

    def control_loop(self):
        self.update_battery()
        self.update_mode()
        if self.mode == "RETURN":
            self.drive_to_target()

        msg = Float64()
        msg.data = self.battery_
        self.battery_publisher_.publish(msg)

    def update_battery(self):
        if self.mode == "CHARGING":
            self.battery_ = min(100.0, self.battery_ + self.charge_rate_ * self.dt)
        else:
            used = (self.drain_idle_ + self.drain_per_meter_ * self.speed) * self.dt
            self.battery_ = max(0.0, self.battery_ - used)

    def update_mode(self):
        if self.battery_ <= 0.0 and self.mode != "CHARGING":
            if self.mode != "EMPTY":
                self.cmd_publisher_.publish(Twist())  # zero = stop
                self.set_mode("EMPTY", "Battery is empty! Robot stopped.")
            return
        if self.mode == "EMPTY":
            self.set_mode("MANUAL", "Battery is not empty anymore.")
        if self.mode == "MANUAL" and self.battery_ < self.low_battery_:
            nearest = self.find_nearest_charger()
            if nearest is not None:
                self.target = nearest[0]
                self.set_mode("RETURN", f"Battery low ({self.battery_:.0f}%). "
                                f"Returning to {nearest[0]} ({nearest[1]:.2f} m)")
        elif self.mode == "RETURN" and self.battery_ >= self.low_battery_:
            self.set_mode("MANUAL", "Battery is OK again.")
        elif self.mode == "CHARGING" and self.battery_ >= 100.0:
            self.set_mode("MANUAL", "Battery full. Manual control is back.")


    def get_charger_in_robot_frame(self, name):
        t = self.tf_buffer.lookup_transform("base_link", name, Time())
        return t.transform.translation.x, t.transform.translation.y

    def find_nearest_charger(self):
        nearest = None
        for name in self.charger_names_:
            try:
                x, y = self.get_charger_in_robot_frame(name)
            except TransformException as ex:
                self.get_logger().warn(f"No transform to {name}: {ex}")
                continue
            distance = math.hypot(x, y)
            if nearest is None or distance < nearest[1]:
                nearest = (name, distance)
        return nearest

    def drive_to_target(self):
        try:
            x, y = self.get_charger_in_robot_frame(self.target)
        except TransformException:
            return  # transform not ready yet, try again in 50 ms
        distance = math.hypot(x, y)
        bearing = math.atan2(y, x)  # rad: 0 ahead, + left, - right
        cmd = Twist()
        if distance < 0.3:
            self.cmd_publisher_.publish(cmd)
            self.set_mode("CHARGING", f"Reached {self.target}. Charging...")
            return
        cmd.angular.z = 4.0 * bearing  # P-controller: turn toward station
        if abs(bearing) < 0.3:  # drive only when looking at the station
            cmd.linear.x = min(1.5 * distance, 2.0)

        self.cmd_publisher_.publish(cmd)

    def set_mode(self, mode, text):
        self.mode = mode
        self.get_logger().info(f"[{mode}] {text}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotControllerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
