#!/usr/bin/env python3
"""juiz の独自型 demo.robot.BatteryState を、型付きの rclpy のノードで読む。

型のパッケージ demo_robot_msgs は juiz idl export-ros2 types/robot.jidl -o ros2_ws/src で書き出し、
colcon でビルドしたもの (README.md)。
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from demo_robot_msgs.msg import BatteryState


class BatteryListener(Node):
    def __init__(self):
        super().__init__("battery_listener")
        self.create_subscription(BatteryState, "/battery", self.on_battery, 10)

    def on_battery(self, msg: BatteryState):
        state = "charging" if msg.charging else "discharging"
        self.get_logger().info(f"{msg.name}: {msg.voltage:.2f} V, {msg.percentage:.1f} % ({state})")


def main():
    rclpy.init()
    try:
        rclpy.spin(BatteryListener())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
