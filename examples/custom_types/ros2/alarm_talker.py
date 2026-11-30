#!/usr/bin/env python3
"""ROS 2 の独自型 alarm_msgs/msg/Alarm を /alarm に 1 秒ごとに書く rclpy のノード。

alarm_msgs は ros2_ws/src/alarm_msgs を colcon でビルドしたもの (README.md)。
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from alarm_msgs.msg import Alarm


class AlarmTalker(Node):
    def __init__(self):
        super().__init__("alarm_talker")
        self.pub = self.create_publisher(Alarm, "/alarm", 10)
        self.count = 0
        self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        msg = Alarm()
        msg.level = Alarm.WARN if self.count % 3 == 2 else Alarm.INFO
        msg.text = f"alarm {self.count} from ROS 2"
        msg.position.x = float(self.count)
        msg.position.y = 1.0
        self.pub.publish(msg)
        self.get_logger().info(f"publish: {msg.text}")
        self.count += 1


def main():
    rclpy.init()
    try:
        rclpy.spin(AlarmTalker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
