#!/usr/bin/env python3
"""ROS 2 の型記述サービス (REP-2016) の確かめに使う書き手 (scripts/ros2-interop.sh、ros2-broker.md §7.7)。

juiz の側には .msg の無い独自型 probe_msgs/msg/Probe を /ros_probe に 5 Hz で書く。rclpy のノードは
(Jazzy では既定で) ~/get_type_description を出すので、ROS 2 ブローカーはそこから型を取って取り込む。
probe_msgs のワークスペースを source してから走らせる。
"""
import sys

import rclpy
from rclpy.node import Node
from probe_msgs.msg import Part, Probe


def main():
    rclpy.init()
    node = Node("probe_talker")
    topic = sys.argv[1] if len(sys.argv) > 1 else "/ros_probe"
    pub = node.create_publisher(Probe, topic, 10)
    n = [0]

    def tick():
        m = Probe()
        m.name = "probe"
        m.count = n[0]
        m.values = [0.5, 1.5]
        m.parts = [Part(label="a", ok=True)]
        pub.publish(m)
        n[0] += 1

    node.create_timer(0.2, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
