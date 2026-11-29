#!/usr/bin/env python3
"""juiz_msgs の Python の読み取りライブラリ juiz_value を ROS 2 (rclpy) で確かめる (scripts/ros2-interop.sh から呼ぶ)。

    ros2-value-check.py read   # /untyped (juiz_msgs/msg/Value) を 1 つ読んで中身と、/juiz/get_schema の答えを表示する
    ros2-value-check.py pub    # /ros_generic に juiz_value.encode で作った値を 10 Hz で 100 回書く

juiz_msgs をビルドした colcon のワークスペースを source してから呼ぶこと。
"""

import json
import sys
import time

import rclpy
from juiz_msgs.msg import Value

import juiz_value


def read(node):
    got = []
    node.create_subscription(Value, "/untyped", got.append, 10)
    deadline = time.time() + 20
    while not got and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not got:
        print("no message on /untyped")
        return 1
    msg = got[0]
    print("VALUE type_name=%r encoding=%s %s" % (msg.type_name, msg.encoding, json.dumps(juiz_value.decode(msg))))
    schema = juiz_value.get_schema(node, "acme.robot.Status", timeout_sec=10.0)
    if schema is None:
        print("no answer from %s" % juiz_value.SERVICE_NAME)
        return 1
    print("SCHEMA %s" % schema["identifier"])
    print(schema["jidl"])
    missing = juiz_value.get_schema(node, "acme.robot.Nothing", timeout_sec=1.0)
    print("UNKNOWN %r" % (missing,))
    return 0


def pub(node):
    publisher = node.create_publisher(Value, "/ros_generic", 10)
    for _ in range(100):
        publisher.publish(juiz_value.encode({"from": "ros", "n": 7}, type_name="demo"))
        rclpy.spin_once(node, timeout_sec=0.1)
    return 0


def main():
    rclpy.init()
    node = rclpy.create_node("juiz_value_check")
    try:
        mode = sys.argv[1] if len(sys.argv) > 1 else "read"
        return {"read": read, "pub": pub}[mode](node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
