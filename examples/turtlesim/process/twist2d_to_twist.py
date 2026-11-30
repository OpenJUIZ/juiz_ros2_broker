# teleop_twist の速度 (juiz_std.geometry.Twist2D) を、turtlesim が受ける形 (juiz_std.geometry.Twist) に変える Process。
# Twist は ROS 2 ブローカーが geometry_msgs/msg/Twist として出す (形が違う型は Process を挟んで変える、ros2-broker.md §7.5)。
# 型は juiz idl -g python -o gen juiz_std/geometry.jidl で作ったもの (gen/)
from juiz import juiz_process
from juiz_std.geometry import Twist, Twist2D, Vector3


@juiz_process
def twist2d_to_twist(twist: Twist2D = Twist2D()) -> Twist:
    """平面の速度 (前後・左右 [m/s]、回転 [rad/s]) を 3 次元の速度にする"""
    return Twist(linear=Vector3(x=twist.linear.x, y=twist.linear.y, z=0.0),
                 angular=Vector3(x=0.0, y=0.0, z=twist.angular))
