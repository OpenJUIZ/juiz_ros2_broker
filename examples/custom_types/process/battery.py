# 独自型 demo.robot.BatteryState をトピック battery に出す Python の Process (main_ec が 2 Hz で呼ぶ)。
# ROS 2 ブローカーが demo_robot_msgs/msg/BatteryState の /battery として出す
import math
import time

from juiz import juiz_process
from demo.robot import BatteryState


@juiz_process
def battery() -> BatteryState:
    """電池の状態を返す (電圧はゆっくり上下させる)"""
    t = time.time()
    percentage = 50.0 + 40.0 * math.sin(t / 10.0)
    return BatteryState(name="battery0", voltage=11.0 + percentage / 100.0 * 1.6,
                        percentage=percentage, charging=math.cos(t / 10.0) > 0.0)
