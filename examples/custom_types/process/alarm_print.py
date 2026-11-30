# ROS 2 の独自型 alarm_msgs/msg/Alarm を取り込んだトピック alarm を受けて表示する Python の Process。
# 型 ros2.alarm_msgs.msg.Alarm は juiz idl import-ros2 で .msg から作った .jidl (idl/) を Python にしたもの (gen/)
from juiz import juiz_process
from ros2.alarm_msgs.msg import Alarm

LEVELS = {0: "INFO", 1: "WARN", 2: "ERROR"}


@juiz_process
def alarm_print(alarm: Alarm = Alarm()) -> Alarm:
    """受け取った Alarm を表示する"""
    p = alarm.position
    print(f"alarm: [{LEVELS.get(alarm.level, alarm.level)}] {alarm.text} at ({p.x:.1f}, {p.y:.1f}, {p.z:.1f})", flush=True)
    return alarm
