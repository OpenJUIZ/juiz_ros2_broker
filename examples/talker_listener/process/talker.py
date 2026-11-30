# 文字列をトピック chatter に出す Python の Process (talker.conf の main_ec が 1 秒ごとに呼ぶ)。
# ROS 2 ブローカーが std_msgs/msg/String の /chatter として出す
import time

from juiz import juiz_process


@juiz_process
def talker() -> str:
    """ROS 2 の listener に送る文字列を返す"""
    return f"Hello from juiz: {time.strftime('%H:%M:%S')}"
