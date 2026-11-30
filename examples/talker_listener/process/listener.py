# トピック chatter (ROS 2 の /chatter を取り込んだもの) を受けて表示する Python の Process。
# std_msgs/msg/String は {"data": <文字列>} のレコードとして届く
from juiz import juiz_process


@juiz_process
def listener(msg: dict = {}) -> str:
    """受け取った文字列を表示する"""
    text = msg.get("data", "")
    print(f"I heard: [{text}]", flush=True)
    return text
