#!/usr/bin/env python3
"""画像など大きなデータの ROS 2 との確認とベンチ (ros2-broker.md §7.10、OpenJUIZ/juiz#672)

scripts/ros2-image-bench.sh から呼ぶ。ROS 2 の setup.bash を source した環境で動かす。

    ros2-image-bench.py check            # juiz の中継 (examples/ros2_image_relay.rs) を通した値を確かめる
    ros2-image-bench.py bench <label>    # /image_in → 中継 → /image_out の往復の時間を測る
    ros2-image-bench.py relay            # ROS 2 の中継 (比べる相手、rclpy で同じことをする)

bench は 1 枚ずつ送り、戻ってから次を送る。画素の先頭 4 バイトに通し番号を入れて、戻ったものと合わせる。
"""

import statistics
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField

SIZES = [("720p", 1280, 720), ("4K", 3840, 2160)]
CLOUD_POINTS = 100_000
ROUNDS = 30
WARMUP = 3
TIMEOUT = 20.0


def image_msg(width, height, encoding, data):
    m = Image()
    m.width = width
    m.height = height
    m.encoding = encoding
    m.is_bigendian = 0
    m.step = len(data) // height
    m.data = data
    return m


def cloud_msg(n, seq):
    m = PointCloud2()
    m.height = 1
    m.width = n
    m.fields = [
        PointField(name=f, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, f in enumerate(["x", "y", "z", "intensity"])
    ]
    m.is_bigendian = False
    m.point_step = 16
    m.row_step = 16 * n
    body = bytearray(16 * n)
    body[0:4] = struct.pack("<I", seq)
    m.data = bytes(body)
    m.is_dense = True
    return m


class Client(Node):
    def __init__(self):
        super().__init__("juiz_image_bench")
        self.image_pub = self.create_publisher(Image, "/image_in", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/cloud_in", 10)
        self.got = []
        self.create_subscription(Image, "/image_out", self.got.append, 10)
        self.create_subscription(PointCloud2, "/cloud_out", self.got.append, 10)

    def wait_peers(self):
        deadline = time.time() + TIMEOUT
        while time.time() < deadline:
            if (
                self.image_pub.get_subscription_count() > 0
                and self.cloud_pub.get_subscription_count() > 0
                and self.count_publishers("/image_out") > 0
                and self.count_publishers("/cloud_out") > 0
            ):
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise SystemExit("the relay is not seen")

    def round_trip(self, pub, msg, match, timeout=TIMEOUT):
        """msg を送り、match に合うものが戻るまでの秒。戻らなければ None"""
        self.got.clear()
        t0 = time.perf_counter()
        pub.publish(msg)
        deadline = t0 + timeout
        while time.perf_counter() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for m in self.got:
                if match(m):
                    return time.perf_counter() - t0, m
        return None, None


def seq_of(m):
    return struct.unpack("<I", bytes(m.data[0:4]))[0] if len(m.data) >= 4 else -1


def check(node):
    # bgr8 (行の終わりに 2 バイトの余白) は rgb8 になって戻る。header.frame_id は中継の conf の値
    data = bytes([1, 2, 3, 4, 5, 6, 0, 0, 7, 8, 9, 10, 11, 12, 0, 0])
    for _ in range(10):
        dt, m = node.round_trip(node.image_pub, image_msg(2, 2, "bgr8", data), lambda m: isinstance(m, Image), 3.0)
        if m is not None:
            break
    else:
        raise SystemExit("CHECK failed: no image came back")
    want = bytes([3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10])
    if (m.encoding, m.width, m.height, m.step, bytes(m.data), m.header.frame_id) != ("rgb8", 2, 2, 6, want, "juiz"):
        raise SystemExit(f"CHECK failed: {m.encoding} {m.width}x{m.height} step {m.step} {bytes(m.data)!r} '{m.header.frame_id}'")
    print("CHECK image bgr8 -> rgb8 ok", flush=True)
    # mono16 はそのまま
    data16 = struct.pack("<4H", 1, 2, 300, 65535)
    dt, m = node.round_trip(node.image_pub, image_msg(2, 2, "mono16", data16), lambda m: isinstance(m, Image))
    if m is None or (m.encoding, bytes(m.data)) != ("mono16", data16):
        raise SystemExit(f"CHECK failed: mono16 {m and m.encoding}")
    print("CHECK image mono16 ok", flush=True)
    c = cloud_msg(4, 7)
    dt, m = node.round_trip(node.cloud_pub, c, lambda m: isinstance(m, PointCloud2))
    if m is None or (bytes(m.data), m.width, [f.name for f in m.fields]) != (bytes(c.data), 4, ["x", "y", "z", "intensity"]):
        raise SystemExit("CHECK failed: point cloud")
    print("CHECK point cloud ok", flush=True)


def bench(node, label):
    cases = []
    for name, w, h in SIZES:
        def make(seq, w=w, h=h):
            body = bytearray(w * h * 3)
            body[0:4] = struct.pack("<I", seq)
            return image_msg(w, h, "rgb8", bytes(body))

        cases.append((f"image {name} rgb8 ({w * h * 3 / 1e6:.1f} MB)", node.image_pub, make, Image))
    cases.append(
        (f"pointcloud2 {CLOUD_POINTS} points ({CLOUD_POINTS * 16 / 1e6:.1f} MB)", node.cloud_pub, lambda s: cloud_msg(CLOUD_POINTS, s), PointCloud2)
    )
    for title, pub, make, kind in cases:
        times = []
        lost = 0
        for seq in range(WARMUP + ROUNDS):
            msg = make(seq)
            dt, _ = node.round_trip(pub, msg, lambda m, s=seq: isinstance(m, kind) and seq_of(m) == s)
            if dt is None:
                lost += 1
                continue
            if seq >= WARMUP:
                times.append(dt * 1000)
        if not times:
            print(f"BENCH {label} | {title} | lost all", flush=True)
            continue
        times.sort()
        p90 = times[min(len(times) - 1, int(len(times) * 0.9))]
        print(
            f"BENCH {label} | {title} | median {statistics.median(times):.1f} ms | p90 {p90:.1f} ms | min {times[0]:.1f} ms | lost {lost}",
            flush=True,
        )


class Relay(Node):
    """ROS 2 だけの中継 (比べる相手)。受けたものをそのまま書く"""

    def __init__(self):
        super().__init__("ros_image_relay")
        image_out = self.create_publisher(Image, "/image_out", 10)
        cloud_out = self.create_publisher(PointCloud2, "/cloud_out", 10)
        self.create_subscription(Image, "/image_in", image_out.publish, 10)
        self.create_subscription(PointCloud2, "/cloud_in", cloud_out.publish, 10)


def main():
    rclpy.init()
    mode = sys.argv[1] if len(sys.argv) > 1 else "check"
    if mode == "relay":
        node = Relay()
        print("READY", flush=True)
        rclpy.spin(node)
        return
    node = Client()
    node.wait_peers()
    time.sleep(1.0)
    if mode == "check":
        check(node)
    elif mode == "bench":
        bench(node, sys.argv[2] if len(sys.argv) > 2 else "?")
    else:
        raise SystemExit(f"unknown mode {mode}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
