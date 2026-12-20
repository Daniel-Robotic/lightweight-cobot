"""Активный ROS-потребитель всех потоков обеих камер для профиля нагрузки.

Подписывается на RGB, глубину, CameraInfo и облака точек так же, как прежний
браузерный клиент, и по завершении печатает сводку числа кадров и байт.
"""
import argparse
import json
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=120.0)
    args = parser.parse_args()

    rclpy.init()
    node = Node("opencode_camera_consumer")
    counts = {}
    sizes = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    stop = [False]

    def on_signal(signum, frame):
        stop[0] = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    def callback(key):
        def handle(msg):
            counts[key] = counts.get(key, 0) + 1
            sizes[key] = sizes.get(key, 0) + len(bytes(getattr(msg, "data", b"")))
        return handle

    for camera in ("d455_hand", "d455_top"):
        node.create_subscription(Image, f"/cameras/{camera}/rgb", callback(f"{camera}/rgb"), qos)
        node.create_subscription(Image, f"/cameras/{camera}/depth", callback(f"{camera}/depth"), qos)
        node.create_subscription(CameraInfo, f"/cameras/{camera}/camera_info", callback(f"{camera}/info"), qos)
        node.create_subscription(PointCloud2, f"/cameras/{camera}/points", callback(f"{camera}/points"), qos)

    started = time.monotonic()
    deadline = started + args.duration
    try:
        while not stop[0] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        elapsed = time.monotonic() - started
        print(json.dumps({"seconds": elapsed, "counts": counts, "bytes": sizes}, ensure_ascii=False),
              flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
