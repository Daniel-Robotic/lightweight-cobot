#!/usr/bin/env python3
"""Локальный публикатор стартового состояния суставов для рабочего процесса.

Запускается в отдельном процессе в изолированном ROS_DOMAIN_ID кандидата,
чтобы MoveItPy получил свежий /joint_states, не завися от внешней симуляции.
"""

from __future__ import annotations

import json
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def main() -> None:
    """Публикует фиксированный снимок суставов с системными метками времени."""
    joints = [float(value) for value in json.loads(sys.argv[1])]
    rclpy.init()
    node = Node("planning_worker_state_publisher")
    publisher = node.create_publisher(JointState, "/joint_states", 10)
    try:
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            message = JointState()
            message.header.stamp = node.get_clock().now().to_msg()
            message.name = [f"joint{i}" for i in range(1, 8)]
            message.position = joints
            message.velocity = [0.0] * 7
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
