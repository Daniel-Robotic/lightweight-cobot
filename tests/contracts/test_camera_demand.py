"""Проверки спроса на настоящих ROS-публикаторах в отдельном домене."""
import asyncio
import struct
import time
from pathlib import Path
from unittest.mock import AsyncMock, Mock

import pytest


@pytest.fixture
def bridge():
    import rclpy
    from iiwa_web.ros_node import CobotWebNode
    rclpy.init(domain_id=167)
    node = CobotWebNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _wait_count(bridge, topic, expected, timeout=3.0):
    deadline = time.monotonic() + timeout
    while bridge.count_subscribers(topic) != expected:
        assert time.monotonic() < deadline, (
            f"count_subscribers({topic}) != {expected}: {bridge.count_subscribers(topic)}"
        )
        time.sleep(0.02)


def test_cloud_demand(bridge, monkeypatch):
    import gz.transport13 as transport
    from iiwa_simulation.cameras_node import CameraRuntime, GzImage, R_FLOAT32
    from sensor_msgs.msg import PointCloud2
    import rclpy
    bridge.gz_node = transport.Node()
    camera = CameraRuntime(bridge, dict(
        id="d455_hand", optical_frame="optical", topic_base="/test/hand",
        camera=dict(width=1, height=1, horizontal_fov=1, rgb_rate=30,
                    depth_rate=30, depth_min=.1, depth_max=5)))
    compute = Mock(wraps=camera._compute_points)
    monkeypatch.setattr(camera, "_compute_points", compute)
    msg = GzImage(width=1, height=1, pixel_format_type=R_FLOAT32, data=struct.pack("<f", 1.))
    topic = "/cameras/d455_hand/points"
    nodes = [rclpy.create_node(f"client_{i}") for i in range(2)]
    try:
        for sec, demand in enumerate([0, 1, 2, 1, 0, 1], 1):
            if sec in (2, 3, 6):
                client = nodes[demand-1]
                client.create_subscription(PointCloud2, topic, lambda m: None, 1)
            if sec in (4, 5):
                client = nodes[demand]
                client.destroy_subscription(next(s for s in client.subscriptions if s.topic_name == topic))
            until = time.monotonic()+3
            while camera._publishers["points"].get_subscription_count() != demand:
                assert time.monotonic() < until
                time.sleep(.02)
            msg.header.stamp.sec = sec
            compute.reset_mock()
            camera._on_gz_depth(msg)
            assert compute.call_count == int(demand > 0)
        camera.set_points_enabled(False)
        msg.header.stamp.sec += 1
        compute.reset_mock()
        camera._on_gz_depth(msg)
        compute.assert_not_called()
    finally:
        camera.destroy()
        for node in nodes:
            node.destroy_node()


def test_gz_subscription_follows_ros_demand(bridge):
    """Подписки gz-transport появляются и снимаются вслед за ROS-спросом."""
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from iiwa_simulation.cameras_node import CameraRuntime

    calls = []

    class FakeGz:
        def subscribe(self, _msg_type, topic, _callback):
            calls.append(("sub", topic))

        def unsubscribe(self, topic):
            calls.append(("unsub", topic))

    bridge.gz_node = FakeGz()
    camera = CameraRuntime(bridge, dict(
        id="d455_cold", optical_frame="optical", topic_base="/cold/hand",
        camera=dict(width=1, height=1, horizontal_fov=1, rgb_rate=30,
                    depth_rate=30, depth_min=.1, depth_max=5)))
    client = rclpy.create_node("cold_client")
    subscriptions = []
    try:
        assert calls == [], "Без ROS-подписчиков gz-подписки не создаются"

        def subscribe(msg_type, topic):
            sub = client.create_subscription(msg_type, topic, lambda m: None, 1)
            subscriptions.append((topic, sub))

        def unsubscribe(topic):
            for index, (name, sub) in enumerate(subscriptions):
                if name == topic:
                    subscriptions.pop(index)
                    client.destroy_subscription(sub)
                    break

        subscribe(PointCloud2, "/cameras/d455_cold/points")
        until = time.monotonic() + 3.0
        while camera._publishers["points"].get_subscription_count() < 1:
            assert time.monotonic() < until
            time.sleep(0.02)
        with camera._lock:
            camera._sync_demand_locked()
        topics = {topic for kind, topic in calls if kind == "sub"}
        assert "/cold/hand/depth_image" in topics
        assert "/cold/hand/camera_info" in topics
        assert "/cold/hand/image" not in topics, "RGB без подписчика не запрашивается"

        subscribe(Image, "/cameras/d455_cold/rgb")
        subscribe(CameraInfo, "/cameras/d455_cold/camera_info")
        until = time.monotonic() + 3.0
        while (camera._publishers["rgb"].get_subscription_count() < 1
               or camera._publishers["info"].get_subscription_count() < 1):
            assert time.monotonic() < until
            time.sleep(0.02)
        with camera._lock:
            camera._sync_demand_locked()
        assert any(kind == "sub" and topic == "/cold/hand/image" for kind, topic in calls)

        unsubscribe("/cameras/d455_cold/points")
        until = time.monotonic() + 3.0
        while camera._publishers["points"].get_subscription_count() > 0:
            assert time.monotonic() < until
            time.sleep(0.02)
        with camera._lock:
            camera._sync_demand_locked()
        assert ("unsub", "/cold/hand/depth_image") in calls, (
            "Глубина должна отписываться, когда ушёл последний подписчик точек"
        )

        unsubscribe("/cameras/d455_cold/rgb")
        unsubscribe("/cameras/d455_cold/camera_info")
        until = time.monotonic() + 3.0
        while (camera._publishers["rgb"].get_subscription_count() > 0
               or camera._publishers["info"].get_subscription_count() > 0):
            assert time.monotonic() < until
            time.sleep(0.02)
        with camera._lock:
            camera._sync_demand_locked()
        assert ("unsub", "/cold/hand/image") in calls
        assert ("unsub", "/cold/hand/camera_info") in calls
    finally:
        camera.destroy()
        client.destroy_node()


def test_release_on_last_callback(bridge):
    from sensor_msgs.msg import PointCloud2
    topic = "/cameras/test/points"
    for _ in range(2):
        a = bridge.add_topic_callback(topic, PointCloud2, lambda msg: None)
        b = bridge.add_topic_callback(topic, PointCloud2, lambda msg: None)
        bridge._handle_message(topic, PointCloud2())
        a()
        _wait_count(bridge, topic, 1)
        b()
        _wait_count(bridge, topic, 0)
        assert bridge.get_latest(topic) is None


def test_effective_yaml_preserves_points_enabled(tmp_path):
    """Временный YAML запуска сохраняет независимое отключение облака точек."""
    import yaml
    from cobot.commands import instance
    from iiwa_utils import setting_loader

    config = yaml.safe_load((Path(__file__).resolve().parents[2] / "cobot-setting.yaml").read_text(encoding="utf-8"))
    config["digital_twin"]["gazebo"]["cameras"][0]["points_enabled"] = False
    config["digital_twin"]["gazebo"]["cameras"][1]["points_enabled"] = True
    path = tmp_path / "points.yaml"
    path.write_text(yaml.safe_dump(config, allow_unicode=True), encoding="utf-8")
    settings = setting_loader.build_settings(str(path), check_files=True)
    effective_text = instance.settings_to_yaml_text(settings)
    data = yaml.safe_load(effective_text)
    cameras = data["digital_twin"]["gazebo"]["cameras"]
    flags = sorted(bool(item["points_enabled"]) for item in cameras)
    assert flags == [False, True], cameras
    effective = tmp_path / "effective.yaml"
    effective.write_text(effective_text, encoding="utf-8")
    reparsed = setting_loader.build_settings(str(effective), check_files=True)
    assert sorted(entry.points_enabled for entry in reparsed.digital_twin.gazebo.camera_entries) == [False, True]


@pytest.mark.parametrize("reason", ["timeout", "cancel", "disconnect"])
def test_release_on_failure(bridge, monkeypatch, reason):
    from iiwa_web.routers import cameras, ws
    monkeypatch.setattr(cameras, "_ensure_stream_available", lambda *a: None)
    for module in (cameras, ws):
        monkeypatch.setattr(module, "get_bridge", lambda: bridge)
    topic = "/cameras/test/points"
    if reason == "timeout":
        monkeypatch.setattr(bridge, "wait_for_message", lambda *a, **k: None)
        with pytest.raises(cameras.ApiError):
            cameras._latest_ros_message("test", "points")
    else:
        async def exercise():
            sock = AsyncMock()
            event = asyncio.Event()
            async def receive():
                await event.wait()
                return {"type": "websocket.disconnect", "code": 1000}
            sock.receive = receive
            task = asyncio.create_task(ws.ws_camera_stream(sock, "test", "points"))
            async with asyncio.timeout(2):
                while not bridge.count_subscribers(topic):
                    await asyncio.sleep(.01)
                if reason == "cancel":
                    task.cancel()
                    with pytest.raises(asyncio.CancelledError):
                        await task
                else:
                    event.set()
                    await task
            sock.send_json.assert_not_called()
        asyncio.run(exercise())
    assert bridge.count_subscribers(topic) == 0
