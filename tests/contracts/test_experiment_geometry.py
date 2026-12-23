"""Контрактные тесты геометрии TCP, сингулярностей, зазоров и пакетной оценки."""

from __future__ import annotations

import copy
import math
from pathlib import Path

import numpy as np
import pytest

from iiwa_planning.experiments.geometry import (
    GeometryError,
    accuracy_metrics,
    clearance_metrics,
    compare_singularity_metrics,
    deviation_from_line,
    deviation_from_plane,
    evaluate_geometry_batch,
    jacobian_singularities,
    quaternion_rotation_angle,
    tcp_metrics,
)


def test_tcp_metrics_orientation_sign_and_zero_displacement():
    points = [
        {
            "time_from_start": 0.0,
            "tcp_position": [0.0, 0.0, 0.0],
            "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
        {
            "time_from_start": 0.5,
            "tcp_position": [0.5, 0.0, 0.0],
            "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
        {
            "time_from_start": 1.0,
            "tcp_position": [1.0, 0.0, 0.0],
            "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    ]
    metrics = tcp_metrics(points, frame_id="world")
    assert metrics["frame_id"] == "world"
    assert metrics["length_m"] == pytest.approx(1.0)
    assert metrics["direct_displacement_m"] == pytest.approx(1.0)
    assert metrics["displacement_to_length"] == pytest.approx(1.0)
    assert metrics["duration_s"] == pytest.approx(1.0)
    assert metrics["linear"]["peak_velocity_m_s"] == pytest.approx(1.0)
    assert metrics["linear"]["velocity_rms_m_s"] == pytest.approx(1.0)
    assert metrics["linear"]["peak_acceleration_m_s2"] == pytest.approx(0.0)
    assert metrics["orientation"]["available"] is True
    assert metrics["orientation"]["total_angle_rad"] == pytest.approx(0.0)
    assert metrics["units"]["length_m"] == "м"
    # Смена знака кватерниона — та же ориентация, приращение угла равно нулю.
    assert quaternion_rotation_angle([0, 0, 0, 1], [0, 0, 0, -1]) == pytest.approx(0.0)
    flipped = [
        {
            "time_from_start": 0.0,
            "tcp_position": [0.0, 0.0, 0.0],
            "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
        {
            "time_from_start": 1.0,
            "tcp_position": [0.0, 0.0, 0.0],
            "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": -1.0},
        },
    ]
    flipped_metrics = tcp_metrics(flipped)
    assert flipped_metrics["orientation"]["total_angle_rad"] == pytest.approx(0.0)
    assert flipped_metrics["displacement_to_length"] is None
    assert flipped_metrics["displacement_to_length_reason"]


def test_jacobian_singularities_rank_loss_characteristic_length_and_comparison():
    matrix = np.zeros((6, 7), dtype=float)
    for index in range(6):
        matrix[index, index] = 1.0
    full = jacobian_singularities(
        [matrix], characteristic_length_m=0.5, frame_id="world", times=[0.0]
    )
    assert full["available"] is True
    point = full["points"][0]
    assert point["full_rank"] is True
    # Линейные строки нормированы характерной длиной 0.5 м → СЧ 2,2,2,1,1,1.
    assert point["condition_number"] == pytest.approx(2.0)
    assert point["manipulability_yoshikawa"] == pytest.approx(8.0)
    assert point["characteristic_length_m"] == 0.5
    assert point["row_order"] == ["vx", "vy", "vz", "wx", "wy", "wz"]
    # Нулевая строка — потеря ранга и отсутствие конечного числа обусловленности.
    deficient = matrix.copy()
    deficient[5, :] = 0.0
    loss = jacobian_singularities(
        [deficient], characteristic_length_m=0.5, frame_id="world"
    )
    loss_point = loss["points"][0]
    assert loss_point["full_rank"] is False
    assert loss_point["rank_deficient"] is True
    assert loss_point["condition_number"] is None
    assert "ранг" in loss_point["condition_reason"]
    assert loss["global"]["condition_number_available"] is False
    assert loss["global"]["condition_number_max"] is None
    # Несовместимые нормировки отклоняются при сравнении.
    other = jacobian_singularities([matrix], characteristic_length_m=1.0, frame_id="world")
    with pytest.raises(GeometryError) as error:
        compare_singularity_metrics(full, other)
    assert error.value.code == "INCOMPATIBLE_SINGULARITY_NORMALIZATION"
    with pytest.raises(GeometryError):
        jacobian_singularities([matrix], characteristic_length_m=0.0)
    assert compare_singularity_metrics(full, full) is True


def test_clearance_separates_environment_self_collision_sentinels_and_interpolation():
    distances = [0.2, 0.1, 0.0, 1e9, None, 0.03]
    collisions = [False, False, True, True, False, False]
    nearest = [
        {"a": "base", "b": "box"}, {"a": "base", "b": "box"},
        {"a": "link1", "b": "link2"}, {"a": "x", "b": "y"}, None,
        {"a": "tcp", "b": "box"},
    ]
    metrics = clearance_metrics(
        distances,
        times=[0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
        thresholds=[0.01, 0.05, 0.1],
        collisions=collisions,
        nearest_bodies=nearest,
        self_distances=[0.2, 0.2, 0.2, 0.2, 0.2, 0.2],
        self_collisions=[False, False, False, False, False, False],
        measurement_resolution_m=0.01,
    )
    env = metrics["environment"]
    assert env["available"] is True
    assert env["valid_count"] == 4
    assert env["missing_count"] == 2
    assert env["missing_indices"] == [3, 4]
    assert env["minimum_m"] == pytest.approx(0.0)
    assert env["minimum_index"] == 2
    assert env["maximum_m"] == pytest.approx(0.2)
    assert env["mean_m"] == pytest.approx((0.2 + 0.1 + 0.0 + 0.03) / 4)
    assert env["collision_detected"] is True
    assert env["collision_count"] == 1
    assert env["nearest_bodies"] == {"a": "link1", "b": "link2"}
    assert env["measurement_resolution_m"] == 0.01
    assert "между точками" in metrics["warning"]
    assert metrics["self_collisions"]["available"] is True
    assert metrics["self_collisions"]["minimum_m"] == pytest.approx(0.2)
    absent = clearance_metrics([0.2, 0.1], times=[0.0, 1.0])
    assert absent["self_collisions"]["available"] is False
    assert absent["self_collisions"]["reason"]
    # Кратковременное сближение: линейно 0.02 → 0.06 за 1 с при пороге 0.05.
    near = clearance_metrics(
        [0.02, 0.06],
        times=[0.0, 1.0],
        thresholds=[0.05],
    )["environment"]
    assert near["thresholds"]["0.05"]["time_below_s"] == pytest.approx(0.75)
    assert near["thresholds"]["0.05"]["point_fraction_below"] == pytest.approx(0.5)


def test_accuracy_metrics_tolerance_and_absence_without_reference():
    result = accuracy_metrics(
        final_position=[0.101, 0.0, 0.0],
        target_position=[0.1, 0.0, 0.0],
        final_orientation={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        target_orientation={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        final_joints=[0.0] * 7,
        target_joints=[0.0] * 7,
        tcp_points=[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        times=[0.0, 1.0],
        reference={"type": "plane", "point": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0]},
        tolerances={
            "position_m": 0.01,
            "orientation_rad": 0.01,
            "joints_rad": 0.01,
            "plane_m": 0.001,
        },
    )
    assert result["position"]["conforms"] is True
    assert result["plane"]["maximum"] == pytest.approx(0.0)
    assert result["plane"]["time_outside_tolerance_s"] == pytest.approx(0.0)
    # Успешная цель, но отклонение от плоскости 3 мм при допуске 1 мм.
    tolerance_failure = accuracy_metrics(
        final_position=[0.1, 0.0, 0.0],
        target_position=[0.1, 0.0, 0.0],
        tcp_points=[[0.0, 0.0, 0.0], [1.0, 0.0, 0.003]],
        times=[0.0, 1.0],
        reference={"type": "plane", "point": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0]},
        tolerances={"position_m": 0.001, "plane_m": 0.001},
    )
    assert tolerance_failure["position"]["conforms"] is True
    assert tolerance_failure["plane"]["conforms"] is False
    assert tolerance_failure["plane"]["maximum"] == pytest.approx(0.003)
    assert tolerance_failure["plane"]["violation_point"] == 1
    assert tolerance_failure["operation_conforms"] is False
    assert tolerance_failure["violations"][0]["kind"] == "plane"
    # Без эталона вывод об отклонении отсутствует, а не равен нулю.
    without = accuracy_metrics(
        final_position=[0.1, 0.0, 0.0],
        target_position=[0.1, 0.0, 0.0],
        tcp_points=[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
        times=[0.0, 1.0],
        tolerances={"position_m": 0.001, "plane_m": 0.001},
    )
    assert without["plane"]["available"] is False
    assert without["plane"].get("maximum") is None
    line_deviation = deviation_from_line([[0.0, 1.0, 0.0]], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    assert line_deviation[0] == pytest.approx(1.0)
    plane_deviation = deviation_from_plane([[0.0, 0.0, 2.0]], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0])
    assert plane_deviation[0] == pytest.approx(2.0)


def test_evaluate_geometry_batch_chunks_are_equal_and_snapshot_is_not_mutated():
    snapshot = {"snapshot_id": "snap_1", "tag": "local-scene", "objects": [{"id": "box"}]}
    original = copy.deepcopy(snapshot)
    points = [{"positions": [float(index), 0.0, 0.0]} for index in range(5)]

    def evaluator(chunk, local_snapshot):
        local_snapshot["objects"].append({"id": "temporary"})
        return [
            {
                "positions": list(point["positions"]),
                "tag": local_snapshot.get("tag"),
                "snapshot_id": local_snapshot.get("snapshot_id"),
            }
            for point in chunk
        ]

    whole = evaluate_geometry_batch(
        points, snapshot=snapshot, evaluator=evaluator, chunk_size=5, frame_id="world"
    )
    chunked = evaluate_geometry_batch(
        points, snapshot=snapshot, evaluator=evaluator, chunk_size=2, frame_id="world"
    )
    assert whole["evaluations"] == chunked["evaluations"]
    assert whole["point_count"] == 5
    assert whole["local_snapshot"] is True
    assert whole["visually_unchanged_scene"] is True
    assert whole["frame_id"] == "world"
    assert chunked["chunk_size"] == 2
    assert snapshot == original
    # Без вычислителя пакетный вызов отказывает, а не подменяет MoveIt.
    with pytest.raises(GeometryError) as error:
        evaluate_geometry_batch(points, snapshot=snapshot)
    assert error.value.code == "EVALUATOR_UNAVAILABLE"


def test_native_geometry_batch_matches_moveit_frame_tool_scene_and_chunks(tmp_path):
    """Сверяет нативный пакет с MoveIt, фреймом, инструментом и неизменностью сцены."""
    import os
    import subprocess
    import sys
    import time

    import yaml

    contracts_dir = Path(__file__).resolve().parent
    if str(contracts_dir) not in sys.path:
        sys.path.insert(0, str(contracts_dir))
    import test_robot_api as harness

    repo = contracts_dir.parents[1]
    install = repo / "install"
    if not (install / "setup.bash").is_file():
        pytest.skip("Не собран штатный install для изолированной симуляции")
    root = tmp_path / "native_geometry"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir(parents=True)
    home.mkdir(parents=True)
    ws = harness.InstalledWorkspace(
        root=root, install=install, build=root / "build", log=root / "log",
        workdir=workdir, home=home,
    )
    setting = harness._write_setting(ws, root / "setting.yaml")
    setting_data = yaml.safe_load(setting.read_text(encoding="utf-8"))
    setting_data["digital_twin"]["gazebo"]["cameras"] = []
    setting.write_text(yaml.safe_dump(setting_data, allow_unicode=True), encoding="utf-8")
    env, _public_domain, drive_domain, partition = harness._session_env(ws, "geom_native")
    session = harness.StackSession.__new__(harness.StackSession)
    session.ws = ws
    session.setting = setting
    session.timeout = 30.0
    session.log_path = root / "launch.log"
    session.env = env
    session.domain = env["ROS_DOMAIN_ID"]
    session.drive_domain = drive_domain
    session.partition = partition
    command = (
        "set -e\nsource /opt/ros/jazzy/setup.bash\n"
        f"source '{install}/setup.bash'\n"
        "exec ros2 launch iiwa_bringup iiwa.launch.py "
        f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
        "runtime_viewer:=headless rviz:=false simulation_timeout:=30 "
        f"motion_manager:=true motion_drive_domain:={drive_domain}"
    )
    session._log_handle = open(session.log_path, "w", encoding="utf-8")
    session.proc = subprocess.Popen(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=workdir, env=env, stdout=session._log_handle,
        stderr=subprocess.STDOUT, start_new_session=True, text=True,
    )
    probe_script = root / "native_geometry_probe.py"
    probe_script.write_text(
        r"""import copy
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import serialize_message
from moveit_msgs.msg import PlanningScene
from iiwa_msgs.msg import GeometryBatchPoint
from iiwa_msgs.srv import (
    ComputeFK, ComputeJacobian, EvaluateGeometryBatch,
    GetPlannerRegistry, GetSceneSnapshot,
)
from iiwa_planning.experiments.trajectory import generic_message_to_dict


def main():
    rclpy.init()
    node = Node("native_geometry_contract")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    clients = {}

    def call(service_type, name, request, timeout=30.0):
        client = clients.get(name)
        if client is None:
            client = node.create_client(service_type, name)
            clients[name] = client
        if not client.wait_for_service(timeout_sec=15.0):
            raise AssertionError(f"Сервис {name} недоступен")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        if not future.done():
            raise AssertionError(f"Сервис {name} не ответил")
        return future.result()

    call(GetPlannerRegistry, "/planning/get_planners", GetPlannerRegistry.Request())
    before_scene = call(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request())
    assert before_scene.success, before_scene.message
    assert before_scene.scene.world.collision_objects, "Живая сцена должна содержать объекты"

    def stable_object(obj):
        record = generic_message_to_dict(copy.deepcopy(obj))
        record.pop("header", None)
        if isinstance(record.get("pose"), dict):
            record["pose"].pop("header", None)
        return record

    def canonical_objects(objects):
        return sorted((stable_object(obj) for obj in objects), key=lambda item: str(item.get("id")))

    def canonical_acm(matrix):
        record = generic_message_to_dict(copy.deepcopy(matrix))
        names = list(record.get("entry_names") or [])
        entries = list(record.get("entry_values") or [])
        pairs = []
        for index, name in enumerate(names):
            enabled = list((entries[index] or {}).get("enabled") or []) if index < len(entries) else []
            pairs.append((name, sorted(names[j] for j, flag in enumerate(enabled) if flag and j < len(names))))
        return sorted(pairs)

    objects_before = canonical_objects(before_scene.scene.world.collision_objects)
    acm_before = canonical_acm(before_scene.scene.allowed_collision_matrix)
    q_home = [0.0] * 7
    q_work = [0.0, 0.0, 0.0, -1.5707963267948966, 0.0, 1.5707963267948966, 0.0]

    def geometry(points, *, frame_id="world", link_name="tcp"):
        request = EvaluateGeometryBatch.Request()
        request.snapshot_id = "live_scene_snapshot"
        request.frame_id = frame_id
        request.link_name = link_name
        request.group_name = "iiwa_arm"
        request.characteristic_length_m = 0.5
        request.rank_tolerance = 1e-9
        request.planning_scene = PlanningScene()
        for positions in points:
            point = GeometryBatchPoint()
            point.positions = [float(value) for value in positions]
            request.points.append(point)
        response = call(EvaluateGeometryBatch, "/planning/evaluate_geometry_batch", request)
        assert response.success, response.code + ": " + response.message
        return response

    whole = geometry([q_home, q_work])
    first = geometry([q_home])
    second = geometry([q_work])
    assert len(whole.results) == 2
    for left, right in zip(whole.results, [first.results[0], second.results[0]]):
        assert abs(left.tcp_pose.position.x - right.tcp_pose.position.x) < 1e-9
        assert abs(left.tcp_pose.position.y - right.tcp_pose.position.y) < 1e-9
        assert abs(left.tcp_pose.position.z - right.tcp_pose.position.z) < 1e-9
        assert len(left.jacobian) == 42
        assert max(abs(float(a) - float(b)) for a, b in zip(left.jacobian, right.jacobian)) < 1e-9

    for index, q in enumerate((q_home, q_work)):
        fk_request = ComputeFK.Request()
        fk_request.joint_positions = [float(value) for value in q]
        fk_request.link_name = "tcp"
        fk_request.frame_id = "world"
        fk_request.check_collisions = False
        fk = call(ComputeFK, "/planning/forward_kinematics", fk_request)
        assert fk.success, fk.message
        result = whole.results[index]
        assert abs(result.tcp_pose.position.x - fk.pose.pose.position.x) < 1e-9
        assert abs(result.tcp_pose.position.y - fk.pose.pose.position.y) < 1e-9
        assert abs(result.tcp_pose.position.z - fk.pose.pose.position.z) < 1e-9
        jacobian_request = ComputeJacobian.Request()
        jacobian_request.joint_positions = [float(value) for value in q]
        jacobian_request.link_name = "tcp"
        jacobian_request.reference_frame = "world"
        jacobian_request.use_reference_point = False
        jacobian = call(ComputeJacobian, "/planning/jacobian", jacobian_request)
        assert jacobian.success, jacobian.message
        assert jacobian.rows == 6 and jacobian.cols == 7
        assert max(abs(float(a) - float(b)) for a, b in zip(jacobian.matrix, result.jacobian)) < 1e-8

    for link_name in ("tcp", "link7"):
        frame_fk = ComputeFK.Request()
        frame_fk.joint_positions = [float(value) for value in q_work]
        frame_fk.link_name = link_name
        frame_fk.frame_id = "base_link"
        frame_fk.check_collisions = False
        moveit_frame_pose = call(ComputeFK, "/planning/forward_kinematics", frame_fk)
        assert moveit_frame_pose.success, moveit_frame_pose.message
        framed = geometry([q_work], frame_id="base_link", link_name=link_name)
        framed_pose = framed.results[0].tcp_pose
        assert abs(framed_pose.position.x - moveit_frame_pose.pose.pose.position.x) < 1e-8
        assert abs(framed_pose.position.y - moveit_frame_pose.pose.pose.position.y) < 1e-8
        assert abs(framed_pose.position.z - moveit_frame_pose.pose.pose.position.z) < 1e-8
        dot = abs(
            float(framed_pose.orientation.x) * float(moveit_frame_pose.pose.pose.orientation.x)
            + float(framed_pose.orientation.y) * float(moveit_frame_pose.pose.pose.orientation.y)
            + float(framed_pose.orientation.z) * float(moveit_frame_pose.pose.pose.orientation.z)
            + float(framed_pose.orientation.w) * float(moveit_frame_pose.pose.pose.orientation.w)
        )
        assert abs(dot - 1.0) < 1e-6

    after_scene = call(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request())
    assert after_scene.success and after_scene.revision == before_scene.revision
    assert after_scene.epoch == before_scene.epoch
    objects_after = canonical_objects(after_scene.scene.world.collision_objects)
    assert objects_after == objects_before, "Объекты живой Planning Scene изменились"
    acm_after = canonical_acm(after_scene.scene.allowed_collision_matrix)
    assert acm_after == acm_before, "Матрица разрешённых столкновений живой сцены изменилась"
    node.destroy_node()
    rclpy.shutdown()
    print("NATIVE_GEOMETRY_OK")


if __name__ == "__main__":
    main()
""",
        encoding="utf-8",
    )
    command = (
        "set -e\nsource /opt/ros/jazzy/setup.bash\n"
        f"source '{install}/setup.bash'\n"
        f"python3 '{probe_script}'"
    )
    try:
        session.wait_for_ready(timeout=90.0)
        result = subprocess.run(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=workdir,
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=90.0,
        )
        assert result.returncode == 0, (
            "Проба нативной геометрии завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}\n"
            f"Журнал запуска (хвост):\n{session.log_text()[-5000:]}"
        )
        assert "NATIVE_GEOMETRY_OK" in result.stdout
    finally:
        try:
            session.stop()
        except Exception:
            pass
