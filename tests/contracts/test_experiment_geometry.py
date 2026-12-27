"""Контрактные тесты геометрии TCP, сингулярностей, зазоров и пакетной оценки."""

from __future__ import annotations

import copy
import math
from pathlib import Path

import numpy as np
import pytest

from iiwa_planning.experiments import motion
from iiwa_planning.experiments import swept_volume
from iiwa_planning.experiments.geometry import (
    GeometryError,
    accuracy_metrics,
    angular_acceleration_metrics,
    clearance_metrics,
    compare_singularity_metrics,
    compute_motion_metrics,
    deviation_from_line,
    deviation_from_plane,
    elbow_deviation_metrics,
    evaluate_geometry_batch,
    jacobian_singularities,
    linear_jerk_metrics,
    max_clearance_metrics,
    normalize_time_grid,
    quaternion_rotation_angle,
    tcp_metrics,
    weighted_derivative_summary,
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
        # Положение центра joint4 сверяется с прямой кинематикой MoveIt.
        elbow_fk = ComputeFK.Request()
        elbow_fk.joint_positions = [float(value) for value in q]
        elbow_fk.link_name = "link4"
        elbow_fk.frame_id = "world"
        elbow_fk.check_collisions = False
        elbow_pose = call(ComputeFK, "/planning/forward_kinematics", elbow_fk)
        assert elbow_pose.success, elbow_pose.message
        assert abs(result.elbow_position.x - elbow_pose.pose.pose.position.x) < 1e-6
        assert abs(result.elbow_position.y - elbow_pose.pose.pose.position.y) < 1e-6
        assert abs(result.elbow_position.z - elbow_pose.pose.pose.position.z) < 1e-6
        assert "link4" in list(result.link_names)
        assert len(result.link_transforms) == len(result.link_names) * 16
        link4_index = list(result.link_names).index("link4")
        link4_translation = [
            result.link_transforms[link4_index * 16 + 3],
            result.link_transforms[link4_index * 16 + 7],
            result.link_transforms[link4_index * 16 + 11],
        ]
        assert max(
            abs(link4_translation[axis] - getattr(result.elbow_position, "xyz"[axis]))
            for axis in range(3)
        ) < 1e-9
        # Смещённая база/фрейм анализа: J4 и FK в base_link и link2.
        for shifted_frame in ("base_link", "link2"):
            shifted_fk = ComputeFK.Request()
            shifted_fk.joint_positions = [float(value) for value in q]
            shifted_fk.link_name = "link4"
            shifted_fk.frame_id = shifted_frame
            shifted_fk.check_collisions = False
            shifted_pose = call(ComputeFK, "/planning/forward_kinematics", shifted_fk)
            assert shifted_pose.success, shifted_pose.message
            shifted_result = geometry(
                [q], frame_id=shifted_frame, link_name="tcp"
            ).results[0]
            assert abs(shifted_result.elbow_position.x - shifted_pose.pose.pose.position.x) < 1e-6
            assert abs(shifted_result.elbow_position.y - shifted_pose.pose.pose.position.y) < 1e-6
            assert abs(shifted_result.elbow_position.z - shifted_pose.pose.pose.position.z) < 1e-6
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
    if objects_after != objects_before:
        before_map = {str(item.get("id")): item for item in objects_before}
        after_map = {str(item.get("id")): item for item in objects_after}
        changed = {
            key: {"before": before_map.get(key), "after": after_map.get(key)}
            for key in set(before_map) | set(after_map)
            if before_map.get(key) != after_map.get(key)
        }
        raise AssertionError(f"Объекты живой Planning Scene изменились: {changed}")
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


def _axis_quat(axis, angle):
    vector = np.asarray(axis, dtype=float)
    vector = vector / np.linalg.norm(vector)
    half = float(angle) / 2.0
    return [*(vector * math.sin(half)), math.cos(half)]


def _quat_mul(left, right):
    x1, y1, z1, w1 = left
    x2, y2, z2, w2 = right
    return [
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ]


def _orientation_dict(quat):
    return {"x": quat[0], "y": quat[1], "z": quat[2], "w": quat[3]}


def test_time_normalization_forms_conflict_repeat_decrease_gap_and_geometry_survives():
    def point(t, format_kind="both", elbow=None):
        item = {"tcp_position": [0.0, 0.0, 0.0]}
        if format_kind in ("both", "ros"):
            item["time_from_start"] = {
                "sec": int(math.floor(t)),
                "nanosec": int(round((t - math.floor(t)) * 1e9)),
            }
        if format_kind in ("both", "seconds"):
            item["time_from_start_s"] = float(t)
        if elbow is not None:
            item["elbow_position_m"] = list(elbow)
        return item

    matching = [point(0.0), point(0.5), point(1.25)]
    grid = normalize_time_grid(matching)
    assert grid["available"] is True
    assert grid["times"] == pytest.approx([0.0, 0.5, 1.25])
    # Совпадающие метки разных форм в пределах 1 нс допустимы.
    near = [dict(point(1.0), time_from_start_s=1.0 + 5e-10)]
    near_grid = normalize_time_grid(near)
    assert near_grid["available"] is True
    assert near_grid["times"] == pytest.approx([1.0 + 5e-10])
    # Конфликт форм более 1 нс.
    conflict = [
        point(0.0),
        {
            "time_from_start_s": 1.0,
            "time_from_start": {"sec": 1, "nanosec": 5_000_000},
            "tcp_position": [0.0, 0.0, 0.0],
        },
    ]
    bad = normalize_time_grid(conflict)
    assert bad["available"] is False
    assert bad["index"] == 1
    assert "конфликт" in bad["reason"]
    # Повтор метки.
    repeated = normalize_time_grid([point(0.0), point(0.0)])
    assert repeated["available"] is False and repeated["index"] == 1
    assert "повтор" in repeated["reason"]
    # Убывание метки.
    decreasing = normalize_time_grid([point(0.0), point(2.0), point(1.0)])
    assert decreasing["available"] is False and decreasing["index"] == 2
    assert "убывают" in decreasing["reason"]
    # Пропуск метки в середине ряда.
    missing = [
        point(0.0),
        {"tcp_position": [0.0, 0.0, 0.0]},
        point(2.0),
    ]
    gap = normalize_time_grid(missing)
    assert gap["available"] is False and gap["index"] == 1
    assert "отсутствует" in gap["reason"]
    # Геометрические оценки по корректным конфигурациям остаются доступны.
    elbow_points = [
        point(0.0, "both", [0.0, 0.0, 0.0]),
        {"tcp_position": [0.0, 0.0, 0.0], "elbow_position_m": [0.5, 0.2, 0.0]},
        point(1.0, "both", [1.0, 0.0, 0.0]),
    ]
    elbow = elbow_deviation_metrics(elbow_points)
    assert elbow["available"] is True
    assert elbow["maximum_m"] == pytest.approx(0.2)
    assert elbow["index"] == 1
    assert elbow["time_s"] is None


def test_angular_acceleration_constant_axis_change_ambiguity_and_zero_quaternion():
    # Постоянное вращение вокруг Z с изменённым знаком второго кватерниона.
    constant = []
    for t, angle, sign in ((0.0, 0.0, 1.0), (0.1, 0.1, -1.0), (0.3, 0.3, 1.0)):
        quat = [sign * value for value in _axis_quat([0, 0, 1], angle)]
        constant.append(
            {
                "time_from_start_s": t,
                "tcp_position": [0.0, 0.0, 0.0],
                "tcp_orientation": _orientation_dict(quat),
            }
        )
    result = angular_acceleration_metrics(constant, frame_id="world")
    assert result["available"] is True
    assert result["sample_count"] == 1
    assert abs(result["peak"]) <= 1e-8
    assert abs(result["rms"]) <= 1e-8
    assert all(abs(component) <= 1e-8 for component in result["samples"][0]["vector"])
    assert result["samples"][0]["start_index"] == 0
    assert result["samples"][0]["end_index"] == 2
    assert result["samples"][0]["weight_s"] == pytest.approx(0.15)
    # Смена оси при постоянном модуле скорости: 0,5 рад вокруг X, затем Y.
    q0 = _axis_quat([1, 0, 0], 0.0)
    q1 = _axis_quat([1, 0, 0], 0.5)
    q2 = _quat_mul(_axis_quat([0, 1, 0], 0.5), q1)
    change = [
        {
            "time_from_start_s": t,
            "tcp_position": [0.0, 0.0, 0.0],
            "tcp_orientation": _orientation_dict(quat),
        }
        for t, quat in ((0.0, q0), (1.0, q1), (2.0, q2))
    ]
    change_result = angular_acceleration_metrics(change)
    assert change_result["available"] is True
    vector = change_result["samples"][0]["vector"]
    assert vector[0] == pytest.approx(-0.5, abs=1e-8)
    assert vector[1] == pytest.approx(0.5, abs=1e-8)
    assert vector[2] == pytest.approx(0.0, abs=1e-8)
    assert change_result["samples"][0]["time_s"] == pytest.approx(1.0)
    assert change_result["unit"] == "рад/с²"
    # Неоднозначное вращение на π помечает ускорение недоступным, независимые показатели живы.
    ambiguous = [
        {
            "time_from_start_s": t,
            "tcp_position": [0.1 * t ** 3, 0.0, 0.0],
            "tcp_orientation": _orientation_dict(_axis_quat([1, 0, 0], angle)),
        }
        for t, angle in ((0.0, 0.0), (1.0, math.pi), (2.0, math.pi), (3.0, math.pi))
    ]
    angular = angular_acceleration_metrics(ambiguous)
    assert angular["available"] is False
    assert "π" in angular["reason"]
    assert angular["problem_pair"] == [0, 1]
    jerk = linear_jerk_metrics(ambiguous)
    assert jerk["available"] is True
    # Нулевой кватернион в точке также отключает только зависимый канал.
    zero = copy.deepcopy(constant)
    zero[1]["tcp_orientation"] = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}
    zero_result = angular_acceleration_metrics(zero)
    assert zero_result["available"] is False
    assert "нулевой" in zero_result["reason"]
    assert "1" in zero_result["reason"]


def test_linear_jerk_divided_differences_cubic_quadratic_and_no_fictitious_edges():
    cubic = [
        {
            "time_from_start_s": t,
            "tcp_position": [0.1 * t ** 3, -0.2 * t ** 3, t ** 2],
        }
        for t in (0.0, 0.1, 0.3, 0.6, 1.0)
    ]
    result = linear_jerk_metrics(cubic)
    assert result["available"] is True
    assert result["sample_count"] == 2  # только два реальных окна, без краевых нулей
    assert [sample["start_index"] for sample in result["samples"]] == [0, 1]
    assert [sample["end_index"] for sample in result["samples"]] == [3, 4]
    for sample in result["samples"]:
        assert sample["vector"][0] == pytest.approx(0.6, abs=1e-8)
        assert sample["vector"][1] == pytest.approx(-1.2, abs=1e-8)
        assert sample["vector"][2] == pytest.approx(0.0, abs=1e-8)
        assert sample["time_s"] == pytest.approx(
            sum(t for t in (0.0, 0.1, 0.3, 0.6, 1.0)[sample["start_index"]:sample["end_index"] + 1]) / 4.0
        )
    assert result["samples"][0]["weight_s"] == pytest.approx((0.6 - 0.0) / 3.0)
    assert result["samples"][1]["weight_s"] == pytest.approx((1.0 - 0.1) / 3.0)
    assert result["unit"] == "м/с³"
    # Квадратичный закон на равномерной и неравномерной сетках даёт нулевой рывок.
    for times in ((0.0, 0.2, 0.4, 0.6, 0.8), (0.0, 0.1, 0.35, 0.8, 1.5)):
        quadratic = [
            {
                "time_from_start_s": t,
                "tcp_position": [0.5 * t * t, -0.25 * t * t, 2.0 * t],
            }
            for t in times
        ]
        zero = linear_jerk_metrics(quadratic)
        assert zero["available"] is True
        assert zero["sample_count"] == len(times) - 3
        for sample in zero["samples"]:
            assert max(abs(value) for value in sample["vector"]) <= 1e-8
    # Три точки: одно угловое ускорение доступно, рывок недоступен с русской причиной.
    three = [
        {
            "time_from_start_s": t,
            "tcp_position": [0.0, 0.0, 0.0],
            "tcp_orientation": _orientation_dict(_axis_quat([0, 0, 1], 0.1 * t)),
        }
        for t in (0.0, 1.0, 2.0)
    ]
    angular = angular_acceleration_metrics(three)
    assert angular["available"] is True and angular["sample_count"] == 1
    jerk = linear_jerk_metrics(three)
    assert jerk["available"] is False
    assert "требуется не менее четырёх точек" in jerk["reason"]


def test_derivative_weights_stats_integral_and_single_window_coverage():
    samples = [
        {"start_index": 0, "end_index": 3, "time_s": 0.0, "weight_s": 0.1, "norm": 1.0},
        {"start_index": 1, "end_index": 4, "time_s": 0.4, "weight_s": 0.2, "norm": 3.0},
    ]
    summary = weighted_derivative_summary(
        samples, duration_s=0.3, kind="linear_jerk", metric_prefix="tcp_linear_jerk"
    )
    assert summary["available"] is True
    assert summary["peak"] == pytest.approx(3.0)
    assert summary["mean"] == pytest.approx(7.0 / 3.0)
    assert summary["rms"] == pytest.approx(math.sqrt(19.0 / 3.0))
    assert summary["integral_square"] == pytest.approx(1.9)
    assert summary["weight_sum_s"] == pytest.approx(0.3)
    assert summary["coverage_fraction"] == pytest.approx(1.0)
    assert "w[i]" in summary["weights_rule"]
    # Единственное доступное окно на четырёх точках с шагом 0,1 с.
    single = [
        {"time_from_start_s": index * 0.1, "tcp_position": [0.0, 0.0, index * 0.0]}
        for index in range(4)
    ]
    jerk = linear_jerk_metrics(single)
    assert jerk["available"] is True
    assert jerk["sample_count"] == 1
    assert jerk["samples"][0]["weight_s"] == pytest.approx(0.1)
    assert jerk["weight_sum_s"] == pytest.approx(0.1)
    assert jerk["coverage_fraction"] == pytest.approx(0.1 / 0.3)
    assert motion.MOTION_METRIC_UNITS["tcp_linear_jerk_peak_m_s3"] == "м/с³"
    assert motion.MOTION_METRIC_UNITS["tcp_angular_acceleration_peak_rad_s2"] == "рад/с²"
    assert motion.MOTION_METRIC_UNITS["tcp_linear_jerk_squared_integral_m2_s5"] == "м²/с⁵"


def test_max_clearance_from_environment_maximum_handles_gaps_zero_sentinels_and_self():
    points = [
        {"clearance_m": 0.03},
        {"clearance_m": 0.11},
        {"clearance_m": None},
        {"clearance_m": 0.06},
    ]
    result = max_clearance_metrics(points)
    assert result["available"] is True
    assert result["maximum_m"] == pytest.approx(0.11)
    assert result["value"] == pytest.approx(0.11)
    assert result["used_count"] == 3
    assert result["skipped_count"] == 1
    assert result["missing_indices"] == [2]
    assert result["unit"] == "м"
    # Ноль — действительное расстояние, а не пропуск.
    zero = max_clearance_metrics([{"clearance_m": 0.0}, {"clearance_m": None}])
    assert zero["available"] is True
    assert zero["maximum_m"] == pytest.approx(0.0)
    assert zero["used_count"] == 1 and zero["skipped_count"] == 1
    # Служебные значения, отрицательные и нечисловые исключаются.
    filtered = max_clearance_metrics(
        [{"clearance_m": 1e9}, {"clearance_m": -0.1}, {"distance_m": None}, {"distance_m": 0.05}]
    )
    assert filtered["available"] is True
    assert filtered["maximum_m"] == pytest.approx(0.05)
    assert filtered["used_count"] == 1 and filtered["skipped_count"] == 3
    # Пустая сцена или отсутствие действительных отсчётов.
    empty = max_clearance_metrics([])
    assert empty["available"] is False and empty["value"] is None
    assert "нет действительных расстояний" in empty["reason"]
    assert max_clearance_metrics([{"clearance_m": 1e9}])["available"] is False
    # Независимость от самоколлизий: максимум окружения не меняется.
    clearance = clearance_metrics(
        [0.03, 0.05, None, 0.11],
        times=[0.0, 1.0, 2.0, 3.0],
        self_distances=[0.001, 0.002, 0.003, 0.004],
        self_collisions=[True, False, False, False],
    )
    env = clearance["environment"]
    assert env["maximum_m"] == pytest.approx(0.11)
    assert env["valid_count"] == 3 and env["missing_count"] == 1
    assert env["used_count"] == 3 and env["skipped_count"] == 1
    assert clearance["max_clearance_m"] == pytest.approx(0.11)
    assert clearance["self_collisions"]["minimum_m"] == pytest.approx(0.001)
    connected = max_clearance_metrics(clearance_result=clearance)
    assert connected["maximum_m"] == pytest.approx(0.11)
    assert connected["used_count"] == 3 and connected["skipped_count"] == 1


def test_elbow_deviation_straight_projection_coincident_ties_and_single_pose():
    def result_for(positions, times=None):
        points = []
        for index, position in enumerate(positions):
            item = {"elbow_position_m": list(position)}
            if times is not None:
                item["time_from_start_s"] = times[index]
            points.append(item)
        return elbow_deviation_metrics(points, frame_id="world", reference_joint="joint4")

    straight = result_for([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]], [0.0, 1.0, 2.0])
    assert straight["available"] is True
    assert straight["maximum_m"] == pytest.approx(0.0)
    assert straight["reference_joint"] == "joint4"
    # Проекция выходит за конец отрезка: максимум 0,3 м в точке с индексом 2.
    projection = result_for(
        [[0.0, 0.0, 0.0], [0.5, 0.2, 0.0], [1.3, 0.0, 0.0], [1.0, 0.0, 0.0]],
        [0.0, 0.5, 1.0, 1.5],
    )
    assert projection["maximum_m"] == pytest.approx(0.3)
    assert projection["index"] == 2
    assert projection["time_s"] == pytest.approx(1.0)
    assert projection["start_m"] == pytest.approx([0.0, 0.0, 0.0])
    assert projection["end_m"] == pytest.approx([1.0, 0.0, 0.0])
    assert projection["elbow_at_max_m"] == pytest.approx([1.3, 0.0, 0.0])
    # Возвращение к старту: концы совпадают.
    returning = result_for([[0.0, 0.0, 0.0], [0.15, 0.0, 0.0], [0.0, 0.0, 0.0]])
    assert returning["maximum_m"] == pytest.approx(0.15)
    same = result_for([[0.2, 0.1, 0.3]] * 3)
    assert same["maximum_m"] == pytest.approx(0.0)
    # Равные максимумы: возвращается первая точка.
    tie = result_for(
        [[0.0, 0.0, 0.0], [1.0, 0.2, 0.0], [1.0, 0.2, 0.0], [2.0, 0.0, 0.0]],
        [0.0, 1.0, 2.0, 3.0],
    )
    assert tie["maximum_m"] == pytest.approx(0.2)
    assert tie["index"] == 1
    # Одна достоверная поза даёт нулевое отклонение.
    single = result_for([[0.4, 0.1, 0.2]], [0.0])
    assert single["available"] is True and single["maximum_m"] == pytest.approx(0.0)
    # Отсутствие модели/координат опоры — русская причина.
    missing = elbow_deviation_metrics([{"tcp_position": [0.0, 0.0, 0.0]}])
    assert missing["available"] is False
    assert "joint4" in missing["reason"]


def _cube_triangles(size):
    h = float(size) / 2.0
    vertices = [
        [-h, -h, -h], [h, -h, -h], [h, h, -h], [-h, h, -h],
        [-h, -h, h], [h, -h, h], [h, h, h], [-h, h, h],
    ]
    faces = [
        (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
        (0, 4, 7), (0, 7, 3), (1, 2, 6), (1, 6, 5),
    ]
    return [[vertices[index] for index in face] for face in faces]


def test_voxel_grid_stationary_overlap_negative_rotation_mesh_and_unsupported():
    cube = {
        "name": "cube",
        "type": "box",
        "size": [0.02, 0.02, 0.02],
        "pose": {"position": {"x": 0.01, "y": 0.01, "z": 0.01}},
    }
    stationary = swept_volume.voxelize_bodies(
        [cube], voxel_size_m=0.01, include_cells=True
    )
    assert stationary["available"] is True
    assert stationary["unique_cells"] == 8
    assert stationary["volume_m3"] == pytest.approx(0.000008)
    assert len(stationary["cells"]) == 8
    # Повтор позы не меняет объединение и объём.
    repeated = swept_volume.voxelize_swept(
        [dict(cube, link="l", local_pose=cube["pose"])],
        [{"l": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}}] * 5,
        voxel_size_m=0.01,
    )
    assert repeated["available"] is True
    assert repeated["pose_count"] == 5
    assert repeated["unique_cells"] == 8
    assert repeated["volume_m3"] == pytest.approx(0.000008)
    # Перекрывающиеся тела объединяются по уникальным ячейкам.
    second = copy.deepcopy(cube)
    second["name"] = "cube_2"
    second["pose"] = {"position": {"x": 0.02, "y": 0.01, "z": 0.01}}
    overlapping = swept_volume.voxelize_bodies([cube, second], voxel_size_m=0.01)
    assert overlapping["unique_cells"] == 12
    assert overlapping["volume_m3"] == pytest.approx(12 * 1e-6)
    # Отрицательные индексы сохраняются в разреженном множестве.
    negative = copy.deepcopy(cube)
    negative["pose"] = {"position": {"x": -0.01, "y": -0.01, "z": -0.01}}
    negative_result = swept_volume.voxelize_bodies([negative], voxel_size_m=0.01, include_cells=True)
    assert negative_result["unique_cells"] == 8
    assert any(any(index < 0 for index in cell) for cell in negative_result["cells"])
    # Поворот формы учитывается локальным преобразованием.
    elongated = {
        "name": "elongated",
        "type": "box",
        "size": [0.03, 0.01, 0.02],
        "pose": {"position": {"x": 0.02, "y": 0.02, "z": 0.02}},
    }
    straight_elongated = swept_volume.voxelize_bodies([elongated], voxel_size_m=0.01)
    rotated = copy.deepcopy(elongated)
    rotated["name"] = "rotated"
    rotated["pose"] = {
        "position": {"x": 0.02, "y": 0.02, "z": 0.02},
        "orientation": _orientation_dict(_axis_quat([0, 0, 1], math.pi / 4.0)),
    }
    rotated_result = swept_volume.voxelize_bodies([rotated], voxel_size_m=0.01)
    assert rotated_result["unique_cells"] != straight_elongated["unique_cells"]
    assert rotated_result["volume_m3"] == pytest.approx(rotated_result["unique_cells"] * 1e-6)
    # Замкнутая сетка куба даёт тот же результат, что примитив.
    mesh_cube = {
        "name": "mesh_cube",
        "type": "mesh",
        "triangles": _cube_triangles(0.02),
        "pose": {"position": {"x": 0.01, "y": 0.01, "z": 0.01}},
    }
    mesh_result = swept_volume.voxelize_bodies([mesh_cube], voxel_size_m=0.01)
    assert mesh_result["unique_cells"] == 8
    assert mesh_result["volume_m3"] == pytest.approx(0.000008)
    # Открытая сетка и неподдерживаемая геометрия явно отклоняются.
    open_mesh = dict(mesh_cube, name="open_mesh", triangles=_cube_triangles(0.02)[:-1])
    with pytest.raises(swept_volume.SweptVolumeError) as error:
        swept_volume.voxelize_bodies([open_mesh], voxel_size_m=0.01)
    assert error.value.code == "UNSUPPORTED_GEOMETRY"
    with pytest.raises(swept_volume.SweptVolumeError) as error:
        swept_volume.voxelize_bodies(
            [{"name": "plane", "type": "plane"}], voxel_size_m=0.01
        )
    assert error.value.code == "UNSUPPORTED_GEOMETRY"


def test_swept_volume_interpolation_merge_reverse_tool_and_base_exclusion():
    body = {
        "name": "cube",
        "link": "l",
        "type": "box",
        "size": [0.02, 0.02, 0.02],
        "local_pose": {"position": {"x": 0.01, "y": 0.01, "z": 0.01}},
    }
    poses = [{"l": {"position": {"x": x, "y": 0.0, "z": 0.0}}} for x in (0.0, 0.01, 0.02, 0.03, 0.04, 0.03, 0.02, 0.01, 0.0)]
    forward = swept_volume.voxelize_swept([body], poses, voxel_size_m=0.01)
    assert forward["available"] is True
    assert forward["unique_cells"] == 24
    assert forward["volume_m3"] == pytest.approx(0.000024)
    reverse = swept_volume.voxelize_swept([body], list(reversed(poses)), voxel_size_m=0.01)
    assert reverse["unique_cells"] == 24
    assert reverse["volume_m3"] == pytest.approx(0.000024)
    repeat = swept_volume.voxelize_swept([body], poses + poses, voxel_size_m=0.01)
    assert repeat["volume_m3"] == pytest.approx(0.000024)
    # Интерполяция суставов равномерна и включает оба конца без дублей.
    configs, info = swept_volume.interpolate_joint_configurations(
        [[0.0] * 7, [0.05] + [0.0] * 6], 0.01
    )
    assert len(configs) == 6
    assert info["interpolated_pose_count"] == 6
    assert configs[0] == [0.0] * 7
    assert configs[-1] == [0.05] + [0.0] * 6
    assert configs[1][0] == pytest.approx(0.01)
    assert configs[4][0] == pytest.approx(0.04)
    # Модель с неподвижным основанием, подвижной коробкой и инструментом.
    urdf = """<robot name="test">
      <link name="world"/>
      <link name="base_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
      <link name="link1"><collision><origin xyz="0 0 0"/><geometry><box size="0.02 0.02 0.02"/></geometry></collision></link>
      <link name="tool"><collision><origin xyz="0.02 0 0"/><geometry><box size="0.02 0.02 0.02"/></geometry></collision></link>
      <joint name="world_base" type="fixed"><parent link="world"/><child link="base_link"/><origin xyz="0 0 0"/></joint>
      <joint name="joint1" type="revolute"><parent link="base_link"/><child link="link1"/><origin xyz="0 0 0"/><axis xyz="0 0 1"/></joint>
      <joint name="tool_joint" type="fixed"><parent link="link1"/><child link="tool"/><origin xyz="0 0 0"/></joint>
    </robot>"""
    model = {
        "urdf": urdf,
        "resources": [],
        "trusted": True,
        "joint_names": ["joint1"],
        "tool_identity": {"name": "tool_1"},
    }
    result = swept_volume.swept_volume_for_configurations(
        model,
        [[0.0]],
        settings={
            "voxel_size_m": 0.01,
            "origin_m": [-0.01, -0.01, -0.01],
            "max_joint_step_rad": 0.01,
            "limits": {},
        },
        frame_id="world",
    )
    assert result["available"] is True
    # Основание 1 м исключено; link1 (2×2×2) + tool (2×2×2 со сдвигом 0,02) = 16 ячеек.
    assert result["unique_cells"] == 16
    assert result["volume_m3"] == pytest.approx(16 * 1e-6)
    assert any(body_item["link"] == "tool" for body_item in result["bodies"])
    assert result["parameters"]["include_base"] is False
    assert result["parameters"]["include_environment"] is False
    assert result["parameters"]["include_payload"] is False
    assert result["tool_identity"]["name"] == "tool_1"


def test_swept_volume_limits_and_default_disabled(monkeypatch):
    cube = {
        "name": "cube",
        "type": "box",
        "size": [0.02, 0.02, 0.02],
        "pose": {"position": {"x": 0.01, "y": 0.01, "z": 0.01}},
    }
    # Каждый защитный предел отменяет публикацию частичного объёма.
    for limits in (
        {"max_poses": 1},
        {"max_cells": 1},
        {"max_checks": 1},
        {"max_time_s": 1e-12},
    ):
        if "max_poses" in limits:
            poses = [{"position": {"x": 0.0, "y": 0.0, "z": 0.0}}] * 2
            result = swept_volume.voxelize_swept(
                [dict(cube, link="l", local_pose=cube["pose"])],
                [{"l": pose} for pose in poses],
                voxel_size_m=0.01,
                limits=limits,
            )
        else:
            result = swept_volume.voxelize_bodies(
                [cube], voxel_size_m=0.01, limits=limits
            )
        assert result["available"] is False
        assert result["reason_code"] == "budget_exceeded"
        assert result["volume_m3"] is None and result["value"] is None
        assert result["unique_cells"] == 0
        assert "cells" not in result
        assert "предел" in result["reason"]
        assert result["partial_published"] is False
    # После превышения лимита временные данные не мешают следующему расчёту.
    clean = swept_volume.voxelize_bodies([cube], voxel_size_m=0.01)
    assert clean["available"] is True and clean["unique_cells"] == 8
    # По умолчанию вокселизация не выполняется и вычислитель объёма не вызывается.
    calls = []
    monkeypatch.setattr(
        swept_volume,
        "swept_volume_for_configurations",
        lambda *args, **kwargs: calls.append((args, kwargs)) or {"available": True},
    )
    points = [{"time_from_start_s": 0.0, "tcp_position": [0.0, 0.0, 0.0]}]
    block = compute_motion_metrics(points, {})
    scalar = block["scalars"]["swept_volume_m3"]
    assert scalar["available"] is False
    assert scalar["reason_code"] == "disabled"
    assert scalar["value"] is None
    assert "отключён" in scalar["reason"]
    assert calls == []
