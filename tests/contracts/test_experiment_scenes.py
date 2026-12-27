"""Контрактные тесты библиотеки сцен, паспорта снимка и повтора эксперимента."""

from __future__ import annotations

import copy
import json
import math
import tempfile
from pathlib import Path

import pytest

from iiwa_planning.experiments.contracts import ExperimentError
from iiwa_planning.experiments.plan import prepare
from iiwa_planning.experiments.snapshots import (
    SnapshotLibrary,
    capture_snapshot,
    decode_scene_cdr,
    freeze_snapshot_for_experiment,
    missing_snapshot_resources,
    repeat,
)
from iiwa_planning.experiments.store import ExperimentStore

JOINTS = [0.0, 0.2, -0.1, 0.3, 0.1, -0.2, 0.0]
GOAL = [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0]
REGISTRY = {
    "ompl/RRTConnect": {"version": "1.7.0", "adapter": "parameter_catalog"},
    "ompl/RRTstar": {"version": "1.7.0", "adapter": "parameter_catalog"},
    "chomp/CHOMP": {"version": "2.12.4", "adapter": "parameter_catalog"},
}


def _request(**extra):
    payload = {
        "schema_version": "1",
        "tasks": [
            {
                "operation_id": "op_home_work",
                "case_id": "case_a",
                "start": JOINTS,
                "goal": {"type": "joints", "joints": GOAL},
            }
        ],
        "planners": ["ompl/RRTConnect"],
        "repeats": 2,
    }
    payload.update(extra)
    return payload


class FakeWorld:
    def __init__(self, objects):
        self.collision_objects = objects
        self.octomap = None


class FakeObject:
    def __init__(self, object_id, x):
        self.id = object_id
        self.operation = 0
        self.header = type("Header", (), {"frame_id": "world"})()
        self.primitives = []
        self.pose = {
            "position": {"x": x, "y": 0.0, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }
        self.meshes = []
        self.planes = []
        self.subframe_names = []


class FakeScene:
    def __init__(self, objects):
        self.world = FakeWorld(objects)
        self.robot_state = type(
            "RobotState",
            (),
            {"attached_collision_objects": [], "joint_state": type("JS", (), {"name": [], "position": []})()},
        )()
        self.robot_model_name = "iiwa"
        self.allowed_collision_matrix = None
        self.transforms = None


def _snapshot(**overrides):
    scene = FakeScene([FakeObject("box_1", 0.5)])
    parameters = {
        "scene_msg": scene,
        "request": {"planners": ["ompl/RRTConnect"]},
        "effective_parameters": {"velocity_scaling": 0.3, "acceleration_scaling": 0.3},
        "revision": 7,
        "epoch": 2,
        "robot_model": {"urdf": "<robot/>", "srdf": "<robot/>"},
        "joint_limits": {"max_velocity": [1.0] * 7},
        "tool": {"name": "tcp"},
        "tcp": "tcp",
        "versions": {"moveit": "2.12.4"},
        "profile_id": "default",
    }
    parameters.update(overrides)
    return capture_snapshot(**parameters), scene


def test_scene_library_empty_versions_freeze_and_persistence(tmp_path):
    store = ExperimentStore(tmp_path / "store")
    library = SnapshotLibrary(store)
    assert library.list_scenes() == []
    assert library.list_versions() == []
    snapshot_v1, scene = _snapshot()
    assert snapshot_v1["complete"] is True
    saved = library.save_scene("Рабочая ячейка", "Стол и куб", snapshot_v1)
    assert saved["version"] == "v1"
    assert len(library.list_scenes()) == 1
    scene.world.collision_objects[0].pose["position"]["x"] = 99.0
    # Старые данные снимка не изменились после изменения живой сцены.
    old = library.get_version(saved["scene_id"] + ":v1")
    assert old["scene"]["planning_scene_cdr_base64"]
    assert old["scene"]["objects"][0]["pose"]["position"]["x"] in (0.5, {"position": {}})
    snapshot_v2, _ = _snapshot(revision=8)
    created = library.create_version(saved["scene_id"], snapshot_v2, description="Новое положение")
    assert created["version"] == "v2"
    assert [version["version"] for version in library.list_versions()] == ["v1", "v2"]
    assert library.get_version("v2")["scene"]["revision"] == 8
    assert library.get_version("v1")["scene"]["revision"] == 7
    # Библиотека восстанавливается из хранилища после перезапуска.
    restored = SnapshotLibrary(store)
    assert [item["version"] for item in restored.list_versions()] == ["v1", "v2"]
    assert restored.get_version("v1")["scene"]["revision"] == 7

    # Фиксация без записи в библиотеку сохраняется в хранилище отдельно.
    frozen = freeze_snapshot_for_experiment(snapshot_v2, name="Опыт", description="Без библиотеки", store=store)
    assert frozen["snapshot_id"].startswith("snap_")
    stored = store.get_snapshot(frozen["snapshot_id"])
    assert stored is not None and stored["data"]["snapshot"]["snapshot_id"] == frozen["snapshot_id"]
    assert len(restored.list_scenes()) == 1
    store.close()


def test_scene_passport_fields_and_missing_geometry_diagnostics(tmp_path):
    missing_path = tmp_path / "absent.stl"
    snapshot, _ = _snapshot(
        geometry_resources=[
            {"name": "cube", "uri": f"file://{missing_path}"},
            {"name": "tool", "uri": "package://iiwa_description/mesh.dae", "sha256": "abc"},
        ]
    )
    assert snapshot["schema"] == "iiwa-experiment-passport-v1"
    for field in (
        "request", "effective_parameters", "scene", "robot", "geometry_resources",
        "joint_limits", "tool", "tcp", "versions", "environment", "profile_id",
        "metric_version", "checksum", "created_at",
    ):
        assert field in snapshot
    assert snapshot["scene"]["revision"] == 7
    assert snapshot["scene"]["epoch"] == 2
    assert snapshot["scene"]["sha256"]
    assert isinstance(decode_scene_cdr(snapshot), bytes) and decode_scene_cdr(snapshot)
    assert snapshot["robot"]["urdf_sha256"]
    assert snapshot["robot"]["srdf_sha256"]
    assert snapshot["environment"]["os"]
    assert snapshot["environment"]["cpu_count"]
    assert snapshot["complete"] is False
    missing = missing_snapshot_resources(snapshot)
    assert any(str(missing_path) in item for item in missing)
    library = SnapshotLibrary(ExperimentStore(tmp_path / "store"))
    version = library.save_scene("Неполная", "", snapshot)
    assert version["complete"] is False
    assert version["missing_resources"]


def test_repeat_uses_saved_conditions_and_blocks_missing_resource(tmp_path):
    store = ExperimentStore(tmp_path / "store")
    snapshot, _ = _snapshot()
    request = _request()
    profile = {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0}
    plan = prepare(request, profile, {"current": snapshot}, REGISTRY, now=100.0)
    store.save_snapshot("snap_parent", version="v1", sha256=snapshot["scene"]["sha256"], data={"snapshot": snapshot})
    store.create_experiment(
        "exp_parent",
        plan_id=plan.preparation_id,
        fingerprint=plan.fingerprint,
        name="Родитель",
        config={
            "request": request,
            "snapshots": {"current": snapshot},
            "prepared": plan.to_dict(),
        },
    )
    before = copy.deepcopy(store.get_experiment("exp_parent"))
    # Живая сцена и профиль изменились, но repeat читает сохранённые условия.
    live_profile = {"max_repeats": 1, "max_runs": 1, "max_total_runs": 0, "velocity_scaling": 0.9}
    result = repeat(
        "exp_parent",
        {"planners": ["ompl/RRTstar", "chomp/CHOMP"], "repeats": 3},
        store=store,
        profile=live_profile,
        registry=REGISTRY,
        now=200.0,
    )
    assert result.parent_id == "exp_parent"
    assert len(result.variants) == 2
    assert {v.pipeline for v in result.variants} == {"ompl", "chomp"}
    assert result.attempts == 2 * 3
    assert len(result.slots) == 6
    assert result.cases[0].start == JOINTS
    assert result.cases[0].goal["joints"] == GOAL
    assert result.snapshots["current"]["scene"]["sha256"] == snapshot["scene"]["sha256"]
    assert result.differences
    assert result.fingerprint != plan.fingerprint
    assert store.get_experiment("exp_parent") == before

    # Прямой повтор с тем же запросом сохраняет раскрытые значения.
    exact = repeat("exp_parent", {}, store=store, registry=REGISTRY, now=200.0)
    assert exact.attempts == plan.attempts
    assert exact.fingerprint == plan.fingerprint
    # Отсутствие обязательного ресурса блокирует точный повтор.
    incomplete_snapshot, _ = _snapshot(geometry_resources=[{"name": "missing", "available": False, "uri": "file:///no/such/file"}])
    store.create_experiment(
        "exp_incomplete",
        config={
            "request": request,
            "snapshots": {"current": incomplete_snapshot},
            "prepared": plan.to_dict(),
        },
    )
    with pytest.raises(ExperimentError) as error:
        repeat("exp_incomplete", {}, store=store, registry=REGISTRY)
    assert error.value.code == "REPEAT_BLOCKED"
    assert "missing" in error.value.message or "no/such/file" in error.value.message
    store.close()


def test_repeat_tool_change_and_saved_elbow_identity_independent_of_model(tmp_path):
    from iiwa_planning.experiments.motion import compute_motion_metrics
    from iiwa_planning.experiments.swept_volume import swept_volume_for_configurations

    store = ExperimentStore(tmp_path / "store_tool")
    snapshot, _ = _snapshot(tool={"name": "old_tool", "tcp": "tcp_old"})
    request = _request()
    profile = {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0}
    plan = prepare(request, profile, {"current": snapshot}, REGISTRY, now=100.0)
    store.create_experiment(
        "exp_old_tool",
        config={
            "request": request,
            "snapshots": {"current": snapshot},
            "prepared": plan.to_dict(),
        },
    )
    repeated = repeat("exp_old_tool", {}, store=store, registry=REGISTRY, now=200.0)
    # Инструмент в живом окружении сменился, но повтор берёт сохранённую идентичность.
    assert repeated.snapshots["current"]["tool"]["name"] == "old_tool"
    assert repeated.snapshots["current"]["tool"]["tcp"] == "tcp_old"
    assert repeated.fingerprint == plan.fingerprint
    # Сохранённые координаты joint4 и TCP анализируются без текущей модели и инструмента.
    points = [
        {
            "time_from_start_s": t,
            "tcp_position": [0.1 * t ** 3, 0.0, 0.0],
            "elbow_position_m": [0.0, 0.0, 0.0] if index != 1 else [0.0, 0.15, 0.0],
        }
        for index, t in enumerate((0.0, 0.1, 0.3, 0.6))
    ]
    block = compute_motion_metrics(
        points,
        {"swept_volume": {"enabled": True}},
        geometry_metadata={"tool_identity": {"name": "old_tool"}},
    )
    assert block["scalars"]["elbow_max_deviation_m"]["available"] is True
    assert block["scalars"]["elbow_max_deviation_m"]["value"] == pytest.approx(0.15)
    assert block["scalars"]["tcp_linear_jerk_peak_m_s3"]["available"] is True
    # Включённый объём без подтверждённой модели и ресурсов недоступен с причиной.
    assert block["scalars"]["swept_volume_m3"]["available"] is False
    assert block["scalars"]["swept_volume_m3"]["reason_code"] == "missing_model"
    # Внешняя ссылка в модели отклоняется, отсутствующий ресурс даёт причину.
    base_urdf = """<robot name="mesh_model">
      <link name="world"/>
      <link name="link1"><collision><geometry><mesh filename="{filename}"/></geometry></collision></link>
      <joint name="joint1" type="revolute"><parent link="world"/><child link="link1"/><axis xyz="0 0 1"/></joint>
    </robot>"""
    untrusted = swept_volume_for_configurations(
        {"urdf": base_urdf.format(filename="https://evil.example/mesh.stl"), "trusted": True},
        [[0.0]],
        settings={"voxel_size_m": 0.01, "origin_m": [0, 0, 0], "max_joint_step_rad": 0.1, "limits": {}},
    )
    assert untrusted["available"] is False
    assert untrusted["reason_code"] == "UNTRUSTED_RESOURCE"
    missing = swept_volume_for_configurations(
        {"urdf": base_urdf.format(filename="package://iiwa_description/meshes/missing.stl"), "trusted": True},
        [[0.0]],
        settings={"voxel_size_m": 0.01, "origin_m": [0, 0, 0], "max_joint_step_rad": 0.1, "limits": {}},
    )
    assert missing["available"] is False
    assert missing["reason_code"] in ("MISSING_RESOURCE", "UNTRUSTED_RESOURCE")
    store.close()
