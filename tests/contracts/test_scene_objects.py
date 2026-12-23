"""Модульные контракты объектов сцены: настройки, геометрия, маркеры, API и MCP.

Проверяются быстрые контракты без запуска Gazebo: загрузка scene.objects
через общий резолвер настроек, проверка форм и размеров, преобразование
KUKA ABC, отбор отключённых коллизий в маркеры RViz2, описание REST OpenAPI
с группой «Объекты сцены» и регистрация четырёх инструментов MCP.
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
import tempfile
from pathlib import Path

import pytest
import yaml

from iiwa_msgs.msg import SceneObject
from iiwa_scene import objects as scene_objects
from iiwa_utils import scene_geometry as geo
from iiwa_utils import setting_loader as settings
from iiwa_web.main import create_app
from iiwa_web.mcp_scene import create_mcp_server
from iiwa_web.models import SceneObjectPatchRequest, SceneObjectRequest


ROOT = Path(__file__).resolve().parents[2]


def _base_setting(tmp_path: Path) -> Path:
    """Копирует корневой профиль во временный файл без секции scene."""
    data = yaml.safe_load((ROOT / "cobot-setting.yaml").read_text(encoding="utf-8"))
    data.pop("scene", None)
    target = tmp_path / "setting.yaml"
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def test_scene_settings_loader_primitives_duplicates_and_immutability(tmp_path: Path) -> None:
    """Старый профиль без scene и пример design.md загружаются без записи файла."""
    path = _base_setting(tmp_path)
    old = settings.build_settings(str(path), check_files=True)
    assert old.scene.objects == ()

    example = yaml.safe_load((ROOT / "cobot-setting.yaml").read_text(encoding="utf-8"))
    example.pop("scene", None)
    example["scene"] = {
        "objects": [
            {
                "id": "barrier_1",
                "shape": "box",
                "dimensions": {"x": 0.30, "y": 0.08, "z": 0.40},
                "frame_id": "base_link",
                "pose": {"x": 0.55, "y": 0.12, "z": 0.20, "a": 0.0, "b": 0.0, "c": 0.0},
                "is_static": True,
                "collision_enabled": True,
            },
            {
                "id": "column_1",
                "shape": "cylinder",
                "dimensions": {"x": 0.10, "y": 0.10, "z": 0.30},
                "pose": {"x": 0.4, "y": 0.0, "z": 0.15, "a": 0.0, "b": 0.0, "c": 0.0},
            },
            {
                "id": "ball_1",
                "shape": "sphere",
                "dimensions": {"x": 0.08, "y": 0.08, "z": 0.08},
                "pose": {"x": 0.3, "y": 0.0, "z": 0.3, "a": 0.0, "b": 0.0, "c": 0.0},
            },
        ]
    }
    path.write_text(yaml.safe_dump(example, allow_unicode=True), encoding="utf-8")
    before = hashlib.sha256(path.read_bytes()).hexdigest()
    loaded = settings.build_settings(str(path), check_files=True)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == before
    assert [item.id for item in loaded.scene.objects] == ["barrier_1", "column_1", "ball_1"]
    assert loaded.scene.objects[0].frame_id == "base_link"
    assert loaded.scene.objects[1].dimensions == (0.10, 0.10, 0.30)
    assert loaded.scene.objects[1].frame_id == "base_link"
    assert loaded.scene.objects[1].collision_enabled is True

    # Эффективные настройки cobot run сериализуют dimensions и stamp списками.
    effective_path = tmp_path / "effective.yaml"
    effective_path.write_text(loaded.to_yaml(), encoding="utf-8")
    effective = settings.build_settings(str(effective_path), check_files=True)
    assert [item.id for item in effective.scene.objects] == ["barrier_1", "column_1", "ball_1"]
    assert effective.scene.objects[0].dimensions == (0.30, 0.08, 0.40)
    assert effective.scene.objects[0].stamp == (0, 0)

    bad_cases = [
        (
            {"id": "dup", "shape": "box", "dimensions": {"x": 1, "y": 1, "z": 1}, "pose": {"x": 0, "y": 0, "z": 0}},
            {"id": "dup", "shape": "box", "dimensions": {"x": 1, "y": 1, "z": 1}, "pose": {"x": 0, "y": 0, "z": 0}},
            settings.SettingsErrorCode.DUPLICATE_SCENE_ID,
        ),
        (
            {"id": "mesh1", "shape": "mesh", "dimensions": {"x": 1, "y": 1, "z": 1}, "pose": {"x": 0, "y": 0, "z": 0}},
            None,
            settings.SettingsErrorCode.INVALID_SCENE_OBJECT,
        ),
        (
            {"id": "bad_sphere", "shape": "sphere", "dimensions": {"x": 1, "y": 2, "z": 1}, "pose": {"x": 0, "y": 0, "z": 0}},
            None,
            settings.SettingsErrorCode.INVALID_SCENE_OBJECT,
        ),
        (
            {"id": "", "shape": "box", "dimensions": {"x": 1, "y": 1, "z": 1}, "pose": {"x": 0, "y": 0, "z": 0}},
            None,
            settings.SettingsErrorCode.INVALID_SCENE_OBJECT,
        ),
    ]
    for first, second, expected_code in bad_cases:
        broken = yaml.safe_load((ROOT / "cobot-setting.yaml").read_text(encoding="utf-8"))
        broken.pop("scene", None)
        broken["scene"] = {"objects": [first] + ([second] if second else [])}
        path.write_text(yaml.safe_dump(broken, allow_unicode=True), encoding="utf-8")
        with pytest.raises(settings.SettingsError) as exc_info:
            settings.build_settings(str(path), check_files=True)
        assert exc_info.value.code == expected_code
        assert any("\u0400" <= ch <= "\u04ff" for ch in str(exc_info.value))


def test_scene_geometry_primitives_abc_and_pose_composition() -> None:
    """Проверяет размеры примитивов, KUKA ABC, композицию и коллизию пути."""
    assert geo.normalize_dimensions("cylinder", [0.10, 0.10, 0.30]) == [0.10, 0.10, 0.30]
    assert geo.normalize_dimensions("box", [0.1, 0.2, 0.3]) == [0.1, 0.2, 0.3]
    with pytest.raises(ValueError):
        geo.normalize_dimensions("sphere", [0.1, 0.1, 0.2])
    with pytest.raises(ValueError):
        geo.normalize_dimensions("box", [0.1, 0.0, 0.1])
    with pytest.raises(ValueError):
        geo.normalize_dimensions("cylinder", [0.1, 0.2, 0.3])
    with pytest.raises(ValueError):
        geo.normalize_dimensions("mesh", [0.1, 0.1, 0.1])

    q_abc = geo.abc_to_quat(math.pi / 2.0, 0.0, 0.0)
    assert abs(q_abc[2] - math.sin(math.pi / 4.0)) < 1e-9
    a, b, c = geo.quat_to_abc(q_abc)
    assert abs(a - math.pi / 2.0) < 1e-9 and abs(b) < 1e-9 and abs(c) < 1e-9

    parent = [1.0, 2.0, 0.0, *geo.abc_to_quat(math.pi / 2.0, 0.0, 0.0)]
    child = [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    world = geo.pose_compose(parent, child)
    assert abs(world[0] - 1.0) < 1e-9 and abs(world[1] - 2.5) < 1e-9 and abs(world[2]) < 1e-9
    roundtrip = geo.pose_compose(geo.pose_inverse(parent), world)
    assert geo.pose_close(roundtrip, child, 1e-6, 1e-5)

    collider = {
        "id": "barrier",
        "shape": "box",
        "dimensions": [0.2, 0.2, 0.2],
        "pose": [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    }
    hit = geo.check_path_collision(
        [[0.0, 0.0, 0.0, 0, 0, 0, 1], [1.0, 0.0, 0.0, 0, 0, 0, 1]], 0.01, [collider]
    )
    miss = geo.check_path_collision(
        [[0.0, 0.5, 0.0, 0, 0, 0, 1], [1.0, 0.5, 0.0, 0, 0, 0, 1]], 0.01, [collider]
    )
    assert hit == "barrier" and miss is None


def test_disabled_collision_markers_include_cleanup_and_only_disabled_objects() -> None:
    """Маркеры RViz2 публикуют очистку и только объекты с collision_enabled=false."""
    now = scene_objects.stamp_to_msg((1, 2))
    entries = {
        "enabled_box": {
            "id": "enabled_box",
            "shape": "box",
            "dimensions": [0.2, 0.2, 0.2],
            "pose": geo.identity_pose(),
            "collision_enabled": True,
        },
        "disabled_cyl": {
            "id": "disabled_cyl",
            "shape": "cylinder",
            "dimensions": [0.1, 0.1, 0.3],
            "pose": [0.5, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0],
            "collision_enabled": False,
        },
    }
    array = scene_objects.build_markers(entries, "world", now)
    clears = [m for m in array.markers if m.action == scene_objects.Marker.DELETEALL]
    adds = [m for m in array.markers if m.action == scene_objects.Marker.ADD]
    assert len(clears) == 1 and len(adds) == 1
    marker = adds[0]
    assert marker.ns == "scene_disabled" and marker.header.frame_id == "world"
    assert marker.type == scene_objects.Marker.CYLINDER
    assert abs(marker.scale.z - 0.3) < 1e-9 and 0.0 < marker.color.a < 1.0
    empty = scene_objects.build_markers({}, "world", now)
    assert [m.action for m in empty.markers] == [scene_objects.Marker.DELETEALL]


def test_scene_rest_models_openapi_group_and_mcp_tools() -> None:
    """OpenAPI выделяет группу «Объекты сцены», MCP публикует ровно четыре инструмента."""
    schema = create_app().openapi()
    tag = next(item for item in schema["tags"] if item["name"] == "scene-objects")
    assert "Объекты сцены" in tag["description"]
    object_path = schema["paths"]["/api/v1/scene/objects/{object_id}"]
    assert {"put", "patch", "delete"} <= set(object_path)
    patch_schema = schema["components"]["schemas"]["SceneObjectPatchRequest"]
    assert "collision_enabled" in patch_schema["properties"]

    request_model = SceneObjectRequest(
        id="barrier_1",
        shape="box",
        dimensions={"x": 0.3, "y": 0.08, "z": 0.4},
        pose={"x": 0.55, "y": 0.12, "z": 0.2},
    )
    assert request_model.frame_id == "world"
    assert request_model.collision_enabled is True
    assert request_model.stamp.sec == 0
    with pytest.raises(Exception):
        SceneObjectRequest(
            id="bad",
            shape="box",
            dimensions={"x": 0.3, "y": 0.08, "z": 0.4},
            pose={"x": 0.55, "y": 0.12, "z": 0.2},
            extra_field=1,
        )
    with pytest.raises(Exception):
        SceneObjectPatchRequest.model_validate({"collision_enabled": False, "unknown": 1})

    msg = SceneObject()
    assert msg.frame_id == "world" and msg.collision_enabled is True

    server = create_mcp_server()
    tools = asyncio.run(server.list_tools())
    names = {tool.name for tool in tools}
    assert names == {
        "scene_list_objects",
        "scene_create_object",
        "scene_update_object",
        "scene_delete_object",
    }
    for tool in tools:
        assert tool.description and any("\u0400" <= ch <= "\u04ff" for ch in tool.description)
        assert tool.parameters.get("type") == "object"


def test_patch_frame_stamp_requires_pose_and_validation_messages_are_russian() -> None:
    """PATCH не меняет кадр/время без pose, а ошибки MCP переводятся на русский."""
    from pydantic import ValidationError

    from iiwa_scene import objects as scene_objects_utils
    from iiwa_web import scene_ops
    from iiwa_web.errors import ApiError
    from iiwa_web.mcp_scene import _validation_summary

    with pytest.raises(ApiError) as exc_info:
        scene_ops.patch_scene_object(
            "barrier_1", SceneObjectPatchRequest(frame_id="base_link")
        )
    assert exc_info.value.status_code == 422
    assert exc_info.value.code == "INVALID_OBJECT"
    assert "pose" in exc_info.value.message

    with pytest.raises(ApiError) as exc_stamp:
        scene_ops.patch_scene_object(
            "barrier_1",
            SceneObjectPatchRequest(stamp={"sec": 1, "nanosec": 0}),
        )
    assert exc_stamp.value.status_code == 422
    assert exc_stamp.value.code == "INVALID_OBJECT"

    try:
        SceneObjectRequest.model_validate(
            {
                "id": "bad",
                "shape": "mesh",
                "dimensions": {"x": 0, "y": 0.1, "z": 0.1},
                "pose": {"x": 0, "y": 0, "z": 0},
            }
        )
        raise AssertionError("Ожидалась ошибка валидации модели")
    except ValidationError as exc:
        summary = _validation_summary(exc)
    assert any("\u0400" <= ch <= "\u04ff" for ch in summary)
    assert "greater than" not in summary and "literal" not in summary

    left = {
        "id": "box",
        "shape": "box",
        "dimensions": [0.1, 0.1, 0.1],
        "pose": [0, 0, 0, 0, 0, 0, 1],
        "stamp": (1, 0),
        "is_static": True,
        "collision_enabled": True,
    }
    right = dict(left, stamp=(2, 0))
    assert not scene_objects_utils.entries_equal(left, right)


def test_epoch_store_migration_crash_corruption_and_limit(tmp_path: Path) -> None:
    """Хранилище эпох начинает с 2^32, не повторяет значения и отклоняет повреждение."""
    import hashlib
    import json

    from iiwa_scene.epoch_store import (
        EpochStore,
        EpochStoreError,
        FIRST_EPOCH,
        HIGHWATER_FILE,
        STATE_FILE,
    )

    directory = tmp_path / "epochs"
    store = EpochStore(directory)
    assert store.reserve_startup() == FIRST_EPOCH
    reserved = store.reserve_reset("reset-a")
    assert reserved == FIRST_EPOCH + 1
    with pytest.raises(EpochStoreError) as busy:
        EpochStore(directory)
    assert busy.value.code == "EPOCH_STORE_BUSY"
    store.close()

    # Процесс завершился после резервирования до публикации: значение не повторяется.
    recovered = EpochStore(directory)
    assert recovered.committed == reserved
    assert recovered.reserve_startup() == reserved + 1
    recovered.close()

    # Явный отказ без изменения мира эпоху не меняет и допускает тот же номер сброса.
    store = EpochStore(directory)
    aborted = store.reserve_reset("reset-b")
    assert aborted == reserved + 2
    assert store.abort_reset("reset-b") is True
    assert store.committed == reserved + 1
    assert store.reserve_reset("reset-c") == reserved + 2
    assert store.commit_reset("reset-c") == reserved + 2
    store.close()

    # Повреждённый файл и устаревшая резервная копия не открывают готовность.
    state_path = directory / STATE_FILE
    high_path = directory / HIGHWATER_FILE
    state_raw = state_path.read_text(encoding="utf-8")
    high_raw = high_path.read_text(encoding="utf-8")
    state_path.write_text(state_raw[: len(state_raw) // 2], encoding="utf-8")
    with pytest.raises(EpochStoreError) as corrupted:
        EpochStore(directory)
    assert corrupted.value.code == "EPOCH_STORE_CORRUPTED"
    state_path.write_text(state_raw, encoding="utf-8")
    high_path.unlink()
    with pytest.raises(EpochStoreError) as missing_high:
        EpochStore(directory)
    assert missing_high.value.code == "EPOCH_STORE_CORRUPTED"
    high_path.write_text(high_raw, encoding="utf-8")

    payload = json.loads(state_raw)
    body = {key: value for key, value in payload.items() if key != "checksum"}
    body["committed"] = FIRST_EPOCH
    body["pending"] = None
    body["processed"] = {}
    canonical = json.dumps(
        body, sort_keys=True, separators=(",", ":"), ensure_ascii=False
    ).encode("utf-8")
    body["checksum"] = hashlib.sha256(canonical).hexdigest()
    state_path.write_text(json.dumps(body), encoding="utf-8")
    with pytest.raises(EpochStoreError) as stale:
        EpochStore(directory)
    assert stale.value.code == "EPOCH_STORE_CORRUPTED"

    with tempfile.TemporaryDirectory() as limit_dir:
        limited = EpochStore(
            limit_dir,
            base_epoch=9007199254740990,
            max_epoch=9007199254740991,
        )
        assert limited.reserve_startup() == 9007199254740990
        assert limited.reserve_reset("last") == 9007199254740991
        assert limited.commit_reset("last") == 9007199254740991
        with pytest.raises(EpochStoreError) as exhausted:
            limited.reserve_reset("overflow")
        assert exhausted.value.code == "EPOCH_EXHAUSTED"
        limited.close()


def test_geometry_precision_thresholds_and_attached_revision_rule() -> None:
    """Пороги 1 мм / 0.01 рад ловят 1,5 мм и 0.015 рад; движение крепления не меняет ревизию."""
    from iiwa_scene.node import SceneNode

    base = [0.5, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]
    assert geo.pose_close(base, base, 1e-3, 1e-2)
    shifted_1mm = list(base)
    shifted_1mm[0] += 1.5e-3
    assert not geo.pose_close(base, shifted_1mm, 1e-3, 1e-2)
    rotated = [*base[:3], *geo.quat_mul([0, 0, 0, 1], geo.rpy_to_quat(0.015, 0.0, 0.0))]
    assert not geo.pose_close(base, rotated, 1e-3, 1e-2)
    sign_flipped = [*base[:3], *(-v for v in base[3:7])]
    assert geo.pose_close(base, sign_flipped, 1e-3, 1e-2)

    accumulated = list(base)
    for _ in range(4):
        accumulated[0] += 4e-4
        assert geo.pose_close(base, accumulated, 1e-3, 1e-2) is (
            abs(accumulated[0] - base[0]) <= 1e-3 + 1e-12
        )

    link_pose = [0.4, 0.1, 0.6, *geo.abc_to_quat(0.3, 0.2, 0.1)]
    relative = [0.05, -0.02, 0.1, *geo.abc_to_quat(0.0, 0.0, 0.4)]
    world_pose = geo.pose_compose(link_pose, relative)
    old_entry = {
        "id": "held",
        "shape": "box",
        "dimensions": [0.05, 0.05, 0.05],
        "pose": list(world_pose),
        "stamp": (10, 0),
        "is_static": False,
        "collision_enabled": True,
        "attached": True,
        "link_name": "tcp",
        "relative_pose": list(relative),
    }
    moved_link = [0.45, 0.15, 0.65, *geo.abc_to_quat(0.35, 0.2, 0.12)]
    moved_entry = dict(
        old_entry,
        pose=geo.pose_compose(moved_link, relative),
        stamp=(11, 0),
    )
    assert SceneNode._confirmed_state_equal_for_revision(old_entry, moved_entry)
    changed_relative = dict(
        moved_entry,
        relative_pose=[0.06, -0.02, 0.1, *geo.abc_to_quat(0.0, 0.0, 0.4)],
    )
    assert not SceneNode._confirmed_state_equal_for_revision(
        old_entry, changed_relative
    )


def test_benchmark_run_versions_preserved_for_each_run_and_export() -> None:
    """Версии запусков не подменяются заголовком серии; REST и CSV сохраняют пары."""
    from iiwa_msgs.msg import BenchmarkRun, BenchmarkSeries
    from iiwa_planning import planning_benchmarks
    from iiwa_web.routers.benchmarks import _series_dict

    series = BenchmarkSeries()
    series.series_id = "artificial-series"
    series.revision = 99
    series.epoch = 1234567890123
    for index, (planner, outcome, success, revision, epoch) in enumerate(
        (
            ("ompl/RRTConnect", "SUCCESS", True, 77, 4294967296),
            ("pilz/PTP", "FAILED", False, 78, 4294967297),
        )
    ):
        run = BenchmarkRun()
        run.series_id = series.series_id
        run.index = index
        run.planner = planner
        run.pipeline = planner.split("/")[0]
        run.planner_id = planner.split("/")[1]
        run.repeat = 1
        run.seed = "start"
        run.outcome = outcome
        run.code = "OK" if success else "PLANNING_FAILED"
        run.message = "Успех" if success else "Отказ"
        run.success = success
        run.timeout_s = 2.0
        run.revision = revision
        run.epoch = epoch
        series.runs.append(run)

    converted = _series_dict(series)
    assert converted["revision"] == 99 and converted["epoch"] == 1234567890123
    assert [
        (item["series_id"], item["index"], item["outcome"], item["revision"], item["epoch"])
        for item in converted["runs"]
    ] == [
        ("artificial-series", 0, "SUCCESS", 77, 4294967296),
        ("artificial-series", 1, "FAILED", 78, 4294967297),
    ]

    payload = planning_benchmarks.make_series_payload(
        series_id="missing-version",
        created_at={"sec": 1, "nanosec": 0},
        snapshot={"revision": 10, "epoch": 20},
        runs=[
            {
                "series_id": "missing-version",
                "index": 0,
                "planner": "ompl/RRTConnect",
                "outcome": "FAILED",
                "revision": 0,
                "epoch": 0,
            }
        ],
        discretization={"step_s": 0.01},
    )
    # Отсутствие версии у запуска не маскируется парой заголовка.
    assert payload["runs"][0]["revision"] == 0
    assert payload["runs"][0]["epoch"] == 0
    exported = json.loads(planning_benchmarks.export_json(payload))
    assert exported["runs"][0]["revision"] == 0
    assert exported["runs"][0]["epoch"] == 0
