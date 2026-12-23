"""Контрактные тесты импорта источников, захвата DisplayTrajectory и показа в RViz."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import pytest
import yaml

from iiwa_planning.experiments.contracts import ExperimentError
from iiwa_planning.experiments.replay import (
    REPLAY_TOPIC,
    TCP_MARKER_TOPIC,
    confirm_replay,
    mark_replay_sent,
    prepare_replay,
)
from iiwa_planning.experiments.sources import (
    CaptureRegistry,
    create_source,
    display_trajectory_to_capture,
    parse_saved_source,
    parse_source_content,
)
from iiwa_planning.experiments.store import ExperimentStore

CSV_VALID = (
    "time_from_start,joint1,joint2,joint3,joint4,joint5,joint6,joint7\n"
    "0.0,0,0,0,0,0,0,0\n"
    "1.0,0.5,0,0,0,0,0,0\n"
)
JSON_VALID = json.dumps(
    {
        "schema": "trajectory-v1",
        "units": {
            "position": "рад",
            "velocity": "рад/с",
            "acceleration": "рад/с^2",
            "time": "с",
        },
        "joint_order": [f"joint{i}" for i in range(1, 8)],
        "points": [
            {
                "time_from_start": 0.0,
                "positions": [0.0] * 7,
                "velocities": [0.0] * 7,
                "accelerations": [0.0] * 7,
            },
            {
                "time_from_start": 1.0,
                "positions": [0.5] + [0.0] * 6,
                "velocities": [0.5] + [0.0] * 6,
                "accelerations": [0.0] * 7,
            },
        ],
    },
    ensure_ascii=False,
)


def test_sources_import_valid_csv_json_line_error_limit_and_no_zero_substitution(tmp_path):
    csv_data = parse_source_content(CSV_VALID)
    assert csv_data["format"] == "csv"
    assert csv_data["positions"][1][0] == pytest.approx(0.5)
    assert csv_data["velocities"] is None
    assert csv_data["accelerations"] is None
    assert csv_data["has_velocities"] is False
    assert csv_data["has_accelerations"] is False
    assert csv_data["unknown_derivatives"] == ["velocities", "accelerations"]
    assert csv_data["provenance"]["unknown"]
    json_data = parse_source_content(JSON_VALID, fmt="json")
    assert json_data["format"] == "json"
    assert json_data["has_velocities"] is True
    assert json_data["has_accelerations"] is True
    assert json_data["velocities"][1][0] == pytest.approx(0.5)
    # Ошибка с номером строки CSV.
    bad_csv = (
        "time_from_start,joint1,joint2,joint3,joint4,joint5,joint6,joint7\n"
        "0,0,0,0,0,0,0,0\n"
        "1,abc,0,0,0,0,0,0\n"
    )
    with pytest.raises(ExperimentError) as error:
        parse_source_content(bad_csv)
    assert error.value.code == "INVALID_CSV"
    assert "Строка 3" in error.value.message
    assert error.value.field.startswith("line:3")
    with pytest.raises(ExperimentError) as error:
        parse_source_content(JSON_VALID, max_bytes=10)
    assert error.value.code == "IMPORT_TOO_LARGE"
    # Оригинал, ограничение размера и раздельные сцены анализа/происхождения.
    store = ExperimentStore(tmp_path / "store", max_import_bytes=1024 * 1024)
    source = create_source(
        store,
        CSV_VALID,
        origin="upload:test",
        analysis_scene={"revision": 7, "source": "analysis"},
        origin_scene={"revision": 6, "source": "origin"},
    )
    saved = parse_saved_source(source)
    assert saved["source_id"].startswith("src_")
    assert saved["format"] == "csv"
    assert saved["velocities"] is None
    assert saved["analysis_scene"]["provided"] is True
    assert saved["analysis_scene"]["origin"] == "analysis_scene_separate_from_origin"
    assert saved["origin_scene"]["provided"] is True
    assert saved["analysis_scene"]["scene"] != saved["origin_scene"]["scene"]
    original_artifact = source["data"]["original_artifact"]
    assert original_artifact["sha256"] == source["data"]["original_sha256"]
    manifest = store.connection.execute(
        "SELECT * FROM files WHERE owner_type='source' AND owner_id=?",
        (source["source_id"],),
    ).fetchall()
    assert len(manifest) == 1
    assert store.list_sources(kind="import")["total"] == 1
    with pytest.raises(ExperimentError) as error:
        create_source(store, JSON_VALID + " " * 2000000, max_bytes=1000)
    assert error.value.code == "IMPORT_TOO_LARGE"
    store.close()


def _display_message():
    def point(t, q):
        return {
            "positions": [q] + [0.0] * 6,
            "velocities": [0.5] + [0.0] * 6,
            "accelerations": [0.0] * 7,
            "time_from_start": {"sec": int(t), "nanosec": int(round((t % 1) * 1e9))},
        }
    return {
        "model_id": "iiwa_model",
        "trajectory_start": {"joint_state": {"name": [], "position": []}},
        "trajectory": [
            {
                "joint_trajectory": {
                    "joint_names": [f"joint{i}" for i in range(1, 8)],
                    "points": [point(0.0, 0.0), point(1.0, 0.5)],
                }
            },
            {
                "joint_trajectory": {
                    "joint_names": [f"joint{i}" for i in range(1, 8)],
                    "points": [point(0.0, 0.5), point(0.5, 0.75)],
                }
            },
        ],
    }


def test_capture_sessions_no_old_messages_segments_publishers_and_close():
    registry = CaptureRegistry()
    opened = registry.open_session()
    capture_id = opened["capture_id"]
    assert opened["active"] is True
    item = registry.record(capture_id, _display_message(), publisher="rviz_node")
    assert item is not None
    assert item["segment_count"] == 2
    assert [segment["segment_index"] for segment in item["segments"]] == [0, 1]
    assert item["segments"][1]["duration_s"] == pytest.approx(0.5)
    assert item["received_at"]["sec"] > 0
    assert item["message_hash"]
    assert item["raw_preserved"] is True
    assert item["settings"]["known"] is False
    assert item["settings"]["planning_time_s"] is None
    assert item["settings"]["algorithm"] is None
    assert item["settings"]["scene"] is None
    assert "algorithm" in item["unknown"]
    assert item["publisher"] == "rviz_node"
    assert item["publisher_ambiguous"] is False
    # Собственная публикация игнорируется и не попадает в список.
    ignored = registry.record(
        capture_id, _display_message(), publisher="iiwa_motion_server", self_published=True
    )
    assert ignored is None
    listed = registry.list_items(capture_id)
    assert listed["item_count"] == 1
    selected = registry.select(capture_id, item_index=0, publisher="rviz_node")
    assert selected["selected"] is True
    assert selected["selected_publisher"] == "rviz_node"
    # Второй издатель делает выбор неоднозначным до явного указания publisher.
    registry.record(capture_id, _display_message(), publisher="rviz_second")
    ambiguous = registry.list_items(capture_id)
    assert ambiguous["publisher_ambiguous"] is True
    assert ambiguous["publishers"] == ["rviz_node", "rviz_second"]
    with pytest.raises(ExperimentError) as error:
        registry.select(capture_id, item_index=0)
    assert error.value.code == "CAPTURE_PUBLISHER_AMBIGUOUS"
    chosen = registry.select(capture_id, item_index=0, publisher="rviz_second")
    assert chosen["selected_publisher"] == "rviz_second"
    # Закрытие сеанса прекращает захват; новое открытие начинается с пустого списка.
    closed = registry.close_session(capture_id)
    assert closed["active"] is False and closed["item_count"] == 2
    assert registry.record(capture_id, _display_message(), publisher="rviz_node") is None
    assert registry.list_items(capture_id)["item_count"] == 2
    next_session = registry.open_session()
    assert registry.list_items(next_session["capture_id"])["item_count"] == 0
    assert registry.list_items(next_session["capture_id"])["items"] == []
    with pytest.raises(ExperimentError) as error:
        registry.record("missing", _display_message())
    assert error.value.code == "CAPTURE_NOT_FOUND"


def _replay_run():
    raw = {
        "version": "raw",
        "points": [
            {
                "time_from_start": {"sec": 0, "nanosec": 0},
                "time_from_start_s": 0.0,
                "positions": [0.0] * 7,
            },
            {
                "time_from_start": {"sec": 1, "nanosec": 0},
                "time_from_start_s": 1.0,
                "positions": [0.5] + [0.0] * 6,
            },
            {
                "time_from_start": {"sec": 2, "nanosec": 0},
                "time_from_start_s": 2.0,
                "positions": [1.0] + [0.0] * 6,
            },
        ],
    }
    normalized = copy.deepcopy(raw)
    normalized["version"] = "normalized"
    return {
        "run_id": "run_replay",
        "raw": raw,
        "normalized": normalized,
        "robot_model": "iiwa_model",
        "scene": {"sha256": "scene_a"},
        "frame_id": "world",
        "capture_list": [{"capture_id": "cap_1"}],
    }


def test_replay_raw_normalized_speed_repeat_scene_warning_and_confirmation():
    run = _replay_run()
    before = copy.deepcopy(run)
    replay = prepare_replay(
        run,
        version="raw",
        speed_factor=0.5,
        repeat=True,
        show_tcp=True,
        current_scene={"sha256": "scene_b"},
        current_model="iiwa_model",
        run_scene=run["scene"],
    )
    assert replay["topic"] == REPLAY_TOPIC
    assert replay["marker_topic"] == TCP_MARKER_TOPIC
    assert replay["markers"]["tcp"] is True
    assert replay["version"] == "raw"
    assert replay["original_duration_s"] == pytest.approx(2.0)
    assert replay["animation_duration_s"] == pytest.approx(4.0)
    assert replay["time_scale"] == pytest.approx(2.0)
    assert replay["repeat"] is True
    assert replay["archive_unchanged"] is True
    assert replay["capture_list_unchanged"] is True
    assert replay["no_replanning"] is True
    assert replay["no_execution"] is True
    assert replay["scene_matches"] is False
    assert replay["warnings"][0]["code"] == "SCENE_MISMATCH"
    assert replay["sent"] is False and replay["confirmed"] is None
    assert replay["capture_registration_created"] is False
    # Масштабирование времени затрагивает только копию, исходные данные и архив прежние.
    times = [
        point["time_from_start"]["sec"] for point in replay["trajectory"]["points"]
    ]
    assert times == [0, 2, 4]
    assert run == before
    normalized = prepare_replay(run, version="normalized", speed_factor=0.5)
    assert normalized["version"] == "normalized"
    with pytest.raises(ExperimentError) as error:
        prepare_replay(run, version="other")
    assert error.value.code == "VERSION_NOT_AVAILABLE"
    no_normalized = copy.deepcopy(run)
    no_normalized.pop("normalized")
    with pytest.raises(ExperimentError) as error:
        prepare_replay(no_normalized, version="normalized")
    assert error.value.code == "VERSION_NOT_AVAILABLE"
    with pytest.raises(ExperimentError) as error:
        prepare_replay(run, current_model="other_model")
    assert error.value.code == "MODEL_INCOMPATIBLE"
    # Отправка не обещает подтверждение просмотра.
    with pytest.raises(ExperimentError) as error:
        confirm_replay(replay, confirmed=True)
    assert error.value.code == "REPLAY_NOT_SENT"
    sent = mark_replay_sent(replay, sent=True, now=10.0)
    assert sent["sent"] is True and sent["confirmed"] is None
    confirmed = confirm_replay(sent, confirmed=True, now=11.0)
    assert confirmed["confirmed"] is True and confirmed["confirmed_at"] == 11.0


def test_rviz_config_has_separate_replay_trajectory_and_tcp_marker_displays():
    path = (
        Path(__file__).resolve().parents[2]
        / "src" / "iiwa_config" / "config" / "rviz" / "rviz_moveit.rviz"
    )
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    displays = config["Visualization Manager"]["Displays"]
    replay_displays = [
        display for display in displays
        if display.get("Class") == "moveit_rviz_plugin/Trajectory"
    ]
    assert replay_displays
    assert any(
        display.get("Trajectory Topic") == "/planning/benchmark/replay"
        or (display.get("Topic") or {}).get("Value") == "/planning/benchmark/replay"
        for display in replay_displays
    )
    tcp_displays = [
        display for display in displays
        if display.get("Class") == "rviz_default_plugins/MarkerArray"
        and (display.get("Topic") or {}).get("Value") == "/planning/benchmark/replay/tcp"
    ]
    assert tcp_displays
    # Старый дисплей MotionPlanning с /display_planned_path сохранён.
    motion = [
        display for display in displays
        if display.get("Class") == "moveit_rviz_plugin/MotionPlanning"
    ]
    assert motion
    assert (motion[0].get("Planned Path") or {}).get("Trajectory Topic") == "/display_planned_path"
