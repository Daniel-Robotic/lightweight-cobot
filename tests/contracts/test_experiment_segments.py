"""Контрактные тесты участков, переноса границ и технологической точности."""

from __future__ import annotations

import copy
import math

import pytest

from iiwa_planning.experiments.contracts import ExperimentError
from iiwa_planning.experiments.geometry import accuracy_metrics
from iiwa_planning.experiments.segments import (
    remap_segments,
    segment_metrics,
    validate_segments,
)


def _trajectory(times, positions=None, events=None):
    if positions is None:
        positions = [[float(index)] + [0.0] * 6 for index in range(len(times))]
    return {
        "joint_names": [f"joint{i}" for i in range(1, 8)],
        "points": [
            {
                "index": index,
                "time_from_start_s": float(t),
                "time_from_start": {
                    "sec": int(t),
                    "nanosec": int(round((t - int(t)) * 1e9)),
                },
                "positions": list(position),
            }
            for index, (t, position) in enumerate(zip(times, positions))
        ],
        "events": events or {},
    }


def test_segments_validation_bounds_version_and_sum_equality():
    trajectory = _trajectory([0.0, 1.0, 2.0, 3.0, 4.0])
    segments = [
        {"name": "approach", "start_index": 0, "end_index": 2},
        {"name": "work", "start_index": 2, "end_index": 4},
    ]
    valid = validate_segments(segments, trajectory, trajectory_version="1")
    assert [item["name"] for item in valid] == ["approach", "work"]
    assert valid[0]["end_time_s"] == 2.0 and valid[1]["start_time_s"] == 2.0
    metrics = segment_metrics(segments, trajectory, trajectory_version="1")
    assert metrics["sums"]["matches_full_duration"] is True
    assert metrics["sums"]["matches_full_length"] is True
    assert metrics["sums"]["duration_s"] == pytest.approx(4.0)
    assert metrics["sums"]["length_rad"] == pytest.approx(4.0)
    assert metrics["full"]["point_count"] == 5
    # Смежные участки не удваивают время и интеграл пути.
    assert sum(item["duration_s"] for item in metrics["segments"]) == pytest.approx(4.0)
    assert sum(item["length_rad"] for item in metrics["segments"]) == pytest.approx(4.0)
    # Границы по времени и событиям.
    by_time = validate_segments(
        [{"name": "work", "start_time": 1.0, "end_time": 3.0}],
        trajectory,
        trajectory_version="1",
    )
    assert by_time[0]["start_index"] == 1 and by_time[0]["end_index"] == 3
    event_trajectory = _trajectory(
        [0.0, 1.0, 2.0, 3.0, 4.0],
        events={"start": {"index": 1}, "finish": {"index": 3}},
    )
    by_event = validate_segments(
        [{"name": "custom", "start_event": "start", "end_event": "finish"}],
        event_trajectory,
        trajectory_version="1",
    )
    assert by_event[0]["start_index"] == 1 and by_event[0]["end_index"] == 3
    assert by_event[0]["start_event"]["event"] == "start"
    # Ошибки границ, версии, перекрытия и дублей.
    for bad_segments, code in (
        ([{"name": "x", "start_index": 0, "end_index": 9}], "SEGMENT_INDEX_OUT_OF_RANGE"),
        ([{"name": "x", "start_index": 2, "end_index": 1}], "INVALID_SEGMENT_BOUNDS"),
        ([{"name": "x", "start_index": 0, "end_index": 2}, {"name": "x", "start_index": 2, "end_index": 4}], "DUPLICATE_SEGMENT"),
        ([{"name": "a", "start_index": 0, "end_index": 3}, {"name": "b", "start_index": 2, "end_index": 4}], "SEGMENT_OVERLAP"),
        ([{"name": "a", "start_index": 0, "end_index": 2, "version": "2"}], "SEGMENT_VERSION_MISMATCH"),
        ([{"name": "a", "start_time": 0.5, "end_time": 2.0}], "SEGMENT_TIME_NOT_FOUND"),
    ):
        with pytest.raises(ExperimentError) as error:
            validate_segments(bad_segments, trajectory, trajectory_version="1")
        assert error.value.code == code


def test_segments_remap_after_totg_event_position_and_ambiguous_stop():
    source = _trajectory([0.0, 1.0, 2.0, 3.0, 4.0])
    source_segments = [
        {"name": "approach", "start_index": 0, "end_index": 2},
        {"name": "work", "start_index": 2, "end_index": 4},
    ]
    # Новая сетка после TOTG с тем же геометрическим путём.
    target = _trajectory([0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0])
    remapped = remap_segments(
        source_segments,
        source,
        target,
        target_version="normalized",
    )
    assert remapped["full_trajectory_available"] is True
    assert remapped["segments"][0]["end_index"] == 4
    assert remapped["segments"][1]["start_index"] == 4
    assert remapped["segments"][0]["end_available"] is True
    assert remapped["segments"][0]["end_transfer_method"] == "path_position"
    assert remapped["segments"][0]["target_version"] == "normalized"

    # Перенос по подтверждённым событиям.
    event_source = _trajectory(
        [0.0, 1.0, 2.0, 3.0, 4.0],
        events={"start": {"index": 1}, "finish": {"index": 3}},
    )
    event_target = _trajectory(
        [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0],
        events={"start": {"index": 2}, "finish": {"index": 6}},
    )
    event_segments = [
        {"name": "custom", "start_event": "start", "end_event": "finish"}
    ]
    event_remap = remap_segments(
        event_segments,
        event_source,
        event_target,
        target_version="normalized",
        target_events=event_target["events"],
    )
    assert event_remap["segments"][0]["start_index"] == 2
    assert event_remap["segments"][0]["end_index"] == 6
    assert event_remap["segments"][0]["start_transfer_method"] == "event"

    # Повтор точки или остановка без события: граница недоступна, полный путь доступен.
    stopped_positions = [[float(index)] + [0.0] * 6 for index in range(9)]
    stopped_positions[4] = [3.0] + [0.0] * 6  # повтор положения в точке границы
    stopped = {
        "joint_names": [f"joint{i}" for i in range(1, 8)],
        "points": [
            {
                "index": index,
                "time_from_start_s": float(index) * 0.5,
                "positions": position,
            }
            for index, position in enumerate(stopped_positions)
        ],
        "events": {},
    }
    ambiguous = remap_segments(
        source_segments, source, stopped, target_version="normalized"
    )
    assert ambiguous["full_trajectory_available"] is True
    unavailable = ambiguous["unavailable"]
    assert unavailable
    assert any("повтор" in item["reason"] or "останов" in item["reason"] for item in unavailable)
    blocked = [entry for entry in ambiguous["segments"] if not entry["available"]]
    assert blocked
    assert blocked[0]["start_unavailable_reason"] or blocked[0]["end_unavailable_reason"]


def test_accuracy_metrics_lines_joints_orientation_feed_and_time_outside():
    result = accuracy_metrics(
        final_position=[1.0, 0.0, 0.0],
        target_position=[1.0, 0.0, 0.0],
        final_orientation={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        target_orientation={"x": 0.0, "y": 0.0, "z": math.sin(0.05), "w": math.cos(0.05)},
        final_joints=[0.0] * 6 + [0.05],
        target_joints=[0.0] * 7,
        tcp_points=[[0.0, 0.0, 0.0], [0.5, 0.05, 0.0], [1.0, 0.0, 0.0]],
        times=[0.0, 0.5, 1.0],
        reference={"type": "line", "point": [0.0, 0.0, 0.0], "direction": [1.0, 0.0, 0.0]},
        tolerances={
            "position_m": 0.001,
            "orientation_rad": 0.01,
            "joints_rad": 0.01,
            "line_m": 0.01,
            "feed_rate": 0.1,
        },
        feed_rate=[0.8, 1.0, 1.2],
        target_feed_rate=1.0,
    )
    assert result["position"]["conforms"] is True
    assert result["orientation"]["maximum"] == pytest.approx(0.1)
    assert result["orientation"]["conforms"] is False
    assert result["joints"]["maximum"] == pytest.approx(0.05)
    assert result["joints"]["conforms"] is False
    assert result["line"]["maximum"] == pytest.approx(0.05)
    assert result["line"]["time_outside_tolerance_s"] is not None
    assert result["line"]["time_outside_tolerance_s"] > 0.0
    assert result["feed_rate"]["maximum"] == pytest.approx(0.2)
    assert result["feed_rate"]["conforms"] is False
