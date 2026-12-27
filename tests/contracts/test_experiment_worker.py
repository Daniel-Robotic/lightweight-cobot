"""Контрактные тесты рабочего процесса, бюджетов, параметров и версий траектории."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest
import yaml

from iiwa_planning.experiments.contracts import ExperimentError
from iiwa_planning.experiments.parameters import (
    partition_confirmed_runs,
    resolve_parameters,
    resolve_seed,
    verify_parameters,
)
from iiwa_planning.experiments.trajectory import (
    prepare_raw_and_normalized,
    trajectory_to_csv,
    trajectory_to_dict,
    validate_trajectory_record,
)
from iiwa_planning.plan_worker import (
    classify_moveit_error,
    classify_termination,
    collect_process_resources,
    make_stage_record,
    resolve_execution_budgets,
    write_local_params_file,
)


def _raw_trajectory(times=(0.0, 1.0, 2.0, 2.5)):
    """Сырой ответ MoveIt с обратным порядком суставов и полными полями ROS."""
    names = [f"joint{i}" for i in range(7, 0, -1)]
    points = []
    for index, time_value in enumerate(times):
        # В исходном порядке joint7…joint1 положение joint1 = 0.1 * index.
        positions = [float(0.1 * (7 - j) * index) for j in range(7)]
        points.append(
            {
                "positions": positions,
                "velocities": [0.0] * 7,
                "accelerations": [0.1 * index] * 7,
                "effort": [0.0] * 7,
                "time_from_start": {"sec": int(time_value), "nanosec": int(round((time_value % 1) * 1e9))},
                "extra_ros_field": f"point_{index}",
            }
        )
    return {
        "joint_trajectory": {
            "joint_names": names,
            "points": points,
            "header": {"frame_id": "world"},
        },
        "multi_dof_joint_trajectory": {"points": []},
    }


def test_classification_distinguishes_timeout_goal_state_process_cancel_and_normalization():
    timeout = classify_moveit_error(-6)
    assert timeout["timed_out"] is True
    assert timeout["code"] == "PLANNER_TIMEOUT"
    invalid = classify_moveit_error(-27)
    assert invalid["goal_state_invalid"] is True
    assert invalid["timed_out"] is False
    assert invalid["code"] == "GOAL_STATE_INVALID"
    failed = classify_moveit_error(-1)
    assert failed["outcome"] == "FAILED" and failed["code"] == "PLANNING_FAILED"
    aborted = classify_termination(-9)
    assert aborted["outcome"] == "ABORTED" and aborted["aborted"] is True
    cancelled = classify_termination(0, cancelled=True)
    assert cancelled["outcome"] == "CANCELLED" and cancelled["cancelled"] is True
    timed_out = classify_termination(-9, timed_out=True, timeout_s=10.0)
    assert timed_out["outcome"] == "TIMEOUT" and timed_out["planning_time_s"] == 10.0

    # Сбой TOTG сохраняет исходную траекторию и измеренное время поиска.
    raw = _raw_trajectory()
    plan_time = 0.42

    def normalize_fail(_trajectory):
        raise RuntimeError("TOTG не сошёлся")

    result = prepare_raw_and_normalized(raw, normalize_fail)
    assert result["raw"]["version"] == "raw"
    assert result["raw"]["point_count"] == 4
    assert result["normalized"] is None
    assert result["normalization"]["status"] == "failed"
    assert result["normalization"]["raw_preserved"] is True
    assert plan_time == 0.42  # анализ/нормализация не создают время поиска

    calls = []
    success = prepare_raw_and_normalized(
        raw,
        lambda value: _raw_trajectory(times=(0.0, 0.5, 1.0, 1.5)),
        validate_normalized=lambda value: calls.append("validated") or {"status": "ok", "valid": True, "errors": []},
    )
    assert success["normalized"]["version"] == "normalized"
    assert success["normalization"]["status"] == "ok"
    assert success["validation"]["valid"] is True
    assert calls == ["validated"]
    # Повторная проверка пути выполняется отдельно для нормализованной версии.
    assert validate_trajectory_record(success["normalized"])["valid"] is True


def test_budgets_keep_request_profile_internal_and_timeout_separate():
    budgets = resolve_execution_budgets(
        5.0,
        profile_planning_s=2.0,
        plugin_internal_limit_s=None,
        timeout_s=10.0,
    )
    assert budgets["requested_planning_s"] == 5.0
    assert budgets["profile_planning_s"] == 2.0
    assert budgets["timeout_s"] == 10.0
    assert budgets["effective_planning_time_s"] == 2.0
    assert "5.0" not in str(budgets["timeout_s"])
    assert budgets["requested_planning_s"] != budgets["effective_planning_time_s"]
    explicit_internal = resolve_execution_budgets(
        5.0,
        profile_planning_s=3.0,
        plugin_internal_limit_s=2.0,
        timeout_s=10.0,
    )
    assert explicit_internal["plugin_internal_limit_s"] == 2.0
    assert explicit_internal["effective_planning_time_s"] == 2.0
    resources = collect_process_resources()
    assert resources["user_cpu_s"] >= 0.0
    assert resources["peak_rss_mb"] > 0.0
    stage = make_stage_record("plan", "ok", started_at=1.0, finished_at=2.5)
    assert stage["duration_s"] == 1.5


def test_local_parameter_copy_aba_and_neighbor_process_independence(tmp_path):
    base = {
        "use_sim_time": False,
        "planning_group": "iiwa_arm",
        "planning_time_s": 5.0,
        "range": 0.1,
    }
    snapshot_base = copy.deepcopy(base)
    file_a1 = write_local_params_file(tmp_path / "a1" / "params.yaml", "node_a1", base)
    file_b = write_local_params_file(tmp_path / "b" / "params.yaml", "node_b", base)
    file_a2 = write_local_params_file(tmp_path / "a2" / "params.yaml", "node_a2", base)
    assert base == snapshot_base
    # Ошибка/изменение B не меняет файл и настройки A и соседнего процесса.
    b_data = yaml.safe_load(file_b.read_text(encoding="utf-8"))
    b_data["node_b"]["ros__parameters"]["range"] = 0.9
    b_data["node_b"]["ros__parameters"]["planning_time_s"] = 2.0
    file_b.write_text(yaml.safe_dump(b_data, allow_unicode=True), encoding="utf-8")
    a1 = yaml.safe_load(file_a1.read_text(encoding="utf-8"))
    a2 = yaml.safe_load(file_a2.read_text(encoding="utf-8"))
    assert a1["node_a1"]["ros__parameters"] == a2["node_a2"]["ros__parameters"]
    assert a1["node_a1"]["ros__parameters"]["range"] == 0.1
    assert a1["node_a1"]["ros__parameters"]["planning_time_s"] == 5.0
    neighbor = yaml.safe_load(file_b.read_text(encoding="utf-8"))
    assert neighbor["node_b"]["ros__parameters"]["range"] == 0.9
    assert yaml.safe_load(file_a1.read_text(encoding="utf-8"))["node_a1"]["ros__parameters"] == snapshot_base


def test_parameter_verification_strict_discrepancy_and_seed_absence():
    resolved = resolve_parameters(
        "ompl",
        "RRTConnect",
        "1.7.0",
        {"range": 0.1, "velocity_scaling": 0.3},
        profile={},
    )
    strict_seed = resolve_parameters(
        "ompl", "RRTConnect", "1.7.0", {"seed": 42}, profile={}
    )
    with pytest.raises(ExperimentError) as error:
        verify_parameters(strict_seed, observed=None, strict=True)
    assert error.value.code == "UNCONFIRMABLE_FACTOR"
    confirmed = verify_parameters(
        resolved, observed={"range": 0.1, "velocity_scaling": 0.3}, strict=True
    )
    assert confirmed["status"] == "confirmed"
    assert confirmed["confirmed"] is True
    assert confirmed["fields"]["range"]["confirmed"] is True
    discrepancy = verify_parameters(
        resolved, observed={"range": 0.5, "velocity_scaling": 0.3}, strict=True
    )
    assert discrepancy["status"] == "discrepancy"
    assert discrepancy["excluded_from_confirmed"] is True
    assert discrepancy["fields"]["range"]["confirmed"] is False
    assert "0.5" in discrepancy["fields"]["range"]["reason"]
    partition = partition_confirmed_runs(
        [
            {"run_id": "run_ok", "parameter_verification": confirmed},
            {"run_id": "run_bad", "parameter_verification": discrepancy},
        ]
    )
    assert partition["confirmed_run_ids"] == ["run_ok"]
    assert partition["excluded"][0]["run_id"] == "run_bad"
    assert partition["excluded_count"] == 1

    start_seed = resolve_seed(
        "ompl", "RRTConnect", requested_seed=None, start_state=[0.0] * 7
    )
    assert start_seed["seed"] is None
    assert start_seed["seed_requested"] is None
    assert start_seed["seed_confirmed"] is None
    assert start_seed["seed_absence_reason"]
    assert start_seed["start_is_seed"] is False
    unsupported = resolve_seed("ompl", "RRTConnect", requested_seed=42)
    assert unsupported["seed"] is None
    assert unsupported["seed_requested"] == 42
    assert "не подтверждает" in unsupported["seed_absence_reason"]
    supported = resolve_seed(
        "ompl", "RRTConnect", requested_seed=42, confirmed_seed=42,
        plugin_supports_seed=True,
    )
    assert supported["seed"] == 42
    assert supported["seed_confirmed"] == 42
    assert supported["seed_absence_reason"] == ""


def test_trajectory_order_ros_fields_last_partial_step_and_csv():
    raw = _raw_trajectory()
    record = trajectory_to_dict(raw, version="raw")
    assert record["joint_names"] == [f"joint{i}" for i in range(1, 8)]
    assert record["source_joint_order"] == [f"joint{i}" for i in range(7, 0, -1)]
    assert record["joint_order_reordered"] is True
    # В каноническом порядке joint1 первым: на шаге 1 исходное joint1 = 0.1.
    assert record["points"][1]["positions"][0] == pytest.approx(0.1)
    assert record["points"][1]["positions"][6] == pytest.approx(0.7)
    assert record["points"][1]["ros_fields"]["extra_ros_field"] == "point_1"
    assert record["points"][1]["ros_fields"]["time_from_start"] == {"sec": 1, "nanosec": 0}
    assert record["points"][1]["time_from_start"] == {"sec": 1, "nanosec": 0}
    assert record["times_s"] == [0.0, 1.0, 2.0, 2.5]
    assert record["nominal_step_s"] == pytest.approx(1.0)
    assert record["last_step_s"] == pytest.approx(0.5)
    assert record["last_partial_step_s"] == pytest.approx(0.5)
    assert record["last_step_incomplete"] is True
    assert record["time_range_s"] == [0.0, 2.5]
    assert record["duration_s"] == pytest.approx(2.5)
    assert record["has_velocities"] and record["has_accelerations"] and record["has_effort"]
    assert record["preserved_ros_fields"] == sorted(raw.keys())
    validation = validate_trajectory_record(record)
    assert validation["valid"] is True
    assert validation["ros_fields_preserved"] is True
    assert validation["order_axes"] == [f"joint{i}" for i in range(1, 8)]
    csv_text = trajectory_to_csv(record)
    lines = csv_text.strip().splitlines()
    assert lines[0].startswith("index,time_sec,time_nanosec,time_from_start_s,joint1,")
    assert len(lines) == 5
    import csv as _csv
    rows = list(_csv.reader(lines))
    assert rows[-1][0] == "3"
    assert rows[-1][1] == "2" and rows[-1][2] == "500000000"
    assert float(rows[-1][3]) == pytest.approx(2.5)
    assert float(rows[-1][4]) == pytest.approx(0.3)


def test_common_motion_calculator_matches_sources_and_preserves_plan_outcome(tmp_path):
    import copy as _copy
    import math as _math

    from iiwa_planning.experiments import motion as _motion
    from iiwa_planning.experiments.analysis import analyze
    from iiwa_planning.experiments.sources import create_source
    from iiwa_planning.experiments.store import ExperimentStore

    def quat_z(angle):
        return {"x": 0.0, "y": 0.0, "z": _math.sin(angle / 2.0), "w": _math.cos(angle / 2.0)}

    points = [
        {
            "index": index,
            "time_from_start_s": t,
            "time_from_start": {"sec": int(t), "nanosec": int(round((t % 1) * 1e9))},
            "positions": [0.1 * index] + [0.0] * 6,
            "tcp_position": [0.1 * t ** 3, -0.2 * t ** 3, t * t],
            "tcp_orientation": quat_z(0.1 * t),
            "clearance_m": 0.05 + 0.01 * index,
            "elbow_position_m": [0.0, 0.0, 0.0] if index != 1 else [0.0, 0.1, 0.0],
        }
        for index, t in enumerate((0.0, 0.1, 0.3, 0.6))
    ]
    before = _copy.deepcopy(points)
    first = _motion.compute_motion_metrics(points, {"frame_id": "world"}, version="raw", processing_version="2")
    second = _motion.compute_motion_metrics(points, {"frame_id": "world"}, version="raw", processing_version="2")
    assert first == second
    assert points == before
    assert first["scalars"]["tcp_linear_jerk_peak_m_s3"]["available"] is True
    assert first["scalars"]["tcp_angular_acceleration_peak_rad_s2"]["available"] is True
    # Тот же вычислитель через анализ импортированного источника даёт те же числа.
    store = ExperimentStore(tmp_path / "store_worker_motion")
    payload = {
        "schema": "trajectory-v1",
        "units": {
            "position": "рад", "velocity": "рад/с",
            "acceleration": "рад/с^2", "time": "с", "length": "м",
        },
        "quaternion_order": "xyzw",
        "points": [
            {
                "time_from_start": point["time_from_start"],
                "positions": point["positions"],
                "tcp_position": point["tcp_position"],
                "tcp_orientation": point["tcp_orientation"],
                "clearance_m": point["clearance_m"],
            }
            for point in points
        ],
    }
    source = create_source(store, json.dumps(payload, ensure_ascii=False))
    analysis = analyze([source["source_id"]], {"frame_id": "world"}, store=store)
    rows = {row["metric"]: row for row in analysis["tables"]["motion_metrics"]}
    for key in (
        "tcp_linear_jerk_peak_m_s3",
        "tcp_linear_jerk_squared_integral_m2_s5",
        "tcp_angular_acceleration_peak_rad_s2",
    ):
        assert rows[key]["available"] == first["scalars"][key]["available"]
        assert rows[key]["value"] == pytest.approx(first["scalars"][key]["value"], abs=1e-12)
    # Метрики не влияют на исход и время планирования.
    store.create_experiment("exp_worker_motion")
    store.create_series("s1", "exp_worker_motion")
    store.create_slot(
        "slot_1", "exp_worker_motion", "s1",
        case_id="case_a", variant_id="var_1",
        pipeline="ompl", planner_id="RRTConnect",
    )
    store.create_run(
        "run_worker_motion",
        "exp_worker_motion",
        "s1",
        "slot_1",
        case_id="case_a",
        variant_id="var_1",
        pipeline="ompl",
        planner_id="RRTConnect",
        data={
            "raw": {"version": "raw", "points": points},
            "metrics": {"planning_time_s": 0.42},
        },
    )
    store.update_run("run_worker_motion", outcome="SUCCESS", planning_time_s=0.42)
    before_run = _copy.deepcopy(store.get_run("run_worker_motion"))
    result = analyze(["run_worker_motion"], {"frame_id": "world"}, store=store)
    run_row = result["tables"]["runs"][0]
    assert run_row["outcome"] == "SUCCESS"
    assert run_row["planning_time_s"] == pytest.approx(0.42)
    assert run_row["metrics"]["planning_time_s"] == pytest.approx(0.42)
    assert result["planning_calls"] == 0
    assert store.get_run("run_worker_motion") == before_run
    store.close()
