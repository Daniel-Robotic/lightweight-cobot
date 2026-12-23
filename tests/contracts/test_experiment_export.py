"""Контрактные тесты экспорта ZIP, порций передачи и независимого пересчёта."""

from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import zipfile
from pathlib import Path

import numpy as np
import pytest

from iiwa_planning.experiments.artifacts import (
    ArtifactError,
    ArtifactManager,
    MAX_CHUNK_BYTES,
    abort_transfer,
    begin_download,
    handle_chunk,
)
from iiwa_planning.experiments.coordinator import ExperimentCoordinator
from iiwa_planning.experiments.export import (
    export_experiment,
    export_series,
    verify_archive,
)
from iiwa_planning.experiments.plan import prepare
from iiwa_planning.experiments.store import ExperimentStore

JOINTS = [0.0, 0.2, -0.1, 0.3, 0.1, -0.2, 0.0]
GOAL = [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0]
REGISTRY = {"ompl/RRTConnect": {"version": "1.7.0", "adapter": "parameter_catalog"}}


def _strict_loads(text: str):
    def reject(value):
        raise ValueError(f"strict JSON forbids {value}")
    return json.loads(text, parse_constant=reject)


def _trajectory(amplitude: float, version: str):
    times = [0.0, 0.5, 1.0, 1.25]
    clearances = [0.02, 0.05, 0.04, 0.06]
    points = []
    for index, time_value in enumerate(times):
        progress = time_value / 1.25
        q = [amplitude * progress] + [0.0] * 6
        velocity = [amplitude / 1.25] + [0.0] * 6
        acceleration = [0.8 if index == 2 else 0.0] + [0.0] * 6
        points.append(
            {
                "index": index,
                "time_from_start": {
                    "sec": int(time_value),
                    "nanosec": int(round((time_value % 1) * 1e9)),
                },
                "time_from_start_s": time_value,
                "positions": q,
                "velocities": velocity,
                "accelerations": acceleration,
                "effort": [0.0] * 7,
                "clearance_m": clearances[index],
                "collision": False,
                "tcp_position": [0.5 * progress, 0.0, 0.4],
                "tcp_orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                "status": "ok",
            }
        )
    return {
        "schema_version": "iiwa-trajectory-v1",
        "version": version,
        "joint_names": [f"joint{i}" for i in range(1, 8)],
        "source_joint_order": [f"joint{i}" for i in range(1, 8)],
        "point_count": len(points),
        "points": points,
        "times_s": times,
        "duration_s": 1.25,
        "ros_fields": {"joint_trajectory": {"joint_names": [f"joint{i}" for i in range(1, 8)]}},
    }


def _accurate_metrics(trajectory: dict) -> dict:
    points = trajectory["points"]
    times = [point["time_from_start_s"] for point in points]
    positions = [point["positions"] for point in points]
    velocities = [point["velocities"] for point in points]
    accelerations = [point["accelerations"] for point in points]
    length = 0.0
    for index in range(len(points) - 1):
        delta = np.asarray(positions[index + 1]) - np.asarray(positions[index])
        length += float(np.linalg.norm(delta))
    duration = times[-1] - times[0]
    weights = [0.0] * len(times)
    for index in range(len(times) - 1):
        dt = times[index + 1] - times[index]
        weights[index] += 0.5 * dt
        weights[index + 1] += 0.5 * dt
    i_v = sum(
        weights[index] * sum(value * value for value in velocities[index])
        for index in range(len(times))
    )
    i_a = sum(
        weights[index] * sum(value * value for value in accelerations[index])
        for index in range(len(times))
    )
    i_j = 0.0
    peak_jerk = 0.0
    for index in range(len(times) - 1):
        dt = times[index + 1] - times[index]
        for joint in range(7):
            jerk = (accelerations[index + 1][joint] - accelerations[index][joint]) / dt
            peak_jerk = max(peak_jerk, abs(jerk))
            i_j += dt * jerk * jerk
    return {
        "length_rad": length,
        "duration_s": duration,
        "peak_velocity_rad_s": max(abs(v) for row in velocities for v in row),
        "peak_acceleration_rad_s2": max(abs(v) for row in accelerations for v in row),
        "peak_jerk_rad_s3": peak_jerk,
        "min_clearance_m": min(point["clearance_m"] for point in points),
        "I_v": i_v,
        "I_a": i_a,
        "I_j": i_j,
    }


def _build_experiment(tmp_path):
    store = ExperimentStore(tmp_path / "store_export")
    coordinator = ExperimentCoordinator(store)
    request = {
        "schema_version": "1",
        "tasks": [{
            "operation_id": "op_home_work",
            "case_id": "case_a",
            "start": JOINTS,
            "goal": {"type": "joints", "joints": GOAL},
        }],
        "planners": ["ompl/RRTConnect"],
        "repeats": 3,
    }
    plan = prepare(
        request,
        {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0},
        {"current": {"version": "v1", "sha256": "a" * 64}},
        REGISTRY,
        now=100.0,
    )
    coordinator.create_experiment(plan, experiment_id="exp_export")
    success_ids = []
    for index, amplitude in enumerate((0.5, 0.8)):
        slot = coordinator.next_slot("exp_export")
        raw = _trajectory(amplitude, "raw")
        normalized = _trajectory(amplitude, "normalized")
        metrics = _accurate_metrics(normalized)
        result = {
            "success": True,
            "outcome": "SUCCESS",
            "code": "OK",
            "message": "План построен",
            "planning_time_s": 0.25 + 0.1 * index,
            "duration_s": 1.25,
            "metrics": metrics,
            "trajectories": {"raw": raw, "normalized": normalized},
            "stages": {"plan": {"status": "ok"}, "transfer": {"status": "ok"}},
            "parameter_verification": {"status": "confirmed", "confirmed": True},
        }
        coordinator.complete_run(slot["run_id"], result)
        success_ids.append(slot["run_id"])
    # Третий слот прерывается рестартом и повторяется с отказом.
    active = coordinator.next_slot("exp_export")
    interrupted_run_id = active["run_id"]
    coordinator.recover_after_restart()
    partial_bytes = export_experiment("exp_export", store=store)
    partial_verified = verify_archive(partial_bytes)
    assert partial_verified["valid"] is True
    assert partial_verified["partial"] is True and partial_verified["complete"] is False
    with zipfile.ZipFile(io.BytesIO(partial_bytes)) as archive:
        partial_meta = _strict_loads(archive.read("experiment.json").decode("utf-8"))
        assert partial_meta["complete"] is False and partial_meta["partial"] is True
    resumed = coordinator.resume("exp_export", task_id="task_export_resume")
    assert resumed["pending_slots"] == 1
    retry_slot = coordinator.next_slot("exp_export", task_id="task_export_resume", generation=resumed["generation"])
    assert retry_slot["retry_of"] == interrupted_run_id
    coordinator.complete_run(
        retry_slot["run_id"],
        {
            "success": False,
            "outcome": "FAILED",
            "code": "PLANNING_FAILED",
            "message": "Планировщик не построил траекторию",
            "planning_time_s": None,
            "metrics": {},
        },
    )
    return store, coordinator, success_ids, interrupted_run_id, retry_slot["run_id"]


def test_export_experiment_zip_composition_strict_json_and_independent_recompute(tmp_path):
    store, coordinator, success_ids, interrupted_run_id, failed_run_id = _build_experiment(tmp_path)
    archive_bytes = export_experiment(store, "exp_export")
    verified = verify_archive(archive_bytes)
    assert verified["valid"] is True
    assert verified["complete"] is True
    assert verified["errors"] == []
    with zipfile.ZipFile(io.BytesIO(archive_bytes)) as archive:
        names = set(archive.namelist())
        required = {
            "experiment.json", "configuration.json", "metrics.json", "runs.csv",
            "joints.csv", "segments.csv", "snapshot/index.json",
            "summary/summary_mean.csv", "summary/statistics.csv",
            "summary/success_rates.csv", "summary/comparisons.csv",
            "summary/joints_summary.csv",
        }
        assert required <= names
        for run_id in success_ids:
            for suffix in ("meta.json", "raw.json", "raw.csv", "normalized.json", "normalized.csv"):
                assert f"runs/{run_id}/{suffix}" in names
        assert f"runs/{failed_run_id}/meta.json" in names
        # Строгий JSON, UTF-8 CSV, обратимая точность и отсутствие путей сервера.
        for name in names:
            raw_data = archive.read(name)
            assert str(store.root).encode() not in raw_data
            if name.endswith(".json"):
                text = raw_data.decode("utf-8")
                parsed = _strict_loads(text)
                assert isinstance(parsed, (dict, list))
            if name.endswith(".csv"):
                text = raw_data.decode("utf-8")
                assert ";" not in text.splitlines()[0]
                rows = list(csv.reader(io.StringIO(text)))
                assert rows
        metrics_doc = _strict_loads(archive.read("metrics.json").decode("utf-8"))
        assert metrics_doc["units"]["length_rad"] == "рад"
        assert "L = Σ" in metrics_doc["formulas"]["length_rad"]
        assert metrics_doc["fields"]["planning_time_s"]["scope"]
        assert metrics_doc["tolerances"]["length_rad"] > 0
        manifest_paths = {item["path"] for item in metrics_doc["manifest"]}
        assert "runs.csv" in manifest_paths
        for item in metrics_doc["manifest"]:
            payload = archive.read(item["path"])
            assert len(payload) == item["size"]
            assert hashlib.sha256(payload).hexdigest() == item["sha256"]
        experiment_meta = _strict_loads(archive.read("experiment.json").decode("utf-8"))
        assert experiment_meta["complete"] is True
        assert experiment_meta["success_count"] == 2
        assert experiment_meta["run_count"] == 4
        # Строки отказов и прерванной попытки присутствуют в runs.csv.
        run_rows = list(csv.DictReader(io.StringIO(archive.read("runs.csv").decode("utf-8"))))
        assert len(run_rows) == 4
        outcomes = [row["outcome"] for row in run_rows]
        assert outcomes.count("SUCCESS") == 2
        assert "FAILED" in outcomes and "INTERRUPTED" in outcomes
        failed_row = next(row for row in run_rows if row["run_id"] == failed_run_id)
        assert failed_row["code"] == "PLANNING_FAILED"
        assert failed_row["message"]
        assert failed_row["missing_reasons"]
        # Таблицы summary содержат средние, n и границы интервалов.
        summary_rows = list(
            csv.DictReader(io.StringIO(archive.read("summary/summary_mean.csv").decode("utf-8")))
        )
        planning_row = next(row for row in summary_rows if row["metric"] == "planning_time_s")
        assert int(planning_row["n"]) == 2
        assert int(planning_row["missing"]) == 2
        assert float(planning_row["mean"]) == pytest.approx(0.30)
        assert planning_row["unit"] == "с"
        statistics_rows = list(
            csv.DictReader(io.StringIO(archive.read("summary/statistics.csv").decode("utf-8")))
        )
        planning_stats = next(row for row in statistics_rows if row["metric"] == "planning_time_s")
        assert "mean_ci_lower" in planning_stats and "mean_ci_upper" in planning_stats
        assert "median_ci_lower" in planning_stats and "median_ci_upper" in planning_stats
        assert float(planning_stats["mean_ci_lower"]) <= float(planning_stats["mean_ci_upper"])
        success_rows = list(
            csv.DictReader(io.StringIO(archive.read("summary/success_rates.csv").decode("utf-8")))
        )
        assert success_rows
        assert "search_lower" in success_rows[0] and "search_upper" in success_rows[0]
        # Независимый пересчёт из normalized.csv без MoveIt и без модуля метрик.
        tolerances = metrics_doc["tolerances"]
        rows_by_id = {row["run_id"]: row for row in run_rows}
        for run_id in success_ids:
            normalized_csv = list(
                csv.DictReader(
                    io.StringIO(archive.read(f"runs/{run_id}/normalized.csv").decode("utf-8"))
                )
            )
            times = [float(row["time_from_start_s"]) for row in normalized_csv]
            positions = [[float(row[f"joint{j}"]) for j in range(1, 8)] for row in normalized_csv]
            velocities = [[float(row[f"joint{j}_velocity"]) for j in range(1, 8)] for row in normalized_csv]
            accelerations = [[float(row[f"joint{j}_acceleration"]) for j in range(1, 8)] for row in normalized_csv]
            clearances = [float(row["clearance_m"]) for row in normalized_csv]
            length = sum(
                float(np.linalg.norm(np.asarray(positions[i + 1]) - np.asarray(positions[i])))
                for i in range(len(positions) - 1)
            )
            duration = times[-1] - times[0]
            weights = [0.0] * len(times)
            for index in range(len(times) - 1):
                dt = times[index + 1] - times[index]
                weights[index] += 0.5 * dt
                weights[index + 1] += 0.5 * dt
            i_v = sum(
                weights[i] * sum(v * v for v in velocities[i]) for i in range(len(times))
            )
            i_a = sum(
                weights[i] * sum(a * a for a in accelerations[i]) for i in range(len(times))
            )
            i_j = 0.0
            peak_jerk = 0.0
            for index in range(len(times) - 1):
                dt = times[index + 1] - times[index]
                for joint in range(7):
                    jerk = (accelerations[index + 1][joint] - accelerations[index][joint]) / dt
                    peak_jerk = max(peak_jerk, abs(jerk))
                    i_j += dt * jerk * jerk
            row = rows_by_id[run_id]
            assert float(row["length_rad"]) == pytest.approx(length, abs=tolerances["length_rad"])
            assert float(row["duration_s"]) == pytest.approx(duration, abs=tolerances["duration_s"])
            assert float(row["peak_velocity_rad_s"]) == pytest.approx(
                max(abs(v) for item in velocities for v in item),
                abs=tolerances["peak_velocity_rad_s"],
            )
            assert float(row["peak_acceleration_rad_s2"]) == pytest.approx(
                max(abs(v) for item in accelerations for v in item),
                abs=tolerances["peak_acceleration_rad_s2"],
            )
            assert float(row["peak_jerk_rad_s3"]) == pytest.approx(
                peak_jerk, abs=tolerances["peak_jerk_rad_s3"]
            )
            assert float(row["min_clearance_m"]) == pytest.approx(
                min(clearances), abs=tolerances["clearance_m"]
            )
            assert float(row["I_v"]) == pytest.approx(i_v, abs=tolerances["integrals"])
            assert float(row["I_a"]) == pytest.approx(i_a, abs=tolerances["integrals"])
            assert float(row["I_j"]) == pytest.approx(i_j, abs=tolerances["integrals"])
            # Обратимая точность времени и углов.
            original = _trajectory(0.5 if run_id == success_ids[0] else 0.8, "normalized")
            assert times == [point["time_from_start_s"] for point in original["points"]]
            assert positions[2][0] == original["points"][2]["positions"][0]
            # Интервальные границы jerk сохранены в CSV.
            assert normalized_csv[1]["interval_start_s"] != ""
            assert normalized_csv[1]["interval_end_s"] != ""
        # Серия экспортируется отдельно с теми же первичными данными.
        series = store.list_series("exp_export")[0]
        series_bytes = export_series(store, series["series_id"])
        assert verify_archive(series_bytes)["valid"] is True
        with zipfile.ZipFile(io.BytesIO(series_bytes)) as archive:
            assert {"series.json", "metrics.json", "runs.csv", "summary/summary_mean.csv"} <= set(archive.namelist())
            series_meta = _strict_loads(archive.read("series.json").decode("utf-8"))
            assert series_meta["series_id"] == series["series_id"]
    # Повреждение любого файла выявляется проверкой архива.
    corrupted = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(archive_bytes)) as source, zipfile.ZipFile(corrupted, "w") as target:
        for info in source.infolist():
            data = source.read(info.filename)
            if info.filename == "runs.csv":
                data = data + b"\nbroken,row\n"
            target.writestr(info, data)
    check = verify_archive(corrupted.getvalue())
    assert check["valid"] is False
    assert check["complete"] is False and check["partial"] is True
    assert any("runs.csv" in error for error in check["errors"])
    # Повреждённый JSON тоже отклоняется строгой проверкой.
    broken_json = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(archive_bytes)) as source, zipfile.ZipFile(broken_json, "w") as target:
        for info in source.infolist():
            data = source.read(info.filename)
            if info.filename == "experiment.json":
                data = b"{broken json"
            target.writestr(info, data)
    check_json = verify_archive(broken_json.getvalue())
    assert check_json["valid"] is False
    assert any("experiment.json" in error for error in check_json["errors"])
    # Пути сервера не попадают в архив.
    store.close()


def test_experiment_chunk_upload_download_offsets_checksum_and_interruption(tmp_path):
    store = ExperimentStore(tmp_path / "store_chunk")
    payload = bytes((index * 31) % 256 for index in range(600 * 1024))
    import hashlib as _hashlib
    digest = _hashlib.sha256(payload).hexdigest()
    transfer_id = "upload_1"
    first = handle_chunk(
        store,
        direction="upload",
        transfer_id=transfer_id,
        offset=0,
        data=payload[:MAX_CHUNK_BYTES],
        expected_size=len(payload),
        expected_sha256=digest,
    )
    assert first["next_offset"] == MAX_CHUNK_BYTES
    assert first["published"] is False
    second = handle_chunk(
        store,
        direction="upload",
        transfer_id=transfer_id,
        offset=MAX_CHUNK_BYTES,
        data=payload[MAX_CHUNK_BYTES:2 * MAX_CHUNK_BYTES],
        expected_size=len(payload),
        expected_sha256=digest,
    )
    assert second["done"] is False
    # Неверное смещение и слишком большая порция отклоняются.
    with pytest.raises(ArtifactError) as error:
        handle_chunk(
            store, direction="upload", transfer_id=transfer_id,
            offset=0, data=b"x",
        )
    assert error.value.code == "INVALID_TRANSFER_OFFSET"
    with pytest.raises(ArtifactError) as error:
        handle_chunk(
            store, direction="upload", transfer_id="too_big", offset=0,
            data=b"x" * (MAX_CHUNK_BYTES + 1),
        )
    assert error.value.code == "CHUNK_TOO_LARGE"
    with pytest.raises(ArtifactError) as error:
        handle_chunk(store, direction="upload", transfer_id="../evil", offset=0, data=b"x")
    assert error.value.code == "INVALID_TRANSFER_ID"
    final = handle_chunk(
        store,
        direction="upload",
        transfer_id=transfer_id,
        offset=2 * MAX_CHUNK_BYTES,
        data=payload[2 * MAX_CHUNK_BYTES:],
        expected_size=len(payload),
        expected_sha256=digest,
        final=True,
    )
    assert final["done"] is True and final["published"] is True
    assert final["sha256"] == digest
    assert final["registered"] is True
    manager = ArtifactManager(store)
    assert manager.read(transfer_id, final["rel_path"], owner_type="transfer") == payload
    verify = manager.verify_manifest(transfer_id, owner_type="transfer")
    assert verify["valid"] is True
    # Скачивание порциями.
    download = begin_download(store, "download_1", final["rel_path"])
    assert download["size"] == len(payload)
    first_download = handle_chunk(
        store, direction="download", transfer_id="download_1", offset=0, data=b""
    )
    assert len(first_download["data"]) == MAX_CHUNK_BYTES
    assert first_download["done"] is False
    collected = bytearray(first_download["data"])
    cursor = first_download["next_offset"]
    while True:
        chunk = handle_chunk(
            store, direction="download", transfer_id="download_1",
            offset=cursor, data=b"",
        )
        collected.extend(chunk["data"])
        cursor = chunk["next_offset"]
        if chunk["done"]:
            break
    assert bytes(collected) == payload
    # Разрыв загрузки не публикует файл; неполный final и неверная сумма отклоняются.
    aborted_id = "upload_abort"
    handle_chunk(
        store, direction="upload", transfer_id=aborted_id, offset=0,
        data=b"half", expected_size=100,
    )
    aborted = abort_transfer(store, aborted_id)
    assert aborted["published"] is False
    assert store.connection.execute(
        "SELECT COUNT(*) FROM files WHERE owner_type='transfer' AND owner_id=?",
        (aborted_id,),
    ).fetchone()[0] == 0
    incomplete_id = "upload_incomplete"
    handle_chunk(
        store, direction="upload", transfer_id=incomplete_id, offset=0,
        data=b"short", expected_size=100,
    )
    with pytest.raises(ArtifactError) as error:
        handle_chunk(
            store, direction="upload", transfer_id=incomplete_id, offset=5,
            data=b"", expected_size=100, final=True,
        )
    assert error.value.code == "TRANSFER_INCOMPLETE"
    assert store.connection.execute(
        "SELECT COUNT(*) FROM files WHERE owner_type='transfer' AND owner_id=?",
        (incomplete_id,),
    ).fetchone()[0] == 0
    bad_checksum_id = "upload_bad_sum"
    handle_chunk(
        store, direction="upload", transfer_id=bad_checksum_id, offset=0,
        data=b"payload", expected_size=7, expected_sha256="0" * 64,
    )
    with pytest.raises(ArtifactError) as error:
        handle_chunk(
            store, direction="upload", transfer_id=bad_checksum_id, offset=7,
            data=b"", expected_size=7, expected_sha256="0" * 64, final=True,
        )
    assert error.value.code == "TRANSFER_CHECKSUM_MISMATCH"
    assert store.connection.execute(
        "SELECT COUNT(*) FROM files WHERE owner_type='transfer' AND owner_id=?",
        (bad_checksum_id,),
    ).fetchone()[0] == 0
    # Произвольный путь не принимается.
    with pytest.raises(ArtifactError) as error:
        begin_download(store, "download_bad", "../secret.txt")
    assert error.value.code == "INVALID_ARTIFACT_PATH"
    store.close()
