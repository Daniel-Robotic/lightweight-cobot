"""Контрактные тесты профиля, хранилища экспериментов и публикации артефактов."""

from __future__ import annotations

import hashlib
import json
import os
import sqlite3
import time
from pathlib import Path

import pytest
import yaml

from iiwa_planning import planning_benchmarks as benchmarks
from iiwa_planning.experiments.artifacts import (
    ArtifactError,
    ArtifactManager,
    bind_store,
    publish,
)
from iiwa_planning.experiments.store import (
    STORE_SCHEMA_VERSION,
    ExperimentStore,
    ExperimentStoreError,
)

PROFILE_PATH = (
    Path(__file__).resolve().parents[2]
    / "src"
    / "iiwa_config"
    / "config"
    / "moveit"
    / "planning_benchmark_profile.yaml"
)


def test_profile_experiments_settings_and_validation(tmp_path):
    profile = benchmarks.load_benchmark_profile(PROFILE_PATH)
    assert profile["max_repeats"] == 20
    assert profile["max_runs"] == 64
    experiments = profile["experiments"]
    assert experiments["storage_root"]
    assert experiments["quota_bytes"] > experiments["reserve_bytes"] > 0
    assert experiments["max_import_bytes"] > 0
    assert experiments["preparation_ttl_s"] > 0
    assert experiments["transfer_ttl_s"] > 0
    assert 0 < experiments["chunk_bytes"] <= 262144
    assert profile["chunk_bytes"] == experiments["chunk_bytes"]
    isolated = tmp_path / "isolated_store"
    custom = {
        "benchmark": dict(yaml.safe_load(PROFILE_PATH.read_text(encoding="utf-8"))["benchmark"]),
        "experiments": dict(experiments),
    }
    custom["experiments"]["storage_root"] = str(isolated)
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(custom, allow_unicode=True), encoding="utf-8")
    loaded = benchmarks.load_benchmark_profile(path)
    with ExperimentStore(
        loaded["experiments"]["storage_root"],
        quota_bytes=loaded["experiments"]["quota_bytes"],
        reserve_bytes=loaded["experiments"]["reserve_bytes"],
        max_import_bytes=loaded["experiments"]["max_import_bytes"],
    ) as store:
        assert Path(store.root) == isolated.resolve()
        info = store.storage_info()
        assert info["quota_bytes"] == loaded["experiments"]["quota_bytes"]
        assert info["reserve_bytes"] == loaded["experiments"]["reserve_bytes"]
        assert info["auto_delete"] is False
    invalid_cases = [
        {"quota_bytes": 100, "reserve_bytes": 100},
        {"chunk_bytes": 262145},
        {"max_import_bytes": 0},
        {"preparation_ttl_s": 0},
        {"transfer_ttl_s": -1},
        {"storage_root": ""},
        {"max_total_runs": -1},
    ]
    for change in invalid_cases:
        bad = {
            "benchmark": dict(custom["benchmark"]),
            "experiments": {**custom["experiments"], **change},
        }
        bad_path = tmp_path / "bad.yaml"
        bad_path.write_text(yaml.safe_dump(bad, allow_unicode=True), encoding="utf-8")
        with pytest.raises(benchmarks.BenchmarkError) as error:
            benchmarks.load_benchmark_profile(bad_path)
        assert error.value.code == "INVALID_PROFILE"


def _make_chain(store: ExperimentStore, experiment_id="exp_1"):
    store.create_experiment(experiment_id, name="Опыт", config={"request": {}})
    store.create_series("series_1", experiment_id, series_index=0)
    store.create_slot(
        "slot_1", experiment_id, "series_1", slot_index=0,
        case_id="case_a", variant_id="var_1", pipeline="ompl",
        planner_id="RRTConnect", repeat=1, order_index=0,
    )
    store.create_run(
        "run_1", experiment_id, "series_1", "slot_1",
        case_id="case_a", variant_id="var_1", pipeline="ompl",
        planner_id="RRTConnect", repeat=1, order_index=0,
        data={"metrics": {"length_rad": 1.0}},
    )
    return experiment_id


def test_store_reopen_active_slot_version_and_pagination(tmp_path):
    root = tmp_path / "store"
    with ExperimentStore(root, quota_bytes=100000) as store:
        assert store.schema_version == STORE_SCHEMA_VERSION
        _make_chain(store)
        store.assign_slot("slot_1", "run_1", generation=1)
        with pytest.raises(ExperimentStoreError) as error:
            store.assign_slot("slot_1", "run_2", generation=1)
        assert error.value.code == "SLOT_ALREADY_ACTIVE"
        # Индексы фильтров объявлены в схеме.
        indexes = {
            row[0]
            for row in store.connection.execute(
                "SELECT name FROM sqlite_master WHERE type='index'"
            ).fetchall()
        }
        assert "idx_runs_filter" in indexes
        assert "idx_slots_one_active_run" in indexes
        for index in range(5):
            store.save_source(
                f"src_{index}", "import", origin="upload", data={"index": index}
            )
        first = store.list_sources(limit=2)
        assert [item["source_id"] for item in first["items"]] == ["src_0", "src_1"]
        second = store.list_sources(limit=2, cursor=first["next_cursor"])
        assert [item["source_id"] for item in second["items"]] == ["src_2", "src_3"]
        third = store.list_sources(limit=2, cursor=second["next_cursor"])
        assert [item["source_id"] for item in third["items"]] == ["src_4"]
        assert third["next_cursor"] is None
        with pytest.raises(ExperimentStoreError) as error:
            store.list_sources(cursor="не-курсор")
        assert error.value.code == "INVALID_CURSOR"
    with ExperimentStore(root, quota_bytes=100000, read_only=True) as reopened:
        assert reopened.get_run("run_1")["outcome"] == "NOT_STARTED"
        assert reopened.get_experiment("exp_1")["name"] == "Опыт"
        with pytest.raises(ExperimentStoreError) as error:
            reopened.create_experiment("exp_2")
        assert error.value.code == "STORE_READ_ONLY"
    # Отказ от записи в неизвестную версию хранилища.
    foreign = tmp_path / "foreign"
    foreign.mkdir()
    connection = sqlite3.connect(foreign / "experiments.sqlite3")
    connection.execute("CREATE TABLE meta (key TEXT PRIMARY KEY, value TEXT NOT NULL)")
    connection.execute("PRAGMA user_version = 99")
    connection.commit()
    connection.close()
    with pytest.raises(ExperimentStoreError) as error:
        ExperimentStore(foreign)
    assert error.value.code == "UNSUPPORTED_STORE_VERSION"


def _chain_with_run(store: ExperimentStore, suffix="1"):
    exp = f"exp_{suffix}"
    series = f"series_{suffix}"
    slot = f"slot_{suffix}"
    run = f"run_{suffix}"
    store.create_experiment(exp)
    store.create_series(series, exp)
    store.create_slot(slot, exp, series, slot_index=0)
    store.create_run(run, exp, series, slot, order_index=0)
    return run


def test_artifacts_publish_verify_failures_space_and_symlink(tmp_path):
    store = ExperimentStore(tmp_path / "store")
    run_id = _chain_with_run(store, "ok")
    manager = ArtifactManager(store)
    published = manager.publish(run_id, "search", b"payload-data", name="result.json")
    assert published["registered"] is True
    assert published["size"] == len(b"payload-data")
    assert manager.read(run_id, published["rel_path"]) == b"payload-data"
    manifest = manager.verify_manifest(run_id)
    assert manifest["valid"] is True and manifest["partial"] is False
    assert len(manager.list_registered(run_id)) == 1

    # Сбой до переименования не оставляет зарегистрированных данных.
    run_before = _chain_with_run(store, "before")
    def fail_before(stage, rel_path):
        return "before_rename" == stage
    with pytest.raises(ArtifactError):
        ArtifactManager(store, failure_hook=fail_before).publish(run_before, "search", b"x")
    assert manager.list_registered(run_before) == []

    # Сбой после переименования: файл не зарегистрирован и не выдаётся.
    run_after = _chain_with_run(store, "after")
    def fail_after(stage, rel_path):
        return "after_rename" == stage
    with pytest.raises(ArtifactError):
        ArtifactManager(store, failure_hook=fail_after).publish(run_after, "search", b"y")
    assert manager.list_registered(run_after) == []
    with pytest.raises(ArtifactError) as error:
        manager.read(run_after, f"runs/{run_after}/search/search.bin")
    assert error.value.code == "ARTIFACT_NOT_REGISTERED"
    verified = manager.verify_manifest(run_after)
    assert verified["valid"] is False and verified["partial"] is True
    assert verified["unregistered"]
    assert store.get_run(run_after)["partial"] is True

    # Исчерпание места отмечает результат частичным и не публикует файл.
    cramped = ExperimentStore(tmp_path / "cramped", quota_bytes=1, reserve_bytes=0)
    run_cramped = _chain_with_run(cramped, "space")
    with pytest.raises(ArtifactError) as error:
        ArtifactManager(cramped).publish(run_cramped, "search", b"too-large")
    assert error.value.partial is True
    assert ArtifactManager(cramped).list_registered(run_cramped) == []

    # Подмена каталога попытки символической ссылкой запрещена.
    run_link = _chain_with_run(store, "link")
    outside = tmp_path / "outside"
    outside.mkdir()
    link_path = store.artifacts_root / "runs" / run_link
    link_path.parent.mkdir(parents=True, exist_ok=True)
    link_path.symlink_to(outside, target_is_directory=True)
    with pytest.raises(ArtifactError) as error:
        manager.publish(run_link, "search", b"z")
    assert error.value.code == "SYMLINK_FORBIDDEN"
    assert list(outside.iterdir()) == []
    store.close()
    cramped.close()


def test_artifacts_functional_publish_and_bound_store(tmp_path):
    store = ExperimentStore(tmp_path / "store")
    run_id = _chain_with_run(store, "bound")
    bind_store(store)
    result = publish(run_id, "analysis", "текст", name="analysis.json")
    assert result["rel_path"].endswith("analysis.json")
    assert publish(run_id, "analysis", b"x", store=store)["registered"]


def test_storage_upgrade_rollback_reads_without_writes_and_preserves_files(tmp_path):
    import shutil

    from iiwa_planning.experiments.export import export_experiment, verify_archive

    original = tmp_path / "store_v1"
    with ExperimentStore(original) as store:
        run_id = _chain_with_run(store, "migration")
        manager = ArtifactManager(store)
        artifact = manager.publish(
            run_id, "normalized", b"normalized-payload", name="normalized.bin"
        )
        store.save_snapshot(
            "snapshot_migration", version="v1", sha256="a" * 64,
            data={"snapshot": {"version": "v1"}},
        )
        store.update_run(run_id, outcome="SUCCESS", planning_time_s=0.25)
        archive = export_experiment(store, "exp_migration")
        assert verify_archive(archive)["valid"] is True
    original_files = {
        str(path.relative_to(original)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(original.rglob("*")) if path.is_file()
    }
    # Обновление хранилища до следующей версии схемы: таблицы совместимы,
    # но старый код не имеет права писать в новый формат.
    upgraded = tmp_path / "store_v2"
    shutil.copytree(original, upgraded)
    connection = sqlite3.connect(upgraded / "experiments.sqlite3")
    connection.execute("PRAGMA user_version = 2")
    connection.commit()
    connection.close()
    upgraded_hashes = {
        str(path.relative_to(upgraded)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(upgraded.rglob("*")) if path.is_file()
    }
    # Совместимый режим только для чтения читает сохранённые результаты и архив.
    with ExperimentStore(upgraded, read_only=True) as compatible:
        experiment = compatible.get_experiment("exp_migration")
        assert experiment is not None and experiment["name"] == ""
        run = compatible.get_run(run_id)
        assert run is not None and run["outcome"] == "SUCCESS"
        assert compatible.list_snapshots()[0]["snapshot_id"] == "snapshot_migration"
        readonly_manager = ArtifactManager(compatible)
        assert readonly_manager.read(
            run_id, artifact["rel_path"]
        ) == b"normalized-payload"
        assert readonly_manager.verify_manifest(run_id)["valid"] is True
        archive_read = export_experiment(compatible, "exp_migration")
        assert verify_archive(archive_read)["valid"] is True
        with pytest.raises(ExperimentStoreError) as error:
            compatible.create_experiment("exp_write_attempt")
        assert error.value.code == "STORE_READ_ONLY"
    # Старая версия не пишет в новый формат: запись отвергается до открытия схемы.
    with pytest.raises(ExperimentStoreError) as error:
        ExperimentStore(upgraded)
    assert error.value.code == "UNSUPPORTED_STORE_VERSION"
    # Исходные файлы, результаты и артефакты не удалены и не изменены.
    after_hashes = {
        str(path.relative_to(upgraded)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(upgraded.rglob("*")) if path.is_file()
    }
    assert after_hashes == upgraded_hashes
    assert (upgraded / "artifacts" / artifact["rel_path"]).read_bytes() == b"normalized-payload"
    # Откат к исходной совместимой версии продолжает читать прежнее хранилище.
    with ExperimentStore(original) as rolled_back:
        assert rolled_back.get_run(run_id)["outcome"] == "SUCCESS"
        assert rolled_back.get_snapshot("snapshot_migration")["version"] == "v1"
        assert ArtifactManager(rolled_back).read(
            run_id, artifact["rel_path"]
        ) == b"normalized-payload"
    assert {
        str(path.relative_to(original)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(original.rglob("*")) if path.is_file()
    } == original_files
