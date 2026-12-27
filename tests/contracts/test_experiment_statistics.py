"""Контрактные тесты статистики, долей, сравнений и сводок анализа."""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy import stats as scipy_stats

from iiwa_planning.experiments.analysis import analyze, export_analysis_table_csv
from iiwa_planning.experiments.artifacts import ArtifactManager
from iiwa_planning.experiments.comparisons import (
    bootstrap_interval,
    friedman_test,
    holm_adjust,
    kruskal_wallis,
    mann_whitney,
    plan_comparisons,
    shapiro_wilk,
    wilcoxon_signed_rank,
)
from iiwa_planning.experiments.statistics import (
    descriptive_statistics,
    group_observations,
    linear_quantile,
    reliability_metrics,
    wilson_interval,
)
from iiwa_planning.experiments.store import ExperimentStore


def test_statistics_grouping_descriptive_n0_n1_quantiles_outliers_cv():
    package_xml = (
        Path(__file__).resolve().parents[2]
        / "src" / "iiwa_planning" / "package.xml"
    ).read_text(encoding="utf-8")
    assert "python3-numpy" in package_xml
    assert "python3-scipy" in package_xml
    records = []
    for index in range(100):
        records.append(
            {
                "run_id": "run_a", "variant_id": "var_a", "operation_id": "op",
                "value": float(index),
            }
        )
    for index in range(300):
        records.append(
            {
                "run_id": "run_b", "variant_id": "var_a", "operation_id": "op",
                "value": float(index + 100),
            }
        )
    records.append(
        {
            "run_id": "warm", "variant_id": "var_a", "operation_id": "op",
            "value": 9999.0, "warmup": True,
        }
    )
    records.append(
        {
            "run_id": "other", "variant_id": "var_b", "operation_id": "op",
            "value": 50.0,
        }
    )
    groups = group_observations(records)
    assert len(groups) == 2
    group_a = next(item for item in groups if item["group"]["variant_id"] == "var_a")
    group_b = next(item for item in groups if item["group"]["variant_id"] == "var_b")
    assert group_a["run_count"] == 2
    assert group_a["statistics"]["n"] == 2
    expected_a = (sum(range(100)) / 100 + sum(range(100, 400)) / 300) / 2
    assert group_a["statistics"]["mean"] == pytest.approx(expected_a)
    assert group_b["run_count"] == 1
    assert group_b["statistics"]["n"] == 1
    assert group_b["statistics"]["sample_variance"] is None
    assert group_b["statistics"]["reasons"]["sample_variance"]
    assert all(9999.0 not in item["values"] for item in groups)

    # Линейные квантили с индексом (n-1)p.
    values = [1.0, 2.0, 3.0, 4.0]
    assert linear_quantile(values, 0.25) == pytest.approx(1.75)
    assert linear_quantile(values, 0.5) == pytest.approx(2.5)
    assert linear_quantile(values, 0.75) == pytest.approx(3.25)
    stats_full = descriptive_statistics([1.0, 2.0, 3.0, 4.0, 100.0, None])
    assert stats_full["n"] == 5
    assert stats_full["missing"] == 1
    assert stats_full["total_count"] == 6
    for key in ("p05", "p10", "p25", "p50", "p75", "p90", "p95", "p99", "q25", "q75", "iqr"):
        assert key in stats_full
    assert stats_full["outlier_count"] == 1
    assert stats_full["outliers"][0]["value"] == 100.0
    assert stats_full["outliers_removed"] is False
    assert len(stats_full["values"]) == 5
    assert stats_full["mean_ci"]["lower"] < stats_full["mean"] < stats_full["mean_ci"]["upper"]
    assert stats_full["median_ci"]["lower"] <= stats_full["median"] <= stats_full["median_ci"]["upper"]
    assert stats_full["method"]["quantiles"]
    # Нулевое среднее: коэффициент вариации неприменим с причиной.
    zero_mean = descriptive_statistics([-1.0, 1.0])
    assert zero_mean["mean"] == pytest.approx(0.0)
    assert zero_mean["cv"] is None
    assert "нулю" in zero_mean["reasons"]["cv"]
    assert zero_mean["sample_variance"] == pytest.approx(2.0)
    # n=0: все оценки отсутствуют с причиной.
    empty = descriptive_statistics([None, None])
    assert empty["available"] is False
    assert empty["n"] == 0 and empty["missing"] == 2
    assert empty["mean"] is None and empty["median_ci"] is None
    assert empty["reasons"]


def test_reliability_proportions_wilson_censoring_cancel_not_started_competing():
    interval = wilson_interval(2, 4)
    assert interval["rate"] == pytest.approx(0.5)
    assert 0.0 <= interval["lower"] < 0.5 < interval["upper"] <= 1.0
    assert interval["numerator"] == 2 and interval["denominator"] == 4
    assert interval["method"] == "Уилсон"
    assert wilson_interval(0, 0)["rate"] is None
    runs = [
        {"run_id": "ok1", "outcome": "SUCCESS", "planning_time_s": 0.1},
        {"run_id": "ok2", "outcome": "SUCCESS", "planning_time_s": 0.2},
        {"run_id": "timeout1", "outcome": "TIMEOUT", "timeout_s": 1.0},
        {"run_id": "timeout2", "outcome": "TIMEOUT", "timeout_s": 1.0},
    ]
    result = reliability_metrics(runs)
    search = result["search"]
    assert search["numerator"] == 2
    assert search["denominator"] == 4
    assert search["rate"] == pytest.approx(0.5)
    assert search["timeout_count"] == 2
    decision = result["time_to_decision"]
    assert decision["observed_count"] == 2
    assert decision["observed_decision_times"] == pytest.approx([0.1, 0.2])
    assert decision["censored_count"] == 2
    assert decision["method"].startswith("Каплан")
    assert decision["limitations"]
    assert result["failure_reasons"]["TIMEOUT"] == 2
    # Отмена/незапущенный слот, конкурирующий отказ и неизвестная технология.
    mixed = [
        {"run_id": "ok", "outcome": "SUCCESS", "planning_time_s": 0.2, "normalization_status": "ok", "valid_plan": True, "operation_conforms": True},
        {"run_id": "fail", "outcome": "FAILED", "code": "COLLISION", "normalization_status": "not_run", "valid_plan": False},
        {"run_id": "cancel", "outcome": "CANCELLED"},
        {"run_id": "queued", "outcome": "NOT_STARTED"},
    ]
    mixed_result = reliability_metrics(mixed)
    assert mixed_result["counts"]["cancelled"] == 1
    assert mixed_result["counts"]["not_started"] == 1
    assert mixed_result["search"]["numerator"] == 1
    assert mixed_result["search"]["denominator"] == 2
    assert mixed_result["search"]["cancelled_count"] == 1
    assert mixed_result["search"]["not_started_count"] == 1
    assert mixed_result["time_to_decision"]["competing_failure_count"] == 1
    assert mixed_result["technology_conformance"]["unknown_count"] == 1
    assert mixed_result["technology_conformance"]["numerator"] == 1
    assert mixed_result["technology_conformance"]["denominator"] == 1
    assert result["overall_attempted"]["denominator"] == 4
    assert result["denominator_note"]


def test_five_scipy_tests_holm_bootstrap_and_applicability():
    a = [1.0, 2.0, 3.0, 4.0, 5.0]
    b = [2.0, 3.0, 4.0, 5.0, 6.0]
    mw = mann_whitney(a, b)
    control = scipy_stats.mannwhitneyu(a, b, alternative="two-sided", method="auto")
    assert mw["executed"] is True
    assert mw["statistic"] == pytest.approx(float(control.statistic))
    assert mw["p_value"] == pytest.approx(float(control.pvalue))
    assert mw["effect_size"]["median_difference_second_minus_first"] == pytest.approx(1.0)
    kw = kruskal_wallis([a, b, [3.0, 4.0, 5.0, 6.0, 7.0]])
    control_kw = scipy_stats.kruskal(a, b, [3.0, 4.0, 5.0, 6.0, 7.0])
    assert kw["statistic"] == pytest.approx(float(control_kw.statistic))
    assert kw["p_value"] == pytest.approx(float(control_kw.pvalue))
    assert kw["effect_size"]["name"] == "epsilon_squared"
    wx = wilcoxon_signed_rank(a, b, paired=True, pair_confirmed=True)
    control_wx = scipy_stats.wilcoxon(a, b, alternative="two-sided", zero_method="wilcox")
    assert wx["statistic"] == pytest.approx(float(control_wx.statistic))
    assert wx["p_value"] == pytest.approx(float(control_wx.pvalue))
    assert wx["effect_size"]["paired_median_difference"] == pytest.approx(1.0)
    blocks = [[1.0, 2.0, 3.0], [2.0, 2.5, 5.0], [1.0, 3.0, 4.0]]
    fr = friedman_test(blocks, blocks_confirmed=True)
    control_fr = scipy_stats.friedmanchisquare(*[np.asarray(col) for col in zip(*blocks)])
    assert fr["statistic"] == pytest.approx(float(control_fr.statistic))
    assert fr["p_value"] == pytest.approx(float(control_fr.pvalue))
    assert fr["effect_size"]["name"] == "kendall_w"
    sh = shapiro_wilk([1.0, 2.0, 2.5, 3.0, 4.5])
    assert sh["statistic"] == pytest.approx(float(scipy_stats.shapiro([1.0, 2.0, 2.5, 3.0, 4.5]).statistic))
    assert holm_adjust([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])
    # Неприменимость: неподтверждённые пары и малое число наблюдений.
    unconfirmed = wilcoxon_signed_rank(a, b, paired=False, pair_confirmed=False)
    assert unconfirmed["applicable"] is False and "пар" in unconfirmed["reason"]
    small = mann_whitney([1.0], [2.0])
    assert small["applicable"] is False and small["reason"]
    unconfirmed_friedman = friedman_test(blocks, blocks_confirmed=False)
    assert unconfirmed_friedman["applicable"] is False
    # Бутстреп воспроизводим при фиксированном зерне и сохраняет пары/блоки.
    pairs = [(1.0, 2.0), (2.0, 4.0), (3.0, 6.0), (4.0, 8.0)]
    first = bootstrap_interval(statistic="median", pairs=pairs, resamples=500, seed=42)
    second = bootstrap_interval(statistic="median", pairs=pairs, resamples=500, seed=42)
    assert first == second
    assert first["preserves_pairs"] is True
    assert first["available"] is True
    good_blocks = [[1.0, 2.0, 3.0], [2.0, 3.0, 4.0], [3.0, 4.0, 5.0]]
    boot_blocks = bootstrap_interval(statistic="contrast", blocks=good_blocks, resamples=300, seed=7)
    assert boot_blocks["preserves_blocks"] is True
    assert boot_blocks["available"] is True
    insufficient = bootstrap_interval(statistic="median", pairs=[(1.0, 2.0)])
    assert insufficient["available"] is False and insufficient["reason"]

    # План сравнений: поправка Холма и отказ без подтверждённых пар.
    groups = {
        "A": {"values": a, "by_id": {str(i): value for i, value in enumerate(a)}},
        "B": {"values": b, "by_id": {str(i): value for i, value in enumerate(b)}},
        "C": {"values": [3.0, 4.0, 5.0, 6.0, 7.0], "by_id": {str(i): value for i, value in enumerate([3.0, 4.0, 5.0, 6.0, 7.0])}},
    }
    plan = plan_comparisons(
        groups,
        [
            {"method": "mann_whitney", "groups": ["A", "B"]},
            {"method": "kruskal_wallis", "groups": ["A", "B", "C"]},
            {"method": "wilcoxon_signed_rank", "groups": ["A", "B"]},
            {"method": "friedman", "groups": ["A", "B", "C"]},
            {"method": "shapiro_wilk", "groups": ["A"]},
        ],
        family_id="family_1",
        seed=9,
    )
    assert plan["family_id"] == "family_1"
    assert plan["not_a_ranking"] is True
    tests = {item["method"]: item for item in plan["tests"]}
    assert tests["mann_whitney"]["executed"] is True
    assert tests["kruskal_wallis"]["executed"] is True
    assert tests["wilcoxon_signed_rank"]["executed"] is False
    assert "пар" in tests["wilcoxon_signed_rank"]["reason"]
    assert tests["friedman"]["executed"] is False
    assert tests["shapiro_wilk"]["executed"] is True
    assert plan["family_size"] == 3
    executed = [item for item in plan["tests"] if item["executed"]]
    assert all(item["p_raw"] is not None and item["p_adjusted"] is not None for item in executed)
    assert all(item["p_adjusted"] >= item["p_raw"] - 1e-12 for item in executed)
    assert "bootstrap" in tests["mann_whitney"]
    assert tests["mann_whitney"]["bootstrap"]["seed"] == 9


def _seed_analysis_store(tmp_path):
    store = ExperimentStore(tmp_path / "store")
    store.create_experiment("exp_analysis", name="Анализ")
    store.create_series("series_1", "exp_analysis", series_index=0)
    store.create_series("series_2", "exp_analysis", series_index=1)
    conditions = {"case": "case_a", "scene": {"version": "v1"}}
    specs = [
        ("run_40", "series_1", "SUCCESS", 0.04, 0.04, None),
        ("run_60", "series_1", "SUCCESS", 0.06, 0.06, None),
        ("run_80", "series_2", "SUCCESS", 0.08, 0.08, None),
        ("run_timeout", "series_2", "TIMEOUT", None, None, 2.0),
    ]
    run_ids = []
    for index, (run_id, series_id, outcome, planning_time, clearance, timeout) in enumerate(specs):
        slot_id = f"slot_{index}"
        store.create_slot(
            slot_id, "exp_analysis", series_id, slot_index=index,
            case_id="case_a", variant_id="var_1", pipeline="ompl",
            planner_id="RRTConnect", repeat=index + 1, order_index=index,
        )
        run = store.create_run(
            run_id,
            "exp_analysis",
            series_id,
            slot_id,
            case_id="case_a",
            variant_id="var_1",
            pipeline="ompl",
            planner_id="RRTConnect",
            operation_id="op_home_work",
            repeat=index + 1,
            order_index=index,
            data={
                "conditions": conditions,
                "metrics": {
                    "planning_time_s": planning_time,
                    "min_clearance_m": clearance,
                },
                "outcome": outcome,
                "timeout_s": timeout,
                "source_kind": "benchmark",
            },
            started_at=100.0 + index,
        )
        store.update_run(
            run_id,
            outcome=outcome,
            stage="transfer" if outcome == "SUCCESS" else "plan",
            code="OK" if outcome == "SUCCESS" else "PLANNER_TIMEOUT",
            message="" if outcome == "SUCCESS" else "Таймаут планирования",
            planning_time_s=planning_time,
            finished_at=101.0 + index,
        )
        run_ids.append(run_id)
    return store, run_ids


def test_analysis_summary_from_runs_mean_rate_navigation_and_minima(tmp_path):
    store, run_ids = _seed_analysis_store(tmp_path)
    before_runs = [copy.deepcopy(store.get_run(run_id)) for run_id in run_ids]
    result = analyze(run_ids, {}, store=store)
    assert result["analysis_id"].startswith("ana_")
    assert result["immutable"] is True
    assert result["planning_calls"] == 0
    assert result["independent_observations"] == 4
    tables = result["tables"]
    assert len(tables["runs"]) == 4
    assert {row["run_id"] for row in tables["runs"]} == set(run_ids)
    mean_row = next(
        row for row in tables["summary_mean"]
        if row["metric"] == "planning_time_s"
    )
    assert mean_row["mean"] == pytest.approx(0.06)
    assert mean_row["n"] == 3
    assert mean_row["missing"] == 1
    assert mean_row["unit"] == "с"
    assert set(mean_row["run_ids"]) == {"run_40", "run_60", "run_80"}
    assert set(mean_row["all_run_ids"]) == set(run_ids)
    assert mean_row["method"]
    assert mean_row["source"]
    reliability_row = tables["success_rates"][0]
    assert reliability_row["search"]["numerator"] == 3
    assert reliability_row["search"]["denominator"] == 4
    assert reliability_row["search"]["rate"] == pytest.approx(0.75)
    assert reliability_row["time_to_decision"]["observed_count"] == 3
    assert reliability_row["time_to_decision"]["censored_count"] == 1
    # Переход от ячейки среднего к исходным run_id и CSV конкретного столбца.
    csv_text = export_analysis_table_csv(result, "summary_mean")
    assert "planning_time_s" in csv_text and "run_40" in csv_text
    return_run = store.get_run(mean_row["run_ids"][0])
    assert return_run["run_id"] in run_ids
    # Исходные записи не изменены анализом.
    assert [store.get_run(run_id) for run_id in run_ids] == before_runs
    # Повтор с теми же настройками возвращает тот же неизменяемый анализ.
    again = analyze(run_ids, {}, store=store)
    assert again["analysis_id"] == result["analysis_id"]
    assert again["reused"] is True
    assert again["tables"] == result["tables"]
    assert store.get_analysis(result["analysis_id"])["tables"]["checksum"] == result["checksum"]
    store.close()


def test_analysis_new_threshold_retime_geometry_recheck_and_old_files_unchanged(tmp_path):
    store = ExperimentStore(tmp_path / "store_retime")
    store.create_experiment("exp_retime")
    store.create_series("s1", "exp_retime")
    store.create_slot(
        "slot_1", "exp_retime", "s1", case_id="c1",
        pipeline="ompl", planner_id="RRTConnect",
    )
    raw_points = []
    for index, (t, q, clearance) in enumerate(
        [
            (0.0, 0.0, 0.02),
            (0.5, 0.25, 0.06),
            (1.0, 0.5, 0.03),
        ]
    ):
        raw_points.append(
            {
                "runtime_time_from_start": t,
                "time_from_start_s": t,
                "time_from_start": {"sec": int(t), "nanosec": int(round((t % 1) * 1e9))},
                "positions": [q] + [0.0] * 6,
                "velocities": [0.5] + [0.0] * 6,
                "accelerations": [0.0] * 7,
                "clearance_m": clearance,
                "collision": False,
            }
        )
    raw_record = {
        "version": "raw",
        "points": raw_points,
        "joint_names": [f"joint{i}" for i in range(1, 8)],
    }
    store.create_run(
        "run_geom",
        "exp_retime",
        "s1",
        "slot_1",
        data={
            "raw": raw_record,
            "metrics": {"length_rad": 0.5},
            "case_id": "c1",
        },
    )
    store.update_run("run_geom", outcome="SUCCESS", planning_time_s=0.123)
    validation_calls = []

    def validator(record):
        validation_calls.append(record.get("version"))
        return {"status": "ok", "valid": True, "errors": []}

    def normalizer(record):
        output = copy.deepcopy(record)
        output["version"] = "normalized"
        output["points"] = copy.deepcopy(output["points"])
        for point in output["points"]:
            point["positions"] = [float(value) * 1.0 for value in point["positions"]]
        return output

    # Запрещённый вызов планировщика не должен происходить при анализе.
    import iiwa_planning.experiments.plan as plan_module

    original_prepare = plan_module.prepare

    def forbidden(*args, **kwargs):
        raise AssertionError("Анализ не должен вызывать планировщик")

    plan_module.prepare = forbidden
    try:
        first = analyze(
            ["run_geom"],
            {"clearance_thresholds": [0.05], "retime": {"velocity_scaling": 0.5}},
            store=store,
            validator=validator,
            normalizer=normalizer,
        )
        assert validation_calls.count("raw") == 1
        assert validation_calls.count("normalized") == 1
        assert first["analysis_id"].startswith("ana_")
        assert first["planning_calls"] == 0
        assert first["independent_observations"] == 1
        old_tables = copy.deepcopy(first["tables"])
        old_manifest = ArtifactManager(store).verify_manifest(
            first["analysis_id"], owner_type="analysis"
        )
        assert old_manifest["valid"] is True
        old_file = old_tables["manifest"]["summary_mean"]["json"]
        manager = ArtifactManager(store)
        stored_bytes = manager.read(
            first["analysis_id"],
            old_file["rel_path"],
            owner_type="analysis",
        )
        assert hashlib.sha256(stored_bytes).hexdigest() == old_file["sha256"]
        # Второй анализ с новым порогом и другим TOTG создаёт новый идентификатор.
        second = analyze(
            ["run_geom"],
            {"clearance_thresholds": [0.08], "retime": {"velocity_scaling": 0.3}},
            store=store,
            validator=validator,
            normalizer=normalizer,
        )
    finally:
        plan_module.prepare = original_prepare
    assert second["analysis_id"] != first["analysis_id"]
    assert second["independent_observations"] == 1
    assert validation_calls.count("raw") >= 2
    # Геометрия проверена повторно; версии raw и normalized присутствуют.
    versions = {row["version"] for row in second["tables"]["timeseries"]}
    assert versions == {"raw", "normalized"}
    assert {row["observation_id"] for row in second["tables"]["timeseries"]} == {"run_geom"}
    clearance_first = first["tables"]["geometry"][0]["clearance"]
    clearance_second = second["tables"]["geometry"][0]["clearance"]
    assert "0.05" in clearance_first["environment"]["thresholds"]
    assert "0.08" in clearance_second["environment"]["thresholds"]
    # Прежний анализ и его файлы не переписаны.
    stored_first = store.get_analysis(first["analysis_id"])
    assert stored_first["tables"] == old_tables
    assert stored_first["tables"]["checksum"] == first["checksum"]
    manager = ArtifactManager(store)
    assert manager.read(
        first["analysis_id"],
        old_tables["manifest"]["summary_mean"]["json"]["rel_path"],
        owner_type="analysis",
    )
    after_manifest = manager.verify_manifest(first["analysis_id"], owner_type="analysis")
    assert after_manifest["valid"] is True
    before_by_path = {
        item["rel_path"]: item["sha256"] for item in old_manifest["files"]
    }
    after_by_path = {
        item["rel_path"]: item["sha256"] for item in after_manifest["files"]
    }
    assert before_by_path == after_by_path
    assert after_by_path[old_tables["manifest"]["summary_mean"]["json"]["rel_path"]] == old_file["sha256"]
    assert first["tables"]["manifest"] == old_tables["manifest"]
    store.close()


def test_analysis_mean_of_minima_differs_from_global_minimum(tmp_path):
    store = ExperimentStore(tmp_path / "store_min")
    store.create_experiment("exp_min")
    store.create_series("s1", "exp_min")
    conditions = {"case": "c", "scene": {"version": "v1"}}
    run_specs = [
        ("run_a", [0.01, 0.04]),
        ("run_b", [0.06, 0.08]),
    ]
    for index, (run_id, clearances) in enumerate(run_specs):
        slot_id = f"slot_{index}"
        store.create_slot(
            slot_id, "exp_min", "s1", case_id="c", variant_id="v",
            pipeline="ompl", planner_id="RRTConnect",
        )
        points = [
            {
                "time_from_start_s": float(point_index),
                "time_from_start": {"sec": point_index, "nanosec": 0},
                "positions": [0.1 * point_index] + [0.0] * 6,
                "velocities": [0.1] + [0.0] * 6,
                "accelerations": [0.0] * 7,
                "clearance_m": clearance,
            }
            for point_index, clearance in enumerate(clearances)
        ]
        store.create_run(
            run_id, "exp_min", "s1", slot_id,
            case_id="c", variant_id="v", pipeline="ompl", planner_id="RRTConnect",
            data={
                "conditions": conditions,
                "points": points,
                "metrics": {"min_clearance_m": min(clearances)},
            },
        )
        store.update_run(run_id, outcome="SUCCESS")
    analysis = analyze(["run_a", "run_b"], {}, store=store)
    row = next(
        item for item in analysis["tables"]["summary_mean"]
        if item["metric"] == "min_clearance_m"
    )
    # Среднее минимумов по попыткам = (0.01 + 0.06) / 2 = 0.035; общий минимум = 0.01.
    assert row["mean_of_minima"] == pytest.approx(0.035)
    assert row["global_minimum"] == pytest.approx(0.01)
    assert row["mean_of_minima"] != pytest.approx(row["global_minimum"])
    store.close()


def _motion_trajectory(amplitude, version, *, with_orientation=True, with_tcp=True):
    points = []
    for index, t in enumerate((0.0, 0.2, 0.4, 0.6)):
        point = {
            "index": index,
            "time_from_start_s": t,
            "time_from_start": {"sec": int(t), "nanosec": int(round((t % 1) * 1e9))},
            "positions": [amplitude * t, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "clearance_m": (0.04 + 0.01 * index) if index != 2 else None,
            "elbow_position_m": [0.0, 0.0, 0.0] if index != 1 else [0.0, 0.1, 0.0],
        }
        if with_tcp:
            point["tcp_position"] = [0.1 * amplitude * t ** 3, -0.2 * amplitude * t ** 3, t * t]
        if with_orientation:
            point["tcp_orientation"] = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
        points.append(point)
    return {
        "schema_version": "iiwa-trajectory-v1",
        "version": version,
        "joint_names": [f"joint{i}" for i in range(1, 8)],
        "point_count": len(points),
        "points": points,
    }


def test_analysis_motion_version_cache_keys_grouping_warmup_missing_and_id_conflict(tmp_path):
    from iiwa_planning.experiments.contracts import ExperimentError

    store = ExperimentStore(tmp_path / "store_motion_stats")
    store.create_experiment("exp_motion", name="Метрики движения")
    store.create_series("s1", "exp_motion")
    conditions = {"case": "case_a", "scene": {"version": "v1"}}
    specs = [
        ("run_a", False, True, True, 0.04, 0.5),
        ("run_b", False, True, True, 0.06, 0.7),
        ("run_warm", True, True, True, 999.0, 5.0),
        ("run_missing", False, False, False, 0.08, 0.3),
    ]
    for index, (run_id, warmup, with_orientation, with_tcp, planning_time, amplitude) in enumerate(specs):
        slot_id = f"slot_{index}"
        store.create_slot(
            slot_id, "exp_motion", "s1", slot_index=index,
            case_id="case_a", variant_id="var_1", pipeline="ompl",
            planner_id="RRTConnect", repeat=index + 1, order_index=index,
        )
        store.create_run(
            run_id,
            "exp_motion",
            "s1",
            slot_id,
            case_id="case_a",
            variant_id="var_1",
            pipeline="ompl",
            planner_id="RRTConnect",
            operation_id="op_home_work",
            repeat=index + 1,
            order_index=index,
            warmup=warmup,
            data={
                "conditions": conditions,
                "raw": _motion_trajectory(amplitude, "raw", with_orientation=with_orientation, with_tcp=with_tcp),
                "normalized": _motion_trajectory(amplitude * 1.1, "normalized", with_orientation=with_orientation, with_tcp=with_tcp),
                "metrics": {"planning_time_s": planning_time},
                "case_id": "case_a",
            },
        )
        store.update_run(run_id, outcome="SUCCESS", planning_time_s=planning_time)
    ids = [item[0] for item in specs]
    # Разные шаги сетки дают разные идентификаторы и не усредняются вместе.
    first = analyze(
        ids,
        {"swept_volume": {"enabled": True, "voxel_size_m": 0.01}},
        store=store,
    )
    second = analyze(
        ids,
        {"swept_volume": {"enabled": True, "voxel_size_m": 0.02}},
        store=store,
    )
    assert first["analysis_id"] != second["analysis_id"]
    assert first["analysis_version"] == "2"
    assert first["effective_settings"]["swept_volume"]["voxel_size_m"] == 0.01
    assert second["effective_settings"]["swept_volume"]["voxel_size_m"] == 0.02
    first_rows = first["tables"]["motion_metrics"]
    second_rows = second["tables"]["motion_metrics"]
    assert {row["settings_id"] for row in first_rows} != {row["settings_id"] for row in second_rows}
    # Обе версии траектории раздельны и одно наблюдение на попытку и версию скаляра.
    versions = {row["trajectory_version"] for row in first_rows}
    assert versions == {"raw", "normalized"}
    jerk_rows = [
        row for row in first_rows
        if row["metric"] == "tcp_linear_jerk_peak_m_s3"
        and row["trajectory_version"] == "raw"
        and row["source_id"] in ("run_a", "run_b")
    ]
    assert len(jerk_rows) == 2
    assert all(row["available"] for row in jerk_rows)
    # Сводка группирует по версии, методу и настройкам, исключает прогрев.
    stats_rows = first["tables"]["motion_statistics"]
    raw_jerk_stat = next(
        row for row in stats_rows
        if row["metric"] == "tcp_linear_jerk_peak_m_s3"
        and row["trajectory_version"] == "raw"
        and row["settings_id"] == first_rows[0]["settings_id"]
    )
    normalized_jerk_stat = next(
        row for row in stats_rows
        if row["metric"] == "tcp_linear_jerk_peak_m_s3"
        and row["trajectory_version"] == "normalized"
        and row["settings_id"] == first_rows[0]["settings_id"]
    )
    assert raw_jerk_stat["n"] == 2
    assert set(raw_jerk_stat["run_ids"]) == {"run_a", "run_b"}
    assert "run_warm" not in raw_jerk_stat["run_ids"]
    assert "run_warm" in raw_jerk_stat["warmup_excluded_run_ids"]
    # Прогревочный выброс 999 не влияет на среднее и медиану.
    assert raw_jerk_stat["maximum"] < 999.0
    assert raw_jerk_stat["mean"] < 100.0
    assert normalized_jerk_stat["n"] == 2
    assert raw_jerk_stat["mean"] != pytest.approx(normalized_jerk_stat["mean"])
    # Пропуски: неполный канал даёт n без него и missing с идентификатором.
    missing_stat = next(
        row for row in stats_rows
        if row["metric"] == "tcp_linear_jerk_peak_m_s3"
        and row["trajectory_version"] == "raw"
        and row["settings_id"] == first_rows[0]["settings_id"]
    )
    assert missing_stat["missing"] == 1
    assert missing_stat["missing_run_ids"] == ["run_missing"]
    assert missing_stat["all_run_ids"] == ["run_a", "run_b", "run_missing"]
    # Статистика по разным настройкам не объединяется.
    raw_stats_second = next(
        row for row in second["tables"]["motion_statistics"]
        if row["metric"] == "tcp_linear_jerk_peak_m_s3"
        and row["trajectory_version"] == "raw"
        and row["settings_id"] == second_rows[0]["settings_id"]
    )
    assert raw_jerk_stat["settings_id"] != raw_stats_second["settings_id"]
    assert len([row for row in stats_rows if row["metric"] == "tcp_linear_jerk_peak_m_s3" and row["trajectory_version"] == "raw"]) == 1
    second_stats_rows = second["tables"]["motion_statistics"]
    assert len([row for row in second_stats_rows if row["metric"] == "tcp_linear_jerk_peak_m_s3" and row["trajectory_version"] == "raw"]) == 1
    assert {
        row["settings_id"] for row in stats_rows
    }.isdisjoint({row["settings_id"] for row in second_stats_rows})
    # Прямая группировка учитывает версию, метод и идентификатор настроек.
    grouped = group_observations(
        [
            {"run_id": "r1", "operation_id": "op", "trajectory_version": "raw", "method": "m", "settings_id": "s1", "value": 1.0},
            {"run_id": "r2", "operation_id": "op", "trajectory_version": "normalized", "method": "m", "settings_id": "s1", "value": 2.0},
            {"run_id": "r3", "operation_id": "op", "trajectory_version": "raw", "method": "m", "settings_id": "s2", "value": 3.0},
        ]
    )
    assert len({json.dumps(item["group"], sort_keys=True) for item in grouped}) == 3
    # Конфликт явного идентификатора с другим набором входов не перезаписывает результат.
    custom = analyze(["run_a"], {"analysis_id": "custom_motion"}, store=store)
    before = copy.deepcopy(store.get_analysis("custom_motion"))
    with pytest.raises(ExperimentError) as error:
        analyze(["run_b"], {"analysis_id": "custom_motion"}, store=store)
    assert error.value.code == "ANALYSIS_ID_CONFLICT"
    assert store.get_analysis("custom_motion") == before
    reused = analyze(["run_a"], {"analysis_id": "custom_motion"}, store=store)
    assert reused["analysis_id"] == custom["analysis_id"]
    assert reused["reused"] is True
    store.close()
