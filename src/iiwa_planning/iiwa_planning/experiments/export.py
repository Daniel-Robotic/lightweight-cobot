"""Переносимый ZIP-архив серии или эксперимента и проверка его целостности.

Архив строится из фиксированной ревизии хранилища: строгий JSON, CSV UTF-8
с запятой и точкой, обратимые числа, словарь формул и единиц, отдельные
версии raw/normalized, строки всех попыток включая отказы и таблицы summary.
Частичная серия или эксперимент явно помечаются complete=false.
"""

from __future__ import annotations

import copy
import csv
import hashlib
import io
import json
import math
import zipfile
from pathlib import Path
from typing import Any, Iterable, Optional

from .analysis import (
    ANALYSIS_VERSION,
    build_summary_tables,
    collect_observations,
)
from .contracts import ExperimentError, canonical_json, sha256_value
from .metrics import METRIC_KEYS, UNITS
from .store import ExperimentStore


EXPORT_VERSION = "1"
DEFAULT_TOLERANCES = {
    "length_rad": 1e-9,
    "duration_s": 1e-9,
    "peak_velocity_rad_s": 1e-6,
    "peak_acceleration_rad_s2": 1e-6,
    "peak_jerk_rad_s3": 1e-4,
    "integrals": 1e-6,
    "clearance_m": 1e-9,
    "angle_rad": 1e-9,
    "elbow_max_deviation_m": 1e-6,
    "max_clearance_m": 1e-9,
    "swept_volume_m3": 1e-12,
    "tcp_angular_acceleration_rad_s2": 1e-6,
    "tcp_linear_jerk_m_s3": 1e-6,
    "tcp_linear_jerk_squared_integral_m2_s5": 1e-6,
}

METRIC_DEFINITIONS = {
    "planning_time_s": {
        "unit": "с",
        "scope": "вызов MoveIt plan() с адаптерами; анализ готового пути не создаёт это время",
        "formula": "монотонный интервал вокруг вызова планировщика; отсутствие значения — null с причиной",
        "version": "experiment-metric-1",
    },
    "length_rad": {
        "unit": "рад",
        "scope": "суставной путь по фактическим положениям",
        "formula": "L = Σ‖q_{i+1} − q_i‖₂",
        "version": "experiment-metric-1",
    },
    "duration_s": {
        "unit": "с",
        "scope": "временная шкала точек траектории",
        "formula": "t_last − t_first по меткам time_from_start",
        "version": "experiment-metric-1",
    },
    "peak_velocity_rad_s": {
        "unit": "рад/с",
        "scope": "максимальный модуль по суставам и точкам",
        "formula": "max |v_{i,j}|",
        "version": "experiment-metric-1",
    },
    "peak_acceleration_rad_s2": {
        "unit": "рад/с^2",
        "scope": "максимальный модуль по суставам и точкам",
        "formula": "max |a_{i,j}|",
        "version": "experiment-metric-1",
    },
    "peak_jerk_rad_s3": {
        "unit": "рад/с^3",
        "scope": "интервальная конечная разность ускорений",
        "formula": "j_k = (a_{k+1} − a_k) / Δt_k; max |j_k|",
        "version": "experiment-metric-1",
    },
    "min_clearance_m": {
        "unit": "м",
        "scope": "дискретная выборка расстояний до столкновений; без гарантии между точками",
        "formula": "min distance по точкам; пороги интерполируются линейно",
        "version": "experiment-metric-1",
    },
    "I_v": {
        "unit": "рад²/с",
        "scope": "кинематический интеграл квадратов скоростей (не энергия и не работа)",
        "formula": "I_v = ∫ Σ_j v_j(t)² dt, трапеции по фактическому времени",
        "version": "experiment-metric-1",
    },
    "I_a": {
        "unit": "рад²/с³",
        "scope": "кинематический интеграл квадратов ускорений",
        "formula": "I_a = ∫ Σ_j a_j(t)² dt, трапеции по фактическому времени",
        "version": "experiment-metric-1",
    },
    "I_j": {
        "unit": "рад²/с⁵",
        "scope": "кинематический интеграл квадратов рывка",
        "formula": "I_j = Σ_k Δt_k Σ_j j_{k,j}², рывок постоянен на интервале",
        "version": "experiment-metric-1",
    },
    "elbow_max_deviation_m": {
        "unit": "м",
        "scope": "максимальное отклонение центра joint4 от отрезка между крайними положениями версии",
        "formula": "max_i ‖r_i − u·clamp((r_i·u)/(u·u),0,1)‖, u=E_last−E_first; при ‖u‖≤10⁻¹² м ‖r_i‖",
        "version": "experiment-metric-2",
    },
    "max_clearance_m": {
        "unit": "м",
        "scope": "максимум environment.maximum_m по версии; самоколлизии отдельно",
        "formula": "max действительных расстояний окружения; служебные значения ≥10⁹ и пропуски исключены",
        "version": "experiment-metric-2",
    },
    "swept_volume_m3": {
        "unit": "м³",
        "scope": "опциональный объём объединения занятых ячеек подвижных звеньев и инструмента",
        "formula": "V=N·h³; центр ячейки origin+h·(index+0.5) внутри замкнутого тела; приближённая оценка",
        "version": "experiment-metric-2",
    },
    "tcp_angular_acceleration_peak_rad_s2": {
        "unit": "рад/с²",
        "scope": "пик нормы векторного углового ускорения TCP в неподвижных осях",
        "formula": "ω=log(R[i+1]R[i]ᵀ)/Δt; α=(ω[i+1]−ω[i])/(m[i+1]−m[i]); peak=max‖α‖",
        "version": "experiment-metric-2",
    },
    "tcp_angular_acceleration_mean_rad_s2": {
        "unit": "рад/с²",
        "scope": "взвешенное среднее нормы углового ускорения TCP",
        "formula": "Σ w‖α‖/Σ w, w=(t[i+2]−t[i])/2",
        "version": "experiment-metric-2",
    },
    "tcp_angular_acceleration_rms_rad_s2": {
        "unit": "рад/с²",
        "scope": "взвешенный RMS нормы углового ускорения TCP",
        "formula": "√(Σ w‖α‖²/Σ w)",
        "version": "experiment-metric-2",
    },
    "tcp_linear_jerk_peak_m_s3": {
        "unit": "м/с³",
        "scope": "пик нормы линейного рывка TCP",
        "formula": "Dₖ[i]=(Dₖ₋₁[i+1]−Dₖ₋₁[i])/(t[i+k]−t[i]); j=6D₃; peak=max‖j‖",
        "version": "experiment-metric-2",
    },
    "tcp_linear_jerk_mean_m_s3": {
        "unit": "м/с³",
        "scope": "взвешенное среднее нормы линейного рывка TCP",
        "formula": "Σ w‖j‖/Σ w, w=(t[i+3]−t[i])/3",
        "version": "experiment-metric-2",
    },
    "tcp_linear_jerk_rms_m_s3": {
        "unit": "м/с³",
        "scope": "взвешенный RMS нормы линейного рывка TCP",
        "formula": "√(Σ w‖j‖²/Σ w)",
        "version": "experiment-metric-2",
    },
    "tcp_linear_jerk_squared_integral_m2_s5": {
        "unit": "м²/с⁵",
        "scope": "взвешенный интеграл квадрата нормы линейного рывка TCP",
        "formula": "Σ w‖j‖², w=(t[i+3]−t[i])/3; покрытие — сумма весов",
        "version": "experiment-metric-2",
    },
}


def _strict_dumps(value: Any, *, indent: Optional[int] = None) -> bytes:
    cleaned = _json_clean(value)
    if indent is not None:
        text = json.dumps(
            cleaned,
            ensure_ascii=False,
            sort_keys=True,
            allow_nan=False,
            indent=indent,
        )
    else:
        text = json.dumps(
            cleaned,
            ensure_ascii=False,
            sort_keys=True,
            allow_nan=False,
            separators=(",", ":"),
        )
    return text.encode("utf-8")


def _json_clean(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            return None
        return value
    if isinstance(value, dict):
        return {str(key): _json_clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_clean(item) for item in value]
    return str(value)


def _sanitize(value: Any, *, store: ExperimentStore) -> Any:
    """Удаляет абсолютные пути сервера из экспортируемого содержимого."""
    root_text = str(store.root)
    root_resolved = str(store.root.resolve())

    def clean(item: Any, key: str = "") -> Any:
        if isinstance(item, dict):
            result = {}
            for child_key, child in item.items():
                if str(child_key) in ("storage_root", "root_dir", "root") and isinstance(child, str):
                    result[str(child_key)] = "local-experiments"
                else:
                    result[str(child_key)] = clean(child, str(child_key))
            return result
        if isinstance(item, list):
            return [clean(child, key) for child in item]
        if isinstance(item, tuple):
            return [clean(child, key) for child in item]
        if isinstance(item, str):
            text = item
            for path in (root_text, root_resolved):
                if path and path in text:
                    text = text.replace(path, "local-experiments")
            if key == "uri" and text.startswith("file:///"):
                return "resource://" + Path(text[7:]).name
            if key in ("path", "local_path") and text.startswith("/"):
                return "local-experiments/" + Path(text).name
            return text
        return item

    return clean(value)


def _float_text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return repr(value) if math.isfinite(value) else ""
    return str(value)


def _csv_bytes(columns: list[str], rows: Iterable[dict]) -> bytes:
    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(columns)
    for row in rows:
        output = []
        for column in columns:
            value = row.get(column)
            if isinstance(value, (dict, list, tuple)):
                output.append(json.dumps(_json_clean(value), ensure_ascii=False, sort_keys=True))
            else:
                output.append(_float_text(value))
        writer.writerow(output)
    return buffer.getvalue().encode("utf-8")


def _trajectory_export_csv(record: dict) -> bytes:
    columns = ["index", "time_sec", "time_nanosec", "time_from_start_s"]
    columns += [f"joint{i}" for i in range(1, 8)]
    columns += [f"joint{i}_velocity" for i in range(1, 8)]
    columns += [f"joint{i}_acceleration" for i in range(1, 8)]
    columns += [f"joint{i}_effort" for i in range(1, 8)]
    columns += [
        "clearance_m", "collision", "tcp_x", "tcp_y", "tcp_z",
        "tcp_qx", "tcp_qy", "tcp_qz", "tcp_qw",
        "singular_value_min", "singular_value_max", "condition_number",
        "status", "interval_start_s", "interval_end_s",
    ]
    rows = []
    previous_time = None
    for point in record.get("points") or []:
        point_time = point.get("time_from_start_s")
        time_parts = point.get("time_from_start") or {}
        row: dict = {
            "index": point.get("index"),
            "time_sec": time_parts.get("sec"),
            "time_nanosec": time_parts.get("nanosec"),
            "time_from_start_s": point_time,
        }
        for index, value in enumerate(point.get("positions") or []):
            row[f"joint{index + 1}"] = value
        for suffix, key in (("velocity", "velocities"), ("acceleration", "accelerations"), ("effort", "effort")):
            values = point.get(key)
            if isinstance(values, list):
                for index, value in enumerate(values):
                    row[f"joint{index + 1}_{suffix}"] = value
        row["clearance_m"] = point.get("clearance_m", point.get("distance_m"))
        row["collision"] = point.get("collision")
        tcp_position = point.get("tcp_position", point.get("tcp"))
        if isinstance(tcp_position, (list, tuple)) and len(tcp_position) >= 3:
            row["tcp_x"], row["tcp_y"], row["tcp_z"] = tcp_position[:3]
        elif isinstance(tcp_position, dict) and all(k in tcp_position for k in ("x", "y", "z")):
            row["tcp_x"], row["tcp_y"], row["tcp_z"] = tcp_position["x"], tcp_position["y"], tcp_position["z"]
        orientation = point.get("tcp_orientation", point.get("orientation"))
        if isinstance(orientation, dict):
            for prefix, key in (("qx", "x"), ("qy", "y"), ("qz", "z"), ("qw", "w")):
                row[f"tcp_{prefix}"] = orientation.get(key)
        elif isinstance(orientation, (list, tuple)) and len(orientation) >= 4:
            row["tcp_qx"], row["tcp_qy"], row["tcp_qz"], row["tcp_qw"] = orientation[:4]
        singular = point.get("singularities") or {}
        if isinstance(singular, dict):
            values = singular.get("singular_values") or []
            if values:
                row["singular_value_min"] = min(values)
                row["singular_value_max"] = max(values)
            row["condition_number"] = singular.get("condition_number")
        row["status"] = point.get("status", record.get("version"))
        if previous_time is not None and point_time is not None:
            row["interval_start_s"] = previous_time
            row["interval_end_s"] = point_time
        previous_time = point_time if point_time is not None else previous_time
        rows.append(row)
    return _csv_bytes(columns, rows)


def _flatten_statistics_rows(rows: list[dict]) -> list[dict]:
    output = []
    for row in rows:
        base = {
            key: value
            for key, value in row.items()
            if key != "statistics"
        }
        stats = row.get("statistics") or {}
        flat = dict(base)
        for key, value in stats.items():
            if key in ("method", "values", "outliers", "outlier_flags", "outlier_fences", "reasons", "intervals"):
                continue
            if key in ("mean_ci", "median_ci") and isinstance(value, dict):
                flat[f"{key}_lower"] = value.get("lower")
                flat[f"{key}_upper"] = value.get("upper")
                flat[f"{key}_confidence"] = value.get("confidence")
                flat[f"{key}_method"] = value.get("method")
            else:
                flat[key] = value
        flat["reasons"] = json.dumps(
            _json_clean(stats.get("reasons") or {}), ensure_ascii=False, sort_keys=True
        )
        flat["outliers"] = json.dumps(
            _json_clean(stats.get("outliers") or []), ensure_ascii=False, sort_keys=True
        )
        flat["method"] = json.dumps(
            _json_clean(stats.get("method") or {}), ensure_ascii=False, sort_keys=True
        )
        output.append(flat)
    return output


def _flatten_success_rows(rows: list[dict]) -> list[dict]:
    output = []
    for row in rows:
        flat = {
            "operation_id": row.get("operation_id"),
            "case_id": row.get("case_id"),
            "conditions": row.get("conditions"),
            "pipeline": row.get("pipeline"),
            "planner_id": row.get("planner_id"),
            "variant_id": row.get("variant_id"),
            "source": row.get("source"),
            "scene_version": row.get("scene_version"),
            "processing_version": row.get("processing_version"),
            "n": row.get("n"),
            "run_ids": row.get("run_ids"),
        }
        search = row.get("search") or {}
        for key in ("numerator", "denominator", "rate", "lower", "upper", "confidence", "method", "reason", "unknown_count", "timeout_count", "failed_count", "cancelled_count", "not_started_count"):
            flat[f"search_{key}"] = search.get(key)
        plan = row.get("valid_plan") or {}
        for key in ("numerator", "denominator", "rate", "lower", "upper", "reason"):
            flat[f"valid_plan_{key}"] = plan.get(key)
        technology = row.get("technology_conformance") or {}
        for key in ("numerator", "denominator", "rate", "lower", "upper", "unknown_count", "reason"):
            flat[f"technology_{key}"] = technology.get(key)
        decision = row.get("time_to_decision") or {}
        for key in ("observed_count", "censored_count", "competing_failure_count", "medium_s", "median_s", "method", "available", "reason"):
            flat[f"decision_{key}"] = decision.get(key)
        flat["failure_reasons"] = json.dumps(
            _json_clean(row.get("failure_reasons") or {}), ensure_ascii=False, sort_keys=True
        )
        flat["counts"] = json.dumps(
            _json_clean(row.get("counts") or {}), ensure_ascii=False, sort_keys=True
        )
        output.append(flat)
    return output


def _flatten_comparison_rows(tables: dict) -> list[dict]:
    rows = []
    for plan in tables.get("comparisons") or []:
        if not isinstance(plan, dict):
            continue
        for test in plan.get("tests") or []:
            flat = {
                "family_id": plan.get("family_id"),
                "family_size": plan.get("family_size"),
                "alpha": plan.get("alpha"),
                "p_adjustment": plan.get("p_adjustment"),
                "not_a_ranking": plan.get("not_a_ranking"),
            }
            for key in ("method", "alternative", "groups", "applicable", "executed", "reason", "statistic", "p_value", "p_raw", "p_adjusted", "n", "effect_size", "bootstrap"):
                flat[key] = test.get(key)
            rows.append(flat)
    return rows


def _suite_rows(tables: dict) -> dict[str, tuple[list[str], list[dict]]]:
    summary_mean = tables.get("summary_mean") or []
    statistics = _flatten_statistics_rows(tables.get("statistics") or [])
    success = _flatten_success_rows(tables.get("success_rates") or [])
    comparisons = _flatten_comparison_rows(tables)
    joints_summary = tables.get("joints_summary") or []
    return {
        "summary_mean": (
            [
                "operation_id", "case_id", "conditions", "pipeline", "planner_id",
                "variant_id", "source", "scene_version", "processing_version",
                "metric", "unit", "n", "missing", "mean", "median", "minimum",
                "maximum", "mean_of_minima", "mean_of_run_minima", "global_minimum",
                "minimum_overall", "run_ids", "all_run_ids", "missing_run_ids",
                "warmup_excluded_run_ids", "source_note", "method",
            ],
            summary_mean,
        ),
        "statistics": (
            [
                "operation_id", "case_id", "conditions", "pipeline", "planner_id",
                "variant_id", "source", "scene_version", "processing_version",
                "metric", "unit", "n", "missing", "mean", "median", "minimum",
                "maximum", "range", "sample_variance", "standard_deviation", "cv",
                "q25", "p25", "p50", "q75", "p75", "iqr", "p05", "p10", "p90",
                "p95", "p99", "mean_ci_lower", "mean_ci_upper", "median_ci_lower",
                "median_ci_upper", "outlier_count", "outliers_removed", "reasons",
                "outliers", "method", "run_ids", "all_run_ids",
            ],
            statistics,
        ),
        "success_rates": (
            [
                "operation_id", "case_id", "conditions", "pipeline", "planner_id",
                "variant_id", "source", "scene_version", "processing_version", "n",
                "run_ids", "search_numerator", "search_denominator", "search_rate",
                "search_lower", "search_upper", "search_method", "search_reason",
                "search_timeout_count", "valid_plan_numerator", "valid_plan_denominator",
                "valid_plan_rate", "valid_plan_lower", "valid_plan_upper",
                "technology_numerator", "technology_denominator", "technology_rate",
                "technology_lower", "technology_upper", "technology_unknown_count",
                "decision_observed_count", "decision_censored_count",
                "decision_competing_failure_count", "decision_method",
                "failure_reasons", "counts",
            ],
            success,
        ),
        "comparisons": (
            [
                "family_id", "family_size", "alpha", "p_adjustment", "not_a_ranking",
                "method", "alternative", "groups", "applicable", "executed", "reason",
                "statistic", "p_value", "p_raw", "p_adjusted", "n", "effect_size",
                "bootstrap",
            ],
            comparisons,
        ),
        "joints_summary": (
            [
                "run_id", "observation_id", "version", "joint", "initial", "final",
                "minimum", "maximum", "range", "max_step", "travel",
                "peak_velocity_rad_s", "rms_velocity_rad_s",
                "peak_acceleration_rad_s2", "rms_acceleration_rad_s2",
                "peak_jerk_rad_s3", "rms_jerk_rad_s3", "units",
            ],
            joints_summary,
        ),
        "motion_metrics": (
            [
                "analysis_id", "observation_id", "run_id", "source_id", "kind",
                "series_id", "experiment_id", "operation_id", "case_id",
                "pipeline", "planner_id", "variant_id", "source", "scene_version",
                "processing_version", "trajectory_version", "version",
                "metric_version", "frame_id", "settings_id", "metric", "unit",
                "available", "value", "reason", "reason_code", "method", "parameters",
            ],
            tables.get("motion_metrics") or [],
        ),
        "motion_samples": (
            [
                "analysis_id", "observation_id", "run_id", "source_id", "version",
                "trajectory_version", "processing_version", "kind", "start_index",
                "end_index", "time_s", "weight_s", "x", "y", "z", "norm", "unit",
                "frame_id", "method", "settings_id",
            ],
            tables.get("motion_samples") or [],
        ),
        "motion_statistics": (
            [
                "analysis_id", "operation_id", "case_id", "conditions", "pipeline",
                "planner_id", "variant_id", "source", "scene_version",
                "processing_version", "trajectory_version", "method",
                "settings_id", "metric", "unit", "n", "missing", "mean", "median",
                "minimum", "maximum", "q25", "q50", "q75", "p95", "count",
                "available_count", "missing_count", "run_ids", "all_run_ids",
                "missing_run_ids", "warmup_excluded_run_ids", "statistics",
            ],
            tables.get("motion_statistics") or [],
        ),
    }


def _all_runs(
    store: ExperimentStore,
    *,
    experiment_id: Optional[str] = None,
    series_id: Optional[str] = None,
) -> list[dict]:
    items: list[dict] = []
    cursor = None
    while True:
        page = store.list_runs(
            experiment_id,
            series_id=series_id,
            limit=500,
            cursor=cursor,
        )
        items.extend(page["items"])
        cursor = page.get("next_cursor")
        if not cursor:
            break
    return items


def _run_metrics(run: dict) -> dict:
    metrics = copy.deepcopy(run.get("metrics") or {})
    for key in METRIC_KEYS:
        if key not in metrics and run.get(key) is not None:
            metrics[key] = run.get(key)
    if run.get("planning_time_s") is not None:
        metrics["planning_time_s"] = run.get("planning_time_s")
    return metrics


def _missing_reasons(run: dict, metrics: dict) -> list[str]:
    reasons = []
    for key, value in metrics.items():
        if value is None:
            reasons.append(f"{key}:missing")
    validation = run.get("validation") or {}
    if isinstance(validation, dict) and validation.get("issues"):
        reasons.extend(str(item) for item in validation.get("issues") or [])
    if run.get("outcome") not in ("SUCCESS", None) and run.get("message"):
        reasons.append(f"outcome:{run.get('outcome')}:{run.get('message')}")
    return reasons


def _joints_rows_for_run(
    run_id: str,
    observation: dict,
    store: ExperimentStore,
) -> list[dict]:
    rows: list[dict] = []
    for version, result in (observation.get("processing") or {}).items():
        joint = result.get("joint_metrics") or {}
        geometry = {
            item.get("joint"): item
            for item in (joint.get("geometry") or {}).get("per_joint", [])
        }
        velocity = {
            item.get("joint"): item
            for item in (joint.get("velocities") or {}).get("per_joint", [])
        }
        acceleration = {
            item.get("joint"): item
            for item in (joint.get("accelerations") or {}).get("per_joint", [])
        }
        jerk = {
            item.get("joint"): item
            for item in (joint.get("jerks") or {}).get("per_joint", [])
        }
        all_joints = sorted(
            set(geometry) | set(velocity) | set(acceleration) | set(jerk)
        )
        for joint_name in all_joints:
            geo = geometry.get(joint_name, {})
            vel = velocity.get(joint_name, {})
            acc = acceleration.get(joint_name, {})
            jer = jerk.get(joint_name, {})
            rows.append(
                {
                    "run_id": run_id,
                    "observation_id": observation.get("observation_id", run_id),
                    "version": version,
                    "processing_version": observation.get("processing_version", ""),
                    "joint": joint_name,
                    "initial": geo.get("initial"),
                    "final": geo.get("final"),
                    "minimum": geo.get("minimum"),
                    "maximum": geo.get("maximum"),
                    "range": geo.get("range"),
                    "max_step": geo.get("max_step"),
                    "travel": geo.get("travel"),
                    "peak_velocity_rad_s": vel.get("peak_abs"),
                    "rms_velocity_rad_s": vel.get("rms"),
                    "peak_acceleration_rad_s2": acc.get("peak_abs"),
                    "rms_acceleration_rad_s2": acc.get("rms"),
                    "peak_jerk_rad_s3": jer.get("peak_abs"),
                    "rms_jerk_rad_s3": jer.get("rms"),
                    "units": {
                        "position": "рад",
                        "velocity": "рад/с",
                        "acceleration": "рад/с^2",
                        "jerk": "рад/с^3",
                    },
                }
            )
    return rows


def _segments_rows(observations: list[dict], tables: dict) -> list[dict]:
    rows = []
    for row in tables.get("segments") or []:
        if not isinstance(row, dict):
            continue
        rows.append(
            {
                "run_id": str(row.get("run_id", "")),
                "observation_id": str(row.get("observation_id", "")),
                "version": str(row.get("version", "")),
                "segment": str(row.get("name", row.get("segment", ""))),
                "start_index": row.get("start_index"),
                "end_index": row.get("end_index"),
                "start_time_s": row.get("start_time_s"),
                "end_time_s": row.get("end_time_s"),
                "duration_s": row.get("duration_s"),
                "length_rad": row.get("length_rad"),
                "available": row.get("available", True),
                "reason": row.get("reason", row.get("unavailable_reason", "")),
            }
        )
    for observation in observations:
        for version, result in (observation.get("processing") or {}).items():
            segments = result.get("segments") or {}
            for segment in segments.get("segments") or []:
                rows.append(
                    {
                        "run_id": observation.get("run_id", ""),
                        "observation_id": observation.get("observation_id", ""),
                        "version": version,
                        "segment": segment.get("name", ""),
                        "start_index": segment.get("start_index"),
                        "end_index": segment.get("end_index"),
                        "start_time_s": segment.get("start_time_s"),
                        "end_time_s": segment.get("end_time_s"),
                        "duration_s": segment.get("duration_s"),
                        "length_rad": segment.get("length_rad"),
                        "available": segment.get("available", True),
                        "reason": segment.get("reason", ""),
                    }
                )
    return rows


def _archive_files(
    *,
    store: ExperimentStore,
    meta: dict,
    runs: list[dict],
    series_list: list[dict],
    snapshots: dict,
    configuration: dict,
    analysis_tables: Optional[dict] = None,
    title: str,
) -> dict[str, bytes]:
    files: dict[str, bytes] = {}
    run_ids = [str(run.get("run_id")) for run in runs]
    observations = collect_observations(run_ids, {}, store=store) if run_ids else []
    settings = {"experiment_id": str(meta.get("experiment_id", "")), "series_id": str(meta.get("series_id", ""))}
    tables = copy.deepcopy(analysis_tables) if analysis_tables else build_summary_tables(
        observations,
        settings,
        analysis_id=str(meta.get("analysis_id") or ""),
    )
    tables.setdefault("summary_mean", [])
    tables.setdefault("statistics", [])
    tables.setdefault("success_rates", [])
    tables.setdefault("comparisons", [])
    tables.setdefault("joints_summary", [])
    tables.setdefault("segments", [])
    tables.setdefault("motion_metrics", [])
    tables.setdefault("motion_samples", [])
    tables.setdefault("motion_statistics", [])
    if not tables.get("joints_summary"):
        joint_rows = []
        for observation in observations:
            joint_rows.extend(
                _joints_rows_for_run(
                    str(observation.get("run_id") or observation.get("observation_id")),
                    observation,
                    store,
                )
            )
        tables["joints_summary"] = joint_rows
    # Метаданные и конфигурация.
    files[f"{title}.json"] = _strict_dumps(_sanitize(meta, store=store), indent=2)
    files["configuration.json"] = _strict_dumps(
        _sanitize(
            {
                "experiment_id": meta.get("experiment_id", ""),
                "series_id": meta.get("series_id", ""),
                "generation": meta.get("generation"),
                "fingerprint": meta.get("fingerprint", ""),
                "plan_id": meta.get("plan_id", ""),
                "configuration": configuration,
            },
            store=store,
        ),
        indent=2,
    )
    if series_list:
        series_payload = series_list[0] if title == "series" and len(series_list) == 1 else series_list
        files["series.json"] = _strict_dumps(
            _sanitize(series_payload, store=store), indent=2
        )
    for key, snapshot in (snapshots or {}).items():
        safe_name = "".join(ch if ch.isalnum() or ch in "._-" else "_" for ch in str(key))
        files[f"snapshot/{safe_name}.json"] = _strict_dumps(
            _sanitize(snapshot, store=store), indent=2
        )
    if snapshots:
        files["snapshot/index.json"] = _strict_dumps(
            {
                "snapshots": [
                    {"key": str(key), "file": f"snapshot/{''.join(ch if ch.isalnum() or ch in '._-' else '_' for ch in str(key))}.json"}
                    for key in (snapshots or {}).keys()
                ]
            },
            indent=2,
        )
    # runs.csv — все попытки, включая отказы.
    observation_by_run = {
        str(item.get("run_id") or item.get("observation_id")): item
        for item in observations
    }
    run_rows = []
    joints_rows = []
    for run in runs:
        run_id = str(run.get("run_id"))
        metrics = _run_metrics(run)
        observation = observation_by_run.get(run_id) or {}
        # Если готовые метрики не сохранены, они пересчитываются из рядов
        # траектории и остаются воспроизводимыми по CSV.
        computed_metrics: dict = {}
        for preferred in ("normalized", "raw"):
            result = (observation.get("processing") or {}).get(preferred)
            if isinstance(result, dict):
                for key, value in (result.get("metrics") or {}).items():
                    if value is not None and key != "planning_time_s":
                        computed_metrics.setdefault(key, value)
                joint = result.get("joint_metrics") or {}
                integrals = joint.get("integrals") or {}
                for key in ("I_v", "I_a", "I_j"):
                    if integrals.get(key) is not None:
                        computed_metrics.setdefault(key, integrals[key])
                break
        for key, value in computed_metrics.items():
            if metrics.get(key) is None:
                metrics[key] = value
        reasons = _missing_reasons(run, metrics)
        entry = {
            "experiment_id": run.get("experiment_id", ""),
            "series_id": run.get("series_id", ""),
            "run_id": run_id,
            "slot_id": run.get("slot_id", ""),
            "case_id": run.get("case_id", ""),
            "variant_id": run.get("variant_id", ""),
            "operation_id": run.get("operation_id", ""),
            "pipeline": run.get("pipeline", ""),
            "planner_id": run.get("planner_id", ""),
            "repeat": run.get("repeat"),
            "order": run.get("order"),
            "outcome": run.get("outcome", ""),
            "stage": run.get("stage", ""),
            "code": run.get("code", ""),
            "message": run.get("message", ""),
            "planning_time_s": run.get("planning_time_s"),
            "duration_s": run.get("duration_s"),
            "partial": bool(run.get("partial", False)),
            "warmup": bool(run.get("warmup", False)),
            "retry_of": run.get("retry_of"),
            "started_at": run.get("started_at"),
            "finished_at": run.get("finished_at"),
            "missing_reasons": "; ".join(reasons),
        }
        entry.update(metrics)
        run_rows.append(entry)
    metric_columns = sorted(
        {
            key
            for row in run_rows
            for key in row
            if key
            not in {
                "experiment_id", "series_id", "run_id", "slot_id", "case_id",
                "variant_id", "operation_id", "pipeline", "planner_id", "repeat",
                "order", "outcome", "stage", "code", "message", "planning_time_s",
                "duration_s", "partial", "warmup", "retry_of", "started_at",
                "finished_at", "missing_reasons",
            }
            and key not in METRIC_KEYS
        }
    )
    run_columns = [
        "experiment_id", "series_id", "run_id", "slot_id", "case_id", "variant_id",
        "operation_id", "pipeline", "planner_id", "repeat", "order", "outcome",
        "stage", "code", "message", "planning_time_s", "duration_s", "partial",
        "warmup", "retry_of", "started_at", "finished_at", "missing_reasons",
    ] + list(METRIC_KEYS) + metric_columns
    files["runs.csv"] = _csv_bytes(run_columns, run_rows)
    files["segments.csv"] = _csv_bytes(
        [
            "run_id", "observation_id", "version", "segment", "start_index",
            "end_index", "start_time_s", "end_time_s", "duration_s", "length_rad",
            "available", "reason",
        ],
        _segments_rows(observations, tables),
    )
    # Каталог каждой попытки: meta, raw/normalized сообщения ROS и CSV.
    for run in runs:
        run_id = str(run.get("run_id"))
        observation = observation_by_run.get(run_id) or {}
        metrics = _run_metrics(run)
        reasons = _missing_reasons(run, metrics)
        meta_payload = _sanitize(
            {
                **run,
                "metrics": metrics,
                "missing_reasons": reasons,
                "validation": copy.deepcopy(run.get("validation") or {}),
                "parameter_verification": copy.deepcopy(run.get("parameter_verification") or {}),
                "processing_versions": sorted((observation.get("trajectories") or {}).keys()),
                "retime_status": observation.get("retime_status", ""),
            },
            store=store,
        )
        files[f"runs/{run_id}/meta.json"] = _strict_dumps(meta_payload, indent=2)
        for version in ("raw", "normalized"):
            record = (observation.get("trajectories") or {}).get(version)
            if record is None:
                continue
            files[f"runs/{run_id}/{version}.json"] = _strict_dumps(
                _sanitize(record, store=store), indent=2
            )
            files[f"runs/{run_id}/{version}.csv"] = _trajectory_export_csv(record)
            ros_fields = record.get("ros_fields") if isinstance(record, dict) else None
            if ros_fields:
                files[f"runs/{run_id}/{version}_message.json"] = _strict_dumps(
                    _sanitize(ros_fields, store=store), indent=2
                )
        # Суставные строки для joints.csv и joints_summary.csv.
        rows = _joints_rows_for_run(run_id, observation, store) if observation else []
        joints_rows.extend(rows)
    files["joints.csv"] = _csv_bytes(
        [
            "run_id", "observation_id", "version", "processing_version", "joint",
            "initial", "final", "minimum", "maximum", "range", "max_step", "travel",
            "peak_velocity_rad_s", "rms_velocity_rad_s",
            "peak_acceleration_rad_s2", "rms_acceleration_rad_s2",
            "peak_jerk_rad_s3", "rms_jerk_rad_s3", "units",
        ],
        joints_rows,
    )
    # Сводные CSV.
    suites = _suite_rows(tables)
    for name, (columns, rows) in suites.items():
        if name == "joints_summary" and not rows:
            rows = joints_rows
        files[f"summary/{name}.csv"] = _csv_bytes(columns, rows)
    # JSON выбранного анализа — в составе архива для внешней обработки.
    if analysis_tables or meta.get("analysis_id"):
        for name in ("motion_metrics", "motion_samples", "motion_statistics"):
            files[f"analysis/{name}.json"] = _strict_dumps(
                _sanitize(tables.get(name) or [], store=store), indent=2
            )
    # Словарь метрик и манифест файлов.
    manifest = [
        {
            "path": path,
            "size": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
        }
        for path, data in sorted(files.items())
    ]
    metrics_doc = {
        "schema_version": "1",
        "export_version": EXPORT_VERSION,
        "analysis_version": ANALYSIS_VERSION,
        "metric_version": str(
            (meta.get("configuration") or {}).get("metric_version", "1")
            if isinstance(meta.get("configuration"), dict) else "1"
        ),
        "units": {
            **{key: value["unit"] for key, value in METRIC_DEFINITIONS.items()},
            **dict(UNITS),
        },
        "fields": {key: dict(value) for key, value in METRIC_DEFINITIONS.items()},
        "formulas": {key: value["formula"] for key, value in METRIC_DEFINITIONS.items()},
        "scope": {key: value["scope"] for key, value in METRIC_DEFINITIONS.items()},
        "versions": {
            "export": EXPORT_VERSION,
            "analysis": ANALYSIS_VERSION,
            "metric": "experiment-metric-1",
            "schema": "1",
        },
        "missing_values": "null в JSON; пустая ячейка в CSV с причиной в missing_reasons/meta.json",
        "precision": "обратимое десятичное представление float через repr; исходные секунды и наносекунды сохранены отдельно",
        "interval_boundaries": "временные интервалы хранят interval_start_s и interval_end_s; доверительные интервалы — lower/upper",
        "tolerances": dict(DEFAULT_TOLERANCES),
        "kinematic_note": "I_v, I_a, I_j — кинематические интегралы, не энергия и не работа",
        "manifest": manifest,
        "manifest_note": "манифест перечисляет все файлы архива кроме metrics.json; контрольные суммы SHA-256",
    }
    files["metrics.json"] = _strict_dumps(metrics_doc, indent=2)
    return files


def _build_zip(files: dict[str, bytes]) -> bytes:
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(files):
            info = zipfile.ZipInfo(path, date_time=(1980, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            archive.writestr(info, files[path])
    return buffer.getvalue()


def _latest_runs_by_slot(runs: list[dict]) -> dict[str, dict]:
    latest: dict[str, dict] = {}
    for run in runs:
        slot_id = str(run.get("slot_id") or run.get("run_id"))
        current = latest.get(slot_id)
        marker = (
            float(run.get("finished_at") or 0.0),
            float(run.get("started_at") or 0.0),
            str(run.get("run_id") or ""),
        )
        if current is None or marker >= (
            float(current.get("finished_at") or 0.0),
            float(current.get("started_at") or 0.0),
            str(current.get("run_id") or ""),
        ):
            latest[slot_id] = run
    return latest


def _series_complete(store: ExperimentStore, series: dict, runs: list[dict]) -> bool:
    if bool(series.get("partial")):
        return False
    slots = store.list_slots(str(series.get("experiment_id")), series_id=str(series.get("series_id")))
    if any(str(slot.get("state")) not in {"succeeded", "failed", "timeout", "cancelled"} for slot in slots):
        return False
    if not runs:
        return False
    latest = _latest_runs_by_slot(runs)
    if any(bool(run.get("partial")) for run in latest.values()):
        return False
    return all(
        str(run.get("outcome")) in {"SUCCESS", "FAILED", "TIMEOUT", "CANCELLED"}
        for run in latest.values()
    )


def _build_series_archive(
    store: ExperimentStore,
    series_id: str,
    *,
    analysis_id: Optional[str] = None,
    settings: Optional[dict] = None,
) -> bytes:
    series = store.get_series(series_id)
    if series is None:
        raise ExperimentError("SERIES_NOT_FOUND", f"Серия '{series_id}' не найдена", "series_id")
    experiment = store.get_experiment(str(series["experiment_id"])) or {}
    runs = _all_runs(store, series_id=series_id)
    complete = _series_complete(store, series, runs)
    analysis_tables = None
    if analysis_id:
        analysis = store.get_analysis(analysis_id)
        if analysis is None:
            raise ExperimentError("ANALYSIS_NOT_FOUND", f"Анализ '{analysis_id}' не найден", "analysis_id")
        analysis_tables = copy.deepcopy(analysis.get("tables") or {})
    snapshots = copy.deepcopy((series.get("config") or {}).get("scene") or {})
    snapshot_payload = {}
    experiment_snapshots = (experiment.get("config") or {}).get("snapshots") or {}
    for key, value in experiment_snapshots.items():
        snapshot_payload[str(key)] = copy.deepcopy(value)
    if snapshots:
        snapshot_payload["series_scene"] = snapshots
    meta = {
        "schema_version": "1",
        "export_version": EXPORT_VERSION,
        "series_id": str(series_id),
        "experiment_id": str(series["experiment_id"]),
        "name": str(experiment.get("name") or ""),
        "description": str(experiment.get("description") or ""),
        "tags": list(experiment.get("tags") or []),
        "status": str(series.get("status")),
        "complete": bool(complete),
        "partial": not bool(complete),
        "created_at": series.get("created_at"),
        "finished_at": series.get("finished_at"),
        "revision": int(series.get("revision", 0)),
        "epoch": int(series.get("epoch", 0)),
        "snapshot_id": series.get("snapshot_id"),
        "conditions": copy.deepcopy((series.get("config") or {}).get("conditions") or {}),
        "run_count": len(runs),
        "success_count": sum(1 for run in runs if run.get("outcome") == "SUCCESS"),
        "failure_count": sum(1 for run in runs if run.get("outcome") == "FAILED"),
        "timeout_count": sum(1 for run in runs if run.get("outcome") == "TIMEOUT"),
        "cancelled_count": sum(1 for run in runs if run.get("outcome") == "CANCELLED"),
        "analysis_id": analysis_id,
    }
    configuration = copy.deepcopy(experiment.get("config") or {})
    files = _archive_files(
        store=store,
        meta=meta,
        runs=runs,
        series_list=[series],
        snapshots=snapshot_payload,
        configuration=configuration,
        analysis_tables=analysis_tables,
        title="series",
    )
    return _build_zip(files)


def _build_experiment_archive(
    store: ExperimentStore,
    experiment_id: str,
    *,
    analysis_id: Optional[str] = None,
    settings: Optional[dict] = None,
) -> bytes:
    experiment = store.get_experiment(experiment_id)
    if experiment is None:
        raise ExperimentError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден", "experiment_id")
    runs = _all_runs(store, experiment_id=experiment_id)
    series_list = store.list_series(experiment_id)
    slots = store.list_slots(experiment_id)
    series_summaries = []
    complete_series = True
    for series in series_list:
        series_runs = [run for run in runs if str(run.get("series_id")) == str(series["series_id"])]
        series_complete = _series_complete(store, series, series_runs)
        complete_series = complete_series and series_complete
        series_summaries.append(
            {
                **copy.deepcopy(series),
                "complete": series_complete,
                "partial": not series_complete,
                "run_count": len(series_runs),
                "success_count": sum(1 for run in series_runs if run.get("outcome") == "SUCCESS"),
            }
        )
    all_slots_terminal = all(
        str(slot.get("state")) in {"succeeded", "failed", "timeout", "cancelled"}
        for slot in slots
    )
    any_partial = any(bool(run.get("partial")) for run in _latest_runs_by_slot(runs).values())
    experiment_complete = bool(
        str(experiment.get("status")) == "completed"
        and all_slots_terminal
        and not any_partial
        and not bool(experiment.get("cancelled"))
        and (complete_series or not series_list)
        and bool(runs)
    )
    analysis_tables = None
    if analysis_id:
        analysis = store.get_analysis(analysis_id)
        if analysis is None:
            raise ExperimentError("ANALYSIS_NOT_FOUND", f"Анализ '{analysis_id}' не найден", "analysis_id")
        analysis_tables = copy.deepcopy(analysis.get("tables") or {})
    config = copy.deepcopy(experiment.get("config") or {})
    snapshots = copy.deepcopy(config.get("snapshots") or {})
    meta = {
        "schema_version": "1",
        "export_version": EXPORT_VERSION,
        "experiment_id": str(experiment_id),
        "parent_id": experiment.get("parent_id"),
        "name": str(experiment.get("name") or ""),
        "description": str(experiment.get("description") or ""),
        "tags": list(experiment.get("tags") or []),
        "status": str(experiment.get("status")),
        "complete": bool(experiment_complete),
        "partial": not bool(experiment_complete),
        "created_at": experiment.get("created_at"),
        "finished_at": experiment.get("finished_at"),
        "fingerprint": str(experiment.get("fingerprint") or ""),
        "plan_id": str(experiment.get("plan_id") or ""),
        "generation": int(experiment.get("generation", 1)),
        "series_ids": [str(series["series_id"]) for series in series_list],
        "series": series_summaries,
        "run_count": len(runs),
        "success_count": sum(1 for run in runs if run.get("outcome") == "SUCCESS"),
        "failure_count": sum(1 for run in runs if run.get("outcome") == "FAILED"),
        "timeout_count": sum(1 for run in runs if run.get("outcome") == "TIMEOUT"),
        "cancelled_count": sum(1 for run in runs if run.get("outcome") == "CANCELLED"),
        "analysis_id": analysis_id,
        "progress": store.experiment_progress(experiment_id),
    }
    configuration = {
        **config,
        "profile": copy.deepcopy(config.get("profile") or {}),
    }
    if isinstance(configuration.get("profile"), dict):
        configuration["profile"].pop("experiments", None)
        configuration["profile"].pop("storage_root", None)
    files = _archive_files(
        store=store,
        meta=meta,
        runs=runs,
        series_list=series_summaries,
        snapshots=snapshots,
        configuration=configuration,
        analysis_tables=analysis_tables,
        title="experiment",
    )
    return _build_zip(files)


def verify_archive(data: bytes) -> dict:
    """Проверяет ZIP, строгий JSON и контрольные суммы манифеста."""
    errors: list[str] = []
    complete = False
    status = ""
    try:
        archive = zipfile.ZipFile(io.BytesIO(bytes(data)), "r")
    except Exception as exc:
        return {
            "valid": False,
            "errors": [f"Повреждённый ZIP-архив: {exc}"],
            "complete": False,
            "partial": True,
        }
    with archive:
        names = archive.namelist()
        if "metrics.json" not in names:
            errors.append("В архиве отсутствует metrics.json")
            metrics = {}
        else:
            try:
                metrics_text = archive.read("metrics.json").decode("utf-8")
                metrics = json.loads(
                    metrics_text,
                    parse_constant=lambda value: (_ for _ in ()).throw(
                        ValueError(f"Недопустимое значение JSON: {value}")
                    ),
                )
            except Exception as exc:
                errors.append(f"Повреждённый metrics.json: {exc}")
                metrics = {}
        manifest = metrics.get("manifest") if isinstance(metrics, dict) else None
        listed = set()
        if isinstance(manifest, list):
            for entry in manifest:
                path = str(entry.get("path", ""))
                listed.add(path)
                if path not in names:
                    errors.append(f"Файл из манифеста отсутствует: {path}")
                    continue
                payload = archive.read(path)
                if int(entry.get("size", -1)) != len(payload):
                    errors.append(f"Размер файла не совпадает с манифестом: {path}")
                if hashlib.sha256(payload).hexdigest() != str(entry.get("sha256", "")):
                    errors.append(f"Контрольная сумма не совпадает: {path}")
        elif "metrics.json" in names:
            errors.append("В metrics.json отсутствует манифест")
        for name in names:
            if name == "metrics.json":
                continue
            if name not in listed:
                errors.append(f"Файл не зарегистрирован в манифесте: {name}")
            if name.endswith(".json"):
                try:
                    json.loads(
                        archive.read(name).decode("utf-8"),
                        parse_constant=lambda value: (_ for _ in ()).throw(
                            ValueError(f"Недопустимое значение JSON: {value}")
                        ),
                    )
                except Exception as exc:
                    errors.append(f"Некорректный JSON в {name}: {exc}")
        meta_name = "experiment.json" if "experiment.json" in names else "series.json" if "series.json" in names else ""
        meta = {}
        if meta_name:
            try:
                meta = json.loads(archive.read(meta_name).decode("utf-8"))
            except Exception:
                meta = {}
        complete = bool(meta.get("complete", False)) and not errors
        status = str(meta.get("status", ""))
    return {
        "valid": not errors,
        "errors": errors,
        "complete": complete,
        "partial": not complete,
        "status": status,
        "file_count": len(names),
    }


def _resolve_export_args(args, kwargs, kind):
    store = kwargs.pop("store", None)
    target_id = kwargs.pop(f"{kind}_id", None)
    if args:
        if isinstance(args[0], ExperimentStore):
            store = args[0]
            if len(args) > 1:
                target_id = args[1]
        else:
            target_id = args[0]
            if len(args) > 1 and isinstance(args[1], ExperimentStore):
                store = args[1]
    return store, target_id, kwargs


def export_series(*args, **kwargs) -> bytes:
    """ZIP-архив серии; поддерживает (store, series_id) и (series_id, store=...)."""
    store, series_id, kwargs = _resolve_export_args(args, kwargs, "series")
    if store is None:
        raise ExperimentError("STORE_REQUIRED", "Для экспорта серии не передано хранилище", "store")
    if not series_id:
        raise ExperimentError("SERIES_REQUIRED", "Не указан идентификатор серии", "series_id")
    return _build_series_archive(store, str(series_id), **kwargs)


def export_experiment(*args, **kwargs) -> bytes:
    """ZIP-архив эксперимента; поддерживает (store, experiment_id) и (id, store=...)."""
    store, experiment_id, kwargs = _resolve_export_args(args, kwargs, "experiment")
    if store is None:
        raise ExperimentError("STORE_REQUIRED", "Для экспорта эксперимента не передано хранилище", "store")
    if not experiment_id:
        raise ExperimentError("EXPERIMENT_REQUIRED", "Не указан идентификатор эксперимента", "experiment_id")
    return _build_experiment_archive(store, str(experiment_id), **kwargs)


build_series_archive = export_series
create_series_archive = export_series
series_archive = export_series
build_experiment_archive = export_experiment
create_experiment_archive = export_experiment
experiment_archive = export_experiment


__all__ = [
    "EXPORT_VERSION",
    "DEFAULT_TOLERANCES",
    "METRIC_DEFINITIONS",
    "export_series",
    "export_experiment",
    "build_series_archive",
    "build_experiment_archive",
    "create_series_archive",
    "create_experiment_archive",
    "series_archive",
    "experiment_archive",
    "verify_archive",
]
