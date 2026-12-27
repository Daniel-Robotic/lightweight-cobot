"""Описательная статистика, доли этапов и анализ цензурирования.

Единица наблюдения — запуск, а не отдельная точка траектории. Квантили
линейные с индексом (n-1)p, выбросы помечаются по правилу 1,5 IQR и не
удаляются. Незапущенные, отменённые и неизвестные наблюдения учитываются
раздельно и не смешиваются со знаменателем поиска.
"""

from __future__ import annotations

import math
from collections import Counter, OrderedDict
from typing import Any, Iterable, Optional

import numpy as np


QUANTILES = (0.05, 0.10, 0.25, 0.50, 0.75, 0.90, 0.95, 0.99)
STATISTICS_METHOD = {
    "quantiles": "линейная интерполяция индекса (n-1)p",
    "variance": "выборочная дисперсия с поправкой n-1",
    "outliers": "границы Q1/Q3 ± 1,5 IQR; выбросы не удаляются",
    "mean_ci": "двусторонний t-интервал 95% (n>=2)",
    "median_ci": "бутстреп медианы 95% с фиксированным зерном",
    "small_sample": "при n=0/1 оценки, требующие разброса, недоступны с указанием причины",
}


def _clean_values(values: Iterable[Any]) -> tuple[list[float], int]:
    """Отделяет конечные числа от пропусков; пропуски не заменяются нулями."""
    valid: list[float] = []
    missing = 0
    for value in values:
        if value is None or isinstance(value, bool):
            missing += 1
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            missing += 1
            continue
        if not math.isfinite(number):
            missing += 1
            continue
        valid.append(number)
    return valid, missing


def linear_quantile(values: Iterable[float], probability: float) -> Optional[float]:
    """Линейный квантиль с индексом (n-1)p."""
    data = sorted(float(v) for v in (list(values) if values is not None else []))
    if not data:
        return None
    p = float(probability)
    if p < 0.0 or p > 1.0:
        raise ValueError("Вероятность квантиля должна быть в диапазоне [0; 1]")
    position = (len(data) - 1) * p
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return data[lower]
    fraction = position - lower
    return float(data[lower] * (1.0 - fraction) + data[upper] * fraction)


def _bootstrap_median_ci(data: list[float], *, seed: int, samples: int, confidence: float) -> dict:
    """Бутстреп-интервал медианы с фиксированным зерном."""
    if len(data) < 2:
        return {"lower": None, "upper": None, "reason": "для интервала медианы нужно n>=2"}
    rng = np.random.default_rng(int(seed))
    array = np.asarray(data, dtype=float)
    medians = np.empty(int(samples), dtype=float)
    block = 512
    index = 0
    while index < int(samples):
        count = min(block, int(samples) - index)
        draws = rng.choice(array, size=(count, len(array)), replace=True)
        medians[index:index + count] = np.median(draws, axis=1)
        index += count
    alpha = (1.0 - float(confidence)) / 2.0
    lower = linear_quantile(medians, alpha)
    upper = linear_quantile(medians, 1.0 - alpha)
    return {"lower": lower, "upper": upper, "method": "бутстреп медианы", "samples": int(samples), "seed": int(seed)}


def descriptive_statistics(
    values: Iterable[Any],
    *,
    confidence: float = 0.95,
    ci_samples: int = 2000,
    seed: int = 12345,
) -> dict:
    """Возвращает описательные оценки по конечным значениям и пропускам."""
    raw = list(values)
    data, missing = _clean_values(raw)
    result: dict = {
        "total_count": len(raw),
        "n": len(data),
        "missing": missing,
        "available": bool(data),
        "method": dict(STATISTICS_METHOD),
        "values": data,
    }
    if not data:
        for key in (
            "mean", "median", "minimum", "maximum", "range", "sample_variance",
            "standard_deviation", "cv", "q25", "q75", "iqr", "p05", "p10",
            "p50", "p90", "p95", "p99", "mean_ci", "median_ci",
        ):
            result[key] = None
        result["reasons"] = {"all": "нет конечных наблюдений"}
        result["outliers"] = []
        result["outlier_flags"] = []
        return result
    array = np.asarray(data, dtype=float)
    mean = float(np.mean(array))
    median = float(np.median(array))
    minimum = float(np.min(array))
    maximum = float(np.max(array))
    result.update(
        {
            "mean": mean,
            "median": median,
            "minimum": minimum,
            "maximum": maximum,
            "range": maximum - minimum,
            "p05": linear_quantile(data, 0.05),
            "p10": linear_quantile(data, 0.10),
            "p25": linear_quantile(data, 0.25),
            "q25": linear_quantile(data, 0.25),
            "p50": linear_quantile(data, 0.50),
            "p75": linear_quantile(data, 0.75),
            "q75": linear_quantile(data, 0.75),
            "p90": linear_quantile(data, 0.90),
            "p95": linear_quantile(data, 0.95),
            "p99": linear_quantile(data, 0.99),
            "reasons": {},
            "intervals": {"confidence": float(confidence)},
        }
    )
    if len(data) > 1:
        variance = float(np.var(array, ddof=1))
        std = math.sqrt(variance)
        result["sample_variance"] = variance
        result["standard_deviation"] = std
        if abs(mean) > 1e-15:
            result["cv"] = std / abs(mean)
        else:
            result["cv"] = None
            result["reasons"]["cv"] = "среднее равно нулю: коэффициент вариации неприменим"
        # t-интервал для среднего.
        try:
            from scipy import stats as scipy_stats

            critical = float(scipy_stats.t.ppf(0.5 + float(confidence) / 2.0, df=len(data) - 1))
            margin = critical * std / math.sqrt(len(data))
            result["mean_ci"] = {
                "confidence": float(confidence),
                "lower": mean - margin,
                "upper": mean + margin,
                "method": "t-интервал Стьюдента",
                "df": len(data) - 1,
            }
        except Exception:
            result["mean_ci"] = None
            result["reasons"]["mean_ci"] = "SciPy недоступен для расчёта t-интервала"
    else:
        result["sample_variance"] = None
        result["standard_deviation"] = None
        result["cv"] = None
        result["mean_ci"] = None
        result["reasons"]["sample_variance"] = "выборочная дисперсия требует n>1"
        result["reasons"]["standard_deviation"] = "стандартное отклонение требует n>1"
        result["reasons"]["cv"] = "коэффициент вариации требует n>1"
        result["reasons"]["mean_ci"] = "доверительный интервал среднего требует n>1"
    result["iqr"] = (result["q75"] - result["q25"]) if result["q75"] is not None and result["q25"] is not None else None
    if result["median_ci"] if False else False:
        pass
    result["median_ci"] = _bootstrap_median_ci(data, seed=seed, samples=ci_samples, confidence=confidence)
    if result["median_ci"].get("lower") is None:
        result["reasons"]["median_ci"] = result["median_ci"].get("reason", "интервал медианы недоступен")
    # Выбросы помечаются, но не удаляются.
    q1, q3, iqr = result["q25"], result["q75"], result["iqr"]
    lower_fence = q1 - 1.5 * iqr
    upper_fence = q3 + 1.5 * iqr
    flags = [bool(value < lower_fence or value > upper_fence) for value in data]
    result["outlier_flags"] = flags
    result["outliers"] = [
        {"index": index, "value": data[index]}
        for index, flag in enumerate(flags) if flag
    ]
    result["outlier_count"] = len(result["outliers"])
    result["outlier_fences"] = {"lower": lower_fence, "upper": upper_fence, "iqr_multiplier": 1.5}
    result["outliers_removed"] = False
    return result


def group_observations(
    records: Iterable[dict],
    *,
    value_key: str = "value",
    run_id_key: str = "run_id",
) -> list[dict]:
    """Группирует наблюдения по сопоставимым условиям, исключая прогрев.

    Если на один запуск приходится несколько точек, сначала усредняется
    показатель внутри запуска, поэтому единица наблюдения остаётся запуском.
    """
    grouped: "OrderedDict[str, dict]" = OrderedDict()
    for record in records:
        if not isinstance(record, dict):
            continue
        if bool(record.get("warmup", False)):
            continue
        run_id = str(record.get(run_id_key) or record.get("run") or "")
        if not run_id:
            continue
        key_payload = {
            "operation_id": str(record.get("operation_id") or ""),
            "case_id": str(record.get("case_id") or ""),
            "conditions": record.get("conditions") or record.get("condition_id") or record.get("parameters_hash") or "",
            "pipeline": str(record.get("pipeline") or ""),
            "planner_id": str(record.get("planner_id") or ""),
            "variant_id": str(record.get("variant_id") or ""),
            "source": str(record.get("source") or record.get("source_kind") or ""),
            "segment": str(record.get("segment") or ""),
            "joint": str(record.get("joint") or ""),
            "processing_version": str(record.get("processing_version") or record.get("metric_version") or record.get("run_version") or ""),
            "trajectory_version": str(record.get("trajectory_version") or record.get("version") or ""),
            "method": str(record.get("method") or ""),
            "settings_id": str(record.get("settings_id") or ""),
        }
        import json

        key = json.dumps(key_payload, ensure_ascii=False, sort_keys=True)
        entry = grouped.setdefault(key, {"key": key_payload, "runs": OrderedDict()})
        entry["runs"].setdefault(run_id, []).append(record.get(value_key))
    result = []
    for entry in grouped.values():
        run_values = []
        for run_id, raw_values in entry["runs"].items():
            clean, _ = _clean_values(raw_values)
            if clean:
                run_values.append(float(sum(clean) / len(clean)))
            else:
                run_values.append(None)
        result.append(
            {
                "group": entry["key"],
                "run_count": len(run_values),
                "values": run_values,
                "statistics": descriptive_statistics(run_values),
            }
        )
    return result


def wilson_interval(successes: int, total: int, *, confidence: float = 0.95) -> dict:
    """95%-й интервал Уилсона для доли независимых успехов."""
    n = int(total)
    k = int(successes)
    if n < 0 or k < 0 or k > n:
        raise ValueError("Число успехов должно быть в диапазоне [0; total]")
    if n == 0:
        return {
            "numerator": k,
            "denominator": n,
            "rate": None,
            "lower": None,
            "upper": None,
            "reason": "знаменатель равен нулю",
            "method": "Уилсон",
        }
    try:
        from scipy import stats as scipy_stats
        z = float(scipy_stats.norm.ppf(0.5 + float(confidence) / 2.0))
    except Exception:
        z = 1.959963984540054 if abs(confidence - 0.95) < 1e-9 else 1.959963984540054
    p = k / n
    denominator = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denominator
    margin = z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n) / denominator
    return {
        "numerator": k,
        "denominator": n,
        "rate": p,
        "lower": max(0.0, center - margin),
        "upper": min(1.0, center + margin),
        "confidence": float(confidence),
        "method": "Уилсон",
    }


def reliability_metrics(runs: Iterable[dict], *, confidence: float = 0.95) -> dict:
    """Доли по этапам, причины отказов и цензурирование времени до решения."""
    run_list = [dict(run) for run in runs]
    not_started = [run for run in run_list if str(run.get("outcome", "")) in ("NOT_STARTED", "not_started", "")]
    cancelled = [run for run in run_list if str(run.get("outcome", "")).upper() == "CANCELLED"]
    attempted = [
        run for run in run_list
        if str(run.get("outcome", "")).upper() not in ("NOT_STARTED", "")
        and str(run.get("outcome", "")).upper() != "CANCELLED"
    ]
    # Поиск: успешный план, неуспех или таймаут. Неизвестный исход не входит.
    known_search = [
        run for run in attempted
        if str(run.get("outcome", "")).upper() in ("SUCCESS", "FAILED", "TIMEOUT", "FAILED_SEARCH")
        or run.get("search_status") in ("success", "failed", "timeout")
    ]
    unknown_search = len(attempted) - len(known_search)
    search_success = sum(
        1 for run in known_search
        if str(run.get("outcome", "")).upper() == "SUCCESS" or run.get("search_status") == "success"
    )
    search = wilson_interval(search_success, len(known_search), confidence=confidence)
    search.update(
        {
            "unknown_count": unknown_search,
            "timeout_count": sum(1 for run in known_search if str(run.get("outcome", "")).upper() == "TIMEOUT"),
            "failed_count": sum(1 for run in known_search if str(run.get("outcome", "")).upper() in ("FAILED", "FAILED_SEARCH")),
            "cancelled_count": len(cancelled),
            "not_started_count": len(not_started),
        }
    )
    # Получение пригодного пути после нормализации/проверки.
    produced = [run for run in attempted if run.get("normalization_status") is not None or run.get("valid_plan") is not None]
    valid_plan = sum(
        1 for run in produced
        if run.get("valid_plan") is True or str(run.get("normalization_status", "")).lower() in ("ok", "success", "valid")
    )
    plan_ratio = wilson_interval(valid_plan, len(produced), confidence=confidence)
    # Технологическое соответствие: только проверенные по эталону/допускам.
    technology_known = [
        run for run in attempted
        if "operation_conforms" in run and run.get("operation_conforms") is not None
    ]
    technology_unknown = len(attempted) - len(technology_known)
    tech_conform = sum(1 for run in technology_known if run.get("operation_conforms") is True)
    technology = wilson_interval(tech_conform, len(technology_known), confidence=confidence)
    technology.update({"unknown_count": technology_unknown})
    # Распределение причин отказов.
    reasons: Counter = Counter()
    for run in run_list:
        outcome = str(run.get("outcome", "")).upper()
        if outcome in ("SUCCESS",):
            continue
        reason = str(run.get("reason") or run.get("code") or outcome or "unknown")
        reasons[reason] += 1
    stage_names = ("search", "normalization", "validation", "analysis", "storage")
    stages = {}
    for stage in stage_names:
        known = []
        for run in attempted:
            stage_record = (run.get("stages") or {}).get(stage)
            if isinstance(stage_record, dict):
                status = str(stage_record.get("status", "")).lower()
                if status not in ("not_run", "skipped", ""):
                    known.append(status)
            elif isinstance(stage_record, str):
                if stage_record.lower() not in ("not_run", "skipped", ""):
                    known.append(stage_record.lower())
            elif stage == "search" and run.get("search_status") is not None:
                known.append(str(run["search_status"]).lower())
            elif stage == "normalization" and run.get("normalization_status") is not None:
                known.append(str(run["normalization_status"]).lower())
        success_statuses = {"ok", "success", "passed", "valid", "succeeded"}
        stages[stage] = wilson_interval(
            sum(1 for status in known if status in success_statuses),
            len(known),
            confidence=confidence,
        )
    # Время до решения: успешные значения наблюдаемы, таймауты — правое цензурирование.
    decision_times = []
    censor_events = []
    competing = 0
    for run in attempted:
        outcome = str(run.get("outcome", "")).upper()
        value = run.get("planning_time_s")
        if outcome == "SUCCESS" and value is not None and math.isfinite(float(value)):
            decision_times.append((float(value), True))
        elif outcome == "TIMEOUT":
            censor_time = run.get("timeout_s", value)
            if censor_time is not None and math.isfinite(float(censor_time)):
                decision_times.append((float(censor_time), False))
            else:
                competing += 1
        elif outcome in ("FAILED", "ABORTED"):
            # Конкурирующий отказ не моделируется как независимое цензурирование.
            competing += 1
    km = kaplan_meier(decision_times)
    observed_times = [time for time, observed in decision_times if observed]
    km.update(
        {
            "observed_decision_times": observed_times,
            "observed_count": len(observed_times),
            "censored_count": sum(1 for _, observed in decision_times if not observed),
            "competing_failure_count": competing,
            "limitations": (
                "При конкурирующих отказах без подходящей модели ограничиваемся раздельными "
                "исходами; время возврата plan не доказывает момент первого решения."
            ),
        }
    )
    return {
        "search": search,
        "valid_plan": plan_ratio,
        "technology_conformance": technology,
        "overall_attempted": wilson_interval(
            sum(1 for run in run_list if str(run.get("outcome", "")).upper() == "SUCCESS"),
            len(run_list),
            confidence=confidence,
        ),
        "stages": stages,
        "failure_reasons": dict(reasons),
        "time_to_decision": km,
        "counts": {
            "total": len(run_list),
            "attempted": len(attempted),
            "not_started": len(not_started),
            "cancelled": len(cancelled),
            "unknown_search": unknown_search,
            "unknown_technology": technology_unknown,
        },
        "denominator_note": "незапущенные и отменённые попытки не входят в знаменатель поиска",
    }


def kaplan_meier(observations: Iterable[tuple[float, bool]]) -> dict:
    """Оценка Каплана — Майера для времени до решения с правым цензурированием."""
    items = sorted(
        [(float(time), bool(observed)) for time, observed in observations if math.isfinite(float(time)) and float(time) >= 0.0],
        key=lambda item: item[0],
    )
    if not items:
        return {
            "available": False,
            "reason": "нет наблюдений времени до решения",
            "method": "Каплан — Майер",
            "curve": [],
            "median_s": None,
        }
    n_at_risk = len(items)
    survival = 1.0
    curve = []
    index = 0
    median = None
    while index < len(items):
        time_value = items[index][0]
        events = 0
        censored = 0
        while index < len(items) and abs(items[index][0] - time_value) <= 1e-12:
            if items[index][1]:
                events += 1
            else:
                censored += 1
            index += 1
        if events > 0 and n_at_risk > 0:
            survival *= (1.0 - events / n_at_risk)
        curve.append(
            {
                "time_s": time_value,
                "at_risk": n_at_risk,
                "events": events,
                "censored": censored,
                "survival": survival,
            }
        )
        if median is None and survival <= 0.5:
            median = time_value
        n_at_risk -= events + censored
    return {
        "available": True,
        "method": "Каплан — Майер (правое цензурирование)",
        "curve": curve,
        "median_s": median,
        "final_survival": survival,
        "total": len(items),
        "events": sum(1 for _, observed in items if observed),
        "censored": sum(1 for _, observed in items if not observed),
    }


__all__ = [
    "QUANTILES",
    "STATISTICS_METHOD",
    "linear_quantile",
    "descriptive_statistics",
    "group_observations",
    "wilson_interval",
    "reliability_metrics",
    "kaplan_meier",
]
