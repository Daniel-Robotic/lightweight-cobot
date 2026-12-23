"""План статистических сравнений, размеры эффекта и бутстреп.

Реализованы диагностика Шапиро — Уилка, независимые критерии Манна — Уитни и
Краскела — Уоллиса, связанные критерии Уилкоксона и Фридмана, поправка Холма
внутри заранее заданного семейства и бутстреп-интервалы с сохранением пар и
блоков. Результаты не превращаются в автоматический рейтинг.
"""

from __future__ import annotations

import math
from typing import Any, Iterable, Optional

import numpy as np


class ComparisonError(ValueError):
    """Ошибка плана сравнения с русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)


def _clean(values: Iterable[Any]) -> list[float]:
    result = []
    for value in values:
        if value is None or isinstance(value, bool):
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(number):
            result.append(number)
    return result


def holm_adjust(p_values: Iterable[Optional[float]]) -> list[Optional[float]]:
    """Поправка Холма для семейства; порядок исходных p сохраняется."""
    values = list(p_values)
    indexed = [(float(p), index) for index, p in enumerate(values) if p is not None]
    result: list[Optional[float]] = [None] * len(values)
    if not indexed:
        return result
    indexed.sort(key=lambda item: item[0])
    m = len(indexed)
    running_max = 0.0
    for rank, (p, original_index) in enumerate(indexed):
        adjusted = min(1.0, max(0.0, p) * (m - rank))
        running_max = max(running_max, adjusted)
        result[original_index] = running_max
    return result


def _not_applicable(method: str, reason: str, *, n: Optional[dict] = None, **extra) -> dict:
    return {
        "applicable": False,
        "executed": False,
        "method": method,
        "reason": reason,
        "statistic": None,
        "p_value": None,
        "n": n or {},
        **extra,
    }


def mann_whitney(
    first: Iterable[Any],
    second: Iterable[Any],
    *,
    alternative: str = "two-sided",
    alpha: float = 0.05,
) -> dict:
    """Независимый критерий Манна — Уитни."""
    a, b = _clean(first), _clean(second)
    if len(a) < 2 or len(b) < 2:
        return _not_applicable("mann_whitney", "для независимого критерия нужно минимум по два наблюдения", n={"first": len(a), "second": len(b)})
    try:
        from scipy import stats

        result = stats.mannwhitneyu(a, b, alternative=alternative, method="auto")
    except Exception as exc:
        return _not_applicable("mann_whitney", f"критерий не выполнен: {exc}", n={"first": len(a), "second": len(b)})
    n1, n2 = len(a), len(b)
    median_diff = float(np.median(b) - np.median(a))
    u_stat = float(result.statistic)
    rank_biserial = 1.0 - 2.0 * u_stat / (n1 * n2) if n1 * n2 else None
    return {
        "applicable": True,
        "executed": True,
        "method": "mann_whitney",
        "alternative": alternative,
        "alpha": float(alpha),
        "n": {"first": n1, "second": n2},
        "statistic": u_stat,
        "p_value": float(result.pvalue),
        "effect_size": {
            "name": "rank_biserial",
            "value": rank_biserial,
            "median_difference_second_minus_first": median_diff,
        },
    }


def wilcoxon_signed_rank(
    first: Iterable[Any],
    second: Iterable[Any],
    *,
    alternative: str = "two-sided",
    alpha: float = 0.05,
    paired: bool = False,
    pair_confirmed: bool = False,
) -> dict:
    """Связанный критерий Уилкоксона для подтверждённых пар."""
    a, b = _clean(first), _clean(second)
    if len(a) != len(b):
        return _not_applicable("wilcoxon_signed_rank", "число пар в выборках не совпадает", n={"first": len(a), "second": len(b)})
    if not paired or not pair_confirmed:
        return _not_applicable(
            "wilcoxon_signed_rank",
            "пары не подтверждены: одинаковый номер повтора сам по себе не образует пару",
            n={"pairs": len(a)},
        )
    differences = [y - x for x, y in zip(a, b)]
    nonzero = [value for value in differences if abs(value) > 1e-15]
    if len(nonzero) < 2:
        return _not_applicable("wilcoxon_signed_rank", "недостаточно ненулевых парных разностей", n={"pairs": len(a)})
    try:
        from scipy import stats

        result = stats.wilcoxon(a, b, alternative=alternative, zero_method="wilcox")
    except Exception as exc:
        return _not_applicable("wilcoxon_signed_rank", f"критерий не выполнен: {exc}", n={"pairs": len(a)})
    difference_array = np.asarray(differences, dtype=float)
    median_diff = float(np.median(difference_array))
    return {
        "applicable": True,
        "executed": True,
        "method": "wilcoxon_signed_rank",
        "alternative": alternative,
        "alpha": float(alpha),
        "n": {"pairs": len(a), "non_zero_pairs": len(nonzero)},
        "statistic": float(result.statistic),
        "p_value": float(result.pvalue),
        "effect_size": {
            "name": "paired_median_difference",
            "value": median_diff,
            "paired_median_difference": median_diff,
            "median_difference_second_minus_first": median_diff,
        },
    }


def kruskal_wallis(
    groups: Iterable[Iterable[Any]],
    *,
    alpha: float = 0.05,
) -> dict:
    """Независимый критерий Краскела — Уоллиса для нескольких групп."""
    cleaned = [_clean(group) for group in groups]
    if len(cleaned) < 3 or any(len(group) < 2 for group in cleaned):
        return _not_applicable("kruskal_wallis", "нужно не менее трёх групп по два наблюдения", n={"groups": [len(g) for g in cleaned]})
    try:
        from scipy import stats

        result = stats.kruskal(*cleaned)
    except Exception as exc:
        return _not_applicable("kruskal_wallis", f"критерий не выполнен: {exc}", n={"groups": [len(g) for g in cleaned]})
    total = sum(len(group) for group in cleaned)
    h = float(result.statistic)
    epsilon_squared = h / (total * total - 1.0) if total > 1 else None
    medians = {str(index): float(np.median(group)) for index, group in enumerate(cleaned)}
    return {
        "applicable": True,
        "executed": True,
        "method": "kruskal_wallis",
        "alpha": float(alpha),
        "n": {"groups": [len(g) for g in cleaned], "total": total},
        "statistic": h,
        "p_value": float(result.pvalue),
        "effect_size": {
            "name": "epsilon_squared",
            "value": epsilon_squared,
            "group_medians": medians,
        },
    }


def friedman_test(
    blocks: Iterable[Iterable[Any]],
    *,
    alpha: float = 0.05,
    blocks_confirmed: bool = False,
) -> dict:
    """Критерий Фридмана для полных связанных блоков."""
    cleaned = [[float(v) for v in block if v is not None and math.isfinite(float(v))] for block in blocks]
    if not cleaned:
        return _not_applicable("friedman", "блоки не переданы", n={"blocks": 0})
    widths = {len(block) for block in cleaned}
    if len(widths) != 1 or next(iter(widths)) < 3:
        return _not_applicable("friedman", "требуются полные блоки одинаковой ширины не менее трёх", n={"blocks": len(cleaned)})
    if len(cleaned) < 2:
        return _not_applicable("friedman", "нужно минимум два полных блока", n={"blocks": len(cleaned)})
    if not blocks_confirmed:
        return _not_applicable(
            "friedman",
            "блоки не подтверждены: одинаковый повтор не образует полный блок",
            n={"blocks": len(cleaned)},
        )
    try:
        from scipy import stats

        result = stats.friedmanchisquare(*[np.asarray(col, dtype=float) for col in zip(*cleaned)])
    except Exception as exc:
        return _not_applicable("friedman", f"критерий не выполнен: {exc}", n={"blocks": len(cleaned)})
    chi2 = float(result.statistic)
    k = next(iter(widths))
    n_blocks = len(cleaned)
    kendall_w = chi2 / (n_blocks * (k - 1)) if n_blocks > 0 and k > 1 else None
    return {
        "applicable": True,
        "executed": True,
        "method": "friedman",
        "alpha": float(alpha),
        "n": {"blocks": n_blocks, "treatments": k},
        "statistic": chi2,
        "p_value": float(result.pvalue),
        "effect_size": {
            "name": "kendall_w",
            "value": kendall_w,
        },
    }


def shapiro_wilk(values: Iterable[Any], *, alpha: float = 0.05) -> dict:
    """Диагностика нормальности Шапиро — Уилка."""
    data = _clean(values)
    if len(data) < 3:
        return _not_applicable("shapiro_wilk", "для диагностики Шапиро — Уилка нужно минимум три наблюдения", n={"n": len(data)})
    try:
        from scipy import stats

        result = stats.shapiro(data)
    except Exception as exc:
        return _not_applicable("shapiro_wilk", f"диагностика не выполнена: {exc}", n={"n": len(data)})
    return {
        "applicable": True,
        "executed": True,
        "method": "shapiro_wilk",
        "alpha": float(alpha),
        "n": {"n": len(data)},
        "statistic": float(result.statistic),
        "p_value": float(result.pvalue),
        "normal_at_alpha": bool(float(result.pvalue) > float(alpha)),
    }


def _statistic(values: np.ndarray, kind: str) -> float:
    if kind == "median":
        return float(np.median(values))
    if kind == "difference_medians":
        return float(np.median(values))
    return float(np.mean(values))


def bootstrap_interval(
    values: Optional[Iterable[Any]] = None,
    *,
    statistic: str = "mean",
    resamples: int = 2000,
    confidence: float = 0.95,
    seed: int = 12345,
    pairs: Optional[list[tuple[float, float]]] = None,
    blocks: Optional[list[list[float]]] = None,
) -> dict:
    """Бутстреп 95% для среднего, медианы или контраста с сохранением блоков."""
    rng = np.random.default_rng(int(seed))
    samples = max(1, int(resamples))
    if blocks is not None:
        # Блоки — список наблюдений внутри блока; пересэмплируем блоки целиком.
        parsed_blocks = [
            [float(v) for v in block if v is not None and math.isfinite(float(v))]
            for block in blocks
        ]
        parsed_blocks = [block for block in parsed_blocks if block]
        if len(parsed_blocks) < 2:
            return {"available": False, "reason": "недостаточно блоков для бутстрепа", "seed": int(seed), "resamples": samples}
        width = len(parsed_blocks[0])
        if any(len(block) != width for block in parsed_blocks):
            return {"available": False, "reason": "блоки неполные и разной ширины", "seed": int(seed), "resamples": samples}
        stats_values = []
        for _ in range(samples):
            chosen = rng.integers(0, len(parsed_blocks), size=len(parsed_blocks))
            matrix = np.asarray([parsed_blocks[i] for i in chosen], dtype=float)
            column_medians = np.median(matrix, axis=0)
            if statistic == "median":
                stats_values.append(float(np.median(column_medians)))
            elif statistic == "contrast":
                stats_values.append(float(column_medians[-1] - column_medians[0]))
            else:
                stats_values.append(float(np.mean(matrix)))
        point = _block_statistic(parsed_blocks, statistic)
        alpha = (1.0 - float(confidence)) / 2.0
        return {
            "available": True,
            "method": "бутстреп с сохранением блоков",
            "statistic": statistic,
            "estimate": point,
            "lower": float(np.quantile(stats_values, alpha)),
            "upper": float(np.quantile(stats_values, 1.0 - alpha)),
            "confidence": float(confidence),
            "resamples": samples,
            "seed": int(seed),
            "preserves_blocks": True,
        }
    if pairs is not None:
        parsed_pairs = [
            (float(a), float(b)) for a, b in pairs
            if a is not None and b is not None and math.isfinite(float(a)) and math.isfinite(float(b))
        ]
        if len(parsed_pairs) < 2:
            return {"available": False, "reason": "недостаточно подтверждённых пар для бутстрепа", "seed": int(seed), "resamples": samples}
        array = np.asarray(parsed_pairs, dtype=float)
        stats_values = []
        for _ in range(samples):
            chosen = rng.integers(0, len(parsed_pairs), size=len(parsed_pairs))
            sample = array[chosen]
            if statistic == "median":
                stats_values.append(float(np.median(sample[:, 1] - sample[:, 0])))
            elif statistic == "contrast":
                stats_values.append(float(np.median(sample[:, 1] - sample[:, 0])))
            else:
                stats_values.append(float(np.mean(sample[:, 1] - sample[:, 0])))
        differences = array[:, 1] - array[:, 0]
        if statistic == "mean":
            estimate = float(np.mean(differences))
        else:
            estimate = float(np.median(differences))
        alpha = (1.0 - float(confidence)) / 2.0
        return {
            "available": True,
            "method": "парный бутстреп с сохранением структуры пар",
            "statistic": statistic,
            "estimate": estimate,
            "lower": float(np.quantile(stats_values, alpha)),
            "upper": float(np.quantile(stats_values, 1.0 - alpha)),
            "confidence": float(confidence),
            "resamples": samples,
            "seed": int(seed),
            "n_pairs": len(parsed_pairs),
            "preserves_pairs": True,
        }
    data = _clean(values or [])
    if not data:
        return {"available": False, "reason": "нет наблюдений для бутстрепа", "seed": int(seed), "resamples": samples}
    array = np.asarray(data, dtype=float)
    if statistic == "median":
        estimate = float(np.median(array))
    elif statistic == "contrast":
        estimate = float(np.median(array))
    else:
        estimate = float(np.mean(array))
    stats_values = []
    for _ in range(samples):
        chosen = rng.integers(0, len(array), size=len(array))
        sample = array[chosen]
        if statistic == "median":
            stats_values.append(float(np.median(sample)))
        elif statistic == "contrast":
            stats_values.append(float(np.median(sample)))
        else:
            stats_values.append(float(np.mean(sample)))
    alpha = (1.0 - float(confidence)) / 2.0
    return {
        "available": True,
        "method": "простой бутстреп",
        "statistic": statistic,
        "estimate": estimate,
        "lower": float(np.quantile(stats_values, alpha)),
        "upper": float(np.quantile(stats_values, 1.0 - alpha)),
        "confidence": float(confidence),
        "resamples": samples,
        "seed": int(seed),
        "n": len(data),
    }


def _block_statistic(blocks: list[list[float]], kind: str) -> float:
    matrix = np.asarray(blocks, dtype=float)
    column_medians = np.median(matrix, axis=0)
    if kind == "contrast":
        return float(column_medians[-1] - column_medians[0])
    if kind == "median":
        return float(np.median(column_medians))
    return float(np.mean(matrix))


def _paired_values(samples: dict) -> tuple[list[float], list[float], bool]:
    """Извлекает пары по явно подтверждённым ключам, а не по одному номеру повтора."""
    first = dict(samples.get("first") or {})
    second = dict(samples.get("second") or {})
    confirmed = bool(samples.get("pair_confirmed")) and set(samples.get("confirmed_pair_ids") or first.keys()) == set(first.keys())
    keys = []
    for key in first:
        if key in second:
            if samples.get("confirmed_pair_ids") and key not in set(samples["confirmed_pair_ids"]):
                continue
            keys.append(key)
    if not confirmed:
        return [], [], False
    a = [first[key] for key in keys]
    b = [second[key] for key in keys]
    return a, b, True


def plan_comparisons(
    groups: dict[str, dict],
    tests: list[dict],
    *,
    family_id: str = "default",
    alpha: float = 0.05,
    bootstrap_resamples: int = 2000,
    seed: int = 12345,
) -> dict:
    """Строит и выполняет план сравнений с поправкой Холма внутри семейства.

    ``groups`` содержит группы с ключами ``values``, ``run_ids``,
    ``confirmed`` и условиями. ``tests`` перечисляет метод, группы, альтернативу
    и, для связанных методов, подтверждение пар/блоков.
    """
    results = []
    for spec in tests:
        method = str(spec.get("method") or "").lower()
        names = list(spec.get("groups") or [])
        alternative = str(spec.get("alternative") or "two-sided")
        entry = {
            "method": method,
            "alternative": alternative,
            "groups": names,
            "family_id": str(family_id),
            "alpha": float(alpha),
            "p_raw": None,
            "p_adjusted": None,
            "applicable": False,
            "executed": False,
            "reason": "",
        }
        if method in ("mann_whitney", "wilcoxon_signed_rank"):
            if len(names) != 2 or any(name not in groups for name in names):
                entry["reason"] = "нужно указать две существующие группы"
                results.append(entry)
                continue
            first, second = groups[names[0]], groups[names[1]]
            if method == "mann_whitney":
                outcome = mann_whitney(
                    first.get("values", []), second.get("values", []),
                    alternative=alternative, alpha=alpha,
                )
            else:
                first_map = first.get("by_id") or {}
                second_map = second.get("by_id") or {}
                shared_ids = sorted(set(first_map) & set(second_map))
                confirmed_ids = set(spec.get("confirmed_pair_ids") or shared_ids)
                pair_confirmed = bool(spec.get("pair_confirmed")) and set(spec.get("confirmed_pair_ids") or shared_ids) == set(shared_ids)
                a = [first_map[key] for key in shared_ids if key in confirmed_ids]
                b = [second_map[key] for key in shared_ids if key in confirmed_ids]
                outcome = wilcoxon_signed_rank(
                    a, b, alternative=alternative, alpha=alpha,
                    paired=pair_confirmed, pair_confirmed=pair_confirmed,
                )
                outcome["n"]["pairs"] = len(a)
            entry.update(outcome)
        elif method == "kruskal_wallis":
            if len(names) < 3 or any(name not in groups for name in names):
                entry["reason"] = "нужно указать минимум три существующие группы"
                results.append(entry)
                continue
            outcome = kruskal_wallis([groups[name].get("values", []) for name in names], alpha=alpha)
            entry.update(outcome)
        elif method == "friedman":
            if not names or any(name not in groups for name in names):
                entry["reason"] = "нужно указать существующие группы блоков"
                results.append(entry)
                continue
            by_id = [groups[name].get("by_id") or {} for name in names]
            common = sorted(set.intersection(*(set(item) for item in by_id))) if by_id else []
            confirmed_blocks = set(spec.get("confirmed_block_ids") or common)
            common = [key for key in common if key in confirmed_blocks]
            blocks = [[by_id[column][key] for column in range(len(names))] for key in common]
            outcome = friedman_test(
                blocks,
                alpha=alpha,
                blocks_confirmed=bool(spec.get("blocks_confirmed")) and len(blocks) >= 2,
            )
            entry.update(outcome)
        elif method == "shapiro_wilk":
            if len(names) != 1 or names[0] not in groups:
                entry["reason"] = "нужно указать одну существующую группу"
                results.append(entry)
                continue
            outcome = shapiro_wilk(groups[names[0]].get("values", []), alpha=alpha)
            entry.update(outcome)
        else:
            entry["reason"] = f"неизвестный критерий '{method}'"
            results.append(entry)
            continue
        entry["p_raw"] = entry.get("p_value")
        entry["p_adjusted"] = entry.get("p_value")
        results.append(entry)
    # Поправка Холма только по выполненным тестам семейства.
    family_indices = [index for index, item in enumerate(results) if item.get("executed")]
    adjusted = holm_adjust([results[index]["p_value"] for index in family_indices])
    for offset, index in enumerate(family_indices):
        results[index]["p_adjusted"] = adjusted[offset]
    # Эффект-размер и бутстреп для контрастов.
    for index, spec in enumerate(tests):
        entry = results[index]
        if not entry.get("executed"):
            continue
        method = entry["method"]
        names = list(entry.get("groups") or [])
        bootstrap_spec = spec.get("bootstrap") or {"statistic": "mean", "resamples": bootstrap_resamples, "seed": seed}
        if method in ("mann_whitney", "wilcoxon_signed_rank") and len(names) == 2 and all(name in groups for name in names):
            first, second = groups[names[0]], groups[names[1]]
            if method == "wilcoxon_signed_rank":
                first_map = first.get("by_id") or {}
                second_map = second.get("by_id") or {}
                common = sorted(set(first_map) & set(second_map))
                pairs = [(first_map[key], second_map[key]) for key in common]
                entry["bootstrap"] = bootstrap_interval(
                    statistic="median",
                    resamples=int(bootstrap_spec.get("resamples", bootstrap_resamples)),
                    seed=int(bootstrap_spec.get("seed", seed)),
                    pairs=pairs,
                )
            else:
                a = _clean(first.get("values", []))
                b = _clean(second.get("values", []))
                entry["bootstrap"] = bootstrap_interval(
                    a,
                    statistic=str(bootstrap_spec.get("statistic", "median")),
                    resamples=int(bootstrap_spec.get("resamples", bootstrap_resamples)),
                    seed=int(bootstrap_spec.get("seed", seed)),
                )
                entry["bootstrap"]["second_group"] = bootstrap_interval(
                    b,
                    statistic=str(bootstrap_spec.get("statistic", "median")),
                    resamples=int(bootstrap_spec.get("resamples", bootstrap_resamples)),
                    seed=int(bootstrap_spec.get("seed", seed)) + 1,
                )
        elif method == "friedman" and names:
            by_id = [groups[name].get("by_id") or {} for name in names]
            common = sorted(set.intersection(*(set(item) for item in by_id)))
            blocks = [[by_id[column][key] for column in range(len(names))] for key in common]
            entry["bootstrap"] = bootstrap_interval(
                statistic="contrast",
                resamples=int(bootstrap_spec.get("resamples", bootstrap_resamples)),
                seed=int(bootstrap_spec.get("seed", seed)),
                blocks=blocks,
            )
    return {
        "family_id": str(family_id),
        "alpha": float(alpha),
        "method": "five tests with Holm correction and bootstrap",
        "tests": results,
        "family_size": len(family_indices),
        "p_adjustment": "Holm внутри заранее заданного семейства",
        "not_a_ranking": True,
        "notes": "результат сравнения не формирует автоматический рейтинг алгоритмов",
    }


__all__ = [
    "ComparisonError",
    "holm_adjust",
    "mann_whitney",
    "wilcoxon_signed_rank",
    "kruskal_wallis",
    "friedman_test",
    "shapiro_wilk",
    "bootstrap_interval",
    "plan_comparisons",
]
