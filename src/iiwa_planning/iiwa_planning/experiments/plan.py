"""Подготовка эксперимента: раскрытие вариантов, отпечаток и разбиение.

``prepare`` не вызывает MoveIt и не планирует движение. Он проверяет формы
запроса, применяет каталог параметров, раскрывает список наборов или сетку,
оценивает квоты до материализации и строит детерминированный план серий.
"""

from __future__ import annotations

import copy
import itertools
import math
import time
from typing import Any, Callable, Optional

from .contracts import (
    Case,
    ExperimentError,
    ExperimentRequest,
    PreparedPlan,
    Variant,
    canonical_json,
    make_id,
    sha256_value,
)
from .parameters import catalog, resolve_parameters


DEFAULT_PREPARE_TTL_S = 900.0
DEFAULT_MAX_RUNS = 64
DEFAULT_MAX_REPEATS = 20


def _profile_value(profile: Any, key: str, default: Any = None) -> Any:
    """Читает значение профиля из плоского или вложенного словаря."""
    if profile is None:
        return default
    if isinstance(profile, dict):
        if key in profile:
            return profile[key]
        benchmark = profile.get("benchmark")
        if isinstance(benchmark, dict) and key in benchmark:
            return benchmark[key]
        return default
    if hasattr(profile, key):
        return getattr(profile, key)
    return default


def _normalize_profile(profile: Any) -> dict:
    """Приводит профиль к словарю с лимитами и сроками."""
    if profile is None:
        return {}
    if isinstance(profile, dict):
        data = copy.deepcopy(profile.get("benchmark", {}))
        if isinstance(profile.get("experiments"), dict):
            data.update(copy.deepcopy(profile["experiments"]))
        for key, value in profile.items():
            if key not in ("benchmark", "experiments"):
                data.setdefault(key, value)
    else:
        data = {key: getattr(profile, key) for key in dir(profile) if not key.startswith("_") and not callable(getattr(profile, key))}
    return data


def _registry_entry(registry: Any, pipeline: str, planner_id: str) -> dict:
    """Находит запись реестра адаптеров для пары."""
    key = f"{pipeline}/{planner_id}"
    if registry is None:
        return {}
    if isinstance(registry, dict):
        if key in registry:
            value = registry[key]
            return value if isinstance(value, dict) else {"adapter": value}
        planners = registry.get("planners")
        if isinstance(planners, dict) and key in planners:
            value = planners[key]
            return value if isinstance(value, dict) else {"adapter": value}
        return {}
    if hasattr(registry, "get"):
        try:
            value = registry.get(key)
        except Exception:
            value = None
        if isinstance(value, dict):
            return value
    return {}


def _planner_version(registry: Any, pipeline: str, planner_id: str) -> Optional[str]:
    """Возвращает версию плагина из реестра, если она известна."""
    entry = _registry_entry(registry, pipeline, planner_id)
    for key in ("version", "plugin_version"):
        if entry.get(key):
            return str(entry[key])
    versions = entry.get("versions")
    if isinstance(versions, list) and versions:
        return str(versions[-1])
    return None


def _scene_lookup(snapshots: Any, case: Case) -> dict:
    """Находит снимок сцены для задачи по версии или текущий снимок."""
    requested = case.expected_scene_version
    if snapshots is None:
        if requested:
            raise ExperimentError(
                "SNAPSHOT_NOT_FOUND",
                f"Запрошенная версия сцены '{requested}' недоступна: снимки не переданы",
                "scene_version",
            )
        return {}
    if hasattr(snapshots, "get_version"):
        snapshot = snapshots.get_version(requested) if requested else snapshots.current()
        return copy.deepcopy(snapshot) if snapshot is not None else {}
    if isinstance(snapshots, dict):
        if requested:
            for key in (requested, f"version:{requested}"):
                if key in snapshots:
                    return copy.deepcopy(snapshots[key])
            versions = snapshots.get("versions")
            if isinstance(versions, dict) and requested in versions:
                return copy.deepcopy(versions[requested])
            raise ExperimentError(
                "SNAPSHOT_NOT_FOUND",
                f"Запрошенная версия сцены '{requested}' отсутствует в библиотеке",
                "expected_scene_version",
            )
        for key in ("current", "live", "scene", "snapshot"):
            value = snapshots.get(key)
            if isinstance(value, dict):
                return copy.deepcopy(value)
        if "scene_sha256" in snapshots or "version" in snapshots or "revision" in snapshots:
            return copy.deepcopy(snapshots)
        for value in snapshots.values():
            if isinstance(value, dict) and (
                "scene" in value or "checksum" in value
                or "snapshot_id" in value or "version" in value
            ):
                return copy.deepcopy(value)
        return {}
    raise ExperimentError(
        "INVALID_SNAPSHOTS",
        "Хранилище снимков должно поддерживать поиск по версии сцены",
        "snapshots",
    )


def _split_parameters(
    parameters: dict,
    pairs: list[tuple[str, str]],
    *,
    registry: Any,
) -> tuple[dict, dict[str, dict]]:
    """Разделяет общие параметры и параметры, адресованные паре алгоритмов."""
    common: dict = {}
    addressed: dict[str, dict] = {f"{p}/{q}": {} for p, q in pairs}
    if not isinstance(parameters, dict):
        raise ExperimentError("INVALID_PARAMETERS", "parameters должно быть объектом", "parameters")
    nested_pairs = set(addressed)
    for key, value in parameters.items():
        if key in ("common", "planners") and isinstance(value, dict):
            if key == "common":
                common.update(copy.deepcopy(value))
            else:
                for pair_key, pair_value in value.items():
                    if pair_key not in addressed:
                        raise ExperimentError(
                            "UNKNOWN_PLANNER_PARAMETER_TARGET",
                            f"Параметры адресованы неизвестному планировщику '{pair_key}'",
                            f"parameters.planners.{pair_key}",
                        )
                    if not isinstance(pair_value, dict):
                        raise ExperimentError(
                            "INVALID_PARAMETERS",
                            f"Параметры планировщика '{pair_key}' должны быть объектом",
                            f"parameters.planners.{pair_key}",
                        )
                    addressed[pair_key].update(copy.deepcopy(pair_value))
            continue
        if key in nested_pairs and isinstance(value, dict):
            addressed[key].update(copy.deepcopy(value))
            continue
        # Плоское поле считается общим, если его понимают все выбранные пары
        # либо это общий параметр запроса. Иначе оно должно быть адресовано паре.
        owners = []
        for pipeline, planner_id in pairs:
            spec = catalog(pipeline, planner_id, _planner_version(registry, pipeline, planner_id)).get("parameters", {})
            if key in spec:
                owners.append(f"{pipeline}/{planner_id}")
        if len(owners) == len(pairs) or not owners:
            common[key] = copy.deepcopy(value)
        else:
            raise ExperimentError(
                "PARAMETER_TARGET_REQUIRED",
                f"Параметр '{key}' относится не ко всем выбранным планировщикам; "
                f"укажите его для пары {', '.join(owners)}",
                f"parameters.{key}",
            )
    return common, addressed


def _flatten_grid(grid: dict, pairs: list[tuple[str, str]], registry: Any) -> tuple[dict[str, list], dict[str, dict[str, list]]]:
    """Разделяет сетку на общие оси и оси, адресованные планировщикам."""
    if not isinstance(grid, dict) or not grid:
        raise ExperimentError("EMPTY_GRID", "Сетка grid должна содержать хотя бы одну ось", "grid")
    common: dict[str, list] = {}
    addressed: dict[str, dict[str, list]] = {f"{p}/{q}": {} for p, q in pairs}
    pair_keys = set(addressed)
    for key, values in grid.items():
        if key == "common" and isinstance(values, dict):
            for factor, axis in values.items():
                common[factor] = _grid_axis(axis, f"grid.common.{factor}")
            continue
        if key == "planners" and isinstance(values, dict):
            for pair_key, axes in values.items():
                if pair_key not in pair_keys:
                    raise ExperimentError(
                        "UNKNOWN_PLANNER_GRID_TARGET",
                        f"Ось сетки адресована неизвестному планировщику '{pair_key}'",
                        f"grid.planners.{pair_key}",
                    )
                if not isinstance(axes, dict):
                    raise ExperimentError(
                        "INVALID_GRID",
                        f"Оси сетки планировщика '{pair_key}' должны быть объектом",
                        f"grid.planners.{pair_key}",
                    )
                for factor, axis in axes.items():
                    addressed[pair_key][factor] = _grid_axis(axis, f"grid.planners.{pair_key}.{factor}")
            continue
        if key in pair_keys and isinstance(values, dict):
            for factor, axis in values.items():
                addressed[key][factor] = _grid_axis(axis, f"grid.{key}.{factor}")
            continue
        # Ключ вида "pair.parameter".
        owner = None
        for pair in pair_keys:
            if key.startswith(pair + "."):
                owner = pair
                factor = key[len(pair) + 1:]
                break
        if owner is not None:
            addressed[owner][factor] = _grid_axis(values, f"grid.{key}")
            continue
        common[key] = _grid_axis(values, f"grid.{key}")
    return common, addressed


def _grid_axis(values: Any, field_name: str) -> list:
    """Проверяет ось сетки: непустой список без дублей после канонизации."""
    if not isinstance(values, list) or not values:
        raise ExperimentError("EMPTY_GRID_AXIS", f"Ось сетки '{field_name}' пуста", field_name)
    result = []
    seen = set()
    for value in values:
        marker = canonical_json(value)
        if marker in seen:
            raise ExperimentError(
                "DUPLICATE_GRID_VALUE",
                f"Ось сетки '{field_name}' содержит повторяющееся значение {value!r}",
                field_name,
            )
        seen.add(marker)
        result.append(copy.deepcopy(value))
    return result


def _grid_combinations(axes: dict[str, list]) -> list[dict]:
    """Декартово произведение осей в детерминированном порядке."""
    if not axes:
        return [{}]
    names = list(axes.keys())
    result = []
    for values in itertools.product(*(axes[name] for name in names)):
        result.append({name: value for name, value in zip(names, values)})
    return result


def _normalize_variants(variants: list[dict], pairs: list[tuple[str, str]]) -> list[dict]:
    """Разбирает явный список наборов и адресацию к планировщику."""
    if not isinstance(variants, list) or not variants:
        raise ExperimentError("EMPTY_VARIANTS", "Список variants должен быть непустым", "variants")
    pair_keys = {f"{p}/{q}": (p, q) for p, q in pairs}
    result = []
    for index, item in enumerate(variants):
        if not isinstance(item, dict):
            raise ExperimentError("INVALID_VARIANTS", f"Вариант {index} должен быть объектом", f"variants[{index}]")
        payload = copy.deepcopy(item)
        target_key = None
        pipeline = payload.pop("pipeline", None)
        planner_id = payload.pop("planner_id", payload.pop("planner", None))
        if pipeline is not None or planner_id is not None:
            if not pipeline or not planner_id:
                raise ExperimentError(
                    "INVALID_VARIANTS",
                    f"В варианте {index} необходимо указать и pipeline, и planner_id",
                    f"variants[{index}]",
                )
            target_key = f"{pipeline}/{planner_id}"
            if target_key not in pair_keys:
                raise ExperimentError(
                    "UNKNOWN_PLANNER_VARIANT_TARGET",
                    f"Вариант {index} адресован не выбранному планировщику '{target_key}'",
                    f"variants[{index}]",
                )
        parameters = payload.pop("parameters", payload.pop("factors", None))
        payload.pop("variant_id", None)
        payload.pop("fingerprint", None)
        if parameters is None:
            parameters = payload
        elif isinstance(parameters, dict) and payload:
            # Допускаем и плоские параметры рядом с parameters только без дублей.
            overlap = set(parameters) & set(payload)
            if overlap:
                raise ExperimentError(
                    "DUPLICATE_VARIANT_FIELD",
                    f"Поля варианта {index} заданы дважды: {', '.join(sorted(overlap))}",
                    f"variants[{index}]",
                )
            merged = copy.deepcopy(payload)
            merged.update(copy.deepcopy(parameters))
            parameters = merged
        if not isinstance(parameters, dict):
            raise ExperimentError(
                "INVALID_VARIANTS",
                f"Параметры варианта {index} должны быть объектом",
                f"variants[{index}].parameters",
            )
        result.append({"target": target_key, "parameters": parameters})
    return result


def _expand_variant_parameters(
    pair: tuple[str, str],
    common: dict,
    addressed: dict[str, dict],
    variant: Optional[dict],
    grid_combinations: list[dict],
    registry: Any,
) -> list[dict]:
    """Строит сырые наборы параметров для одной пары без чужих осей."""
    key = f"{pair[0]}/{pair[1]}"
    base = copy.deepcopy(common)
    base.update(copy.deepcopy(addressed.get(key, {})))
    result = []
    if variant is not None:
        target = variant.get("target")
        if target is None or target == key:
            params = copy.deepcopy(base)
            params.update(copy.deepcopy(variant.get("parameters", {})))
            result.append(params)
    else:
        for combination in grid_combinations:
            params = copy.deepcopy(base)
            params.update(copy.deepcopy(combination))
            result.append(params)
    return result


def _expand_grid_for_pair(
    pair: tuple[str, str],
    common_grid: dict[str, list],
    addressed_grid: dict[str, dict[str, list]],
    registry: Any,
) -> list[dict]:
    """Оставляет в сетке только оси, применимые к данной паре."""
    key = f"{pair[0]}/{pair[1]}"
    axes = copy.deepcopy(common_grid)
    axes.update(copy.deepcopy(addressed_grid.get(key, {})))
    info = catalog(pair[0], pair[1], _planner_version(registry, pair[0], pair[1]))
    supported = info.get("parameters", {})
    applicable: dict[str, list] = {}
    version = _planner_version(registry, pair[0], pair[1])
    for factor, values in axes.items():
        if factor in supported:
            spec = supported[factor]
            if not spec.get("supported", False):
                # Проверяем, была ли ось адресована именно этой паре.
                if factor in addressed_grid.get(key, {}):
                    raise ExperimentError(
                        "UNSUPPORTED_PARAMETER",
                        f"Ось '{factor}' не поддерживается для '{key}': {spec.get('support_reason', '')}",
                        f"grid.{factor}",
                    )
                continue
            applicable[factor] = values
        elif factor in common_grid and factor in {
            "velocity_scaling", "acceleration_scaling", "planning_budget_s",
            "planning_time_s", "timeout_s", "planning_attempts",
            "discretization_step_s", "path_tolerance_rad", "seed",
        }:
            applicable[factor] = values
        elif factor in addressed_grid.get(key, {}):
            raise ExperimentError(
                "UNKNOWN_PARAMETER",
                f"Параметр '{factor}' отсутствует в каталоге '{key}'",
                f"grid.{factor}",
            )
        # Общая ось чужого плагина не размножает данную пару и не включается в неё.
        _ = version
    return _grid_combinations(applicable)


def _resolve_variant(
    pair: tuple[str, str],
    raw_parameters: dict,
    *,
    profile: dict,
    registry: Any,
) -> Variant:
    """Проверяет параметры пары и формирует стабильный вариант."""
    version = _planner_version(registry, pair[0], pair[1])
    resolved = resolve_parameters(
        pair[0], pair[1], version, raw_parameters, profile=profile, strict=True
    )
    from .parameters import verify_parameters

    verify_parameters(resolved, observed=None, strict=True)
    effective = {
        key: value
        for key, value in resolved["effective"].items()
        if value is not None
    }
    identity = {
        "pipeline": pair[0],
        "planner_id": pair[1],
        "plugin_version": version or "",
        "parameters": effective,
        "adapter": _registry_entry(registry, pair[0], pair[1]).get("adapter", "parameter_catalog"),
    }
    fingerprint = sha256_value(identity)
    variant_id = "var_" + fingerprint[:12]
    return Variant(
        variant_id=variant_id,
        pipeline=pair[0],
        planner_id=pair[1],
        factors=copy.deepcopy(raw_parameters),
        parameters=copy.deepcopy(resolved),
        fingerprint=fingerprint,
    )


def _conditions_signature(case: Case, variant: Variant, scene: dict) -> dict:
    """Общие условия серии: сцена, задача, бюджет, таймаут и масштабы."""
    effective = variant.parameters.get("effective", {})
    return {
        "operation_id": case.operation_id,
        "case_id": case.case_id,
        "case": case.canonical(),
        "scene": {
            "version": scene.get("version") or scene.get("snapshot_id") or case.expected_scene_version,
            "revision": scene.get("revision", case.expected_revision),
            "epoch": scene.get("epoch", case.expected_epoch),
            "sha256": scene.get("scene_sha256") or scene.get("sha256") or scene.get("checksum"),
        },
        "group_name": case.group_name,
        "pose_link": case.pose_link,
        "common_conditions": {
            key: effective.get(key)
            for key in (
                "velocity_scaling",
                "acceleration_scaling",
                "planning_budget_s",
                "planning_time_s",
                "timeout_s",
                "discretization_step_s",
                "path_tolerance_rad",
            )
        },
    }


def _partition_series(
    slots: list[dict],
    *,
    max_repeats: int,
    max_runs: int,
) -> list[dict]:
    """Делит слоты на серии с ограничениями повторов и общего числа запусков."""
    if max_repeats <= 0 or max_runs <= 0:
        raise ExperimentError("INVALID_QUOTA", "Лимиты max_repeats и max_runs должны быть положительными")
    grouped: dict[str, list[dict]] = {}
    order: list[str] = []
    for slot in slots:
        key = str(slot["conditions_key"])
        if key not in grouped:
            grouped[key] = []
            order.append(key)
        grouped[key].append(slot)
    series: list[dict] = []
    for key in order:
        group = grouped[key]
        # Чередуем варианты в пределах повтора, чтобы серия содержала
        # сопоставимые алгоритмы, а затем режем по max_repeats и max_runs.
        by_variant: dict[str, list[dict]] = {}
        variant_order: list[str] = []
        for slot in sorted(group, key=lambda item: (int(item["repeat"]), int(item["order"]))):
            vid = str(slot["variant_id"])
            if vid not in by_variant:
                by_variant[vid] = []
                variant_order.append(vid)
            by_variant[vid].append(slot)
        interleaved: list[dict] = []
        max_repeat = max((len(items) for items in by_variant.values()), default=0)
        for repeat_index in range(max_repeat):
            for vid in variant_order:
                items = by_variant[vid]
                if repeat_index < len(items):
                    interleaved.append(items[repeat_index])
        current: list[dict] = []
        counts: dict[str, int] = {}
        for slot in interleaved:
            vid = str(slot["variant_id"])
            would_exceed_repeat = counts.get(vid, 0) >= max_repeats
            would_exceed_runs = len(current) >= max_runs
            varying_common = False
            if current:
                # Смена общих условий в одном блоке не допускается.
                base_sig = current[0]["condition_signature"]
                if slot["condition_signature"] != base_sig:
                    varying_common = True
            if current and (would_exceed_repeat or would_exceed_runs or varying_common):
                series.append(_make_series_plan(len(series), current))
                current = []
                counts = {}
            current.append(slot)
            counts[vid] = counts.get(vid, 0) + 1
        if current:
            series.append(_make_series_plan(len(series), current))
    return series


def _make_series_plan(index: int, slots: list[dict]) -> dict:
    """Формирует описание серии из назначенных слотов."""
    first = slots[0]
    return {
        "series_index": int(index),
        "series_id": f"series_plan_{index + 1}",
        "conditions": copy.deepcopy(first["condition_signature"]),
        "slot_ids": [str(slot["slot_id"]) for slot in slots],
        "attempts": len(slots),
        "variants": sorted({str(slot["variant_id"]) for slot in slots}),
    }


def _build_differences(parent: Optional[dict], payload: dict) -> list[dict]:
    """Возвращает перечень отличий раскрытых условий от родителя."""
    if not parent:
        return []
    result: list[dict] = []

    def walk(prefix: str, old: Any, new: Any) -> None:
        if isinstance(old, dict) and isinstance(new, dict):
            for key in sorted(set(old) | set(new)):
                path = f"{prefix}.{key}" if prefix else str(key)
                if key not in old:
                    result.append({"path": path, "parent": None, "child": copy.deepcopy(new[key]), "kind": "added"})
                elif key not in new:
                    result.append({"path": path, "parent": copy.deepcopy(old[key]), "child": None, "kind": "removed"})
                else:
                    walk(path, old[key], new[key])
            return
        if isinstance(old, list) and isinstance(new, list):
            try:
                old_cmp = sorted(canonical_json(item) for item in old)
                new_cmp = sorted(canonical_json(item) for item in new)
            except Exception:
                old_cmp, new_cmp = old, new
            if old_cmp != new_cmp:
                result.append({"path": prefix, "parent": copy.deepcopy(old), "child": copy.deepcopy(new), "kind": "changed"})
            return
        if old != new:
            result.append({"path": prefix, "parent": copy.deepcopy(old), "child": copy.deepcopy(new), "kind": "changed"})

    walk("", parent, payload)
    return result


def prepare(
    request: ExperimentRequest | dict,
    profile: Any,
    snapshots: Any,
    registry: Any = None,
    *,
    now: Optional[float] = None,
    parent: Optional[dict] = None,
    ttl_s: Optional[float] = None,
) -> PreparedPlan:
    """Подготавливает план без вызова планировщика и записи в архив.

    Проверяет явную пару алгоритмов, формы цели, параметры и квоты до
    материализации слотов. Отпечаток одинаков при перестановке ключей и
    меняется при изменении сцены, задачи или условий.
    """
    parsed = request if isinstance(request, ExperimentRequest) else ExperimentRequest.from_dict(request)
    profile_data = _normalize_profile(profile)
    pairs: list[tuple[str, str]] = []
    for item in parsed.planners:
        pipeline, planner_id = item.split("/", 1)
        pairs.append((pipeline, planner_id))

    # Квота оценивается до полного раскрытия и материализации.
    quota = {
        "max_repeats": int(_profile_value(profile_data, "max_repeats", DEFAULT_MAX_REPEATS) or DEFAULT_MAX_REPEATS),
        "max_runs": int(_profile_value(profile_data, "max_runs", DEFAULT_MAX_RUNS) or DEFAULT_MAX_RUNS),
        "max_total_runs": int(_profile_value(profile_data, "max_total_runs", 0) or 0),
    }
    grid_common: dict[str, list] = {}
    grid_addressed: dict[str, dict[str, list]] = {}
    explicit_variants: Optional[list[dict]] = None
    if parsed.variants is not None:
        explicit_variants = _normalize_variants(parsed.variants, pairs)
        estimate_variants = max(1, len(explicit_variants))
        # При вариантах, адресованных разным парам, оценка сверху достаточна
        # для проверки квоты до раскрытия параметров.
        upper_variants = sum(
            1 for variant in explicit_variants
            if variant["target"] is None
        ) * len(pairs) + sum(
            1 for variant in explicit_variants if variant["target"] is not None
        )
        estimate_variants = upper_variants
    elif parsed.grid is not None:
        grid_common, grid_addressed = _flatten_grid(parsed.grid, pairs, registry)
        product = 1
        for value in grid_common.values():
            product *= len(value)
        for axes in grid_addressed.values():
            local_product = 1
            for value in axes.values():
                local_product *= len(value)
            product = max(product, product * local_product)
        estimate_variants = max(1, product) * len(pairs)
    else:
        estimate_variants = len(pairs)
    estimated_total = len(parsed.cases) * estimate_variants * parsed.repeats
    if quota["max_total_runs"] > 0 and estimated_total > quota["max_total_runs"]:
        raise ExperimentError(
            "QUOTA_EXCEEDED",
            f"Оценка числа попыток {estimated_total} превышает квоту {quota['max_total_runs']}",
            "repeats",
        )
    explicit_quota = parsed.parameters.get("quota") if isinstance(parsed.parameters, dict) else None
    if isinstance(explicit_quota, dict) and explicit_quota.get("max_attempts") is not None:
        max_attempts = int(explicit_quota["max_attempts"])
        if estimated_total > max_attempts:
            raise ExperimentError(
                "QUOTA_EXCEEDED",
                f"Оценка числа попыток {estimated_total} превышает заданную квоту {max_attempts}",
                "parameters.quota.max_attempts",
            )

    common_parameters, addressed_parameters = _split_parameters(parsed.parameters, pairs, registry=registry)
    common_parameters.pop("quota", None)

    variants_by_pair: dict[tuple[str, str], list[Variant]] = {}
    all_variants: list[Variant] = []
    for pair in pairs:
        if explicit_variants is not None:
            raw_sets = _expand_variant_parameters(
                pair, common_parameters, addressed_parameters, None, [], registry
            )
            raw_sets = []
            for variant in explicit_variants:
                target = variant.get("target")
                if target is not None and target != f"{pair[0]}/{pair[1]}":
                    continue
                base = copy.deepcopy(common_parameters)
                base.update(copy.deepcopy(addressed_parameters.get(f"{pair[0]}/{pair[1]}", {})))
                base.update(copy.deepcopy(variant.get("parameters", {})))
                raw_sets.append(base)
        elif parsed.grid is not None:
            combinations = _expand_grid_for_pair(pair, grid_common, grid_addressed, registry)
            raw_sets = []
            for combination in combinations:
                base = copy.deepcopy(common_parameters)
                base.update(copy.deepcopy(addressed_parameters.get(f"{pair[0]}/{pair[1]}", {})))
                base.update(copy.deepcopy(combination))
                raw_sets.append(base)
        else:
            base = copy.deepcopy(common_parameters)
            base.update(copy.deepcopy(addressed_parameters.get(f"{pair[0]}/{pair[1]}", {})))
            raw_sets = [base]
        local_variants: list[Variant] = []
        seen_ids: set[str] = set()
        for raw_set in raw_sets:
            variant = _resolve_variant(pair, raw_set, profile=profile_data, registry=registry)
            if variant.variant_id in seen_ids:
                raise ExperimentError(
                    "DUPLICATE_VARIANT",
                    f"После раскрытия получен повторяющийся вариант для '{pair[0]}/{pair[1]}'",
                    "variants",
                )
            seen_ids.add(variant.variant_id)
            local_variants.append(variant)
            all_variants.append(variant)
        variants_by_pair[pair] = local_variants

    # Снимки и проверка явно запрошенных версий.
    scene_snapshots: dict[str, dict] = {}
    case_scenes: list[dict] = []
    for case_index, case in enumerate(parsed.cases):
        scene = _scene_lookup(snapshots, case)
        key = case.expected_scene_version or str(scene.get("version") or scene.get("snapshot_id") or "current")
        scene_snapshots[key] = copy.deepcopy(scene)
        case_scenes.append(scene)

    # Итоговое число попыток после точного раскрытия.
    attempts = len(parsed.cases) * sum(len(items) for items in variants_by_pair.values()) * parsed.repeats
    if quota["max_total_runs"] > 0 and attempts > quota["max_total_runs"]:
        raise ExperimentError(
            "QUOTA_EXCEEDED",
            f"Число попыток {attempts} превышает квоту {quota['max_total_runs']}",
            "repeats",
        )
    if isinstance(explicit_quota, dict) and explicit_quota.get("max_attempts") is not None:
        if attempts > int(explicit_quota["max_attempts"]):
            raise ExperimentError(
                "QUOTA_EXCEEDED",
                f"Число попыток {attempts} превышает заданную квоту {explicit_quota['max_attempts']}",
                "parameters.quota.max_attempts",
            )

    # Раскрытые слоты: задача × вариант × повтор.
    slots: list[dict] = []
    order = 0
    for case_index, case in enumerate(parsed.cases):
        scene = case_scenes[case_index]
        for pair in pairs:
            variants = variants_by_pair[pair]
            for repeat in range(1, parsed.repeats + 1):
                for variant in variants:
                    signature = _conditions_signature(case, variant, scene)
                    slot = {
                        "slot_id": f"slot_{len(slots) + 1:06d}",
                        "slot_index": len(slots),
                        "order": order,
                        "case_index": case_index,
                        "case_id": case.case_id or f"case_{case_index + 1}",
                        "operation_id": case.operation_id,
                        "variant_id": variant.variant_id,
                        "pipeline": variant.pipeline,
                        "planner_id": variant.planner_id,
                        "repeat": repeat,
                        "conditions_key": sha256_value(signature),
                        "condition_signature": signature,
                        "fingerprint": sha256_value({"case": case.canonical(), "variant": variant.fingerprint, "scene": signature["scene"]}),
                    }
                    slots.append(slot)
                    order += 1
    series_plan = _partition_series(
        slots,
        max_repeats=quota["max_repeats"],
        max_runs=quota["max_runs"],
    )
    for series in series_plan:
        for slot in slots:
            if slot["slot_id"] in series["slot_ids"]:
                slot["series_plan_id"] = series["series_id"]

    # Канонический отпечаток не зависит от порядка ключей и времени.
    fingerprint_payload = {
        "request": {
            "cases": [case.canonical() for case in parsed.cases],
            "planners": parsed.planners,
            "repeats": parsed.repeats,
            "analysis": parsed.analysis,
        },
        "variants": sorted(
            [
                {
                    "pipeline": variant.pipeline,
                    "planner_id": variant.planner_id,
                    "fingerprint": variant.fingerprint,
                }
                for variant in all_variants
            ],
            key=lambda item: canonical_json(item),
        ),
        "scenes": {key: {
            "version": value.get("version") or value.get("snapshot_id") or key,
            "revision": value.get("revision"),
            "epoch": value.get("epoch"),
            "sha256": value.get("scene_sha256") or value.get("sha256") or value.get("checksum"),
        } for key, value in sorted(scene_snapshots.items())},
        "registry": {
            f"{p}/{q}": {
                "version": _planner_version(registry, p, q) or "",
                "adapter": _registry_entry(registry, p, q).get("adapter", ""),
            }
            for p, q in pairs
        },
        "quota": {
            "max_repeats": quota["max_repeats"],
            "max_runs": quota["max_runs"],
        },
    }
    fingerprint = sha256_value(fingerprint_payload)
    now_value = float(now if now is not None else time.time())
    ttl_value = float(ttl_s if ttl_s is not None else _profile_value(profile_data, "preparation_ttl_s", DEFAULT_PREPARE_TTL_S))
    if not math.isfinite(ttl_value) or ttl_value <= 0.0:
        raise ExperimentError("INVALID_PROFILE", "Срок действия подготовки должен быть положительным")
    plan_id = "prep_" + make_id("plan").split("_", 1)[1]
    plan_payload = {
        "repeats": parsed.repeats,
        "planners": list(parsed.planners),
        "attempts": attempts,
        "cases": [case.canonical() for case in parsed.cases],
        "variants": [variant.to_dict() for variant in all_variants],
        "series_plan": series_plan,
    }
    differences = _build_differences(parent, plan_payload) if parent else []
    estimate_per_attempt = int(_profile_value(profile_data, "estimated_bytes_per_attempt", 1024 * 1024) or 0)
    return PreparedPlan(
        preparation_id=plan_id,
        fingerprint=fingerprint,
        created_at=now_value,
        expires_at=now_value + ttl_value,
        cases=copy.deepcopy(parsed.cases),
        variants=all_variants,
        series_plan=series_plan,
        attempts=attempts,
        slots=slots,
        differences=differences,
        estimated_bytes=max(0, estimate_per_attempt) * attempts,
        quota=quota,
        request=parsed.to_dict(),
        snapshots=scene_snapshots,
        parent_id=parsed.parent_id,
    )


def check_prepared_valid(plan: PreparedPlan, *, now: Optional[float] = None, fingerprint: Optional[str] = None, scene_state: Optional[dict] = None) -> None:
    """Проверяет срок действия, отпечаток и доступность условий запуска."""
    current = float(now if now is not None else time.time())
    if current > float(plan.expires_at):
        raise ExperimentError(
            "PREPARATION_EXPIRED",
            "Срок действия подготовленного плана истёк; выполните подготовку повторно",
            "preparation_id",
        )
    if fingerprint is not None and str(fingerprint) != plan.fingerprint:
        raise ExperimentError(
            "FINGERPRINT_MISMATCH",
            "Отпечаток подготовленного плана не совпадает с запросом",
            "preparation_id",
        )
    if scene_state:
        for key, snapshot in (plan.snapshots or {}).items():
            expected = snapshot.get("scene_sha256") or snapshot.get("sha256") or snapshot.get("checksum")
            current_digest = scene_state.get("scene_sha256") or scene_state.get("sha256") or scene_state.get("digest")
            if key not in ("current", "live", "scene", "snapshot") and expected and current_digest and expected != current_digest:
                raise ExperimentError(
                    "SNAPSHOT_CHANGED",
                    f"Снимок сцены '{key}' изменился после подготовки плана",
                    "scene_version",
                )


def validate_scene_request(case: Case, scene_state: Optional[dict]) -> None:
    """Проверяет ожидаемую ревизию/эпоху до постановки задачи."""
    if not scene_state:
        return
    if case.expected_revision is not None and int(scene_state.get("revision", case.expected_revision)) != int(case.expected_revision):
        raise ExperimentError(
            "REVISION_MISMATCH",
            f"Ревизия сцены {scene_state.get('revision')} не совпадает с ожидаемой {case.expected_revision}",
            "expected_revision",
        )
    if case.expected_epoch is not None and int(scene_state.get("epoch", case.expected_epoch)) != int(case.expected_epoch):
        raise ExperimentError(
            "EPOCH_MISMATCH",
            f"Эпоха мира {scene_state.get('epoch')} не совпадает с ожидаемой {case.expected_epoch}",
            "expected_epoch",
        )


__all__ = [
    "prepare",
    "check_prepared_valid",
    "validate_scene_request",
    "DEFAULT_PREPARE_TTL_S",
    "DEFAULT_MAX_RUNS",
    "DEFAULT_MAX_REPEATS",
]
