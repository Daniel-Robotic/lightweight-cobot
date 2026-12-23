"""Координатор расписания экспериментов, поколений и восстановления.

Координатор — единственный писатель архива: он создаёт эксперимент, серии,
слоты и попытки, выдаёт следующий совместимый слот, фиксирует результаты,
поддерживает отмену и явное продолжение после сбоя. Автоматическое
возобновление после рестарта и исполнение движения запрещены.
"""

from __future__ import annotations

import copy
import json
import math
import random
import threading
import time
import uuid
from typing import Any, Callable, Optional

from .contracts import (
    Outcome,
    PreparedPlan,
    canonical_json,
    make_id,
    sha256_value,
)
from .parameters import resolve_seed
from .plan import prepare
from .store import ExperimentStore, ExperimentStoreError


TERMINAL_SLOT_STATES = frozenset({"succeeded", "failed", "timeout", "cancelled"})
PENDING_SLOT_STATES = frozenset({"not_started", "interrupted"})
COMPLETED_OUTCOMES = TERMINAL_SLOT_STATES


class ExperimentCoordinator:
    """Планирует слоты, ведёт поколения и сохраняет результаты попыток."""

    def __init__(
        self,
        store: ExperimentStore,
        *,
        runner: Optional[Callable[[dict], dict]] = None,
        profile: Optional[dict] = None,
        registry: Optional[dict] = None,
        clock: Optional[Callable[[], float]] = None,
        initial_warmup: int = 0,
    ):
        self.store = store
        self.runner = runner
        self.profile = copy.deepcopy(profile or {})
        self.registry = copy.deepcopy(registry or {})
        self.clock = clock or time.time
        self.initial_warmup = int(initial_warmup or 0)
        self._lock = threading.RLock()
        self._active_processes: dict[str, dict] = {}

    # ------------------------------------------------------------------
    # Постановка и расписание
    # ------------------------------------------------------------------

    def create_experiment(
        self,
        plan: PreparedPlan | dict,
        *,
        experiment_id: Optional[str] = None,
        name: str = "",
        description: str = "",
        tags: Optional[list[str]] = None,
        warmup: Optional[int] = None,
        order_seed: Optional[int] = None,
        profile: Optional[dict] = None,
        registry: Optional[dict] = None,
        parent_id: Optional[str] = None,
    ) -> dict:
        """Создаёт эксперимент, серии и слоты из проверенного PreparedPlan."""
        prepared = (
            plan
            if isinstance(plan, PreparedPlan)
            else PreparedPlan.from_dict(plan)
        )
        if not prepared.slots or prepared.attempts <= 0:
            raise ExperimentStoreError("EMPTY_PLAN", "Подготовленный план не содержит попыток")
        identifier = str(experiment_id or f"exp_{uuid.uuid4().hex[:16]}")
        if self.store.get_experiment(identifier) is not None:
            raise ExperimentStoreError("EXPERIMENT_EXISTS", f"Эксперимент '{identifier}' уже существует")
        profile_used = profile if profile is not None else self.profile
        registry_used = registry if registry is not None else self.registry
        warmup_count = int(
            self.initial_warmup if warmup is None else warmup
        )
        if warmup_count < 0:
            raise ExperimentStoreError("INVALID_WARMUP", "Число прогревочных запусков не может быть отрицательным")
        # Внешние (не запланированные) серии создаются по series_plan.
        original_slots = {str(slot["slot_id"]): copy.deepcopy(slot) for slot in prepared.slots}
        slot_specs: dict[str, dict] = {}
        internal_series: list[dict] = []
        series_specs = prepared.series_plan or []
        series_map: dict[str, str] = {}
        planned_series_slots: list[tuple[dict, list[dict]]] = []
        for index, series_plan in enumerate(series_specs):
            series_id = f"{identifier}_series_{index + 1}"
            series_map[str(series_plan.get("series_id", ""))] = series_id
            slots_for_series = [
                original_slots[slot_id]
                for slot_id in series_plan.get("slot_ids", [])
                if slot_id in original_slots
            ]
            if not slots_for_series:
                continue
            ordered = self._order_slots(slots_for_series, order_seed=order_seed)
            planned_series_slots.append((series_plan, ordered))
            internal_series.append(
                {
                    "series_id": series_id,
                    "series_index": index,
                    "conditions": copy.deepcopy(series_plan.get("conditions") or {}),
                    "attempts": len(ordered),
                    "snapshot": self._scene_for_conditions(
                        prepared, series_plan.get("conditions") or {}
                    ),
                }
            )
        if not internal_series:
            # План без явного series_plan: собираем одну серию из всех слотов.
            internal_series.append(
                {
                    "series_id": f"{identifier}_series_1",
                    "series_index": 0,
                    "conditions": {},
                    "attempts": len(prepared.slots),
                    "snapshot": None,
                }
            )
            planned_series_slots.append(
                ({"series_id": "", "slot_ids": list(original_slots.keys())}, self._order_slots(list(original_slots.values()), order_seed=order_seed))
            )
        # Прогревочные слоты не входят в число запланированных наблюдений.
        warmup_slots: list[dict] = []
        if warmup_count > 0:
            source_slots = [
                slot for _, slots in planned_series_slots for slot in slots
            ]
            for index in range(warmup_count):
                base = copy.deepcopy(source_slots[index % len(source_slots)])
                base["slot_id"] = f"warmup_{index + 1}"
                base["warmup"] = True
                base["order"] = -1000 + index
                base["repeat"] = 0
                base["conditions_key"] = str(base.get("conditions_key") or base.get("conditions_key", ""))
                warmup_slots.append(base)
        request_payload = copy.deepcopy(prepared.request)
        config = {
            "request": request_payload,
            "prepared": prepared.to_dict(),
            "snapshots": copy.deepcopy(prepared.snapshots or {}),
            "order_seed": order_seed,
            "warmup": warmup_count,
            "slot_specs": slot_specs,
            "series_plan": copy.deepcopy(series_specs),
            "profile": copy.deepcopy(profile_used or {}),
            "registry": copy.deepcopy(registry_used or {}),
            "plan_fingerprint": prepared.fingerprint,
            "cancelled": False,
        }
        self.store.create_experiment(
            identifier,
            plan_id=prepared.preparation_id,
            fingerprint=prepared.fingerprint,
            name=name or str(request_payload.get("name") or ""),
            description=description or str(request_payload.get("description") or ""),
            tags=list(tags if tags is not None else (request_payload.get("tags") or [])),
            parent_id=parent_id or prepared.parent_id,
            config=config,
            created_at=self.clock(),
        )
        series_results = []
        slot_counter = 0
        # Сначала прогревочные слоты, затем серии в порядке плана.
        if warmup_slots:
            first_series_id = internal_series[0]["series_id"]
            first_snapshot = internal_series[0].get("snapshot") or {}
            for slot in warmup_slots:
                internal_slot_id = f"{identifier}:{slot['slot_id']}"
                slot_counter += 1
                slot_specs[internal_slot_id] = copy.deepcopy(slot)
                self.store.create_slot(
                    internal_slot_id,
                    identifier,
                    first_series_id,
                    slot_index=slot_counter,
                    case_id=str(slot.get("case_id", "")),
                    variant_id=str(slot.get("variant_id", "")),
                    pipeline=str(slot.get("pipeline", "")),
                    planner_id=str(slot.get("planner_id", "")),
                    repeat=int(slot.get("repeat", 0) or 0),
                    order_index=int(slot.get("order", 0)),
                    conditions_key=str(slot.get("conditions_key", "")),
                    fingerprint=str(slot.get("fingerprint", "")),
                    generation=1,
                    warmup=True,
                )
        # Серии и их слоты.
        for series_index, (series_plan, ordered_slots) in enumerate(planned_series_slots):
            series_info = internal_series[series_index] if series_index < len(internal_series) else internal_series[-1]
            series_id = series_info["series_id"]
            snapshot = self._scene_for_conditions(
                prepared, series_plan.get("conditions") or {}
            )
            scene_info = snapshot.get("scene") or snapshot
            self.store.create_series(
                series_id,
                identifier,
                series_index=series_index,
                snapshot_id=str(snapshot.get("snapshot_id") or ""),
                config={
                    "conditions": copy.deepcopy(series_plan.get("conditions") or {}),
                    "scene": copy.deepcopy(scene_info),
                    "plan_series_id": str(series_plan.get("series_id", "")),
                },
                revision=int(scene_info.get("revision", 0) or 0),
                epoch=int(scene_info.get("epoch", 0) or 0),
                created_at=self.clock(),
            )
            for slot in ordered_slots:
                internal_slot_id = f"{identifier}:{slot['slot_id']}"
                slot_counter += 1
                slot_specs[internal_slot_id] = copy.deepcopy(slot)
                self.store.create_slot(
                    internal_slot_id,
                    identifier,
                    series_id,
                    slot_index=slot_counter,
                    case_id=str(slot.get("case_id", "")),
                    variant_id=str(slot.get("variant_id", "")),
                    pipeline=str(slot.get("pipeline", "")),
                    planner_id=str(slot.get("planner_id", "")),
                    repeat=int(slot.get("repeat", 1)),
                    order_index=slot_counter,
                    conditions_key=str(slot.get("conditions_key", "")),
                    fingerprint=str(slot.get("fingerprint", "")),
                    generation=1,
                    warmup=False,
                )
            series_results.append(
                {
                    "series_id": series_id,
                    "series_index": series_index,
                    "attempts": len(ordered_slots),
                }
            )
        config["slot_specs"] = slot_specs
        self.store.update_experiment(identifier, config=config)
        return {
            "success": True,
            "experiment_id": identifier,
            "series_ids": [item["series_id"] for item in internal_series],
            "series": series_results,
            "attempts": prepared.attempts,
            "slot_count": slot_counter,
            "warmup_slots": len(warmup_slots),
            "order_seed": order_seed,
            "fingerprint": prepared.fingerprint,
            "plan_id": prepared.preparation_id,
            "state": "created",
        }

    def _order_slots(self, slots: list[dict], *, order_seed: Optional[int]) -> list[dict]:
        """Чередует варианты по повторам; зерно перестановки отдельно от планировщика."""
        grouped: dict[int, list[dict]] = {}
        for slot in slots:
            grouped.setdefault(int(slot.get("repeat", 1)), []).append(slot)
        variant_keys = sorted(
            {
                (
                    str(item.get("variant_id", "")),
                    str(item.get("pipeline", "")),
                    str(item.get("planner_id", "")),
                )
                for item in slots
            }
        )
        if order_seed is not None and len(variant_keys) > 1:
            random.Random(int(order_seed)).shuffle(variant_keys)
        rank = {key: index for index, key in enumerate(variant_keys)}
        ordered: list[dict] = []
        for repeat in sorted(grouped):
            group = sorted(
                grouped[repeat],
                key=lambda item: (
                    rank.get(
                        (
                            str(item.get("variant_id", "")),
                            str(item.get("pipeline", "")),
                            str(item.get("planner_id", "")),
                        ),
                        len(rank),
                    ),
                    str(item.get("variant_id", "")),
                ),
            )
            ordered.extend(group)
        return ordered

    def _scene_for_conditions(self, prepared: PreparedPlan, conditions: dict) -> dict:
        scene = (conditions or {}).get("scene") if isinstance(conditions, dict) else None
        version = ""
        if isinstance(scene, dict):
            version = str(scene.get("version") or "")
        snapshots = prepared.snapshots or {}
        if version and version in snapshots:
            return copy.deepcopy(snapshots[version])
        if "current" in snapshots:
            return copy.deepcopy(snapshots["current"])
        if snapshots:
            return copy.deepcopy(next(iter(snapshots.values())))
        return {}

    # ------------------------------------------------------------------
    # Выдача слотов и фиксация результатов
    # ------------------------------------------------------------------

    def next_slot(
        self,
        experiment_id: str,
        *,
        task_id: str = "",
        generation: Optional[int] = None,
    ) -> Optional[dict]:
        """Атомарно назначает следующий слот и создаёт запись попытки до запуска."""
        with self._lock:
            experiment = self.store.get_experiment(experiment_id)
            if experiment is None:
                raise ExperimentStoreError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден")
            if bool(experiment.get("cancelled")):
                return None
            current_generation = int(experiment.get("generation", 1))
            if generation is not None and int(generation) != current_generation:
                return None
            slots = self.store.list_slots(experiment_id)
            pending = [
                slot
                for slot in slots
                if str(slot["state"]) in PENDING_SLOT_STATES
                and int(slot.get("generation", 1)) == current_generation
            ]
            if not pending:
                return None
            pending.sort(
                key=lambda item: (
                    int(item.get("order_index", 0)),
                    int(item.get("slot_index", 0)),
                    str(item.get("slot_id", "")),
                )
            )
            slot = pending[0]
            return self._start_slot(experiment, slot, task_id=task_id)

    def _start_slot(self, experiment: dict, slot: dict, *, task_id: str = "") -> dict:
        experiment_id = str(experiment["experiment_id"])
        config = experiment.get("config") or {}
        slot_specs = config.get("slot_specs") or {}
        slot_id = str(slot["slot_id"])
        spec = copy.deepcopy(slot_specs.get(slot_id) or {})
        run_id = f"run_{uuid.uuid4().hex[:16]}"
        retry_of = slot.get("retry_of") or spec.get("retry_of")
        generation = int(slot.get("generation", 1))
        try:
            self.store.assign_slot(
                slot_id,
                run_id,
                generation=generation,
                retry_of=retry_of,
            )
        except ExperimentStoreError:
            return None
        case_index = int(spec.get("case_index", 0) or 0)
        cases = (config.get("prepared") or {}).get("cases") or []
        case = copy.deepcopy(cases[case_index]) if case_index < len(cases) else {}
        variants = (config.get("prepared") or {}).get("variants") or []
        variant = next(
            (
                copy.deepcopy(item)
                for item in variants
                if str(item.get("variant_id", "")) == str(slot.get("variant_id", ""))
            ),
            {},
        )
        effective_parameters = copy.deepcopy(
            (variant.get("parameters") or {}).get("effective") or {}
        )
        requested_parameters = copy.deepcopy(
            {
                key: entry.get("requested")
                for key, entry in ((variant.get("parameters") or {}).get("parameters") or {}).items()
                if isinstance(entry, dict) and entry.get("requested_present")
            }
        )
        pipeline = str(slot.get("pipeline", ""))
        planner_id = str(slot.get("planner_id", ""))
        requested_seed = None
        if isinstance(requested_parameters.get("seed"), (int, float)) and not isinstance(requested_parameters.get("seed"), bool):
            requested_seed = int(requested_parameters["seed"])
        seed_info = resolve_seed(
            pipeline,
            planner_id,
            requested_seed=requested_seed,
            plugin_supports_seed=False,
            start_state=case.get("start"),
        )
        operation_id = str(case.get("operation_id", ""))
        started_at = self.clock()
        data = {
            "case": case,
            "variant": variant,
            "scene": copy.deepcopy(
                (config.get("snapshots") or {}).get(
                    str(((spec.get("condition_signature") or {}).get("scene") or {}).get("version") or "current")
                )
                or next(iter((config.get("snapshots") or {}).values()), {})
            ),
            "parameters": effective_parameters,
            "requested_parameters": requested_parameters,
            "seed": seed_info.get("seed"),
            "seed_requested": seed_info.get("seed_requested"),
            "seed_confirmed": seed_info.get("seed_confirmed"),
            "seed_absence_reason": seed_info.get("seed_absence_reason", ""),
            "seed_info": seed_info,
            "warmup": bool(slot.get("warmup", False)),
            "order_seed": config.get("order_seed"),
            "shuffle_seed": config.get("order_seed"),
            "fingerprint": str(slot.get("fingerprint", "")),
            "conditions": copy.deepcopy(spec.get("condition_signature") or {}),
            "slot_id": slot_id,
            "task_id": str(task_id or ""),
            "retry_of": retry_of,
            "generation": generation,
            "experiment_id": experiment_id,
        }
        run = self.store.create_run(
            run_id,
            experiment_id,
            str(slot["series_id"]),
            slot_id,
            case_id=str(slot.get("case_id", "")),
            variant_id=str(slot.get("variant_id", "")),
            pipeline=pipeline,
            planner_id=planner_id,
            operation_id=operation_id,
            repeat=int(slot.get("repeat", 1)),
            order_index=int(slot.get("order_index", 0)),
            data=data,
            started_at=started_at,
            warmup=bool(slot.get("warmup", False)),
            retry_of=retry_of,
        )
        if str(experiment.get("status") or "") in ("created", "partial"):
            self.store.update_experiment(experiment_id, status="running")
        return {
            "success": True,
            "available": True,
            "experiment_id": experiment_id,
            "series_id": str(slot["series_id"]),
            "slot_id": slot_id,
            "run_id": run_id,
            "run": run,
            "slot": self.store.get_slot(slot_id),
            "case": case,
            "variant": variant,
            "scene": data["scene"],
            "operation_id": operation_id,
            "pipeline": pipeline,
            "planner_id": planner_id,
            "repeat": int(slot.get("repeat", 1)),
            "order": int(slot.get("order_index", 0)),
            "warmup": bool(slot.get("warmup", False)),
            "retry_of": retry_of,
            "generation": generation,
            "parameters": effective_parameters,
            "requested_parameters": requested_parameters,
            "seed": seed_info.get("seed"),
            "seed_requested": seed_info.get("seed_requested"),
            "seed_confirmed": seed_info.get("seed_confirmed"),
            "seed_absence_reason": seed_info.get("seed_absence_reason", ""),
            "task_id": str(task_id or ""),
        }

    def register_active_process(
        self,
        run_id: str,
        cancel_callback: Optional[Callable[[str], Any]] = None,
        *,
        available: bool = True,
    ) -> None:
        """Регистрирует доступный обработчик отмены активного процесса."""
        with self._lock:
            self._active_processes[str(run_id)] = {
                "run_id": str(run_id),
                "cancel_callback": cancel_callback,
                "available": bool(available and cancel_callback is not None),
            }

    def unregister_active_process(self, run_id: str) -> None:
        with self._lock:
            self._active_processes.pop(str(run_id), None)

    def complete_run(
        self,
        run_id: str,
        result: dict,
        *,
        outcome: Optional[str] = None,
    ) -> dict:
        """Фиксирует исход попытки и завершает слот одной транзакцией."""
        with self._lock:
            run = self.store.get_run(run_id)
            if run is None:
                raise ExperimentStoreError("RUN_NOT_FOUND", f"Попытка '{run_id}' не найдена")
            payload = copy.deepcopy(result or {})
            final_outcome = outcome or payload.get("outcome")
            if not final_outcome:
                if payload.get("success") is True:
                    final_outcome = Outcome.SUCCESS
                elif str(payload.get("code", "")).upper() in ("PLANNER_TIMEOUT", "TIMEOUT"):
                    final_outcome = Outcome.TIMEOUT
                elif str(payload.get("code", "")).upper() == "CANCELLED":
                    final_outcome = Outcome.CANCELLED
                elif str(payload.get("outcome", "")).upper() == "ABORTED":
                    final_outcome = Outcome.ABORTED
                else:
                    final_outcome = Outcome.FAILED
            final_outcome = str(final_outcome).upper()
            if final_outcome not in {
                "SUCCESS", "FAILED", "TIMEOUT", "CANCELLED", "ABORTED", "INTERRUPTED",
            }:
                final_outcome = Outcome.FAILED
            stage = str(
                payload.get("stage")
                or payload.get("final_stage")
                or run.get("stage")
                or "not_run"
            )
            code = str(payload.get("code") or ("OK" if final_outcome == "SUCCESS" else "FAILED"))
            message = str(payload.get("message") or "")
            planning_time = payload.get("planning_time_s", payload.get("planning_time"))
            try:
                planning_time = (
                    float(planning_time) if planning_time is not None else None
                )
                if planning_time is not None and not math.isfinite(planning_time):
                    planning_time = None
            except (TypeError, ValueError):
                planning_time = None
            duration = payload.get("duration_s")
            try:
                duration = float(duration) if duration is not None else None
                if duration is not None and not math.isfinite(duration):
                    duration = None
            except (TypeError, ValueError):
                duration = None
            finished_at = self.clock()
            extra_data = payload.get("data") if isinstance(payload.get("data"), dict) else {}
            record_data = {
                "result": copy.deepcopy(payload),
                "stages": copy.deepcopy(payload.get("stages") or {}),
                "timings": copy.deepcopy(payload.get("timings") or {}),
                "resources": copy.deepcopy(payload.get("resources") or {}),
                "normalization": copy.deepcopy(payload.get("normalization") or {}),
                "validation": copy.deepcopy(payload.get("validation") or {}),
                "parameter_verification": copy.deepcopy(payload.get("parameter_verification") or {}),
                "artifacts": copy.deepcopy(payload.get("artifacts") or []),
                **copy.deepcopy(extra_data),
            }
            if "seed" in payload:
                record_data["seed"] = payload.get("seed")
                record_data["seed_confirmed"] = payload.get("seed_confirmed")
                record_data["seed_absence_reason"] = payload.get("seed_absence_reason", "")
            # Сначала сохраняется результат; гонка с отменой не теряет его.
            self.store.update_run(
                run_id,
                outcome=final_outcome,
                stage=stage,
                code=code,
                message=message,
                planning_time_s=planning_time,
                duration_s=duration,
                partial=bool(payload.get("partial", False)),
                finished_at=finished_at,
                data=record_data,
            )
            slot = self.store.finish_slot(
                str(run["slot_id"]),
                run_id=run_id,
                outcome=final_outcome,
                allowed_active_run_id=run_id,
                retry_of=run.get("retry_of"),
            )
            self._active_processes.pop(str(run_id), None)
            experiment_status = self._finalize_experiment_state(str(run["experiment_id"]))
            experiment = self.store.get_experiment(str(run["experiment_id"]))
            series_after = self.store.get_series(str(run["series_id"]))
            return {
                "success": True,
                "run": self.store.get_run(run_id),
                "slot": slot,
                "experiment": experiment,
                "experiment_status": experiment_status,
                "series": series_after,
            }

    def _finalize_experiment_state(self, experiment_id: str) -> str:
        experiment = self.store.get_experiment(experiment_id)
        if experiment is None:
            return ""
        config = copy.deepcopy(experiment.get("config") or {})
        cancel_info = dict(config.get("cancel") or {})
        slots = self.store.list_slots(experiment_id)
        all_terminal = all(str(slot["state"]) in TERMINAL_SLOT_STATES for slot in slots)
        active = [slot for slot in slots if str(slot["state"]) == "active"]
        cancel_requested = bool(experiment.get("cancelled")) or bool(cancel_info.get("requested"))
        if cancel_requested and not active:
            # Подтверждённая отмена: остаток снимается, результаты сохранены.
            for slot in slots:
                if str(slot["state"]) in PENDING_SLOT_STATES:
                    self.store.update_slot(str(slot["slot_id"]), state="cancelled")
            cancel_info["confirmed"] = True
            cancel_info["confirmed_at"] = self.clock()
            config["cancel"] = cancel_info
            self.store.update_experiment(
                experiment_id,
                cancelled=True,
                status="cancelled",
                finished_at=self.clock(),
                config=config,
            )
            return "cancelled"
        if all_terminal and not active:
            self.store.update_experiment(
                experiment_id,
                status="completed",
                finished_at=self.clock(),
                config=config,
            )
            return "completed"
        if cancel_requested:
            cancel_info["confirmed"] = False
            config["cancel"] = cancel_info
            self.store.update_experiment(
                experiment_id,
                status="cancelling",
                config=config,
            )
            return "cancelling"
        return str(experiment.get("status") or "running")

    # ------------------------------------------------------------------
    # Выполнение через переданный исполнитель
    # ------------------------------------------------------------------

    def execute(
        self,
        experiment_id: str,
        *,
        task_id: str = "",
        max_runs: Optional[int] = None,
        generation: Optional[int] = None,
    ) -> dict:
        """Последовательно выполняет выданные слоты переданным runner без движения."""
        if self.runner is None:
            raise ExperimentStoreError(
                "RUNNER_REQUIRED",
                "Для выполнения эксперимента не передан обработчик расчёта",
            )
        executed = []
        completed_slots = 0
        limit = max_runs
        while True:
            if limit is not None and len(executed) >= int(limit):
                break
            slot = self.next_slot(experiment_id, task_id=task_id, generation=generation)
            if slot is None:
                break
            result = self.runner(slot)
            if not isinstance(result, dict):
                result = {"success": False, "code": "INVALID_RESULT", "message": "Исполнитель вернул не объект"}
            final = self.complete_run(slot["run_id"], result)
            completed_slots += 1
            executed.append(
                {
                    "run_id": slot["run_id"],
                    "slot_id": slot["slot_id"],
                    "series_id": slot["series_id"],
                    "outcome": final["run"].get("outcome"),
                    "code": final["run"].get("code", ""),
                }
            )
        return {
            "success": True,
            "experiment_id": experiment_id,
            "executed": len(executed),
            "runs": executed,
            "progress": self.progress(experiment_id),
        }

    # ------------------------------------------------------------------
    # Отмена
    # ------------------------------------------------------------------

    def request_cancel(
        self,
        experiment_id: str,
        *,
        task_id: str = "",
        reason: str = "",
        executor_available: bool = True,
    ) -> dict:
        """Отменяет выдачу слотов и подтверждает останов только по факту."""
        with self._lock:
            experiment = self.store.get_experiment(experiment_id)
            if experiment is None:
                raise ExperimentStoreError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден")
            if str(experiment.get("status")) == "completed":
                return {
                    "success": False,
                    "code": "TASK_NOT_ACTIVE",
                    "message": "Эксперимент уже завершён; отмена не изменяет сохранённые результаты",
                    "experiment_id": experiment_id,
                    "state": "completed",
                    "confirmed": False,
                    "cancel_requested": False,
                    "preserved_results": True,
                }
            config = copy.deepcopy(experiment.get("config") or {})
            cancel_info = dict(config.get("cancel") or {})
            if not cancel_info.get("requested") and not bool(experiment.get("cancelled")):
                cancel_info = {
                    "requested": True,
                    "reason": str(reason or ""),
                    "requested_at": self.clock(),
                    "task_id": str(task_id or ""),
                    "confirmed": False,
                    "executor_available": bool(executor_available),
                }
            else:
                cancel_info["executor_available"] = bool(
                    cancel_info.get("executor_available", True) and executor_available
                )
            config["cancel"] = cancel_info
            self.store.update_experiment(
                experiment_id,
                cancelled=True,
                status="cancelling",
                config=config,
            )
            slots = self.store.list_slots(experiment_id)
            active_slots = [slot for slot in slots if str(slot["state"]) == "active"]
            active_runs = [
                slot["active_run_id"] for slot in active_slots if slot.get("active_run_id")
            ]
            callbacks = []
            unavailable = not bool(executor_available)
            for run_id in active_runs:
                process = self._active_processes.get(str(run_id))
                if process is None or not process.get("available"):
                    unavailable = True
                    continue
                callback = process.get("cancel_callback")
                if callback is None:
                    unavailable = True
                    continue
                callbacks.append((str(run_id), callback))
            for run_id, callback in callbacks:
                try:
                    callback(run_id)
                except Exception:
                    unavailable = True
            if active_runs:
                cancel_info["executor_available"] = not unavailable
                cancel_info["confirmed"] = False
                config["cancel"] = cancel_info
                self.store.update_experiment(experiment_id, config=config)
                if task_id:
                    self.update_task(
                        task_id,
                        state="cancel_requested",
                        result={
                            "task_id": task_id,
                            "state": "cancel_requested",
                            "experiment_id": experiment_id,
                            "cancel_requested": True,
                            "stop_confirmed": False,
                            "executor_available": not unavailable,
                        },
                    )
                return {
                    "success": True,
                    "code": "CANCEL_REQUESTED",
                    "message": (
                        "Запрос отмены принят; терминальный статус будет подтверждён "
                        "после завершения активной попытки"
                    ),
                    "experiment_id": experiment_id,
                    "state": "cancel_requested",
                    "cancel_requested": True,
                    "confirmed": False,
                    "stop_confirmed": False,
                    "executor_available": not unavailable,
                    "active_run_ids": active_runs,
                    "pending_slots": sum(
                        1 for slot in slots if str(slot["state"]) in PENDING_SLOT_STATES
                    ),
                }
            # Нет активного исполнителя: подтверждение сразу, результаты сохранены.
            for slot in slots:
                if str(slot["state"]) in PENDING_SLOT_STATES:
                    self.store.update_slot(str(slot["slot_id"]), state="cancelled")
            cancel_info["confirmed"] = True
            cancel_info["confirmed_at"] = self.clock()
            config["cancel"] = cancel_info
            self.store.update_experiment(
                experiment_id,
                cancelled=True,
                status="cancelled",
                finished_at=self.clock(),
                config=config,
            )
            if task_id:
                self.update_task(
                    task_id,
                    state="CANCELED",
                    result={
                        "task_id": task_id,
                        "state": "canceled",
                        "experiment_id": experiment_id,
                        "cancel_requested": True,
                        "stop_confirmed": True,
                        "confirmed": True,
                    },
                )
            return {
                "success": True,
                "code": "CANCELED",
                "message": "Эксперимент отменён; незапущенные слоты сняты, готовые результаты сохранены",
                "experiment_id": experiment_id,
                "state": "canceled",
                "cancel_requested": True,
                "confirmed": True,
                "stop_confirmed": True,
                "executor_available": bool(executor_available),
                "active_run_ids": [],
                "cancelled_slots": sum(
                    1 for slot in slots if str(slot["state"]) in PENDING_SLOT_STATES
                ),
            }

    # ------------------------------------------------------------------
    # Продолжение и восстановление
    # ------------------------------------------------------------------

    def resume(
        self,
        experiment_id: str,
        *,
        task_id: str,
        expected_fingerprint: Optional[str] = None,
        overrides: Optional[dict] = None,
    ) -> dict:
        """Явное продолжение с исключительным владельцем поколения."""
        if overrides:
            raise ExperimentStoreError(
                "CONDITIONS_CHANGE_FORBIDDEN",
                "Продолжение не принимает замены условий; для нового опыта используйте repeat",
            )
        with self._lock:
            experiment = self.store.get_experiment(experiment_id)
            if experiment is None:
                raise ExperimentStoreError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден")
            fingerprint = expected_fingerprint or str(experiment.get("fingerprint") or "")
            claim = self.store.claim_generation(
                experiment_id,
                task_id,
                expected_fingerprint=fingerprint,
                allow_cancelled=False,
            )
            generation = int(claim["generation"])
            config = copy.deepcopy(experiment.get("config") or {})
            config["cancel"] = {"requested": False, "confirmed": False}
            self.store.update_experiment(
                experiment_id,
                status="running",
                finished_at=None,
                config=config,
            )
            slots = self.store.list_slots(experiment_id)
            terminal = sum(
                1 for slot in slots if str(slot["state"]) in TERMINAL_SLOT_STATES
            )
            pending = sum(
                1 for slot in slots if str(slot["state"]) in PENDING_SLOT_STATES
            )
            interrupted = sum(
                1 for slot in slots if str(slot["state"]) == "interrupted"
            )
            self._record_task_link(
                task_id,
                experiment_id,
                series_id=",".join(
                    str(item["series_id"]) for item in self.store.list_series(experiment_id)
                ),
                state="running",
                payload={"operation": "resume", "generation": generation},
            )
            return {
                "success": True,
                "experiment_id": experiment_id,
                "task_id": str(task_id),
                "generation": generation,
                "skipped_terminal": terminal,
                "pending_slots": pending,
                "interrupted_slots": interrupted,
                "launched_automatically": False,
                "state": "running",
            }

    def recover_after_restart(self) -> dict:
        """Восстанавливает журнал после рестарта без автозапуска работы."""
        with self._lock:
            now = self.clock()
            interrupted: list[dict] = []
            self.store._begin()
            try:
                active_slots = self.store.connection.execute(
                    "SELECT * FROM slots WHERE state='active'"
                ).fetchall()
                for slot in active_slots:
                    old_run = slot["active_run_id"]
                    self.store.connection.execute(
                        "UPDATE slots SET retry_of=COALESCE(retry_of, active_run_id), "
                        "state='interrupted', active_run_id=NULL WHERE slot_id=?",
                        (slot["slot_id"],),
                    )
                    if old_run:
                        self.store.connection.execute(
                            "UPDATE runs SET outcome='INTERRUPTED', partial=1, finished_at=? "
                            "WHERE run_id=? AND outcome IN ('NOT_STARTED')",
                            (now, old_run),
                        )
                    self.store.connection.execute(
                        "UPDATE series SET status='partial', partial=1 WHERE series_id=? AND status!='completed'",
                        (slot["series_id"],),
                    )
                    interrupted.append(
                        {
                            "slot_id": slot["slot_id"],
                            "experiment_id": slot["experiment_id"],
                            "series_id": slot["series_id"],
                            "run_id": old_run,
                            "retry_of": old_run,
                        }
                    )
                # Прежний живой исполнитель исключается: активное поколение закрывается.
                self.store.connection.execute(
                    "UPDATE generations SET status='interrupted', finished_at=? WHERE status='active'",
                    (now,),
                )
                self.store.connection.execute(
                    "UPDATE experiments SET status='partial', updated_at=? WHERE status IN ('running','cancelling')",
                    (now,),
                )
                tasks = [
                    dict(row)
                    for row in self.store.connection.execute(
                        "SELECT task_id, kind, experiment_id, series_id, state FROM tasks ORDER BY created_at"
                    ).fetchall()
                ]
                self.store._commit()
            except Exception:
                self.store._rollback()
                raise
            return {
                "success": True,
                "interrupted_slots": interrupted,
                "interrupted_count": len(interrupted),
                "task_link_count": len(tasks),
                "tasks": tasks,
                "auto_started": 0,
                "automatic_resumption": False,
            }

    # ------------------------------------------------------------------
    # Связь задач с экспериментом, активной серией и поколением
    # ------------------------------------------------------------------

    def _record_task_link(
        self,
        task_id: str,
        experiment_id: str,
        *,
        series_id: str = "",
        kind: str = "experiment",
        state: str = "queued",
        payload: Optional[dict] = None,
        result: Optional[dict] = None,
    ) -> dict:
        if not task_id:
            return {}
        existing = self.store.get_task(task_id)
        if existing is None:
            created = self.store.create_task(
                task_id,
                kind,
                experiment_id=experiment_id,
                series_id=series_id,
                state=state,
                payload={"experiment_id": experiment_id, "series_id": series_id, **(payload or {})},
                created_at=self.clock(),
            )
        else:
            created = self.store.update_task(
                task_id,
                state=state,
                experiment_id=experiment_id,
                series_id=series_id,
                payload={"experiment_id": experiment_id, "series_id": series_id, **(payload or {})},
            )
        if result is not None:
            created = self.store.update_task(task_id, result=result)
        return created

    def update_task(
        self,
        task_id: str,
        *,
        state: Optional[str] = None,
        result: Optional[dict] = None,
        payload: Optional[dict] = None,
        experiment_id: Optional[str] = None,
        series_id: Optional[str] = None,
    ) -> Optional[dict]:
        fields = {}
        if state is not None:
            fields["state"] = state
        if result is not None:
            fields["result"] = result
        if payload is not None:
            fields["payload"] = payload
        if experiment_id is not None:
            fields["experiment_id"] = experiment_id
        if series_id is not None:
            fields["series_id"] = series_id
        return self.store.update_task(task_id, **fields)

    def get_task_link(self, task_id: str) -> Optional[dict]:
        return self.store.get_task(task_id)

    def restore_task_links(self) -> list[dict]:
        """Возвращает сохранённые связи task_id → эксперимент/серия после рестарта."""
        return self.store.list_tasks()

    def bind_task(
        self,
        task_id: str,
        experiment_id: str,
        *,
        series_id: str = "",
        state: str = "queued",
    ) -> dict:
        return self._record_task_link(
            task_id, experiment_id, series_id=series_id, state=state
        )

    # ------------------------------------------------------------------
    # Прогресс
    # ------------------------------------------------------------------

    def progress(self, experiment_id: str) -> dict:
        experiment = self.store.get_experiment(experiment_id)
        if experiment is None:
            raise ExperimentStoreError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден")
        progress = self.store.experiment_progress(experiment_id)
        config = experiment.get("config") or {}
        prepared_attempts = int((config.get("prepared") or {}).get("attempts", 0) or 0)
        terminal = sum(
            int(progress.get(key, 0))
            for key in ("succeeded", "failed", "timeout", "cancelled")
        )
        completed_measured = sum(
            int(progress.get(key, 0)) for key in ("succeeded", "failed", "timeout")
        )
        return {
            **progress,
            "experiment_id": experiment_id,
            "status": str(experiment.get("status") or ""),
            "experiment_cancelled": bool(experiment.get("cancelled")),
            "expected_attempts": prepared_attempts,
            "completed_slots": terminal,
            "completed_measured": completed_measured,
            "remaining_slots": max(0, int(progress.get("total", 0)) - terminal),
            "state": str(experiment.get("status") or ""),
            "series": self.store.list_series(experiment_id),
            "cancel": copy.deepcopy((config.get("cancel") or {})),
        }


__all__ = [
    "ExperimentCoordinator",
    "TERMINAL_SLOT_STATES",
    "PENDING_SLOT_STATES",
]
