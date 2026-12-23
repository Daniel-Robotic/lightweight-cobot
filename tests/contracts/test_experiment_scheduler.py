"""Контрактные тесты координатора, расписания, продолжения и отмены."""

from __future__ import annotations

import copy
import threading

import pytest

from iiwa_planning.experiments.coordinator import ExperimentCoordinator
from iiwa_planning.experiments.contracts import ExperimentError
from iiwa_planning.experiments.plan import prepare
from iiwa_planning.experiments.store import ExperimentStore, ExperimentStoreError

JOINTS = [0.0, 0.2, -0.1, 0.3, 0.1, -0.2, 0.0]
GOAL = [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0]
REGISTRY = {
    "ompl/RRTConnect": {"version": "1.7.0", "adapter": "parameter_catalog"},
    "ompl/EST": {"version": "1.7.0", "adapter": "parameter_catalog"},
    "ompl/RRTstar": {"version": "1.7.0", "adapter": "parameter_catalog"},
}
SNAPSHOTS = {"current": {"version": "v1", "sha256": "a" * 64}}


def _request(cases=1, planners=None, repeats=3, **extra):
    tasks = []
    for index in range(cases):
        tasks.append(
            {
                "operation_id": f"op_{index + 1}",
                "case_id": f"case_{index + 1}",
                "start": JOINTS,
                "goal": {"type": "joints", "joints": GOAL},
            }
        )
    payload = {
        "schema_version": "1",
        "tasks": tasks,
        "planners": planners or ["ompl/RRTConnect", "ompl/EST"],
        "repeats": repeats,
    }
    payload.update(extra)
    return payload


def _plan(request=None, **kwargs):
    return prepare(
        request or _request(),
        {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0},
        SNAPSHOTS,
        REGISTRY,
        **kwargs,
    )


def _store(tmp_path):
    return ExperimentStore(tmp_path / "store")


def test_scheduler_twelve_slots_alternation_warmup_and_outcome_counters(tmp_path):
    store = _store(tmp_path)
    coordinator = ExperimentCoordinator(store)
    plan = _plan(_request(cases=2, repeats=3), now=100.0)
    assert plan.attempts == 12
    created = coordinator.create_experiment(plan, experiment_id="exp_12", warmup=1, order_seed=77)
    assert created["attempts"] == 12
    assert created["slot_count"] == 13
    assert created["warmup_slots"] == 1
    assert len(created["series"]) == 2
    assert created["order_seed"] == 77
    slots = store.list_slots("exp_12")
    warmups = [slot for slot in slots if slot["warmup"]]
    assert len(warmups) == 1
    assert warmups[0]["state"] == "not_started"
    # Первый выданный слот — прогрев, затем чередование двух алгоритмов.
    first = coordinator.next_slot("exp_12")
    assert first is not None and first["warmup"] is True
    # В каждом повторе обе пары алгоритмов присутствуют, порядок чередуется.
    order = []
    for _ in range(6):
        item = coordinator.next_slot("exp_12")
        assert item is not None
        order.append((item["series_id"], item["repeat"], item["planner_id"]))
    by_series: dict[str, list[tuple[int, str]]] = {}
    for series_id, repeat, planner in order:
        by_series.setdefault(series_id, []).append((repeat, planner))
    for entries in by_series.values():
        repeats = sorted({repeat for repeat, _ in entries})
        assert repeats == [1, 2, 3]
        for repeat in repeats:
            planners = [p for r, p in entries if r == repeat]
            assert set(planners) == {"RRTConnect", "EST"}
        assert entries[0][1] != entries[1][1]  # соседние слоты чередуют алгоритмы
    assert first["seed"] is None
    assert first["seed_absence_reason"]
    assert first["run"]["seed"] is None
    assert first["run"]["order_seed"] == 77
    assert "start" not in str(first["run"].get("seed"))
    # Zавершаем прогревочный слот и остальные с новыми слотами смешанных исходов.
    coordinator.complete_run(first["run_id"], {"success": True, "code": "OK", "planning_time_s": 0.1})
    # Создаём ещё один эксперимент без прогрева, чтобы перебрать все 12 исходов.
    store2 = ExperimentStore(tmp_path / "store2")
    coord2 = ExperimentCoordinator(store2)
    coord2.create_experiment(plan, experiment_id="exp_mix")
    outcomes = [
        {"success": True, "code": "OK", "planning_time_s": 0.1},
        {"success": False, "code": "GOAL_STATE_INVALID", "planning_time_s": 0.05},
        {"success": False, "code": "PLANNER_TIMEOUT", "planning_time_s": 2.0},
    ]
    for index in range(12):
        slot = coord2.next_slot("exp_mix")
        assert slot is not None
        coord2.complete_run(slot["run_id"], outcomes[index % 3])
    progress = coord2.progress("exp_mix")
    assert progress["total"] == 12
    assert progress["succeeded"] == 4
    assert progress["failed"] == 4
    assert progress["timeout"] == 4
    assert progress["completed_slots"] == 12
    assert progress["status"] == "completed"
    assert progress["outcomes"]["SUCCESS"] == 4
    assert progress["outcomes"]["TIMEOUT"] == 4
    assert coord2.next_slot("exp_mix") is None
    store.close()
    store2.close()


def test_resume_after_138_of_300_and_generation_exclusivity(tmp_path):
    store = _store(tmp_path)
    coordinator = ExperimentCoordinator(store)
    plan = _plan(_request(cases=1, planners=["ompl/RRTConnect", "ompl/EST", "ompl/RRTstar"], repeats=100))
    assert plan.attempts == 300
    coordinator.create_experiment(plan, experiment_id="exp_300")
    success_count = 0
    for index in range(138):
        slot = coordinator.next_slot("exp_300")
        assert slot is not None
        coordinator.complete_run(
            slot["run_id"],
            {"success": index % 7 != 0, "code": "OK" if index % 7 != 0 else "FAILED"},
        )
        success_count += 1
    progress = coordinator.progress("exp_300")
    assert progress["completed_slots"] == 138
    assert progress["remaining_slots"] == 162
    assert coordinator.restore_task_links() == []
    # Явное продолжение пропускает все терминальные результаты.
    result = coordinator.resume(
        "exp_300",
        task_id="task_resume_1",
        expected_fingerprint=plan.fingerprint,
    )
    assert result["generation"] == 2
    assert result["skipped_terminal"] == 138
    assert result["pending_slots"] == 162
    assert result["launched_automatically"] is False
    # Второй одновременный владелец отклоняется.
    with pytest.raises(ExperimentStoreError) as error:
        coordinator.resume("exp_300", task_id="task_resume_2")
    assert error.value.code == "GENERATION_BUSY"
    launched = []

    def runner(slot):
        launched.append(slot["run_id"])
        return {"success": True, "code": "OK", "planning_time_s": 0.01}

    coordinator2 = ExperimentCoordinator(store, runner=runner)
    executed = coordinator2.execute("exp_300", task_id="task_resume_1")
    assert len(launched) == 162
    assert executed["executed"] == 162
    assert coordinator2.progress("exp_300")["completed_slots"] == 300
    assert coordinator2.progress("exp_300")["status"] == "completed"
    assert len(store.list_runs("exp_300", limit=500)["items"]) == 300
    store.close()


def test_resume_interrupted_active_slot_keeps_retry_of_and_no_auto_resume(tmp_path):
    store = _store(tmp_path)
    coordinator = ExperimentCoordinator(store)
    plan = _plan(_request(cases=1, planners=["ompl/RRTConnect"], repeats=2))
    coordinator.create_experiment(plan, experiment_id="exp_interrupt")
    first = coordinator.next_slot("exp_interrupt")
    assert first is not None
    old_run_id = first["run_id"]
    # Имитация рестарта с активным слотом: работа не запускается автоматически.
    recovered = coordinator.recover_after_restart()
    assert recovered["auto_started"] == 0
    assert recovered["interrupted_count"] == 1
    assert recovered["interrupted_slots"][0]["retry_of"] == old_run_id
    interrupted_slot = store.get_slot(first["slot_id"])
    assert interrupted_slot["state"] == "interrupted"
    assert interrupted_slot["retry_of"] == old_run_id
    assert store.get_run(old_run_id)["outcome"] == "INTERRUPTED"
    # Условия продолжения менять нельзя.
    with pytest.raises(ExperimentStoreError) as error:
        coordinator.resume("exp_interrupt", task_id="t1", overrides={"repeats": 1})
    assert error.value.code == "CONDITIONS_CHANGE_FORBIDDEN"
    resumed = coordinator.resume("exp_interrupt", task_id="t1")
    assert resumed["pending_slots"] == 2
    assert resumed["interrupted_slots"] == 1
    retry = coordinator.next_slot("exp_interrupt", task_id="t1", generation=resumed["generation"])
    assert retry is not None
    assert retry["retry_of"] == old_run_id
    assert retry["run_id"] != old_run_id
    assert retry["run"]["retry_of"] == old_run_id
    coordinator.complete_run(retry["run_id"], {"success": True, "code": "OK"})
    assert store.get_run(retry["run_id"])["retry_of"] == old_run_id
    # Два действительно одновременных продолжения допускают одного владельца.
    store2 = ExperimentStore(tmp_path / "store2")
    coord2 = ExperimentCoordinator(store2)
    coord2.create_experiment(plan, experiment_id="exp_concurrent")
    blockers = threading.Barrier(2)
    results: list[str] = []

    def attempt(task_id: str):
        blockers.wait()
        try:
            coord2.resume("exp_concurrent", task_id=task_id)
            results.append("ok")
        except ExperimentStoreError as exc:
            results.append(exc.code)

    threads = [
        threading.Thread(target=attempt, args=("task_a",)),
        threading.Thread(target=attempt, args=("task_b",)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert results.count("ok") == 1
    assert results.count("GENERATION_BUSY") == 1
    store.close()
    store2.close()


def test_cancel_queue_active_race_unavailable_and_second_package_independent(tmp_path):
    store = _store(tmp_path)
    coordinator = ExperimentCoordinator(store)
    plan = _plan(_request(cases=1, repeats=3))
    coordinator.create_experiment(plan, experiment_id="exp_cancel")
    coordinator.create_experiment(plan, experiment_id="exp_other")
    done = []
    for _ in range(2):
        slot = coordinator.next_slot("exp_cancel")
        coordinator.complete_run(slot["run_id"], {"success": True, "code": "OK"})
        done.append(slot["run_id"])
    cancelled = coordinator.request_cancel("exp_cancel", reason="Пользовательская отмена")
    assert cancelled["confirmed"] is True and cancelled["state"] == "canceled"
    assert coordinator.next_slot("exp_cancel") is None
    for run_id in done:
        assert store.get_run(run_id)["outcome"] == "SUCCESS"
    progress = coordinator.progress("exp_cancel")
    assert progress["succeeded"] == 2
    assert progress["cancelled"] >= 4
    # Второй пакет не затронут отменой.
    other = coordinator.next_slot("exp_other")
    assert other is not None
    coordinator.complete_run(other["run_id"], {"success": True, "code": "OK"})
    assert coordinator.progress("exp_other")["status"] == "running"

    # Активная отмена: подтверждение только после завершения процесса.
    store2 = ExperimentStore(tmp_path / "store2")
    coord2 = ExperimentCoordinator(store2)
    coord2.create_experiment(plan, experiment_id="exp_active")
    active = coord2.next_slot("exp_active")
    signalled = []
    coord2.register_active_process(active["run_id"], lambda run_id: signalled.append(run_id))
    pending = coord2.request_cancel("exp_active", reason="Отмена расчёта")
    assert pending["state"] == "cancel_requested"
    assert pending["confirmed"] is False and pending["stop_confirmed"] is False
    assert signalled == [active["run_id"]]
    assert coord2.next_slot("exp_active") is None
    final = coord2.complete_run(active["run_id"], {"success": True, "code": "OK", "planning_time_s": 0.2})
    assert final["run"]["outcome"] == "SUCCESS"
    assert final["experiment_status"] == "cancelled"
    assert coord2.progress("exp_active")["succeeded"] == 1
    assert store2.get_run(active["run_id"])["outcome"] == "SUCCESS"

    # Гонка с завершением: завершённый результат не затёрт отменой.
    single_plan = _plan(_request(cases=1, planners=["ompl/RRTConnect"], repeats=1))
    coord2.create_experiment(single_plan, experiment_id="exp_race")
    slot = coord2.next_slot("exp_race")
    coord2.complete_run(slot["run_id"], {"success": False, "code": "FAILED"})
    race = coord2.request_cancel("exp_race")
    assert race["success"] is False and race["code"] == "TASK_NOT_ACTIVE"
    assert race["preserved_results"] is True
    assert store2.get_run(slot["run_id"])["outcome"] == "FAILED"

    # Недоступный исполнитель не даёт ложного подтверждения отмены.
    coord2.create_experiment(plan, experiment_id="exp_unavailable")
    active2 = coord2.next_slot("exp_unavailable")
    unavailable = coord2.request_cancel("exp_unavailable", executor_available=False)
    assert unavailable["state"] == "cancel_requested"
    assert unavailable["confirmed"] is False
    assert unavailable["executor_available"] is False
    # Даже при подтверждённом флаге без зарегистрированного процесса — не подтверждено.
    unavailable2 = coord2.request_cancel("exp_unavailable", executor_available=True)
    assert unavailable2["confirmed"] is False
    assert unavailable2["stop_confirmed"] is False
    assert store2.get_run(active2["run_id"])["outcome"] == "NOT_STARTED"
    # Две отмены подряд не запускают работу.
    assert coord2.next_slot("exp_unavailable") is None
    # Пакет не импортирует ROS-команды движения и останова.
    import iiwa_planning.experiments.coordinator as module

    assert "rclpy" not in module.__dict__
    source = open(module.__file__, encoding="utf-8").read()
    for forbidden in ("publish(", "FollowJointTrajectory", "ServoCommand", "request_safety_stop"):
        assert forbidden not in source
    store.close()
    store2.close()


def test_task_links_persist_and_restore_after_restart(tmp_path):
    store = _store(tmp_path)
    coordinator = ExperimentCoordinator(store)
    plan = _plan(_request(cases=1, repeats=2))
    coordinator.create_experiment(plan, experiment_id="exp_links")
    coordinator.bind_task("task_legacy", "exp_links", series_id="series_x", state="running")
    coordinator.update_task("task_legacy", state="succeeded", result={"series_id": "series_x"})
    store.close()
    reopened = ExperimentStore(tmp_path / "store")
    coordinator2 = ExperimentCoordinator(reopened)
    links = coordinator2.restore_task_links()
    assert len(links) == 1
    assert links[0]["task_id"] == "task_legacy"
    assert links[0]["experiment_id"] == "exp_links"
    assert links[0]["series_id"] == "series_x"
    assert links[0]["state"] == "succeeded"
    assert links[0]["result"]["series_id"] == "series_x"
    assert coordinator2.get_task_link("task_legacy")["result"]["series_id"] == "series_x"
    reopened.close()
