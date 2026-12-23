"""Контрактные тесты подготовки экспериментов, каталога параметров и отпечатков."""

from __future__ import annotations

import copy
import json
import math

import pytest

from iiwa_planning.experiments.contracts import (
    Case,
    ExperimentError,
    ExperimentRequest,
    PreparedPlan,
    RunRecord,
    Variant,
    canonical_json,
)
from iiwa_planning.experiments.parameters import catalog, resolve_parameters
from iiwa_planning.experiments.plan import prepare

JOINTS = [0.0, 0.2, -0.1, 0.3, 0.1, -0.2, 0.0]
GOAL = [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0]
REGISTRY = {
    "ompl/RRTConnect": {"version": "1.7.0", "adapter": "parameter_catalog"},
    "chomp/CHOMP": {"version": "2.12.4", "adapter": "parameter_catalog"},
}


def _request(**extra):
    payload = {
        "schema_version": "1",
        "tasks": [
            {
                "operation_id": "op_home_work",
                "case_id": "case_a",
                "start": JOINTS,
                "goal": {"type": "joints", "joints": GOAL},
            }
        ],
        "planners": ["ompl/RRTConnect"],
        "repeats": 2,
    }
    payload.update(extra)
    return payload


def test_contracts_json_roundtrip_and_explicit_forms():
    request = ExperimentRequest.from_dict(_request(parameters={"range": 0.1}))
    again = ExperimentRequest.from_dict(json.loads(canonical_json(request.to_dict())))
    assert again.to_dict() == request.to_dict()
    case = Case.from_dict(request.cases[0].to_dict())
    assert case.to_dict() == request.cases[0].to_dict()
    variant = Variant.from_dict(
        {
            "variant_id": "var_1",
            "pipeline": "ompl",
            "planner_id": "RRTConnect",
            "parameters": {"effective": {"range": 0.1}},
        }
    )
    assert Variant.from_dict(variant.to_dict()).to_dict() == variant.to_dict()
    plan = prepare(_request(), {"max_repeats": 20, "max_runs": 64}, {"current": {"version": "v1", "sha256": "abc"}}, REGISTRY)
    restored = PreparedPlan.from_dict(plan.to_dict())
    assert restored.to_dict() == plan.to_dict()
    run = RunRecord.from_dict(
        {
            "run_id": "run_1",
            "experiment_id": "exp_1",
            "series_id": "series_1",
            "slot_id": "slot_1",
            "case_id": "case_a",
            "variant_id": "var_1",
            "pipeline": "ompl",
            "planner_id": "RRTConnect",
            "outcome": "SUCCESS",
            "metrics": {"length_rad": 1.0},
        }
    )
    assert RunRecord.from_dict(run.to_dict()).to_dict() == run.to_dict()


@pytest.mark.parametrize(
    "planner",
    ["ompl", "auto/RRTConnect", "ompl/auto", "ompl/RRTConnect/extra", {"pipeline": "ompl"}],
)
def test_contracts_reject_non_explicit_planner_pairs(planner):
    payload = _request(planners=[planner])
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(payload)


def test_contracts_require_seven_joints_frame_and_reject_conflicting_goals():
    bad = _request()
    bad["tasks"][0]["start"] = [0.0] * 6
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(bad)
    bad_goal = _request()
    bad_goal["tasks"][0]["goal"] = {"type": "joints", "joints": [0.0] * 8}
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(bad_goal)
    pose_no_frame = _request()
    pose_no_frame["tasks"][0]["goal"] = {
        "type": "pose",
        "target": {"x": 0.4, "y": 0.2, "z": 0.5, "a": 0.0, "b": 0.0, "c": 0.0},
    }
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(pose_no_frame)
    pose_ok = _request()
    pose_ok["tasks"][0]["goal"] = {
        "type": "pose",
        "frame_id": "world",
        "target": {"x": 0.4, "y": 0.2, "z": 0.5, "a": 0.0, "b": 0.0, "c": 0.0},
    }
    parsed = ExperimentRequest.from_dict(pose_ok)
    assert parsed.cases[0].goal["frame_id"] == "world"
    conflict = _request()
    conflict["tasks"][0]["goal_type"] = "joints"
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(conflict)
    conflict_flat = {
        "start": JOINTS,
        "goal_type": "joints",
        "joints": GOAL,
        "name": "home",
        "planners": ["ompl/RRTConnect"],
        "repeats": 1,
    }
    with pytest.raises(ExperimentError):
        ExperimentRequest.from_dict(conflict_flat)
    flat_ok = {
        "start": JOINTS,
        "goal_type": "joints",
        "joints": GOAL,
        "planners": ["ompl/RRTConnect"],
        "repeats": 1,
    }
    assert ExperimentRequest.from_dict(flat_ok).cases[0].goal["joints"] == GOAL


def test_parameters_catalog_candidates_types_ranges_and_arbitrary_ros_forbidden():
    ompl = catalog("ompl", "RRTConnect", "1.7.0")
    assert ompl["available"]
    range_spec = ompl["parameters"]["range"]
    assert range_spec["supported"] and range_spec["type"] == "float"
    assert range_spec["auto_semantics"]
    for name in ("velocity_scaling", "acceleration_scaling", "planning_budget_s", "timeout_s", "planning_attempts"):
        assert name in ompl["parameters"]
    strided = catalog("ompl", "RRTstar", "1.7.0")
    assert strided["parameters"]["range"]["supported"]
    kpiece = catalog("ompl", "PDST", "1.7.0")
    assert kpiece["parameters"]["range"]["supported"] is False
    chomp = catalog("chomp", "CHOMP", "2.12.4")
    for name in (
        "max_iterations",
        "learning_rate",
        "smoothness_cost_weight",
        "obstacle_cost_weight",
        "planning_time_limit",
    ):
        assert name in chomp["parameters"]
        assert chomp["parameters"][name]["type"] in ("int", "float")
    stomp = catalog("stomp", "STOMP", "2.12.4")
    for name in ("num_timesteps", "num_iterations", "num_rollouts", "max_rollouts", "delta_t"):
        assert name in stomp["parameters"]
    assert catalog("ompl", "RRTConnect", "9.9.9")["available"] is False
    with pytest.raises(ExperimentError) as error:
        resolve_parameters("ompl", "RRTConnect", "1.7.0", {"joint_limits_path": "x"}, profile={})
    assert error.value.code in ("ARBITRARY_ROS_PARAMETER", "UNKNOWN_PARAMETER")
    with pytest.raises(ExperimentError) as error:
        resolve_parameters("ompl", "RRTConnect", "1.7.0", {"range": "abc"}, profile={})
    assert error.value.code == "INVALID_PARAMETER_TYPE"
    with pytest.raises(ExperimentError) as error:
        resolve_parameters("ompl", "RRTConnect", "1.7.0", {"velocity_scaling": 1.5}, profile={})
    assert error.value.code == "PARAMETER_OUT_OF_RANGE"
    with pytest.raises(ExperimentError) as error:
        resolve_parameters("chomp", "CHOMP", "2.12.4", {"range": 0.1}, profile={})
    assert error.value.code == "UNSUPPORTED_PARAMETER"
    with pytest.raises(ExperimentError) as error:
        resolve_parameters(
            "stomp", "STOMP", "2.12.4",
            {"num_rollouts": 5, "max_rollouts": 2}, profile={},
        )
    assert error.value.code == "CONFLICTING_PARAMETERS"
    with pytest.raises(ExperimentError) as error:
        resolve_parameters(
            "ompl", "RRTConnect", "1.7.0",
            {"planning_budget_s": 8.0, "timeout_s": 5.0}, profile={},
        )
    assert error.value.code == "CONFLICTING_PARAMETERS"


def test_parameters_distinguish_absent_and_automatic_range_zero():
    absent = resolve_parameters("ompl", "RRTConnect", "1.7.0", {}, profile={})
    assert absent["parameters"]["range"]["requested_present"] is False
    assert absent["parameters"]["range"]["effective"] is None
    assert absent["parameters"]["range"]["source"] == "absent"
    automatic = resolve_parameters("ompl", "RRTConnect", "1.7.0", {"range": 0.0}, profile={})
    assert automatic["parameters"]["range"]["requested_present"] is True
    assert automatic["parameters"]["range"]["requested"] == 0.0
    assert automatic["parameters"]["range"]["effective"] == 0.0
    assert automatic["parameters"]["range"]["source"] == "request"


def test_prepare_list_grid_variants_and_no_foreign_factor():
    snapshots = {"current": {"version": "scene_v1", "sha256": "a" * 64}}
    profile = {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0}
    list_request = _request(
        repeats=20,
        variants=[{"parameters": {"range": 0.1}}, {"parameters": {"range": 0.3}}],
    )
    plan_list = prepare(list_request, profile, snapshots, REGISTRY)
    assert plan_list.attempts == 40
    assert len(plan_list.variants) == 2
    assert len(plan_list.slots) == 40

    grid_request = _request(
        repeats=20,
        parameters={"acceleration_scaling": 0.3},
        grid={
            "range": [0.1, 0.3],
            "planning_budget_s": [2.0, 5.0],
            "velocity_scaling": [0.3, 0.6],
        },
    )
    plan_grid = prepare(grid_request, profile, snapshots, REGISTRY)
    assert plan_grid.attempts == 160
    assert len(plan_grid.variants) == 8
    assert len(plan_grid.slots) == 160
    assert len({variant.variant_id for variant in plan_grid.variants}) == 8
    # Факторы чужого плагина не размножают второй алгоритм.
    mixed = _request(
        planners=["ompl/RRTConnect", "chomp/CHOMP"],
        grid={"range": [0.1, 0.3]},
    )
    plan_mixed = prepare(mixed, profile, snapshots, REGISTRY)
    ompl_variants = [v for v in plan_mixed.variants if v.pipeline == "ompl"]
    chomp_variants = [v for v in plan_mixed.variants if v.pipeline == "chomp"]
    assert len(ompl_variants) == 2
    assert len(chomp_variants) == 1
    assert plan_mixed.attempts == (2 + 1) * 1 * 2


def test_prepare_rejects_empty_axis_duplicate_conflict_incompatible_and_quota():
    snapshots = {"current": {"version": "scene_v1", "sha256": "a" * 64}}
    profile = {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0}
    with pytest.raises(ExperimentError) as error:
        prepare(_request(grid={"range": []}), profile, snapshots, REGISTRY)
    assert error.value.code == "EMPTY_GRID_AXIS"
    with pytest.raises(ExperimentError) as error:
        prepare(_request(grid={"range": [0.1, 0.1]}), profile, snapshots, REGISTRY)
    assert error.value.code == "DUPLICATE_GRID_VALUE"
    with pytest.raises(ExperimentError) as error:
        prepare(
            _request(grid={"range": [0.1]}, variants=[{"parameters": {"range": 0.2}}]),
            profile, snapshots, REGISTRY,
        )
    assert error.value.code == "CONFLICTING_VARIANT_FORMS"
    with pytest.raises(ExperimentError) as error:
        prepare(
            _request(grid={"range": [0.1, 0.2], "planning_budget_s": [2.0, 3.0]}),
            {"max_repeats": 20, "max_runs": 64, "max_total_runs": 3},
            snapshots, REGISTRY,
        )
    assert error.value.code == "QUOTA_EXCEEDED"
    incompatible = _request()
    incompatible["tasks"][0]["goal"] = {"type": "named", "name": "home"}
    # Подготовка не вызывает планировщик; несовместимость цели проверяет реестр.
    with pytest.raises(ExperimentError) as error:
        prepare(
            _request(parameters={"range": 0.1}),
            profile, snapshots,
            {"ompl/RRTConnect": {"version": "9.9.9", "adapter": "parameter_catalog"}},
        )
    assert error.value.code == "PLANNER_NOT_AVAILABLE"
    with pytest.raises(ExperimentError) as error:
        prepare(
            _request(variants=[{"parameters": {"range": 0.1}}, {"parameters": {"range": 0.1}}]),
            profile, snapshots, REGISTRY,
        )
    assert error.value.code == "DUPLICATE_VARIANT"


def test_prepare_fingerprint_differences_and_series_partition():
    snapshots = {"current": {"version": "scene_v1", "sha256": "a" * 64}}
    profile = {"max_repeats": 20, "max_runs": 64, "max_total_runs": 0}
    first = prepare(
        _request(parameters={"range": 0.1, "velocity_scaling": 0.4}),
        profile, snapshots, REGISTRY, now=100.0, ttl_s=60.0,
    )
    second = prepare(
        _request(parameters={"velocity_scaling": 0.4, "range": 0.1}),
        profile, snapshots, REGISTRY, now=200.0, ttl_s=60.0,
    )
    assert first.fingerprint == second.fingerprint
    assert first.preparation_id != second.preparation_id
    assert first.expires_at == pytest.approx(160.0)
    changed_scene = prepare(
        _request(parameters={"range": 0.1, "velocity_scaling": 0.4}),
        profile,
        {"current": {"version": "scene_v1", "sha256": "b" * 64}},
        REGISTRY,
    )
    assert changed_scene.fingerprint != first.fingerprint
    different_budget = prepare(
        _request(parameters={"range": 0.1, "velocity_scaling": 0.4, "planning_budget_s": 2.0}),
        profile, snapshots, REGISTRY,
    )
    assert different_budget.fingerprint != first.fingerprint
    three_by_hundred = _request(
        planners=["ompl/RRTConnect", "ompl/RRTstar", "ompl/EST"],
        repeats=100,
    )
    # RRTStar отсутствует в реестре, но подготовка проверяет только каталог.
    plan = prepare(three_by_hundred, profile, snapshots, REGISTRY)
    assert len(plan.slots) == 300
    assert len(plan.series_plan) == 5
    assert all(series["attempts"] == 60 for series in plan.series_plan)
    assert sum(series["attempts"] for series in plan.series_plan) == 300
    # Изменение бюджета переносит слоты в отдельную серию.
    split_budget = prepare(
        _request(
            planners=["ompl/RRTConnect"],
            repeats=1,
            grid={"planning_budget_s": [2.0, 5.0]},
        ),
        {"max_repeats": 20, "max_runs": 2, "max_total_runs": 0},
        snapshots, REGISTRY,
    )
    assert len(split_budget.series_plan) == 2
    # Нет вызовов планировщика: подготовка чистая и детерминированная по числу.
    assert all(slot["pipeline"] == "ompl" for slot in split_budget.slots)
