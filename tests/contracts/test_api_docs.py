"""Контракт понятности REST API /api/v1 и README для движения и Foxglove.

Проверяются русские описания, обязательные поля и рабочие примеры OpenAPI,
а также наличие в корневых README разделов про REST API, MoveIt/RViz и
высокоуровневый топик Foxglove /motion/joint_trajectory.
"""

from __future__ import annotations

import json
from pathlib import Path

from iiwa_web.main import create_app


ROOT = Path(__file__).resolve().parents[2]
VALID_PIPELINES = {
    "pilz_industrial_motion_planner",
    "ompl",
    "chomp",
    "stomp",
}


def _openapi() -> dict:
    """Собирает опубликованную схему OpenAPI без запуска ROS-узлов."""
    return create_app().openapi()


def test_motion_openapi_examples_fields_and_descriptions() -> None:
    """Примеры и описания OpenAPI объясняют единицы, frame_id, планировщики и task_id."""
    schema = _openapi()
    components = schema["components"]["schemas"]

    joints = components["MotionJointsRequest"]
    joints_example = joints.get("example") or {}
    assert joints_example.get("pipeline") in VALID_PIPELINES, joints_example
    assert joints_example.get("planner") == "PTP", joints_example
    assert joints_example.get("mode") in ("plan_only", "plan_and_execute")
    assert len(joints_example.get("joints", [])) == 7
    assert joints_example["joints"][3] == -1.57

    pose = components["MotionPoseRequest"]
    pose_example = pose.get("example") or {}
    assert pose_example.get("pipeline") in VALID_PIPELINES, pose_example
    assert pose_example.get("planner") == "LIN", pose_example
    assert pose_example.get("frame_id") in ("base_link", "world")
    assert pose_example.get("mode") in ("plan_only", "plan_and_execute")
    assert set(pose_example.get("target", {})) >= {"x", "y", "z", "a", "b", "c"}

    for name in (
        "MotionJointsRequest",
        "MotionPoseRequest",
        "MotionRelativeRequest",
        "MotionNamedRequest",
        "MotionCartesianRequest",
        "MotionCircularRequest",
        "MotionSequenceRequest",
    ):
        model = components[name]
        assert "pipeline" in model["properties"], name
        assert "planner" in model["properties"], name
        assert "mode" in model["properties"], name
        assert "рад" in json.dumps(model, ensure_ascii=False), name
    parallel = components["MotionParallelRequest"]
    assert "planners" in parallel["properties"]
    assert "pilz_industrial_motion_planner/PTP" in json.dumps(parallel, ensure_ascii=False)
    assert "рад" in json.dumps(parallel, ensure_ascii=False)

    joints_desc = joints["properties"]["joints"]["description"]
    assert "рад" in joints_desc and "joint1…joint7" in joints_desc
    pose_fields = components["MotionPoseRequest"]["properties"]
    assert "base_link" in pose_fields["frame_id"]["description"]
    assert "ABC" in pose_fields["target"]["description"]
    assert "ABC" in components["PoseInput"]["properties"]["a"]["description"]
    assert "метрах" in components["PoseInput"]["properties"]["x"]["description"]
    task_accepted = components["TaskAccepted"]
    assert "/api/v1/tasks/{task_id}" in task_accepted["description"]
    assert "/result" in task_accepted["description"]

    paths = schema["paths"]
    joints_post = paths["/api/v1/motion/joints"]["post"]
    assert "202" in joints_post["description"]
    assert "/api/v1/tasks/{task_id}" in joints_post["description"]
    assert "pilz_industrial_motion_planner/PTP" in joints_post["description"]
    pose_post = paths["/api/v1/motion/pose"]["post"]
    assert "frame_id" in pose_post["description"]
    assert "KUKA ABC" in pose_post["description"]
    assert "plan_only" in pose_post["description"]
    assert "plan_and_execute" in pose_post["description"]
    task_get = paths["/api/v1/tasks/{task_id}"]["get"]
    result_get = paths["/api/v1/tasks/{task_id}/result"]["get"]
    assert "queued" in task_get["description"]
    assert "succeeded" in task_get["description"]
    assert "TASK_NOT_FINISHED" in result_get["description"]
    assert "trajectory_id" in result_get["description"]


def test_readme_contains_actionable_api_moveit_and_foxglove_examples() -> None:
    """Оба корневых README содержат рабочие примеры API, MoveIt и Foxglove."""
    for filename in ("README.md", "README_en.md"):
        text = (ROOT / filename).read_text(encoding="utf-8")
        required = [
            "REST API /api/v1",
            "/api/v1/motion/joints",
            "/api/v1/motion/pose",
            "/api/v1/tasks/",
            "/result",
            "pilz_industrial_motion_planner",
            "PTP",
            "LIN",
            "ompl",
            "RRTConnect",
            "base_link",
            "plan_only",
            "plan_and_execute",
            "KUKA ABC",
            "/motion/follow_joint_trajectory",
            "/move_action",
            "/execute_trajectory",
            "/motion/joint_trajectory",
            "/iiwa_arm_controller/joint_trajectory",
            "/iiwa_arm_controller/follow_joint_trajectory",
            "202",
            "task_id",
            "LOCKED",
        ]
        missing = [item for item in required if item not in text]
        assert not missing, f"В {filename} не хватает разделов/примеров: {missing}"
        assert ("рад" in text) if filename == "README.md" else ("radians" in text), filename
        assert text.count("```bash") >= 4, f"В {filename} мало примеров curl"
        assert "-1.57" in text and "1.57" in text, f"В {filename} нет примера суставов work"
        assert "time_from_start" in text, f"В {filename} нет формата Foxglove"
