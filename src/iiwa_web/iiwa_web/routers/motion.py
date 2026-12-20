"""Группа motion: планирование/исполнение, останов, защёлка и сброс движения."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter
from fastapi.responses import JSONResponse
from iiwa_msgs.msg import MotionGoal, MotionRequest, PilzSegment, PlanningGoal
from iiwa_msgs.srv import SubmitMotionTask, SubmitParallelTask

from ..api_common import (
    build_motion_request,
    call_ros,
    control_motion,
    ensure_response,
    motion_status,
    motion_status_dict,
    pose_stamped_from_input,
    validate_planner_ids,
    validate_planner_selection,
)
from ..config_loader import load_joint_limits_full
from ..errors import ApiError, ERROR_RESPONSES
from ..models import (
    MotionCartesianRequest,
    MotionCircularRequest,
    MotionJointsRequest,
    MotionNamedRequest,
    MotionParallelRequest,
    MotionPoseRequest,
    MotionRelativeRequest,
    MotionSequenceRequest,
    OkResponse,
    ReasonRequest,
    TaskAccepted,
)

router = APIRouter(
    prefix="/api/v1/motion",
    tags=["motion"],
    responses=ERROR_RESPONSES,
)


def _check_joint_limits(joints: list[float]) -> None:
    """Проверяет положения суставов по joint_limits.yaml до постановки задачи."""
    limits = load_joint_limits_full()["joints"]
    for index, value in enumerate(joints, start=1):
        item = limits.get(f"joint{index}")
        if item is None:
            continue
        low = float(item["min_position"])
        high = float(item["max_position"])
        if not (low <= float(value) <= high):
            raise ApiError(
                422,
                "LIMIT_VIOLATION",
                (
                    f"Сустав joint{index}: положение {float(value):.4f} рад вне диапазона "
                    f"[{low:.3f}; {high:.3f}]"
                ),
            )


def _accepted(response):
    """Преобразует ответ ROS-владельца в 202 с task_id и state."""
    ensure_response(response, stage="постановки задачи движения")
    return JSONResponse(
        status_code=202,
        content={
            "task_id": str(response.task_id),
            "state": str(response.state or "queued"),
        },
    )


def _submit_motion(request: MotionRequest):
    """Отправляет задачу движения ROS-владельцу Motion Manager."""
    service_request = SubmitMotionTask.Request()
    service_request.request = request
    response = call_ros(
        SubmitMotionTask,
        "/motion/submit_task",
        service_request,
        timeout=8.0,
    )
    return _accepted(response)


@router.post(
    "/joints",
    status_code=202,
    response_model=TaskAccepted,
    summary="Суставное движение",
    description=(
        "Ставит в очередь Motion Manager задачу движения к семи положениям "
        "joint1…joint7 в радианах (рад) в фиксированном порядке. Обязательны поля "
        "joints, pipeline и planner; примеры допустимых пар: "
        "pilz_industrial_motion_planner/PTP, ompl/RRTConnect, chomp/CHOMP, stomp/STOMP. "
        "velocity_scale и acceleration_scale задаются в (0, 1]. mode=plan_only только "
        "проверяет и сохраняет план без движения, mode=plan_and_execute исполняет его. "
        "Успешный ответ — HTTP 202 с {task_id, state}; статус и результат читайте "
        "через GET /api/v1/tasks/{task_id} и GET /api/v1/tasks/{task_id}/result."
    ),
)
def motion_joints(model: MotionJointsRequest):
    """Суставное движение."""
    _check_joint_limits(model.joints)

    def build_goal(goal: MotionGoal, _pipeline: str, _planner: str) -> None:
        goal.joints = [float(value) for value in model.joints]

    request = build_motion_request(
        "joints", model, source="web:rest:motion_joints", goal_builder=build_goal
    )
    return _submit_motion(request)


@router.post(
    "/pose",
    status_code=202,
    response_model=TaskAccepted,
    summary="Декартово движение к позе TCP",
    description=(
        "Принимает целевую позу TCP: target.x/y/z в метрах и target.a/b/c — углы "
        "KUKA ABC (ZYX: A — рыскание, B — тангаж, C — крен) в радианах. Обязательны "
        "frame_id (base_link или world), pipeline и planner (например "
        "pilz_industrial_motion_planner/LIN для линейного движения или ompl/RRTConnect "
        "для обхода препятствий), velocity_scale и acceleration_scale в (0, 1]. "
        "mode=plan_only сохраняет план и trajectory_id без движения; mode=plan_and_execute "
        "исполняет через Motion Manager. Ответ HTTP 202 содержит task_id для опроса "
        "GET /api/v1/tasks/{task_id} и /result."
    ),
)
def motion_pose(model: MotionPoseRequest):
    """Декартово движение к позе TCP."""
    request = build_motion_request(
        "pose",
        model,
        source="web:rest:motion_pose",
        goal_builder=lambda goal, _p, _pl: setattr(
            goal,
            "pose",
            pose_stamped_from_input(model.target, model.frame_id),
        ),
    )
    return _submit_motion(request)


@router.post(
    "/relative",
    status_code=202,
    response_model=TaskAccepted,
    summary="Относительное смещение TCP",
    description=(
        "Ставит задачу относительного смещения TCP: relative.x/y/z в метрах и "
        "relative.a/b/c — KUKA ABC (ZYX) в радианах, обязательный frame_id "
        "(base_link, world или tcp), явный pipeline/planner (например "
        "pilz_industrial_motion_planner/LIN) и режим plan_only или plan_and_execute. "
        "Возвращает HTTP 202 с task_id; статус и результат — GET /api/v1/tasks/{task_id} "
        "и /result."
    ),
)
def motion_relative(model: MotionRelativeRequest):
    """Относительное смещение TCP."""
    request = build_motion_request(
        "relative",
        model,
        source="web:rest:motion_relative",
        goal_builder=lambda goal, _p, _pl: setattr(
            goal,
            "relative_pose",
            pose_stamped_from_input(model.relative, model.frame_id),
        ),
    )
    return _submit_motion(request)


@router.post(
    "/named",
    status_code=202,
    response_model=TaskAccepted,
    summary="Движение в именованную позицию",
    description=(
        "Ставит задачу движения к именованной позиции (например home, work или "
        "transport из SRDF либо GET /api/v1/positions). Обязательны name, pipeline и "
        "planner (обычно pilz_industrial_motion_planner/PTP); режим plan_only или "
        "plan_and_execute. Возвращает HTTP 202 с task_id для опроса "
        "GET /api/v1/tasks/{task_id} и /result."
    ),
)
def motion_named(model: MotionNamedRequest):
    """Движение в именованную позицию."""
    request = build_motion_request(
        "named",
        model,
        source="web:rest:motion_named",
        goal_builder=lambda goal, _p, _pl: setattr(
            goal, "named_target", str(model.name)
        ),
    )
    return _submit_motion(request)


@router.post(
    "/cartesian",
    status_code=202,
    response_model=TaskAccepted,
    summary="Движение по декартову пути Cartesian Path",
    description=(
        "Ставит задачу планирования пути через последовательность точек TCP: "
        "poses[].x/y/z в метрах и poses[].a/b/c — KUKA ABC (ZYX) в радианах. "
        "Обязательны frame_id (base_link или world), pipeline и planner (например "
        "ompl/RRTConnect, chomp/CHOMP или stomp/STOMP). mode=plan_only только строит "
        "и проверяет план без движения; mode=plan_and_execute исполняет его. "
        "Возвращает HTTP 202 с task_id; результат — /api/v1/tasks/{task_id}/result."
    ),
)
def motion_cartesian(model: MotionCartesianRequest):
    """Движение по декартову пути Cartesian Path."""

    def build_goal(goal: MotionGoal, _pipeline: str, _planner: str) -> None:
        for item in model.poses:
            goal.cartesian_poses.append(
                pose_stamped_from_input(item, model.frame_id)
            )

    request = build_motion_request(
        "cartesian_path",
        model,
        source="web:rest:motion_cartesian",
        goal_builder=build_goal,
    )
    return _submit_motion(request)


@router.post(
    "/circular",
    status_code=202,
    response_model=TaskAccepted,
    summary="Дуговое движение CIRC",
    description=(
        "Ставит задачу движения по дуге окружности: требуется pipeline "
        "pilz_industrial_motion_planner и planner CIRC, обязательный frame_id "
        "(base_link или world), target и ровно одна геометрия — center (центр "
        "окружности) или intermediate (промежуточная точка). Координаты target, "
        "center и intermediate задаются в метрах, ориентация — KUKA ABC (ZYX) в "
        "радианах. Режим plan_only или plan_and_execute; ответ HTTP 202 с task_id "
        "для GET /api/v1/tasks/{task_id} и /result."
    ),
)

def motion_circular(model: MotionCircularRequest):
    """Дуговое движение CIRC."""

    def build_goal(goal: MotionGoal, _pipeline: str, _planner: str) -> None:
        goal.pose = pose_stamped_from_input(model.target, model.frame_id)
        if model.center is not None:
            goal.has_center = True
            goal.center = pose_stamped_from_input(model.center, model.frame_id)
        if model.intermediate is not None:
            goal.has_intermediate = True
            goal.intermediate = pose_stamped_from_input(
                model.intermediate, model.frame_id
            )

    request = build_motion_request(
        "pose",
        model,
        source="web:rest:motion_circular",
        goal_builder=build_goal,
    )
    return _submit_motion(request)


@router.post(
    "/sequence",
    status_code=202,
    response_model=TaskAccepted,
    summary="Последовательность Pilz с blending",
    description=(
        "Ставит задачу последовательности сегментов ptp/lin/circ с blending: "
        "обязательны pipeline pilz_industrial_motion_planner и planner SEQUENCE, "
        "а также frame_id при наличии хотя бы одного сегмента pose. Суставные "
        "сегменты задают joints (семь положений joint1…joint7 в радианах), "
        "пространственные — метры и KUKA ABC (ZYX) в радианах. Режим plan_only или "
        "plan_and_execute; ответ HTTP 202 с task_id для опроса "
        "GET /api/v1/tasks/{task_id} и /result."
    ),
)
def motion_sequence(model: MotionSequenceRequest):
    """Последовательность Pilz с blending."""
    _pipeline, _planner, entry = validate_planner_selection(
        model.pipeline, model.planner
    )
    if not bool(entry.supports_sequence):
        raise ApiError(
            422,
            "PLANNER_GOAL_UNSUPPORTED",
            (
                f"Планировщик '{entry.id}' не поддерживает цель sequence; "
                "выберите pilz_industrial_motion_planner/SEQUENCE"
            ),
        )

    def build_goal(goal: MotionGoal, _pipeline_name: str, _planner_name: str) -> None:
        for item in model.segments:
            segment = PilzSegment()
            segment.motion = str(item.motion)
            segment.goal_type = str(item.goal_type)
            if item.goal_type == "joints" and item.joints is not None:
                segment.joints = [float(v) for v in item.joints]
            if item.pose is not None:
                segment.pose = pose_stamped_from_input(item.pose, model.frame_id)
            if item.center is not None:
                segment.has_center = True
                segment.center = pose_stamped_from_input(item.center, model.frame_id)
            if item.intermediate is not None:
                segment.has_intermediate = True
                segment.intermediate = pose_stamped_from_input(
                    item.intermediate, model.frame_id
                )
            segment.blend_radius = float(item.blend_radius)
            segment.velocity_scaling = float(item.velocity_scale)
            segment.acceleration_scaling = float(item.acceleration_scale)
            goal.segments.append(segment)

    request = build_motion_request(
        "sequence",
        model,
        source="web:rest:motion_sequence",
        goal_builder=build_goal,
    )
    return _submit_motion(request)


@router.post(
    "/parallel",
    status_code=202,
    response_model=TaskAccepted,
    summary="Параллельный расчёт кандидатов планировщиков",
    description=(
        "Ставит задачу параллельного планирования для явно перечисленных полных "
        "идентификаторов pipeline/planner_id (например "
        "pilz_industrial_motion_planner/PTP и ompl/RRTConnect) без автоматического "
        "выбора победителя и без исполнения движения. Цель задаётся goal_type "
        "(joints в радианах, pose с обязательным frame_id в метрах и KUKA ABC (ZYX) "
        "или named). Возвращает HTTP 202 с task_id; кандидаты и причины отказа — "
        "в GET /api/v1/tasks/{task_id}/result."
    ),
)
def motion_parallel(model: MotionParallelRequest):
    """Параллельный расчёт кандидатов планировщиков."""
    planners = validate_planner_ids(model.planners)
    goal = PlanningGoal()
    goal.type = str(model.goal_type)
    if model.goal_type == "joints":
        assert model.joints is not None
        _check_joint_limits(model.joints)
        goal.joints = [float(value) for value in model.joints]
    elif model.goal_type == "pose":
        assert model.target is not None and model.frame_id
        goal.pose = pose_stamped_from_input(model.target, model.frame_id)
    else:
        goal.named_target = str(model.name or "")
    goal.velocity_scaling = float(model.velocity_scale)
    goal.acceleration_scaling = float(model.acceleration_scale)
    goal.avoid_collisions = True
    service_request = SubmitParallelTask.Request()
    service_request.planners = planners
    service_request.goal = goal
    service_request.timeout = float(model.timeout)
    response = call_ros(
        SubmitParallelTask,
        "/motion/submit_parallel",
        service_request,
        timeout=8.0,
    )
    return _accepted(response)


def _control_operation(operation: str, model: Optional[ReasonRequest]) -> dict:
    """Выполняет операцию /motion/control и возвращает статус с русской причиной."""
    reason = str(model.reason if model is not None else "")
    response = control_motion(operation, reason)
    ensure_response(
        response,
        stage=f"операции управления движением '{operation}'",
        default_code="MOTION_CONTROL_FAILED",
    )
    return {
        "success": True,
        "message": str(response.message),
        "code": str(response.code),
        "state": str(response.status.state),
        "locked": bool(response.status.locked),
        "stop_phase": str(response.status.stop_phase),
        "stop_confirmed": bool(response.status.stop_confirmed),
        "stop_branch": str(response.status.stop_branch),
        "fault_code": str(response.status.fault_code),
        "fault_message": str(response.status.fault_message),
        "status": motion_status_dict(response.status),
    }


@router.post(
    "/stop",
    response_model=OkResponse,
    summary="Единый останов движения",
    description=(
        "Не требует идентификатора задачи: направляет в Motion Manager "
        "контролируемый останов stop → IDLE с подтверждением по обратной связи."
    ),
)
def motion_stop(model: Optional[ReasonRequest] = None):
    """Единый останов движения."""
    return _control_operation("stop", model)


@router.post(
    "/stop-and-lock",
    response_model=OkResponse,
    summary="Останов с защёлкой LOCKED",
    description=(
        "Не требует идентификатора задачи: выполняет stop_and_lock → STOPPING → LOCKED. "
        "Защёлка сохраняется при переподключении клиента и перезапуске API."
    ),
)
def motion_stop_and_lock(model: Optional[ReasonRequest] = None):
    """Останов с защёлкой LOCKED."""
    return _control_operation("stop_and_lock", model)


@router.post(
    "/reset",
    response_model=OkResponse,
    summary="Сброс движения и снятие блокировки",
    description=(
        "Снимает LOCKED или FAULT только после проверки контроллеров и покоя. "
        "Сбрасывает движение, но не сбрасывает мир Gazebo (эпоха мира сохраняется)."
    ),
)
def motion_reset(model: Optional[ReasonRequest] = None):
    """Сброс движения и снятие блокировки."""
    before = motion_status().status
    result = _control_operation("reset", model)
    result["simulation_reset_performed"] = False
    result["epoch_before"] = int(before.epoch)
    result["epoch_after"] = int(result["status"]["epoch"])
    return result


@router.get(
    "/status",
    response_model=OkResponse,
    summary="Состояние Motion Manager",
    description=(
        "Возвращает состояние, признак блокировки, фазу останова и причину сбоя. "
        "Чтение телеметрии доступно в том числе в состоянии LOCKED."
    ),
)
def motion_status_endpoint():
    """Состояние Motion Manager."""
    status = motion_status().status
    payload = motion_status_dict(status)
    return {
        "success": True,
        "message": "Состояние Motion Manager получено",
        **payload,
    }


@router.get(
    "/stop/status",
    response_model=OkResponse,
    summary="Состояние контролируемого останова",
    description="Возвращает фазу останова, подтверждение обратной связью, ветку и защёлку.",
)
def motion_stop_status():
    """Состояние контролируемого останова."""
    status = motion_status().status
    return {
        "success": True,
        "message": "Состояние останова получено",
        "state": str(status.state),
        "locked": bool(status.locked),
        "stop_phase": str(status.stop_phase),
        "stop_confirmed": bool(status.stop_confirmed),
        "stop_branch": str(status.stop_branch),
        "stop_request_id": str(status.stop_request_id),
        "stop_request_accepted": bool(status.stop_request_accepted),
        "fault_code": str(status.fault_code),
        "fault_message": str(status.fault_message),
        "status": motion_status_dict(status),
    }
