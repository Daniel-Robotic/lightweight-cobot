"""Группа kinematics: FK, IK, достижимость, якобиан, сингулярность и преобразования."""

from __future__ import annotations

from fastapi import APIRouter
from iiwa_msgs.srv import (
    CheckRobotState,
    ComputeFK,
    ComputeJacobian,
    GetFrameTransform,
    SolveIK,
)
from sensor_msgs.msg import JointState

from ..api_common import (
    call_ros,
    ensure_response,
    pose_fields,
    pose_stamped_fields,
    pose_stamped_from_input,
    transform_fields,
)
from ..errors import ApiError, ERROR_RESPONSES
from ..models import (
    FKRequest,
    IKRequest,
    JacobianRequest,
    OkResponse,
    ReachabilityRequest,
    SingularityRequest,
    TransformRequest,
)
from ..ros_node import get_bridge

router = APIRouter(
    prefix="/api/v1/kinematics",
    tags=["kinematics"],
    responses=ERROR_RESPONSES,
)


def _current_joints() -> list[float]:
    """Возвращает текущие положения семи суставов из /joint_states."""
    bridge = get_bridge()
    bridge.subscribe("/joint_states", JointState)
    message = bridge.wait_for_message("/joint_states", 5.0)
    if message is None or len(message.position) < 7:
        raise ApiError(
            503,
            "ROBOT_STATE_UNAVAILABLE",
            "Текущие положения суставов недоступны для кинематического расчёта",
        )
    return [float(value) for value in message.position[:7]]


@router.post(
    "/fk",
    response_model=OkResponse,
    summary="Прямая кинематика",
    description=(
        "Вычисляет позу TCP через ROS-сервис /planning/forward_kinematics для "
        "заданных или текущих положений суставов."
    ),
)
def kinematics_fk(model: FKRequest):
    """Прямая кинематика."""
    joints = [float(v) for v in model.joints] if model.joints is not None else _current_joints()
    request = ComputeFK.Request()
    request.joint_positions = joints
    request.link_name = str(model.link_name)
    request.frame_id = str(model.frame_id)
    request.check_collisions = bool(model.check_collisions)
    response = call_ros(ComputeFK, "/planning/forward_kinematics", request, timeout=8.0)
    ensure_response(response, stage="прямой кинематики")
    pose = pose_stamped_fields(response.pose, default_frame=model.frame_id)
    return {
        "success": True,
        "message": str(response.message),
        "link_name": str(model.link_name),
        **pose,
        "collision_free": bool(response.collision_free),
        "min_singular_value": float(response.min_singular_value),
        "condition_number": float(response.condition_number),
        "singular": bool(response.singular),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
    }


@router.post(
    "/ik",
    response_model=OkResponse,
    summary="Обратная кинематика",
    description="Решает ИК для целевой позы TCP в обязательном frame_id через planning_native.",
)
def kinematics_ik(model: IKRequest):
    """Обратная кинематика."""
    request = SolveIK.Request()
    request.target_pose = pose_stamped_from_input(model.target, model.frame_id)
    request.link_name = str(model.link_name)
    request.use_seed = bool(model.use_seed)
    if model.seed_positions is not None:
        request.seed_positions = [float(v) for v in model.seed_positions]
    request.timeout = float(model.timeout)
    request.check_collisions = bool(model.check_collisions)
    response = call_ros(SolveIK, "/planning/inverse_kinematics", request, timeout=10.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "Сервис обратной кинематики недоступен")
    if not bool(response.success):
        code = str(response.code or "IK_UNREACHABLE")
        message = str(response.message or "Обратная кинематика не нашла решения")
        if not any("\u0400" <= ch <= "\u04ff" for ch in message):
            message = "Обратная кинематика не нашла решения: " + message
        status = 422 if code.startswith("IK_") or code.startswith("INVALID") else 409
        raise ApiError(status, code, message)
    fk = pose_stamped_fields(response.fk_pose, default_frame=model.frame_id)
    return {
        "success": True,
        "message": str(response.message),
        "reachable": bool(response.reachable),
        "joints": [float(v) for v in response.joint_positions],
        "fk_pose": fk,
        "position_error": float(response.position_error),
        "orientation_error": float(response.orientation_error),
        "min_singular_value": float(response.min_singular_value),
        "condition_number": float(response.condition_number),
        "singular": bool(response.singular),
        "collision_free": bool(response.collision_free),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
    }


@router.post(
    "/reachability",
    response_model=OkResponse,
    summary="Проверка достижимости цели или конфигурации",
    description=(
        "Проверяет достижимость декартовой цели через ИК или допустимость "
        "конфигурации суставов через /planning/check_state без движения робота."
    ),
)
def kinematics_reachability(model: ReachabilityRequest):
    """Проверка достижимости цели или конфигурации."""
    if model.target is not None:
        request = SolveIK.Request()
        request.target_pose = pose_stamped_from_input(
            model.target, str(model.frame_id or "")
        )
        request.link_name = str(model.link_name)
        request.use_seed = False
        request.timeout = 0.5
        request.check_collisions = bool(model.check_collisions)
        response = call_ros(SolveIK, "/planning/inverse_kinematics", request, timeout=10.0)
        if response is None:
            raise ApiError(503, "ROS_UNAVAILABLE", "Сервис проверки достижимости недоступен")
        if not bool(response.success):
            code = str(response.code or "IK_UNREACHABLE")
            message = str(response.message or "Цель недостижима")
            if not any("\u0400" <= ch <= "\u04ff" for ch in message):
                message = "Цель недостижима: " + message
            raise ApiError(422, code, message)
        return {
            "success": True,
            "message": str(response.message),
            "reachable": bool(response.reachable),
            "mode": "pose",
            "joints": [float(v) for v in response.joint_positions],
            "collision_free": bool(response.collision_free),
            "singular": bool(response.singular),
            "min_singular_value": float(response.min_singular_value),
            "condition_number": float(response.condition_number),
            "revision": int(response.revision),
            "epoch": int(response.epoch),
        }
    assert model.joints is not None
    request = CheckRobotState.Request()
    request.joint_positions = [float(v) for v in model.joints]
    request.check_collisions = bool(model.check_collisions)
    request.singularity_threshold = float(model.singularity_threshold)
    response = call_ros(CheckRobotState, "/planning/check_state", request, timeout=8.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "Сервис проверки состояния недоступен")
    if not bool(response.success):
        code = str(response.code or "STATE_INVALID")
        message = str(response.message or "Состояние робота недопустимо")
        raise ApiError(422, code, message)
    if not bool(response.valid):
        raise ApiError(
            422,
            str(response.code or "STATE_INVALID"),
            str(response.message or "Конфигурация суставов недопустима"),
        )
    return {
        "success": True,
        "message": str(response.message),
        "reachable": True,
        "mode": "joints",
        "valid": bool(response.valid),
        "within_limits": bool(response.within_limits),
        "collision_free": bool(response.collision_free),
        "singular": bool(response.singular),
        "min_singular_value": float(response.min_singular_value),
        "condition_number": float(response.condition_number),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
    }


@router.post(
    "/jacobian",
    response_model=OkResponse,
    summary="Матрица Якоби 6×7",
    description="Вычисляет матрицу Якоби и метрики сингулярности через /planning/jacobian.",
)
def kinematics_jacobian(model: JacobianRequest):
    """Матрица Якоби 6×7."""
    request = ComputeJacobian.Request()
    request.joint_positions = [float(v) for v in model.joints]
    request.link_name = str(model.link_name)
    request.reference_frame = str(model.reference_frame)
    request.use_reference_point = bool(model.use_reference_point)
    if model.reference_point is not None:
        request.reference_point = [float(v) for v in model.reference_point]
    response = call_ros(ComputeJacobian, "/planning/jacobian", request, timeout=8.0)
    ensure_response(response, stage="вычисления якобиана")
    end_pose = pose_stamped_fields(response.end_effector_pose, default_frame="world")
    return {
        "success": True,
        "message": str(response.message),
        "joint_names": [str(v) for v in response.joint_names],
        "rows": int(response.rows),
        "cols": int(response.cols),
        "matrix": [float(v) for v in response.matrix],
        "min_singular_value": float(response.min_singular_value),
        "condition_number": float(response.condition_number),
        "singular": bool(response.singular),
        "end_effector_pose": end_pose,
    }


@router.post(
    "/singularity",
    response_model=OkResponse,
    summary="Оценка сингулярности конфигурации",
    description="Возвращает минимальное сингулярное число, число обусловленности и признак сингулярности.",
)
def kinematics_singularity(model: SingularityRequest):
    """Оценка сингулярности конфигурации."""
    request = ComputeJacobian.Request()
    request.joint_positions = [float(v) for v in model.joints]
    request.link_name = str(model.link_name)
    request.reference_frame = str(model.reference_frame)
    request.use_reference_point = bool(model.use_reference_point)
    if model.reference_point is not None:
        request.reference_point = [float(v) for v in model.reference_point]
    response = call_ros(ComputeJacobian, "/planning/jacobian", request, timeout=8.0)
    ensure_response(response, stage="оценки сингулярности")
    threshold = float(model.singularity_threshold)
    singular = bool(response.singular or float(response.min_singular_value) < threshold)
    return {
        "success": True,
        "message": (
            "Конфигурация близка к сингулярной"
            if singular
            else "Конфигурация несингулярна"
        ),
        "singular": singular,
        "singularity_threshold": threshold,
        "min_singular_value": float(response.min_singular_value),
        "condition_number": float(response.condition_number),
        "code": "SINGULAR_CONFIGURATION" if singular else "OK",
        "end_effector_pose": pose_stamped_fields(
            response.end_effector_pose, default_frame="world"
        ),
    }


@router.post(
    "/transform",
    response_model=OkResponse,
    summary="Преобразование между фреймами",
    description="Вычисляет преобразование from_frame → to_frame при заданной или текущей конфигурации.",
)
def kinematics_transform(model: TransformRequest):
    """Преобразование между фреймами."""
    joints = [float(v) for v in model.joints] if model.joints is not None else _current_joints()
    request = GetFrameTransform.Request()
    request.joint_positions = joints
    request.from_frame = str(model.from_frame)
    request.to_frame = str(model.to_frame)
    response = call_ros(GetFrameTransform, "/planning/frame_transform", request, timeout=8.0)
    ensure_response(response, stage="преобразования фреймов")
    payload = transform_fields(
        response.transform,
        str(response.parent_frame or model.from_frame),
        str(response.child_frame or model.to_frame),
        None,
    )
    return {
        "success": True,
        "message": str(response.message),
        "parent_frame": str(response.parent_frame),
        "child_frame": str(response.child_frame),
        "transform": payload,
        **payload,
    }
