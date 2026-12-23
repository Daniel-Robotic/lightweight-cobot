#!/usr/bin/env python3
"""Изолированный рабочий процесс одного кандидата параллельного планирования.

Процесс получает неизменяемый снимок Planning Scene и стартового состояния,
создаёт собственный MoveItPy, строит план реальным плагином MoveIt и
возвращает результат через файлы. Родительский сервер управляет таймаутом,
завершая процесс при превышении отведённого времени.
"""

from __future__ import annotations

import copy
import json
import math
import resource
import sys
import time
import traceback
from pathlib import Path

import numpy as np


MOVEIT_TIMED_OUT = -6
MOVEIT_GOAL_STATE_INVALID = -27


def classify_moveit_error(code_value: int, message: str = "") -> dict:
    """Различает TIMED_OUT (−6) и GOAL_STATE_INVALID (−27) MoveIt Jazzy."""
    code = int(code_value)
    if code == MOVEIT_TIMED_OUT:
        return {
            "outcome": "TIMEOUT",
            "code": "PLANNER_TIMEOUT",
            "moveit_code": code,
            "timed_out": True,
            "goal_state_invalid": False,
            "message": "Планировщик не уложился в отведённый бюджет времени (TIMED_OUT)",
        }
    if code == MOVEIT_GOAL_STATE_INVALID:
        return {
            "outcome": "FAILED",
            "code": "GOAL_STATE_INVALID",
            "moveit_code": code,
            "timed_out": False,
            "goal_state_invalid": True,
            "message": "Целевое состояние недопустимо для планирования (GOAL_STATE_INVALID)",
        }
    return {
        "outcome": "FAILED",
        "code": "PLANNING_FAILED",
        "moveit_code": code,
        "timed_out": False,
        "goal_state_invalid": False,
        "message": _error_text(code),
    }


def resolve_execution_budgets(
    requested_planning_s: float | None,
    *,
    profile_planning_s: float | None,
    plugin_internal_limit_s: float | None,
    timeout_s: float | None,
) -> dict:
    """Сохраняет раздельно бюджет запроса, лимит профиля/плагина и таймаут."""
    requested = (
        float(requested_planning_s)
        if requested_planning_s is not None and float(requested_planning_s) > 0.0
        else None
    )
    internal = (
        float(plugin_internal_limit_s)
        if plugin_internal_limit_s is not None and float(plugin_internal_limit_s) > 0.0
        else None
    )
    profile = (
        float(profile_planning_s)
        if profile_planning_s is not None and float(profile_planning_s) > 0.0
        else None
    )
    timeout = (
        float(timeout_s)
        if timeout_s is not None and float(timeout_s) > 0.0
        else None
    )
    if internal is None:
        internal = profile
    if requested is not None:
        effective = requested
    elif profile is not None:
        effective = profile
    else:
        effective = 2.0
    if internal is not None:
        effective = min(effective, internal)
    if timeout is not None:
        effective = min(effective, timeout)
    return {
        "requested_planning_s": requested,
        "profile_planning_s": profile,
        "plugin_internal_limit_s": internal,
        "timeout_s": timeout,
        "effective_planning_time_s": float(effective),
        "priority_rule": (
            "явный бюджет запроса ограничивается внутренним лимитом плагина "
            "и внешним таймаутом процесса; фактические ограничения фиксируются отдельно"
        ),
    }


def collect_process_resources() -> dict:
    """Возвращает процессорное время и пик резидентной памяти процесса."""
    usage = resource.getrusage(resource.RUSAGE_SELF)
    children = resource.getrusage(resource.RUSAGE_CHILDREN)
    return {
        "scope": "process_self",
        "units": {"cpu": "с", "memory": "МБ"},
        "user_cpu_s": float(usage.ru_utime),
        "system_cpu_s": float(usage.ru_stime),
        "total_cpu_s": float(usage.ru_utime + usage.ru_stime),
        "peak_rss_mb": float(usage.ru_maxrss) / 1024.0,
        "children_user_cpu_s": float(children.ru_utime),
        "children_system_cpu_s": float(children.ru_stime),
        "children_peak_rss_mb": float(children.ru_maxrss) / 1024.0,
    }


def make_stage_record(
    stage: str,
    status: str,
    *,
    started_at: float | None = None,
    finished_at: float | None = None,
    code: str = "",
    message: str = "",
    details: dict | None = None,
) -> dict:
    """Формирует запись этапа с монотонными границами и длительностью."""
    duration = (
        max(0.0, float(finished_at) - float(started_at))
        if started_at is not None and finished_at is not None
        else None
    )
    return {
        "stage": str(stage),
        "status": str(status),
        "started_at": started_at,
        "finished_at": finished_at,
        "duration_s": duration,
        "code": str(code),
        "message": str(message),
        "details": copy.deepcopy(details or {}),
    }


def classify_termination(
    returncode: int | None,
    *,
    cancelled: bool = False,
    timed_out: bool = False,
    elapsed_s: float | None = None,
    timeout_s: float | None = None,
) -> dict:
    """Классифицирует прекращение процесса отдельно от отказа планировщика."""
    if cancelled:
        return {
            "outcome": "CANCELLED",
            "code": "CANCELLED",
            "timed_out": False,
            "cancelled": True,
            "aborted": False,
            "planning_time_s": elapsed_s,
            "message": "Рабочий процесс планирования отменён пользователем",
        }
    if timed_out:
        return {
            "outcome": "TIMEOUT",
            "code": "PLANNER_TIMEOUT",
            "timed_out": True,
            "cancelled": False,
            "aborted": False,
            "planning_time_s": float(timeout_s) if timeout_s is not None else elapsed_s,
            "message": (
                "Рабочий процесс остановлен по внешнему таймауту"
                + (f" {float(timeout_s):.3f} с" if timeout_s is not None else "")
            ),
        }
    if returncode is not None and int(returncode) != 0:
        return {
            "outcome": "ABORTED",
            "code": "WORKER_TERMINATED",
            "timed_out": False,
            "cancelled": False,
            "aborted": True,
            "planning_time_s": None,
            "message": f"Рабочий процесс аварийно завершился с кодом {int(returncode)}",
        }
    return {
        "outcome": "FAILED",
        "code": "PLANNING_FAILED",
        "timed_out": False,
        "cancelled": False,
        "aborted": False,
        "planning_time_s": elapsed_s,
        "message": "Рабочий процесс завершился без подтверждённого результата",
    }


def write_local_params_file(path: str | Path, node_name: str, parameters: dict) -> Path:
    """Пишет локальную копию параметров узла, не изменяя исходный словарь."""
    import yaml

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = {str(node_name): {"ros__parameters": copy.deepcopy(parameters)}}
    target.write_text(
        yaml.safe_dump(payload, allow_unicode=True, sort_keys=True),
        encoding="utf-8",
    )
    return target


def _parse_args(argv: list[str]) -> dict:
    """Разбирает аргументы до секции --ros-args."""
    values = {}
    index = 0
    while index < len(argv):
        item = argv[index]
        if item == "--ros-args":
            break
        if item.startswith("--") and index + 1 < len(argv):
            values[item[2:].replace("-", "_")] = argv[index + 1]
            index += 2
            continue
        index += 1
    return values


def _deserialize(path: str, message_type):
    """Читает CDR-сообщение ROS 2 из файла."""
    from rclpy.serialization import deserialize_message

    data = Path(path).read_bytes()
    return deserialize_message(data, message_type)


def _serialize(temp_path: Path, message) -> None:
    """Записывает CDR-сообщение ROS 2 во временный файл."""
    from rclpy.serialization import serialize_message

    temp_path.write_bytes(serialize_message(message))


def _error_text(code_value: int) -> str:
    """Возвращает русское пояснение кода ошибки MoveIt."""
    mapping = {
        -27: "целевое состояние недопустимо для планирования (GOAL_STATE_INVALID)",
        -6: "планировщик не уложился в отведённое время (TIMED_OUT)",
        -2: "запрос недопустим или путь заблокирован для выбранного планировщика",
        -17: "недопустимое начальное состояние робота",
        -3: "неизвестная группа планирования",
        -1: "планирование завершилось неудачей",
        99999: "планировщик завершился с ошибкой",
    }
    return mapping.get(int(code_value), f"код ошибки MoveIt {code_value}")


def _lookup_world_from_frame(scene, state, frame: str) -> np.ndarray:
    """Возвращает матрицу перехода из frame в кадр планирования."""
    planning_frame = str(scene.planning_frame or "world")
    frame = str(frame or "").strip()
    if not frame or frame == planning_frame:
        return np.eye(4, dtype=float)
    if not scene.knows_frame_transform(frame):
        from iiwa_planning.planning_utils import PlanningCode, PlanningValidationError

        raise PlanningValidationError(
            PlanningCode.UNKNOWN_FRAME,
            f"Неизвестный фрейм позы '{frame}' для кадра планирования '{planning_frame}'",
        )
    try:
        matrix = np.asarray(state.get_global_link_transform(frame), dtype=float)
        if matrix.shape == (4, 4):
            return matrix
    except Exception:
        pass
    matrix = np.asarray(scene.get_frame_transform(frame), dtype=float)
    if matrix.shape != (4, 4):
        from iiwa_planning.planning_utils import PlanningCode, PlanningValidationError

        raise PlanningValidationError(
            PlanningCode.UNKNOWN_FRAME,
            f"Не удалось получить преобразование фрейма '{frame}'",
        )
    return matrix


def _build_scene(model, scene_msg):
    """Создаёт локальную копию Planning Scene из снимка сообщения."""
    from moveit.core.planning_scene import PlanningScene
    from iiwa_planning import planning_benchmarks as benchmarks

    scene = PlanningScene(model)
    if scene_msg is not None:
        try:
            scene.process_planning_scene_world(scene_msg.world)
        except Exception:
            for obj in scene_msg.world.collision_objects:
                scene.apply_collision_object(obj)
        acm = benchmarks.build_allowed_collision_matrix(scene_msg)
        if acm is not None:
            try:
                scene.allowed_collision_matrix = acm
            except Exception:
                pass
        attached = getattr(scene_msg.robot_state, "attached_collision_objects", [])
        for item in attached:
            try:
                scene.process_attached_collision_object(item)
            except Exception:
                pass
    return scene


def _make_state(model, group_name: str, joints: list[float]):
    """Создаёт RobotState по положениям суставов группы."""
    from moveit.core.robot_state import RobotState

    state = RobotState(model)
    state.set_joint_group_positions(group_name, [float(value) for value in joints])
    state.update()
    return state


def run_worker(args: dict) -> int:
    """Инициализирует MoveItPy, сообщает готовность и выполняет план."""
    process_started = time.monotonic()
    request_path = Path(args["request"])
    result_path = Path(args["result"])
    trajectory_path = Path(args["trajectory"])
    stages: dict = {}
    timings: dict = {}
    result = {
        "schema_version": "1",
        "success": False,
        "outcome": "FAILED",
        "code": "PLANNING_FAILED",
        "message": "Планирование не выполнено",
        "timed_out": False,
        "cancelled": False,
        "aborted": False,
        "goal_state_invalid": False,
        "planning_time": None,
        "points": 0,
        "stages": stages,
        "timings": timings,
        "resources": {},
        "request_parameters": {},
        "passed_parameters": {},
        "normalization": {
            "status": "not_run",
            "reason": "нормализация TOTG выполняется владельцем архива после исходного ответа",
        },
        "analysis": {
            "status": "not_run",
            "reason": "анализ готового пути выполняется отдельно и не создаёт времени поиска",
        },
    }
    prepare_started = time.monotonic()
    try:
        request = json.loads(request_path.read_text(encoding="utf-8"))
    except Exception as exc:
        result["code"] = "INVALID_WORKER_REQUEST"
        result["message"] = f"Не удалось прочитать запрос рабочего процесса: {exc}"
        result["outcome"] = "FAILED"
        stages["prepare"] = make_stage_record(
            "prepare", "failed", started_at=prepare_started,
            finished_at=time.monotonic(), code=result["code"], message=result["message"],
        )
        result["stages"] = stages
        result["resources"] = collect_process_resources()
        result_path.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
        return 1
    result["request_parameters"] = copy.deepcopy(
        request.get("requested_parameters")
        or request.get("parameters")
        or {}
    )
    result["passed_parameters"] = copy.deepcopy(
        request.get("effective_parameters")
        or request.get("passed_parameters")
        or {}
    )

    import subprocess

    import rclpy
    from moveit.planning import MoveItPy, PlanRequestParameters
    from moveit.core.robot_state import RobotState
    from moveit_msgs.msg import Constraints, PlanningScene
    from geometry_msgs.msg import PoseStamped
    from iiwa_planning import planning_utils as utils

    goal_type = __import__("iiwa_msgs.msg", fromlist=["PlanningGoal"]).PlanningGoal
    goal_msg = _deserialize(request["goal_file"], goal_type)
    scene_msg = _deserialize(request["scene_file"], PlanningScene)
    group_name = request["group_name"]
    pose_link = request["pose_link"]
    pipeline = request["pipeline"]
    planner_id = request["planner_id"]
    start_joints = [float(value) for value in request["start_joints"]]
    timeout = float(request.get("timeout", 0.0) or 0.0)

    publisher_process = None
    rclpy.init()
    moveit = None
    try:
        # Рабочий процесс работает в собственном ROS_DOMAIN_ID и запускает
        # отдельный процесс-публикатор стартового снимка /joint_states, чтобы
        # MoveItPy не зависел от внешней симуляции и других кандидатов.
        publisher_process = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "iiwa_planning.state_publisher",
                json.dumps(start_joints),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        time.sleep(0.4)
        moveit = MoveItPy(node_name=request["node_name"])
        model = moveit.get_robot_model()
        component = moveit.get_planning_component(group_name)
        scene = _build_scene(model, scene_msg)
        start_state = _make_state(model, group_name, start_joints)
        component.set_start_state(robot_state=start_state)

        if goal_msg.type == "joints":
            goal_joints = utils.check_joint_vector(list(goal_msg.joints))
            goal_state = _make_state(model, group_name, goal_joints)
            component.set_goal_state(robot_state=goal_state)
        elif goal_msg.type == "pose":
            matrix = utils.transform_pose_into_world(
                goal_msg.pose,
                lambda frame: _lookup_world_from_frame(scene, start_state, frame),
            )
            target_pose = PoseStamped()
            target_pose.header.frame_id = str(scene.planning_frame or "world")
            target_pose.header.stamp = goal_msg.pose.header.stamp
            utils.matrix_to_pose(matrix, target_pose.pose)
            component.set_goal_state(pose_stamped_msg=target_pose, pose_link=pose_link)
        elif goal_msg.type == "named":
            component.set_goal_state(configuration_name=str(goal_msg.named_target))
        else:
            raise utils.PlanningValidationError(
                utils.PlanningCode.INVALID_GOAL_TYPE,
                f"Рабочий процесс не поддерживает тип цели '{goal_msg.type}'",
            )

        if goal_msg.use_path_constraints:
            component.set_path_constraints(goal_msg.path_constraints)
        else:
            component.set_path_constraints(Constraints())

        params = PlanRequestParameters(moveit, group_name)
        params.planning_pipeline = pipeline
        params.planner_id = planner_id
        planning_time = float(goal_msg.planning_time or 0.0)
        if planning_time <= 0.0:
            planning_time = 2.0
        if timeout > 0.0:
            planning_time = min(planning_time, max(timeout, 0.001))
        params.planning_time = planning_time
        params.planning_attempts = int(goal_msg.planning_attempts) if goal_msg.planning_attempts > 0 else 1
        params.max_velocity_scaling_factor = float(goal_msg.velocity_scaling or 0.3)
        params.max_acceleration_scaling_factor = float(goal_msg.acceleration_scaling or 0.3)
        result["passed_parameters"] = {
            **result.get("passed_parameters", {}),
            "pipeline": pipeline,
            "planner_id": planner_id,
            "planning_time_s": float(params.planning_time),
            "planning_attempts": int(params.planning_attempts),
            "velocity_scaling": float(params.max_velocity_scaling_factor),
            "acceleration_scaling": float(params.max_acceleration_scaling_factor),
            "timeout_s": timeout,
        }
        prepare_finished = time.monotonic()
        timings["prepare_s"] = prepare_finished - prepare_started
        stages["prepare"] = make_stage_record(
            "prepare", "ok", started_at=prepare_started, finished_at=prepare_finished,
        )

        print("READY", flush=True)
        line = sys.stdin.readline()
        if line.strip() != "GO":
            result["cancelled"] = True
            result["outcome"] = "CANCELLED"
            result["code"] = "CANCELLED"
            result["message"] = "Рабочий процесс отменён до вызова планирования"
            stages["plan"] = make_stage_record(
                "plan", "cancelled", code="CANCELLED", message=result["message"],
            )
            stages["transfer"] = make_stage_record(
                "transfer", "skipped", code="CANCELLED", message="Вызов планирования отменён",
            )
            print("CANCELLED", flush=True)
            return 2

        plan_started = time.monotonic()
        plan_result = component.plan(single_plan_parameters=params, planning_scene=scene)
        elapsed = time.monotonic() - plan_started
        result["planning_time"] = float(elapsed)
        timings["plan_s"] = float(elapsed)
        result["analysis"] = {
            "status": "skipped",
            "reason": "анализ выполняется отдельно и не изменяет время поиска plan()",
            "planning_time_s_created": False,
        }
        stages["analysis"] = make_stage_record(
            "analysis", "not_run", code="ANALYSIS_OUT_OF_SEARCH_SCOPE",
            message="Анализ выполняется владельцем архива и не создаёт времени поиска",
        )
        if not plan_result:
            code_value = -1
            try:
                code_value = int(plan_result.error_code.val)
            except Exception:
                pass
            failure = classify_moveit_error(code_value)
            result["success"] = False
            result["outcome"] = failure["outcome"]
            result["code"] = failure["code"]
            result["moveit_code"] = int(code_value)
            result["timed_out"] = bool(failure["timed_out"])
            result["goal_state_invalid"] = bool(failure["goal_state_invalid"])
            detail = ""
            try:
                detail = str(plan_result.error_code.message or "").strip()
            except Exception:
                detail = ""
            result["message"] = (
                f"Планировщик '{pipeline}/{planner_id}' не построил траекторию: "
                f"{failure['message']} (код MoveIt {code_value})"
                + (f": {detail}" if detail else "")
            )
            stages["plan"] = make_stage_record(
                "plan", "timeout" if result["timed_out"] else "failed",
                started_at=plan_started, finished_at=time.monotonic(),
                code=result["code"], message=result["message"],
                details={"moveit_code": int(code_value)},
            )
            stages["transfer"] = make_stage_record(
                "transfer", "not_run", code=result["code"],
                message="Траектория не получена: передача не выполнялась",
            )
        else:
            transfer_started = time.monotonic()
            try:
                trajectory_msg = plan_result.trajectory.get_robot_trajectory_msg()
                _serialize(trajectory_path, trajectory_msg)
                transfer_finished = time.monotonic()
                points = len(trajectory_msg.joint_trajectory.points)
                result["success"] = True
                result["outcome"] = "SUCCESS"
                result["code"] = utils.PlanningCode.OK
                result["message"] = (
                    f"План построен планировщиком '{pipeline}/{planner_id}' "
                    f"({points} точек за {elapsed:.3f} с)"
                )
                result["points"] = points
                result["raw_trajectory_file"] = str(trajectory_path)
                stages["plan"] = make_stage_record(
                    "plan", "ok", started_at=plan_started, finished_at=transfer_started,
                    details={"moveit_code": 1, "points": points},
                )
                stages["transfer"] = make_stage_record(
                    "transfer", "ok", started_at=transfer_started,
                    finished_at=transfer_finished, details={"points": points},
                )
                timings["transfer_s"] = transfer_finished - transfer_started
            except Exception as exc:
                result["success"] = False
                result["outcome"] = "FAILED"
                result["code"] = "TRANSFER_FAILED"
                result["message"] = f"Не удалось передать исходную траекторию: {exc}"
                stages["plan"] = make_stage_record(
                    "plan", "ok", started_at=plan_started, finished_at=transfer_started,
                )
                stages["transfer"] = make_stage_record(
                    "transfer", "failed", started_at=transfer_started,
                    finished_at=time.monotonic(), code=result["code"],
                    message=result["message"],
                )
    except utils.PlanningValidationError as exc:
        result["success"] = False
        result["outcome"] = "FAILED"
        result["code"] = exc.code
        result["message"] = exc.message
        if "prepare" not in stages:
            stages["prepare"] = make_stage_record(
                "prepare", "failed", started_at=prepare_started,
                finished_at=time.monotonic(), code=exc.code, message=exc.message,
            )
        stages.setdefault(
            "plan",
            make_stage_record("plan", "not_run", code=exc.code, message=exc.message),
        )
    except Exception as exc:
        result["success"] = False
        result["outcome"] = "FAILED"
        result["code"] = "PLANNING_FAILED"
        result["message"] = (
            f"Ошибка рабочего процесса планирования: {exc}\n"
            f"{traceback.format_exc(limit=3)}"
        )
        if "prepare" not in stages:
            stages["prepare"] = make_stage_record(
                "prepare", "failed", started_at=prepare_started,
                finished_at=time.monotonic(), code=result["code"], message=result["message"],
            )
        stages.setdefault(
            "plan",
            make_stage_record("plan", "failed", code=result["code"], message=result["message"]),
        )
    finally:
        if publisher_process is not None:
            try:
                publisher_process.terminate()
                publisher_process.wait(timeout=1.0)
            except Exception:
                try:
                    publisher_process.kill()
                except Exception:
                    pass
        result["resources"] = collect_process_resources()
        process_finished = time.monotonic()
        stages["process"] = make_stage_record(
            "process", "ok", started_at=process_started, finished_at=process_finished,
            details={"outcome": result.get("outcome", "")},
        )
        stages.setdefault(
            "analysis",
            make_stage_record(
                "analysis", "not_run",
                message="Анализ выполняется отдельно и не создаёт времени поиска",
            ),
        )
        stages.setdefault(
            "write", make_stage_record("write", "in_progress"),
        )
        result["stages"] = stages
        timings["process_s"] = process_finished - process_started
        result["timings"] = timings
        write_started = time.monotonic()
        # Первая запись измеряет стоимость записи; итоговая запись содержит её длительность.
        result_path.write_text(
            json.dumps(result, ensure_ascii=False, sort_keys=True),
            encoding="utf-8",
        )
        write_finished = time.monotonic()
        stages["write"] = make_stage_record(
            "write", "ok", started_at=write_started, finished_at=write_finished,
        )
        timings["write_s"] = write_finished - write_started
        try:
            result_path.write_text(
                json.dumps(result, ensure_ascii=False, sort_keys=True),
                encoding="utf-8",
            )
        except Exception:
            pass
        try:
            if moveit is not None:
                moveit.shutdown()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
    print("DONE", flush=True)
    return 0

def main() -> None:
    """Точка входа рабочего процесса."""
    args = _parse_args(sys.argv[1:])
    try:
        code = run_worker(args)
    except Exception as exc:  # pragma: no cover - аварийная диагностика
        result_path = args.get("result")
        if result_path:
            Path(result_path).write_text(
                json.dumps(
                    {
                        "success": False,
                        "code": "PLANNING_FAILED",
                        "message": f"Критическая ошибка рабочего процесса: {exc}",
                        "timed_out": False,
                        "planning_time": 0.0,
                        "points": 0,
                    },
                    ensure_ascii=False,
                ),
                encoding="utf-8",
            )
        print(f"FATAL: {exc}", file=sys.stderr, flush=True)
        code = 1
    sys.stdout.flush()
    sys.stderr.flush()
    # Завершаем процесс без ожидания фоновых потоков MoveItPy.
    __import__("os")._exit(code)


if __name__ == "__main__":
    main()
