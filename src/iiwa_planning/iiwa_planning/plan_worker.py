#!/usr/bin/env python3
"""Изолированный рабочий процесс одного кандидата параллельного планирования.

Процесс получает неизменяемый снимок Planning Scene и стартового состояния,
создаёт собственный MoveItPy, строит план реальным плагином MoveIt и
возвращает результат через файлы. Родительский сервер управляет таймаутом,
завершая процесс при превышении отведённого времени.
"""

from __future__ import annotations

import json
import math
import sys
import time
import traceback
from pathlib import Path

import numpy as np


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
        -27: "планировщик не уложился в отведённое время",
        -6: "планировщик не смог построить траекторию",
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
    request_path = Path(args["request"])
    result_path = Path(args["result"])
    trajectory_path = Path(args["trajectory"])
    request = json.loads(request_path.read_text(encoding="utf-8"))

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

    result = {
        "success": False,
        "code": utils.PlanningCode.PLANNING_FAILED,
        "message": "Планирование не выполнено",
        "timed_out": False,
        "planning_time": 0.0,
        "points": 0,
    }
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

        print("READY", flush=True)
        line = sys.stdin.readline()
        if line.strip() != "GO":
            print("CANCELLED", flush=True)
            return 2

        start_time = time.monotonic()
        plan_result = component.plan(single_plan_parameters=params, planning_scene=scene)
        elapsed = time.monotonic() - start_time
        result["planning_time"] = elapsed
        if not plan_result:
            code_value = -1
            try:
                code_value = int(plan_result.error_code.val)
            except Exception:
                pass
            result["success"] = False
            result["code"] = (
                utils.PlanningCode.PLANNER_TIMEOUT
                if code_value == -27
                else utils.PlanningCode.PLANNING_FAILED
            )
            result["timed_out"] = code_value == -27
            detail = ""
            try:
                detail = str(plan_result.error_code.message or "").strip()
            except Exception:
                detail = ""
            result["message"] = (
                f"Планировщик '{pipeline}/{planner_id}' не построил траекторию: "
                f"{_error_text(code_value)} (код MoveIt {code_value})"
                + (f": {detail}" if detail else "")
            )
        else:
            trajectory_msg = plan_result.trajectory.get_robot_trajectory_msg()
            _serialize(trajectory_path, trajectory_msg)
            points = len(trajectory_msg.joint_trajectory.points)
            result["success"] = True
            result["code"] = utils.PlanningCode.OK
            result["message"] = (
                f"План построен планировщиком '{pipeline}/{planner_id}' "
                f"({points} точек за {elapsed:.3f} с)"
            )
            result["points"] = points
    except utils.PlanningValidationError as exc:
        result["success"] = False
        result["code"] = exc.code
        result["message"] = exc.message
    except Exception as exc:
        result["success"] = False
        result["code"] = "PLANNING_FAILED"
        result["message"] = f"Ошибка рабочего процесса планирования: {exc}\n{traceback.format_exc(limit=3)}"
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
        result_path.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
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
