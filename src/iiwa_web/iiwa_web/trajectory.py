"""Веб-адаптер траекторий к единому Motion Manager.

Модуль не публикует команды напрямую в контроллер привода: каждая траектория
передаётся через сервис /motion/submit, поэтому блокировка, режимы, проверка
сцены/лимитов и арбитраж Servo выполняются единым диспетчером движения.
"""

import csv
import io
from collections import deque
from datetime import datetime
from fastapi import APIRouter, File, HTTPException, Query, UploadFile
from pydantic import BaseModel, Field
from trajectory_msgs.msg import JointTrajectoryPoint

from iiwa_msgs.msg import MotionGoal, MotionRequest
from iiwa_msgs.srv import ControlMotion, SubmitMotion
from moveit_msgs.msg import RobotTrajectory

from .config_loader import load_joint_limits, load_joint_names
from .ros_node import get_bridge

router = APIRouter(prefix="/trajectory", tags=["trajectory"])

JOINT_NAMES = load_joint_names()
N_JOINTS = len(JOINT_NAMES)

_log_lines: deque[str] = deque(maxlen=300)


def _log(msg: str) -> None:
    _log_lines.append(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {msg}")


def _to_duration(seconds: float):
    from builtin_interfaces.msg import Duration

    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    return Duration(sec=sec, nanosec=nanosec)


def _validate_limits(points: list[list[float]]) -> None:
    limits = load_joint_limits()
    for row_idx, positions in enumerate(points):
        for j, (pos, (lo, hi)) in enumerate(zip(positions, limits)):
            if not (lo <= pos <= hi):
                raise HTTPException(
                    422,
                    f"Точка {row_idx + 1}, сустав {j + 1}: "
                    f"{pos:.4f} рад вне диапазона [{lo:.3f}, {hi:.3f}]",
                )


def _build_trajectory(rows: list[tuple[list[float], float]]) -> RobotTrajectory:
    """Строит moveit_msgs/RobotTrajectory для единого Motion Manager."""
    trajectory = RobotTrajectory()
    joint_trajectory = trajectory.joint_trajectory
    joint_trajectory.joint_names = list(JOINT_NAMES)
    for positions, t in rows:
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        point.velocities = [0.0] * N_JOINTS
        point.accelerations = [0.0] * N_JOINTS
        point.time_from_start = _to_duration(float(t))
        joint_trajectory.points.append(point)
    return trajectory


def _submit_trajectory(rows: list[tuple[list[float], float]]) -> dict:
    """Передаёт траекторию в Motion Manager; прямой публикации в привод нет."""
    request = SubmitMotion.Request()
    request.request.mode = "plan_and_execute"
    request.request.source = "web:trajectory"
    request.request.goal.type = "trajectory"
    request.request.goal.trajectory = _build_trajectory(rows)
    try:
        response = get_bridge().call_service(
            SubmitMotion, "/motion/submit", request, timeout=30.0
        )
    except (RuntimeError, TimeoutError) as exc:
        message = f"Motion Manager недоступен для траектории: {exc}"
        _log(f"[submit] отказ: {message}")
        raise HTTPException(503, message) from exc
    if not response.success:
        message = response.message or "Motion Manager отклонил траекторию"
        _log(f"[submit] отказ {response.code}: {message}")
        raise HTTPException(409, message)
    _log(
        f"[submit] принято Motion Manager: plan_id={response.plan_id}, "
        f"task_id={response.task_id}, mode={response.status.mode}"
    )
    return {
        "status": "sent",
        "plan_id": response.plan_id,
        "task_id": response.task_id,
        "code": response.code,
        "message": response.message,
    }


class Waypoint(BaseModel):
    positions: list[float] = Field(
        ..., min_length=N_JOINTS, max_length=N_JOINTS,
        description="Позиции суставов [j1..j7] в радианах",
    )
    time_from_start: float = Field(..., ge=0.0, description="Время от начала траектории [с]")


class SendRequest(BaseModel):
    points: list[Waypoint] = Field(..., min_length=1, description="Точки траектории")
    validate_limits: bool = Field(True, description="Проверять лимиты суставов")


@router.post("/send", summary="Отправить траекторию вручную через Motion Manager")
def send_trajectory(req: SendRequest):
    """
    Принимает список точек с позициями суставов и временем от начала.
    Передаёт траекторию в `/motion/submit` Motion Manager; прямой публикации
    в низкоуровневый контроллер привода нет.
    """
    rows = [(wp.positions, wp.time_from_start) for wp in req.points]

    if req.validate_limits:
        _validate_limits([r[0] for r in rows])

    result = _submit_trajectory(rows)
    _log(f"[send] {len(rows)} точек, t_end={rows[-1][1]:.2f}с")
    return {"status": "sent", "points": len(rows), **result}


@router.post("/send_csv", summary="Загрузить CSV и отправить траекторию через Motion Manager")
async def send_csv_trajectory(
    file: UploadFile = File(
        ...,
        description="CSV с заголовком. Колонки суставов: joint_1..joint_7 (или joint1..joint7). Колонка времени: t.",
    ),
    separator: str = Query(",", description="Разделитель колонок (например: ',' ';' '\\t')"),
    validate_limits: bool = Query(True, description="Проверять лимиты суставов"),
):
    """
    Ожидаемый формат (первая строка — обязательный заголовок):

        joint1,joint2,joint3,joint4,joint5,joint6,joint7,t
        -2.55,-0.71,-0.77,0.028,0.0,-2.09,-0.10,0.0
        -2.54,-0.71,-0.77,0.029,0.0,-2.09,-0.10,0.01

    Порядок и имена колонок произвольны — сопоставление идёт по заголовку.
    Имена суставов нормализуются: `joint_1` = `joint1` = `JOINT1`.
    Колонка времени определяется по заголовку `t`, `time` или `time_from_start`.
    Траектория передаётся только через единый Motion Manager.
    """
    sep = separator.replace("\\t", "\t")
    content = (await file.read()).decode("utf-8")
    reader = csv.reader(io.StringIO(content), delimiter=sep)

    try:
        raw_headers = next(reader)
    except StopIteration:
        raise HTTPException(422, "Файл пуст")

    headers = [h.strip() for h in raw_headers]

    def _norm(s: str) -> str:
        return s.lower().replace("_", "").replace(" ", "")

    TIME_ALIASES = {"t", "time", "timefromstart"}
    norm_joint_to_idx = {_norm(j): i for i, j in enumerate(JOINT_NAMES)}

    col_joint: dict[int, int] = {}
    col_time: int | None = None

    for col_idx, h in enumerate(headers):
        n = _norm(h)
        if n in TIME_ALIASES:
            col_time = col_idx
        elif n in norm_joint_to_idx:
            col_joint[col_idx] = norm_joint_to_idx[n]

    if col_time is None:
        raise HTTPException(
            422,
            "Колонка времени не найдена. Ожидалось одно из: t, time, time_from_start. "
            f"Заголовки: {headers}",
        )

    missing = sorted(set(range(N_JOINTS)) - set(col_joint.values()))
    if missing:
        raise HTTPException(
            422,
            f"Не найдены колонки для суставов: {[JOINT_NAMES[i] for i in missing]}",
        )

    joint_to_col = {j_idx: c_idx for c_idx, j_idx in col_joint.items()}

    rows: list[tuple[list[float], float]] = []
    for line_no, row in enumerate(reader, start=2):
        row = [c.strip() for c in row]
        if not any(row):
            continue
        if len(row) != len(headers):
            raise HTTPException(
                422,
                f"Строка {line_no}: ожидалось {len(headers)} столбцов, получено {len(row)}",
            )
        try:
            positions = [float(row[joint_to_col[i]]) for i in range(N_JOINTS)]
            t = float(row[col_time])
        except ValueError as e:
            raise HTTPException(422, f"Строка {line_no}: не удалось распарсить число — {e}")
        if t < 0:
            raise HTTPException(422, f"Строка {line_no}: t не может быть отрицательным")
        rows.append((positions, t))

    if not rows:
        raise HTTPException(422, "CSV не содержит точек траектории")

    if validate_limits:
        _validate_limits([r[0] for r in rows])

    result = _submit_trajectory(rows)
    _log(f"[csv] {file.filename} → {len(rows)} точек, t_end={rows[-1][1]:.2f}с")
    return {"status": "sent", "points": len(rows), "filename": file.filename, **result}


def request_motion_stop(
    reason: str = "Останов движения из веб-интерфейса",
    operation: str = "stop",
) -> dict:
    """Единый останов через Motion Manager: запрос и отличие от результата."""
    request = ControlMotion.Request()
    request.operation = str(operation or "stop")
    request.reason = str(reason or "Останов движения из веб-интерфейса")
    try:
        response = get_bridge().call_service(
            ControlMotion, "/motion/control", request, timeout=15.0
        )
    except (RuntimeError, TimeoutError) as exc:
        message = f"Motion Manager недоступен для останова: {exc}"
        _log(f"[stop] отказ: {message}")
        return {
            "success": False,
            "code": "MOTION_MANAGER_UNAVAILABLE",
            "message": message,
            "state": "",
            "stop_phase": "",
            "stop_confirmed": False,
            "stop_request_id": "",
            "stop_request_accepted": False,
            "fault_code": "",
        }
    status = response.status
    _log(f"[stop] {response.code}: {response.message}")
    return {
        "success": bool(response.success),
        "code": str(response.code),
        "message": str(response.message),
        "state": str(status.state),
        "locked": bool(status.locked),
        "stop_phase": str(status.stop_phase),
        "stop_confirmed": bool(status.stop_confirmed),
        "stop_request_id": str(status.stop_request_id),
        "stop_request_accepted": bool(status.stop_request_accepted),
        "fault_code": str(status.fault_code),
        "fault_message": str(status.fault_message),
        "safety_stop_requested": bool(status.safety_stop_requested),
        "safety_stop_confirmed": bool(status.safety_stop_confirmed),
    }


@router.get("/logs", summary="Последние лог-записи траекторного модуля")
def trajectory_logs(n: int = Query(50, ge=1, le=300, description="Количество последних строк")):
    lines = list(_log_lines)
    return {"lines": lines[-n:], "total_buffered": len(lines)}
