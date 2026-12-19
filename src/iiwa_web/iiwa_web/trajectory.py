"""Веб-адаптер траекторий к хранилищу и Motion Manager.

Модуль не публикует команды напрямую в контроллер привода: CSV или JSON
сначала импортируется и проверяется в ROS-хранилище Motion Manager, затем
получает разрешение на исполнение и исполняется только через единый
диспетчер движения. Единый путь исполнения Motion Manager использует
сервис /motion/submit; прямой публикации в низкоуровневый топик контроллера
здесь нет. Останов также проходит через /motion/control Motion Manager.
"""

import csv
import io
import json
from collections import deque
from datetime import datetime
from fastapi import APIRouter, File, HTTPException, Query, UploadFile
from pydantic import BaseModel, Field

from iiwa_msgs.srv import (
    AuthorizeTrajectory,
    ControlMotion,
    ExecuteTrajectory,
    ImportTrajectory,
)

from .config_loader import load_joint_limits, load_joint_names
from .ros_node import get_bridge

router = APIRouter(prefix="/trajectory", tags=["trajectory"])

JOINT_NAMES = load_joint_names()
N_JOINTS = len(JOINT_NAMES)

_log_lines: deque[str] = deque(maxlen=300)


def _log(msg: str) -> None:
    """Добавляет строку в буфер журнала траекторного модуля."""
    _log_lines.append(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {msg}")


def _validate_limits(points: list[list[float]]) -> None:
    """Ранняя проверка положений суставов для совместимости веб-маршрута."""
    limits = load_joint_limits()
    for row_idx, positions in enumerate(points):
        for j, (pos, (lo, hi)) in enumerate(zip(positions, limits)):
            if not (lo <= pos <= hi):
                raise HTTPException(
                    422,
                    f"Точка {row_idx + 1}, сустав {j + 1}: "
                    f"{pos:.4f} рад вне диапазона [{lo:.3f}, {hi:.3f}]",
                )


def _normalize_csv_separator(content: str, separator: str) -> str:
    """Приводит пользовательский разделитель CSV к запятой без изменения строк."""
    sep = str(separator or ",").replace("\\t", "\t")
    if sep == ",":
        return content
    if not sep or len(sep) != 1:
        raise HTTPException(422, "Разделитель CSV должен состоять из одного символа")
    try:
        rows = list(csv.reader(io.StringIO(content), delimiter=sep))
    except csv.Error as exc:
        raise HTTPException(422, f"Не удалось разобрать CSV с разделителем {sep!r}: {exc}")
    output = io.StringIO()
    writer = csv.writer(output, delimiter=",", lineterminator="\n")
    for row in rows:
        writer.writerow(row)
    return output.getvalue()


def _call_trajectory_service(
    service_type,
    service_name: str,
    request,
    timeout: float = 30.0,
):
    """Вызывает ROS-сервис Motion Manager с понятной русской ошибкой недоступности."""
    try:
        return get_bridge().call_service(service_type, service_name, request, timeout=timeout)
    except (RuntimeError, TimeoutError) as exc:
        message = f"Motion Manager недоступен для сервиса {service_name}: {exc}"
        _log(f"[store] отказ: {message}")
        raise HTTPException(503, message) from exc


def _pipeline_status(prefix: str) -> str:
    """Возвращает состояние диспетчера движения для журнала."""
    request = ControlMotion.Request()
    request.operation = "status"
    request.reason = "состояние после запроса траектории"
    try:
        response = get_bridge().call_service(
            ControlMotion, "/motion/control", request, timeout=5.0
        )
        return str(response.status.state)
    except (RuntimeError, TimeoutError):
        return ""
    except Exception:
        return ""


def _check_response(response, *, status_code: int, stage: str) -> None:
    """Преобразует отказ сервиса Motion Manager в HTTP-ошибку с русской причиной."""
    if response is None:
        message = f"Motion Manager не вернул ответ на этапе {stage}"
        _log(f"[{stage}] отказ: {message}")
        raise HTTPException(503, message)
    if not bool(response.success):
        message = str(response.message or f"Motion Manager отклонил этап {stage}")
        code = str(getattr(response, "code", "") or "")
        line = int(getattr(response, "line", 0) or 0)
        _log(f"[{stage}] отказ {code} (строка {line}): {message}")
        raise HTTPException(status_code, message)
    return


def _import_and_execute(
    *,
    format_name: str,
    content: str,
    source: str,
    mode: str = "plan_and_execute",
    filename: str = "",
) -> dict:
    """Импортирует траекторию в ROS-хранилище, проверяет, разрешает и исполняет."""
    import_request = ImportTrajectory.Request()
    import_request.format = str(format_name)
    import_request.content = str(content)
    import_request.source = source
    import_response = _call_trajectory_service(
        ImportTrajectory, "/motion/trajectories/import", import_request, timeout=30.0
    )
    _check_response(import_response, status_code=422, stage="import")
    record = import_response.trajectory
    trajectory_id = str(record.id)
    points = len(record.waypoints)
    _log(
        f"[import] {filename or source} → {trajectory_id}, точек={points}, "
        f"ревизия={int(record.revision)}, отпечаток={str(record.robot_fingerprint)[:8]}"
    )

    authorize_request = AuthorizeTrajectory.Request()
    authorize_request.trajectory_id = trajectory_id
    authorize_request.source = source
    authorize_response = _call_trajectory_service(
        AuthorizeTrajectory,
        "/motion/trajectories/authorize",
        authorize_request,
        timeout=30.0,
    )
    _check_response(authorize_response, status_code=409, stage="authorize")

    execute_request = ExecuteTrajectory.Request()
    execute_request.trajectory_id = trajectory_id
    execute_request.mode = str(mode or "plan_and_execute")
    execute_request.source = source
    execute_response = _call_trajectory_service(
        ExecuteTrajectory,
        "/motion/trajectories/execute",
        execute_request,
        timeout=60.0,
    )
    _check_response(execute_response, status_code=409, stage="execute")
    _log(
        f"[execute] {trajectory_id}: plan_id={execute_response.plan_id}, "
        f"task_id={execute_response.task_id}, state={execute_response.state}"
    )
    return {
        "status": "sent",
        "trajectory_id": trajectory_id,
        "plan_id": str(execute_response.plan_id),
        "task_id": str(execute_response.task_id),
        "state": str(execute_response.state),
        "points": points,
        "code": str(execute_response.code),
        "message": str(execute_response.message),
    }


class Waypoint(BaseModel):
    """Точка ручной траектории: семь положений суставов и время от начала."""

    positions: list[float] = Field(
        ..., min_length=N_JOINTS, max_length=N_JOINTS,
        description="Позиции суставов [j1..j7] в радианах",
    )
    time_from_start: float = Field(..., ge=0.0, description="Время от начала траектории [с]")


class SendRequest(BaseModel):
    """Запрос ручной отправки траектории через хранилище Motion Manager."""

    points: list[Waypoint] = Field(..., min_length=1, description="Точки траектории")
    validate_limits: bool = Field(True, description="Проверять лимиты суставов")


@router.post("/send", summary="Импортировать траекторию в хранилище и исполнить через Motion Manager")
def send_trajectory(req: SendRequest):
    """
    Принимает список точек с позициями суставов и временем от начала.
    Траектория импортируется в ROS-хранилище Motion Manager, проверяется,
    получает разрешение на исполнение и исполняется только единым
    диспетчером движения; прямой публикации в контроллер привода нет.
    """
    rows = [(wp.positions, wp.time_from_start) for wp in req.points]
    if req.validate_limits:
        _validate_limits([r[0] for r in rows])
    payload = {
        "schema": "iiwa-trajectory-v1",
        "joint_order": list(JOINT_NAMES),
        "units": {
            "position": "рад",
            "velocity": "рад/с",
            "acceleration": "рад/с^2",
            "time": "с",
        },
        "points": [
            {
                "time_from_start": float(t),
                "positions": [float(v) for v in positions],
            }
            for positions, t in rows
        ],
    }
    result = _import_and_execute(
        format_name="json",
        content=json.dumps(payload, ensure_ascii=False),
        source="web:trajectory",
    )
    _log(f"[send] {len(rows)} точек, t_end={rows[-1][1]:.2f}с")
    return result


@router.post("/send_csv", summary="Импортировать CSV в хранилище и исполнить через Motion Manager")
async def send_csv_trajectory(
    file: UploadFile = File(
        ...,
        description=(
            "CSV с заголовком. Обязательная колонка time_from_start в секундах "
            "и именованные столбцы joint1…joint7 (допускаются joint_1..joint_7)."
        ),
    ),
    separator: str = Query(",", description="Разделитель колонок (например: ',' ';' '\\t')"),
    validate_limits: bool = Query(True, description="Проверять лимиты суставов"),
):
    """
    Ожидаемый формат (первая строка — обязательный заголовок):

        time_from_start,joint1,joint2,joint3,joint4,joint5,joint6,joint7
        0.0,-2.55,-0.71,-0.77,0.028,0.0,-2.09,-0.10
        0.01,-2.54,-0.71,-0.77,0.029,0.0,-2.09,-0.10

    Порядок и имена колонок суставов сопоставляются по заголовку.
    Имена суставов нормализуются: `joint_1` = `joint1` = `JOINT1`.
    Ошибки входных данных возвращаются с номером строки и русской причиной;
    при отказе импорта или проверки команды на привод не отправляются.
    Траектория передаётся только через единый Motion Manager.
    """
    content = (await file.read()).decode("utf-8")
    content = _normalize_csv_separator(content, separator)
    # Параметр validate_limits сохранён для совместимости маршрута; хранилище
    # всегда проверяет пределы суставов, структуру и коллизии перед импортом.
    result = _import_and_execute(
        format_name="csv",
        content=content,
        source="web:trajectory",
        filename=file.filename or "",
    )
    _log(
        f"[csv] {file.filename} → траектория {result['trajectory_id']}, "
        f"точек={result['points']}"
    )
    return {"filename": file.filename, **result}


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
