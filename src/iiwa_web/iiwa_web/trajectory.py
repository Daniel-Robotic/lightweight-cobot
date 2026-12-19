"""Веб-адаптер траекторий к ROS-хранилищу и Motion Manager.

Модуль не публикует команды напрямую в контроллер привода: импорт,
проверка и разрешение версии выполняются сервисами Motion Manager, а
исполнение идёт только через единый путь /motion/submit и контролируемый
останов /motion/control. Прямой публикации в низкоуровневый топик
контроллера здесь нет: любая передача движения принадлежит Motion Manager.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime

from iiwa_msgs.srv import ControlMotion
from .ros_node import get_bridge

_log_lines: deque[str] = deque(maxlen=300)


def _log(msg: str) -> None:
    """Добавляет строку в буфер журнала траекторного модуля."""
    _log_lines.append(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {msg}")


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
    except Exception as exc:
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
