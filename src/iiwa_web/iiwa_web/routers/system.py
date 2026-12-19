"""Группа system: здоровье, статус, версия, режим и диагностика."""

from __future__ import annotations

from fastapi import APIRouter

from iiwa_msgs.srv import GetSimulationStatus, ListMotionTasks

from ..api_common import (
    call_ros,
    ensure_response,
    motion_status,
    motion_status_dict,
    simulation_status_dict,
)
from ..errors import ERROR_RESPONSES
from ..models import OkResponse
from ..ros_node import get_bridge

router = APIRouter(
    prefix="/api/v1/system",
    tags=["system"],
    responses=ERROR_RESPONSES,
)

API_VERSION = "v1"
PACKAGE_VERSION = "2026.5.31"


@router.get(
    "/health",
    response_model=OkResponse,
    summary="Проверка здоровья ROS-моста и Motion Manager",
    description=(
        "Проверяет доступность ROS-сервисов Motion Manager и симуляции. "
        "Возвращает 503 с единым форматом ошибки, если ROS-мост или узлы недоступны."
    ),
)
def system_health():
    """Проверка здоровья ROS-моста и Motion Manager."""
    status = motion_status().status
    simulation = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=4.0,
    )
    ensure_response(simulation, stage="чтения состояния симуляции")
    return {
        "success": True,
        "message": "ROS-мост и Motion Manager доступны",
        "status": "ok",
        "ros_connected": True,
        "api_version": API_VERSION,
        "motion_state": str(status.state),
        "simulation_mode": str(simulation.status.mode),
        "in_simulation": bool(simulation.status.in_simulation),
        "time": get_bridge().now_seconds(),
    }


@router.get(
    "/status",
    response_model=OkResponse,
    summary="Сводный статус системы",
    description="Возвращает состояние Motion Manager, симуляции и ревизию сцены.",
)
def system_status():
    """Сводный статус системы."""
    motion = motion_status().status
    simulation = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=4.0,
    )
    ensure_response(simulation, stage="чтения состояния симуляции")
    return {
        "success": True,
        "message": "Сводный статус системы получен",
        "api_version": API_VERSION,
        "motion": motion_status_dict(motion),
        "simulation": simulation_status_dict(simulation.status),
        "time": get_bridge().now_seconds(),
    }


@router.get(
    "/version",
    response_model=OkResponse,
    summary="Версия REST API и компонентов",
    description="Возвращает версию API v1 и версии пакетов веб-адаптера и сообщений.",
)
def system_version():
    """Версия REST API и компонентов."""
    motion_status()  # подтверждает доступность ROS-моста через Motion Manager
    return {
        "success": True,
        "message": "Версия REST API получена",
        "api_version": API_VERSION,
        "base_path": "/api/v1",
        "openapi_url": "/openapi.json",
        "docs_url": "/docs",
        "components": {
            "iiwa_web": PACKAGE_VERSION,
            "iiwa_msgs": "2026.5.31",
            "ros_distro": "jazzy",
        },
    }


@router.get(
    "/mode",
    response_model=OkResponse,
    summary="Текущий режим оборудования",
    description=(
        "Возвращает режим simulation или real из ROS-узла симуляции. "
        "В режиме real операции симуляции отклоняются с кодом SIMULATION_DISABLED."
    ),
)
def system_mode():
    """Текущий режим оборудования."""
    simulation = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=4.0,
    )
    ensure_response(simulation, stage="чтения режима оборудования")
    status = simulation.status
    return {
        "success": True,
        "message": f"Режим оборудования: {status.mode}",
        "mode": str(status.mode),
        "in_simulation": bool(status.in_simulation),
        "equipment_mode": "simulation" if bool(status.in_simulation) else "real",
        "world_name": str(status.world_name),
        "time": get_bridge().now_seconds(),
    }


@router.get(
    "/diagnostics",
    response_model=OkResponse,
    summary="Диагностика ROS-моста, Motion Manager и симуляции",
    description=(
        "Собирает состояние Motion Manager, симуляции, таблицу задач и "
        "краткую сводку графа ROS для поиска причины недоступности."
    ),
)
def system_diagnostics():
    """Диагностика ROS-моста, Motion Manager и симуляции."""
    motion = motion_status().status
    simulation = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=4.0,
    )
    ensure_response(simulation, stage="чтения состояния симуляции")
    tasks = call_ros(
        ListMotionTasks, "/motion/tasks", ListMotionTasks.Request(), timeout=4.0
    )
    ensure_response(tasks, stage="чтения задач Motion Manager")
    bridge = get_bridge()
    return {
        "success": True,
        "message": "Диагностика системы собрана",
        "motion": motion_status_dict(motion),
        "simulation": simulation_status_dict(simulation.status),
        "tasks": {
            "count": len(tasks.tasks),
            "states": [str(task.state) for task in tasks.tasks[-10:]],
        },
        "graph": {
            "nodes": sorted(bridge.node_names()),
            "topic_count": len(bridge.topic_names_and_types()),
            "service_count": len(bridge.service_names()),
        },
        "time": bridge.now_seconds(),
    }
