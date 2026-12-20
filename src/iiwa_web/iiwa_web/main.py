"""Точка входа веб-сервера iiwa_web с версионированным REST API /api/v1.

Все операции выполняются через единый асинхронный ROS-мост и
маршрутизаторы по областям; старые маршруты без /api/v1 удалены.
"""

from __future__ import annotations

from fastapi import FastAPI
import uvicorn

from .errors import install_error_handlers
from .ros_node import get_bridge, init_ros_node, shutdown_ros_node
from .routers import (
    benchmarks,
    cameras,
    kinematics,
    motion,
    planners,
    positions,
    robot,
    scene,
    servo,
    simulation,
    system,
    tasks,
    tools,
    trajectories,
    ws,
)
from .trajectory import request_motion_stop  # noqa: F401 - совместимый адаптер


OPENAPI_TAGS = [
    {"name": "system", "description": "Система: здоровье ROS-моста, сводный статус, версия, режим оборудования и диагностика."},
    {"name": "robot", "description": "Робот: телеметрия суставов, поза TCP, пределы, фреймы TF и контроллеры привода."},
    {"name": "motion", "description": "Движение: асинхронные задачи планирования/исполнения, единый останов, защёлка LOCKED и сброс движения."},
    {"name": "planners", "description": "Планировщики: реестр MoveIt, конвейеры, параметры и возможности."},
    {"name": "kinematics", "description": "Кинематика без движения робота: FK, IK, достижимость, якобиан, сингулярность и фреймы."},
    {"name": "servo", "description": "Servo: сессия Motion Manager, команды joints/twist/pose, останов и статус."},
    {"name": "trajectories", "description": "Траектории: импорт, версии, проверка, сглаживание, retime, экспорт и исполнение через Motion Manager."},
    {"name": "scene", "description": "Сцена: объекты Gazebo/Planning Scene, захват, освобождение и проверка коллизий."},
    {"name": "simulation", "description": "Симуляция: пауза, продолжение, шаг, сброс мира, скорость и объекты; в режиме real возвращает 409 SIMULATION_DISABLED."},
    {"name": "cameras", "description": "Камеры: список, статус, RGB PNG, глубина float32, облако XYZ float32, CameraInfo, поза и управление."},
    {"name": "tools", "description": "Инструменты: реестр tools.yaml, активный инструмент и его TCP."},
    {"name": "positions", "description": "Именованные позиции: SRDF и пользовательское хранилище Motion Manager, включая захват текущей позы."},
    {"name": "benchmarks", "description": "Бенчмарки: асинхронный запуск серии сравнения планировщиков, список, чтение и экспорт JSON/CSV."},
    {"name": "tasks", "description": "Задачи: состояния queued/running/succeeded/failed/canceled, отдельный результат и отмена через единый останов."},
]


def create_app() -> FastAPI:
    """Создаёт приложение FastAPI со всеми 14 группами /api/v1 и WebSocket."""
    app = FastAPI(
        title="REST API управления роботом KUKA iiwa 7 (версия /api/v1)",
        description=(
            "Версионированный REST API и WebSocket для управления симуляцией "
            "KUKA LBR iiwa 7 R800. Все величины в SI: метры, радианы, секунды. "
            "Ориентация задаётся углами KUKA ABC (ZYX) в радианах. "
            "Долгие операции возвращают 202 и task_id ROS-владельца; "
            "статус и результат доступны отдельно в группе tasks. "
            "WebSocket: /api/v1/ws/telemetry, /api/v1/ws/cameras/{id}/{stream}, "
            "/api/v1/ws/servo."
        ),
        version="1.0.0",
        openapi_url="/openapi.json",
        docs_url="/docs",
        redoc_url=None,
        openapi_tags=OPENAPI_TAGS,
    )
    install_error_handlers(app)
    for module in (
        system,
        robot,
        motion,
        planners,
        kinematics,
        servo,
        trajectories,
        scene,
        simulation,
        cameras,
        tools,
        positions,
        benchmarks,
        tasks,
    ):
        app.include_router(module.router)
    app.include_router(ws.router)
    return app


def main():
    """Запускает ROS-мост и HTTP-сервер /api/v1."""
    node = init_ros_node()
    host = node.get_parameter("host").value
    port = int(node.get_parameter("port").value)
    app = create_app()
    try:
        uvicorn.run(
            app,
            host=host,
            port=port,
            log_level="info",
            ws_ping_interval=1.0,
            ws_ping_timeout=1.0,
            ws_max_queue=4,
            ws_max_size=32 * 1024 * 1024,
        )
    finally:
        shutdown_ros_node()


if __name__ == "__main__":
    main()
