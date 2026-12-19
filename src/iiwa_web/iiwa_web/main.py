"""Точка входа веб-сервера iiwa_web с версионированным REST API /api/v1.

Все операции выполняются через единый асинхронный ROS-мост и
маршрутизаторы по областям; старые маршруты без /api/v1 удалены.
"""

from __future__ import annotations

from fastapi import FastAPI
import uvicorn

from .config_loader import load_api_catalog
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


def _catalog_tags() -> list[dict[str, str]]:
    """Формирует русские описания тегов OpenAPI из api_endpoints.yaml."""
    try:
        catalog = load_api_catalog()
    except Exception:
        catalog = {}
    groups = catalog.get("groups", {}) if isinstance(catalog, dict) else {}
    tags: list[dict[str, str]] = []
    if isinstance(groups, dict):
        for name, data in groups.items():
            if isinstance(data, dict):
                tags.append(
                    {
                        "name": str(name),
                        "description": str(data.get("description", "")),
                    }
                )
    return tags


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
        openapi_tags=_catalog_tags(),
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
