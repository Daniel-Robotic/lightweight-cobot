"""Группа tools: реестр инструментов, активный инструмент и его TCP."""

from __future__ import annotations

from fastapi import APIRouter

from ..api_common import motion_status
from ..config_loader import load_setting_profile, load_tools_registry
from ..errors import ApiError, ERROR_RESPONSES
from ..models import OkResponse

router = APIRouter(
    prefix="/api/v1/tools",
    tags=["tools"],
    responses=ERROR_RESPONSES,
)


def _active_tool_id() -> str:
    """Определяет активный инструмент из Motion Manager или профиля настроек."""
    status = motion_status().status
    name = str(getattr(status, "tool_name", "") or "").strip()
    if name:
        return name
    setting = load_setting_profile()
    tool = setting.get("tool", {}) if isinstance(setting, dict) else {}
    return str(tool.get("active", "") or "").strip()


def _tool_dict(tool_id: str, config: dict, active_id: str) -> dict:
    """Описание инструмента из tools.yaml."""
    return {
        "id": str(tool_id),
        "label": str(config.get("label", tool_id)),
        "tip_link": str(config.get("tip_link", "")),
        "tcp_link": str(config.get("tcp_link", "")),
        "active": str(tool_id) == str(active_id),
        "has_gripper": config.get("xacro") is not None,
    }


def _find_tool(tool_id: str) -> tuple[dict, dict, str]:
    """Возвращает реестр, конфигурацию и активный идентификатор или 404."""
    tools = load_tools_registry()
    active_id = _active_tool_id()
    config = tools.get(str(tool_id))
    if config is None or not isinstance(config, dict):
        raise ApiError(
            404,
            "TOOL_NOT_FOUND",
            f"Инструмент '{tool_id}' не найден в реестре tools.yaml",
        )
    return tools, config, active_id


@router.get(
    "",
    response_model=OkResponse,
    summary="Реестр инструментов",
    description="Возвращает доступные инструменты из tools.yaml и активный инструмент Motion Manager.",
)
def tools_list():
    """Реестр инструментов."""
    tools = load_tools_registry()
    active_id = _active_tool_id()
    items = [
        _tool_dict(tool_id, config, active_id)
        for tool_id, config in tools.items()
        if isinstance(config, dict)
    ]
    return {
        "success": True,
        "message": f"Получено инструментов: {len(items)}",
        "active": active_id,
        "count": len(items),
        "tools": items,
    }


@router.get(
    "/active",
    response_model=OkResponse,
    summary="Активный инструмент",
    description="Возвращает активный инструмент, его tip_link и tcp_link.",
)
def tools_active():
    """Активный инструмент."""
    tools = load_tools_registry()
    active_id = _active_tool_id()
    config = tools.get(active_id)
    if config is None or not isinstance(config, dict):
        raise ApiError(
            404,
            "TOOL_NOT_FOUND",
            f"Активный инструмент '{active_id}' не найден в реестре tools.yaml",
        )
    data = _tool_dict(active_id, config, active_id)
    return {
        "success": True,
        "message": f"Активный инструмент: {active_id}",
        "tool": data,
        **data,
    }


@router.get(
    "/{tool_id}",
    response_model=OkResponse,
    summary="Инструмент по идентификатору",
    description="Возвращает описание выбранного инструмента из реестра tools.yaml.",
)
def tools_get(tool_id: str):
    """Инструмент по идентификатору."""
    _tools, config, active_id = _find_tool(tool_id)
    data = _tool_dict(tool_id, config, active_id)
    return {
        "success": True,
        "message": f"Инструмент '{tool_id}' получен",
        "tool": data,
        **data,
    }


@router.get(
    "/{tool_id}/tcp",
    response_model=OkResponse,
    summary="TCP инструмента",
    description="Возвращает имя TCP-линка инструмента и признак его активности.",
)
def tools_tcp(tool_id: str):
    """TCP инструмента."""
    _tools, config, active_id = _find_tool(tool_id)
    return {
        "success": True,
        "message": f"TCP инструмента '{tool_id}' получен",
        "tool_id": str(tool_id),
        "tcp_link": str(config.get("tcp_link", "")),
        "tip_link": str(config.get("tip_link", "")),
        "frame_id": "base_link",
        "link_name": str(config.get("tcp_link", "")),
        "active": str(tool_id) == str(active_id),
    }
