"""MCP-сервер управления объектами сцены через те же scene_ops, что и REST.

Публикуются только инструменты объектов сцены; команды движения, симулятора
и ROS-интерфейсы напрямую не доступны. Ошибки ROS-сервисов возвращаются
структурированными словарями с кодом и русской причиной.
"""

from __future__ import annotations

import os
import pwd
import sys
from typing import Annotated, Any, Optional

try:
    from fastmcp import FastMCP
except ModuleNotFoundError:
    # В изолированном окружении с другим HOME пакет fastmcp может быть
    # установлен в пользовательский каталог реального владельца процесса.
    try:
        _pw_dir = pwd.getpwuid(os.getuid()).pw_dir
    except Exception:
        _pw_dir = ""
    _candidate = os.path.join(
        _pw_dir,
        ".local",
        "lib",
        f"python{sys.version_info.major}.{sys.version_info.minor}",
        "site-packages",
    )
    if _pw_dir and os.path.isdir(_candidate) and _candidate not in sys.path:
        sys.path.insert(0, _candidate)
    from fastmcp import FastMCP
from pydantic import Field, ValidationError

from . import scene_ops
from .errors import ApiError
from .models import SceneObjectPatchRequest, SceneObjectRequest

MCP_PATH = "/api/v1/mcp"


def _error_result(code: str, message: str) -> dict:
    """Формирует единый структурированный ответ об ошибке инструмента MCP."""
    return {
        "success": False,
        "code": str(code),
        "message": str(message),
        "error": {"code": str(code), "message": str(message)},
    }


def _api_error_result(exc: ApiError) -> dict:
    """Преобразует ApiError в структурированный ответ MCP."""
    return _error_result(exc.code, exc.message)


_VALIDATION_ERROR_TEXTS = {
    "missing": "обязательное поле не задано",
    "extra_forbidden": "неизвестное поле",
    "string_type": "должно быть строкой",
    "string_too_short": "строка не должна быть пустой",
    "literal_error": "недопустимое значение",
    "dict_type": "должно быть объектом",
    "list_type": "должно быть списком",
    "greater_than": "значение должно быть больше {gt}",
    "greater_than_equal": "значение должно быть не меньше {ge}",
    "less_than": "значение должно быть меньше {lt}",
    "less_than_equal": "значение должно быть не больше {le}",
    "finite_number": "значение должно быть конечным числом",
    "float_parsing": "должно быть числом",
    "float_type": "должно быть числом",
    "int_parsing": "должно быть целым числом",
    "int_type": "должно быть целым числом",
    "bool_type": "должно быть логическим значением",
    "bool_parsing": "должно быть логическим значением",
    "value_error": "некорректное значение",
}


def _validation_summary(exc: ValidationError) -> str:
    """Формирует русское краткое описание ошибки валидации параметров."""
    parts = []
    for error in exc.errors():
        location = ".".join(str(item) for item in error.get("loc", ())) or "параметры"
        error_type = str(error.get("type", "") or "")
        ctx = error.get("ctx", {}) or {}
        if error_type == "value_error":
            raw = ctx.get("error")
            raw_text = str(raw) if raw is not None else ""
            if raw_text and any("\u0400" <= ch <= "\u04ff" for ch in raw_text):
                message = raw_text
            else:
                message = _VALIDATION_ERROR_TEXTS.get(error_type, "некорректное значение")
        else:
            template = _VALIDATION_ERROR_TEXTS.get(error_type)
            if template is None:
                message = str(error.get("msg", "") or "некорректное значение")
            else:
                try:
                    message = template.format(**ctx)
                except Exception:
                    message = template
        parts.append(f"{location}: {message}")
    return "; ".join(parts) if parts else "некорректное значение"


def _internal_error_result(exc: Exception) -> dict:
    """Преобразует неожиданную ошибку в структурированный ответ MCP."""
    return _error_result(
        "INTERNAL_ERROR",
        f"Внутренняя ошибка операции со сценой: {exc}",
    )


def create_mcp_server() -> FastMCP:
    """Создаёт FastMCP-сервер с четырьмя инструментами объектов сцены."""
    mcp = FastMCP(
        "iiwa_scene",
        instructions=(
            "Инструменты управления объектами сцены робота: список объектов, создание, "
            "частичное изменение и удаление. Работают через общий узел сцены в режимах "
            "simulation и real; команды движения и управления симулятором не публикуются."
        ),
    )

    @mcp.tool(
        name="scene_list_objects",
        description=(
            "Возвращает полный снимок объектов сцены с ревизией, эпохой мира, "
            "признаками согласованности и устаревания и позами в кадре world."
        ),
    )
    def scene_list_objects() -> dict:
        """Возвращает список объектов сцены и состояние снимка."""
        try:
            return scene_ops.list_scene_objects()
        except ApiError as exc:
            return _api_error_result(exc)
        except Exception as exc:  # noqa: BLE001 - граница инструмента MCP
            return _internal_error_result(exc)

    @mcp.tool(
        name="scene_create_object",
        description=(
            "Создаёт объект сцены box/cylinder/sphere в метрах и углах KUKA ABC (ZYX) "
            "в радианах; frame_id и stamp задают систему координат и время измерения позы, "
            "collision_enabled управляет коллизиями и контактами, replace заменяет объект с тем же id."
        ),
    )
    def scene_create_object(
        id: Annotated[
            str,
            Field(description="Стабильный непустой идентификатор создаваемого объекта"),
        ],
        shape: Annotated[
            str,
            Field(description="Форма объекта: box, cylinder или sphere"),
        ],
        dimensions: Annotated[
            dict[str, Any],
            Field(
                description=(
                    "Размеры в метрах: box (x, y, z), cylinder (диаметр X, диаметр Y, высота Z), "
                    "sphere (равные диаметры X, Y, Z)"
                )
            ),
        ],
        pose: Annotated[
            dict[str, Any],
            Field(
                description=(
                    "Поза центра объекта в метрах и углах KUKA ABC (ZYX) в радианах"
                )
            ),
        ],
        frame_id: Annotated[
            str,
            Field(
                description="Система координат позы: world или кадр робота (например base_link)",
            ),
        ] = "world",
        stamp: Annotated[
            Optional[dict[str, Any]],
            Field(
                description=(
                    "Время измерения позы в часах ROS (sec, nanosec); не задано или ноль — "
                    "последнее доступное преобразование TF"
                )
            ),
        ] = None,
        is_static: Annotated[
            bool,
            Field(description="Признак статического объекта: True — неподвижен, False — подвижен"),
        ] = True,
        collision_enabled: Annotated[
            bool,
            Field(
                description=(
                    "Учитывать объект в коллизиях MoveIt и контактах Gazebo; "
                    "False сохраняет видимость объекта"
                )
            ),
        ] = True,
        replace: Annotated[
            bool,
            Field(description="Заменить существующий объект с тем же id"),
        ] = False,
    ) -> dict:
        """Создаёт объект сцены и возвращает подтверждённый объект и ревизию."""
        try:
            payload = {
                "id": id,
                "shape": shape,
                "dimensions": dimensions,
                "pose": pose,
                "frame_id": frame_id,
                "is_static": is_static,
                "collision_enabled": collision_enabled,
                "replace": replace,
            }
            if stamp is not None:
                payload["stamp"] = stamp
            model = SceneObjectRequest.model_validate(payload)
            return scene_ops.create_scene_object(model)
        except ApiError as exc:
            return _api_error_result(exc)
        except ValidationError as exc:
            return _error_result(
                "VALIDATION_ERROR",
                f"Некорректные параметры объекта сцены: {_validation_summary(exc)}",
            )
        except Exception as exc:  # noqa: BLE001 - граница инструмента MCP
            return _internal_error_result(exc)

    @mcp.tool(
        name="scene_update_object",
        description=(
            "Частично изменяет объект сцены по id: применяются только переданные поля "
            "(shape, dimensions, pose, frame_id, stamp, is_static, collision_enabled), "
            "остальные свойства сохраняются. Изменять id запрещено."
        ),
    )
    def scene_update_object(
        id: Annotated[
            str,
            Field(description="Идентификатор изменяемого объекта сцены"),
        ],
        shape: Annotated[
            Optional[str],
            Field(description="Новая форма объекта: box, cylinder или sphere"),
        ] = None,
        dimensions: Annotated[
            Optional[dict[str, Any]],
            Field(description="Новые размеры объекта в метрах по локальным осям"),
        ] = None,
        pose: Annotated[
            Optional[dict[str, Any]],
            Field(
                description=(
                    "Новая поза центра в метрах и углах KUKA ABC (ZYX) в радианах; "
                    "без frame_id применяется в кадре world"
                )
            ),
        ] = None,
        frame_id: Annotated[
            Optional[str],
            Field(
                description=(
                    "Новая система координат позы: world или кадр робота (например base_link); "
                    "изменяется только вместе с pose"
                )
            ),
        ] = None,
        stamp: Annotated[
            Optional[dict[str, Any]],
            Field(
                description=(
                    "Новое время измерения позы в часах ROS (sec, nanosec); ноль — "
                    "последнее доступное преобразование TF; изменяется только вместе с pose"
                )
            ),
        ] = None,
        is_static: Annotated[
            Optional[bool],
            Field(description="Новый признак статического объекта"),
        ] = None,
        collision_enabled: Annotated[
            Optional[bool],
            Field(
                description=(
                    "Новый признак учёта в коллизиях MoveIt и контактах Gazebo; "
                    "False сохраняет видимость объекта"
                )
            ),
        ] = None,
    ) -> dict:
        """Частично изменяет объект сцены и возвращает подтверждённое состояние."""
        try:
            updates: dict = {}
            if shape is not None:
                updates["shape"] = shape
            if dimensions is not None:
                updates["dimensions"] = dimensions
            if pose is not None:
                updates["pose"] = pose
            if frame_id is not None:
                updates["frame_id"] = frame_id
            if stamp is not None:
                updates["stamp"] = stamp
            if is_static is not None:
                updates["is_static"] = is_static
            if collision_enabled is not None:
                updates["collision_enabled"] = collision_enabled
            model = SceneObjectPatchRequest.model_validate(updates)
            return scene_ops.patch_scene_object(id, model)
        except ApiError as exc:
            return _api_error_result(exc)
        except ValidationError as exc:
            return _error_result(
                "VALIDATION_ERROR",
                f"Некорректные параметры объекта сцены: {_validation_summary(exc)}",
            )
        except Exception as exc:  # noqa: BLE001 - граница инструмента MCP
            return _internal_error_result(exc)

    @mcp.tool(
        name="scene_delete_object",
        description=(
            "Удаляет объект сцены по id через общий узел сцены; "
            "в симуляции объект удаляется также из Gazebo."
        ),
    )
    def scene_delete_object(
        id: Annotated[
            str,
            Field(description="Идентификатор удаляемого объекта сцены"),
        ],
    ) -> dict:
        """Удаляет объект сцены по идентификатору."""
        try:
            return scene_ops.delete_scene_object(id)
        except ApiError as exc:
            return _api_error_result(exc)
        except Exception as exc:  # noqa: BLE001 - граница инструмента MCP
            return _internal_error_result(exc)

    return mcp


def create_mcp_app(mcp: Optional[FastMCP] = None):
    """Создаёт ASGI-приложение Streamable HTTP MCP по пути /api/v1/mcp."""
    server = mcp if mcp is not None else create_mcp_server()
    # Приложение монтируется по точному префиксу /api/v1/mcp, поэтому
    # внутренний путь равен корню; middleware в main.py нормализует запрос
    # без завершающего слеша, не перехватывая остальные маршруты API.
    return server.http_app(path="/", transport="streamable-http")
