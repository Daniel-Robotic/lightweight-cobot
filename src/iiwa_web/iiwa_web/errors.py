"""Единый формат ошибок REST API /api/v1 и русская локализация проверок."""

from __future__ import annotations

from typing import Any, Optional

from fastapi import FastAPI, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from starlette.exceptions import HTTPException as StarletteHTTPException

from .models import ErrorResponse


class ApiError(Exception):
    """Ошибка API со стабильным кодом, русским сообщением и HTTP-статусом."""

    def __init__(
        self,
        status_code: int,
        code: str,
        message: str,
        *,
        task_id: Optional[str] = None,
    ) -> None:
        self.status_code = int(status_code)
        self.code = str(code)
        self.message = str(message)
        self.task_id = task_id
        super().__init__(self.message)


ERROR_RESPONSES: dict[int | str, dict[str, Any]] = {
    404: {
        "model": ErrorResponse,
        "description": "Ресурс или маршрут не найден",
    },
    409: {
        "model": ErrorResponse,
        "description": "Конфликт состояния или блокировка движения",
    },
    413: {
        "model": ErrorResponse,
        "description": "Превышен допустимый размер файла или порции передачи",
    },
    422: {
        "model": ErrorResponse,
        "description": "Ошибка входных данных",
    },
    429: {
        "model": ErrorResponse,
        "description": "Превышена квота очереди или хранилища; содержит условия повтора",
    },
    503: {
        "model": ErrorResponse,
        "description": "ROS-узел или сервис недоступен",
    },
}


def error_payload(
    code: str, message: str, *, task_id: Optional[str] = None
) -> dict[str, Any]:
    """Формирует единый JSON ошибки: success=false, error.code, error.message."""
    payload: dict[str, Any] = {
        "success": False,
        "error": {"code": str(code), "message": str(message)},
    }
    if task_id:
        payload["task_id"] = str(task_id)
    return payload


def _field_location(loc: Any) -> str:
    """Превращает путь ошибки Pydantic в читаемое имя поля."""
    parts = [str(item) for item in loc if str(item) not in ("body", "query", "path")]
    return ".".join(parts) if parts else "тело запроса"


def _russian_validation_message(error: dict[str, Any]) -> str:
    """Переводит типовую ошибку Pydantic в русское сообщение."""
    loc = str(_field_location(error.get("loc", ())))
    error_type = str(error.get("type", ""))
    ctx = error.get("ctx") or {}
    raw = str(error.get("msg", "") or "")
    if error_type == "missing":
        return f"Поле '{loc}' обязательно"
    if error_type == "extra_forbidden":
        return f"Поле '{loc}' не разрешено схемой запроса"
    if error_type in ("greater_than", "greater_than_equal"):
        limit = ctx.get("gt", ctx.get("ge"))
        relation = "больше" if error_type == "greater_than" else "не меньше"
        return f"Поле '{loc}' должно быть {relation} {limit}"
    if error_type in ("less_than", "less_than_equal"):
        limit = ctx.get("lt", ctx.get("le"))
        relation = "меньше" if error_type == "less_than" else "не больше"
        return f"Поле '{loc}' должно быть {relation} {limit}"
    if error_type in ("string_too_short", "too_short"):
        return f"Поле '{loc}' не должно быть пустым или короче {ctx.get('min_length', 1)}"
    if error_type in ("string_too_long", "too_long"):
        return f"Поле '{loc}' превышает допустимую длину {ctx.get('max_length')}"
    if error_type in ("list_too_short", "too_short"):
        return f"Список '{loc}' должен содержать не меньше {ctx.get('min_length')} элементов"
    if error_type in ("list_too_long",):
        return f"Список '{loc}' должен содержать не больше {ctx.get('max_length')} элементов"
    if error_type in ("float_parsing", "int_parsing", "int_type", "float_type"):
        return f"Поле '{loc}' должно быть числом"
    if error_type in ("finite_number", "finite"):
        return f"Поле '{loc}' должно быть конечным числом"
    if error_type in ("literal_error", "enum"):
        expected = ctx.get("expected", "")
        return f"Поле '{loc}' должно принимать допустимое значение {expected}".strip()
    if error_type in ("bool_parsing", "bool_type"):
        return f"Поле '{loc}' должно быть логическим значением"
    if error_type == "value_error":
        text = raw.removeprefix("Value error, ").strip()
        if text:
            return f"Поле '{loc}': {text}"
        return f"Некорректное значение поля '{loc}'"
    if error_type == "model_attributes_type":
        return f"Ожидается объект в поле '{loc}'"
    if raw:
        # Собственные валидаторы уже пишут русскую причину; для прочих
        # случаев не выдаём английский текст как основное сообщение.
        if any("\u0400" <= ch <= "\u04ff" for ch in raw):
            return raw
    return f"Некорректное значение поля '{loc}'"


def install_error_handlers(app: FastAPI) -> None:
    """Устанавливает обработчики ApiError, 404, 422 и внутренних ошибок."""

    @app.exception_handler(ApiError)
    async def _api_error(_request: Request, exc: ApiError) -> JSONResponse:
        response = JSONResponse(
            status_code=exc.status_code,
            content=error_payload(exc.code, exc.message, task_id=exc.task_id),
        )
        if exc.task_id:
            response.headers["X-Task-Id"] = str(exc.task_id)
        return response

    @app.exception_handler(RequestValidationError)
    async def _validation_error(_request: Request, exc: RequestValidationError) -> JSONResponse:
        messages = [_russian_validation_message(item) for item in exc.errors()]
        unique: list[str] = []
        for message in messages:
            if message not in unique:
                unique.append(message)
        text = "; ".join(unique) if unique else "Ошибка входных данных запроса"
        return JSONResponse(
            status_code=422,
            content=error_payload("VALIDATION_ERROR", text),
        )

    @app.exception_handler(StarletteHTTPException)
    async def _http_error(_request: Request, exc: StarletteHTTPException) -> JSONResponse:
        status_code = int(exc.status_code)
        if status_code == 404:
            return JSONResponse(
                status_code=404,
                content=error_payload("NOT_FOUND", "Маршрут или ресурс не найден"),
            )
        if status_code == 405:
            return JSONResponse(
                status_code=405,
                content=error_payload("METHOD_NOT_ALLOWED", "Метод не поддерживается"),
            )
        detail = str(exc.detail or "Ошибка HTTP-запроса")
        return JSONResponse(
            status_code=status_code,
            content=error_payload("HTTP_ERROR", detail),
        )

    @app.exception_handler(Exception)
    async def _unhandled_error(_request: Request, exc: Exception) -> JSONResponse:
        return JSONResponse(
            status_code=500,
            content=error_payload(
                "INTERNAL_ERROR", f"Внутренняя ошибка API: {exc}"
            ),
        )
