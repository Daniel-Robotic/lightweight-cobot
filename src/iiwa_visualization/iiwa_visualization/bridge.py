"""Мост только для чтения между браузером (Gzweb) и WebSocket gz-launch.

Разрешены исключительно операции чтения сцены и локальная отдача ресурсов.
Любая попытка публикации, сервисного запроса или подписки на управляющий
топик приводит к закрытию соединения с русской причиной; мост не хранит и
не повторяет мутации после переподключения.
"""

from __future__ import annotations

import asyncio
import fnmatch
import logging
import re
from typing import Any, List, Optional

import websockets
from websockets.exceptions import ConnectionClosed

from .assets import AssetResolver
from .config import GzwebConfig


LOGGER = logging.getLogger("iiwa_visualization.bridge")


def _encode_varint(value: int) -> bytes:
    """Кодирует беззнаковое число в protobuf varint."""
    result = bytearray()
    number = int(value)
    while True:
        byte = number & 0x7F
        number >>= 7
        if number:
            result.append(byte | 0x80)
        else:
            result.append(byte)
            return bytes(result)


def _encode_data_field(payload: bytes) -> bytes:
    """Кодирует поле data=2 для gz.msgs.Bytes и gz.msgs.StringMsg."""
    return b"\x12" + _encode_varint(len(payload)) + payload


def encode_asset_frame(uri: str, data: bytes, *, text_frame: bool = False) -> bytes:
    """Формирует бинарный кадр ответа asset для gzweb SceneManager."""
    if text_frame:
        type_name = "gz.msgs.StringMsg"
        payload = _encode_data_field(data)
    else:
        type_name = "gz.msgs.Bytes"
        payload = _encode_data_field(data)
    header = f"asset,{uri},{type_name},".encode("utf-8")
    return header + payload


def encode_asset_error(uri: str, code: str = "asset_not_found") -> bytes:
    """Формирует кадр ошибки ресурса в формате gz.msgs.StringMsg."""
    payload = _encode_data_field(code.encode("utf-8"))
    header = f"asset,{uri},gz.msgs.StringMsg,".encode("utf-8")
    return header + payload


def _safe_close_reason(text: str) -> str:
    """Ограничивает причину закрытия WebSocket по байтам UTF-8."""
    raw = str(text or "Соединение закрыто").encode("utf-8")
    if len(raw) <= 120:
        return str(text)
    cut = raw[:120]
    while cut:
        try:
            return cut.decode("utf-8")
        except UnicodeDecodeError:
            cut = cut[:-1]
    return "Соединение закрыто"


class GzwebBridge:
    """Ограниченный чтением прокси к плагину websocket_server gz-launch."""

    def __init__(
        self,
        config: GzwebConfig,
        resolver: AssetResolver,
        *,
        upstream_port: int,
        upstream_host: str = "127.0.0.1",
    ) -> None:
        self.config = config
        self.resolver = resolver
        self.upstream_host = upstream_host
        self.upstream_port = int(upstream_port)
        self.upstream_url = f"ws://{self.upstream_host}:{self.upstream_port}"
        self.allowed_operations = set(config.allowed_operations)
        self.allowed_topics: List[str] = list(config.allowed_topics)

    def topic_allowed(self, topic: str) -> bool:
        """Проверяет топик чтения сцены по шаблонам allowed_topics."""
        text = str(topic or "").strip()
        if not text or "\x00" in text:
            return False
        return any(fnmatch.fnmatchcase(text, pattern) for pattern in self.allowed_topics)

    async def _reject(self, websocket: Any, reason: str) -> None:
        """Закрывает соединение с кодом политики и русской причиной."""
        LOGGER.warning("Мост Gzweb отклонил запрос: %s", reason)
        try:
            await websocket.close(code=1008, reason=_safe_close_reason(reason))
        except Exception:
            pass

    def _handle_asset(self, raw_uri: str) -> bytes:
        """Разрешает локальный ресурс и строит бинарный кадр ответа."""
        uri = str(raw_uri or "").strip()
        if not uri or "/../" in uri or uri.endswith("/..") or "\\" in uri:
            return encode_asset_error(uri)
        asset = self.resolver.resolve(uri)
        if asset is None:
            LOGGER.warning("Ресурс Gzweb не найден или вне разрешённых корней: %s", uri)
            return encode_asset_error(uri)
        LOGGER.debug("Локальный ресурс Gzweb: %s (%d байт)", asset.path, len(asset.data))
        return encode_asset_frame(uri, asset.data, text_frame=asset.text_frame)

    async def _client_to_upstream(self, websocket: Any, upstream: Any) -> None:
        """Читает кадры браузера, фильтрует операции и пересылает чтение."""
        while True:
            event = await websocket.receive()
            if event.get("type") == "websocket.disconnect":
                return
            if event.get("text") is not None:
                text = str(event["text"])
            elif event.get("bytes") is not None:
                try:
                    text = bytes(event["bytes"]).decode("utf-8")
                except UnicodeDecodeError:
                    await self._reject(websocket, "Некорректный UTF-8 кадр моста Gzweb")
                    return
            else:
                continue
            parts = text.split(",", 3)
            operation = parts[0].strip()
            if not operation:
                await self._reject(websocket, "Пустая операция моста Gzweb отклонена")
                return
            if operation == "asset":
                uri = parts[3] if len(parts) > 3 else ""
                await websocket.send_bytes(self._handle_asset(uri))
                continue
            if operation not in self.allowed_operations:
                await self._reject(
                    websocket,
                    f"Операция '{operation}' запрещена: мост Gzweb только читает сцену",
                )
                return
            if operation in ("sub", "unsub", "throttle"):
                topic = parts[1].strip() if len(parts) > 1 else ""
                if not self.topic_allowed(topic):
                    await self._reject(
                        websocket,
                        f"Топик '{topic}' запрещён: мост Gzweb только читает сцену",
                    )
                    return
            if operation == "scene":
                world = parts[1].strip() if len(parts) > 1 else ""
                if not re.fullmatch(r"[A-Za-z0-9_]+", world):
                    await self._reject(websocket, "Некорректное имя мира для чтения сцены")
                    return
            await upstream.send(text)

    async def _upstream_to_client(self, websocket: Any, upstream: Any) -> None:
        """Пересылает ответы gz-launch в браузер без хранения очереди."""
        async for message in upstream:
            if isinstance(message, (bytes, bytearray)):
                await websocket.send_bytes(bytes(message))
            else:
                await websocket.send_text(str(message))

    async def handle(self, websocket: Any) -> None:
        """Обслуживает одно WebSocket-подключение Gzweb."""
        await websocket.accept()
        try:
            async with websockets.connect(
                self.upstream_url,
                max_size=64 * 1024 * 1024,
                open_timeout=5.0,
                close_timeout=1.0,
                ping_interval=None,
            ) as upstream:
                tasks = [
                    asyncio.create_task(self._client_to_upstream(websocket, upstream)),
                    asyncio.create_task(self._upstream_to_client(websocket, upstream)),
                ]
                done, pending = await asyncio.wait(
                    tasks, return_when=asyncio.FIRST_COMPLETED
                )
                for task in pending:
                    task.cancel()
                for task in done:
                    exc = task.exception()
                    if exc and not isinstance(exc, (ConnectionClosed,)):
                        raise exc
                if any(task.cancelled() for task in tasks):
                    return
        except ConnectionClosed:
            pass
        except Exception as exc:
            LOGGER.info("Мост Gzweb завершён: %s", exc)
            try:
                await websocket.close(code=1011, reason="Связь с gz-launch потеряна")
            except Exception:
                pass
            return
        # Если клиентский обработчик завершился по политике, соединение уже закрыто.
        try:
            await websocket.close(code=1000, reason="Мост Gzweb завершён")
        except Exception:
            pass
