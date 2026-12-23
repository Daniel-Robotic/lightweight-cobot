"""Импорт внешних источников траекторий JSON/CSV и выбор источника.

Разбор переиспользует правила ``trajectory_store``: допустимые заголовки и
оси, строгий JSON, ошибки с номером строки, лимит размера. Оригинал файла
сохраняется без изменений, отсутствующие производные не заполняются нулями.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Optional

from .artifacts import ArtifactManager
from .contracts import ExperimentError
from .store import ExperimentStore
from .trajectory import generic_message_to_dict, trajectory_to_dict


DEFAULT_MAX_IMPORT_BYTES = 16 * 1024 * 1024


def detect_format(content: str, fmt: Optional[str] = None) -> str:
    """Определяет формат по явному значению или началу содержимого."""
    if fmt:
        text = str(fmt).strip().lower().lstrip(".")
        if text in ("json",):
            return "json"
        if text in ("csv", "txt"):
            return "csv"
        raise ExperimentError("INVALID_IMPORT_FORMAT", f"Неизвестный формат импорта '{fmt}': допустимы JSON и CSV", "format")
    stripped = str(content or "").lstrip("\ufeff \t\r\n")
    return "json" if stripped.startswith(("{", "[")) else "csv"


def parse_source_content(
    content: str | bytes,
    *,
    fmt: Optional[str] = None,
    max_bytes: int = DEFAULT_MAX_IMPORT_BYTES,
    origin: str = "upload",
) -> dict:
    """Разбирает JSON/CSV, сохраняя оригинал и неизвестные производные."""
    if isinstance(content, bytes):
        raw_bytes = content
        try:
            text = content.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ExperimentError("INVALID_ENCODING", "Файл импорта должен быть в кодировке UTF-8", "file") from exc
    else:
        text = str(content)
        raw_bytes = text.encode("utf-8")
    limit = int(max_bytes)
    if limit > 0 and len(raw_bytes) > limit:
        raise ExperimentError(
            "IMPORT_TOO_LARGE",
            f"Размер файла импорта {len(raw_bytes)} байт превышает предел {limit} байт",
            "file",
        )
    format_name = detect_format(text, fmt)
    # Импорт ROS-модулей ленивый, чтобы проверка размера работала без ROS.
    try:
        from iiwa_planning import trajectory_store
    except Exception as exc:
        raise ExperimentError(
            "IMPORT_PARSER_UNAVAILABLE",
            f"Разбор траекторий недоступен: {exc}",
            "file",
        ) from exc
    try:
        if format_name == "csv":
            parsed = trajectory_store.parse_csv(text)
        else:
            parsed = trajectory_store.parse_json(text)
    except trajectory_store.TrajectoryValidationError as exc:
        line = int(getattr(exc, "line", 0) or 0)
        reason = str(getattr(exc, "reason", str(exc)))
        message = f"Строка {line}: {reason}" if line > 0 else reason
        raise ExperimentError(
            str(getattr(exc, "code", "INVALID_IMPORT")),
            message,
            f"line:{line}" if line > 0 else "file",
        ) from exc
    except Exception as exc:
        raise ExperimentError("INVALID_IMPORT", f"Не удалось разобрать файл импорта: {exc}", "file") from exc
    has_velocities = bool(getattr(parsed, "has_velocities", False))
    has_accelerations = bool(getattr(parsed, "has_accelerations", False))
    unknown_derivatives = []
    if not has_velocities:
        unknown_derivatives.append("velocities")
    if not has_accelerations:
        unknown_derivatives.append("accelerations")
    # Не сохраняем нулевые подстановки trajectory_store.ensure_shapes.
    velocities = None
    if has_velocities and getattr(parsed, "velocities", None):
        velocities = [[float(v) for v in row] for row in parsed.velocities]
    accelerations = None
    if has_accelerations and getattr(parsed, "accelerations", None):
        accelerations = [[float(v) for v in row] for row in parsed.accelerations]
    data = {
        "format": format_name,
        "original_content": text,
        "original_sha256": __import__("hashlib").sha256(raw_bytes).hexdigest(),
        "original_size": len(raw_bytes),
        "times": [float(v) for v in parsed.times],
        "positions": [[float(v) for v in row] for row in parsed.positions],
        "velocities": velocities,
        "accelerations": accelerations,
        "has_velocities": has_velocities,
        "has_accelerations": has_accelerations,
        "unknown_derivatives": unknown_derivatives,
        "source_lines": [int(v) for v in getattr(parsed, "source_lines", [])],
        "origin": str(origin),
        "provenance": {
            "confirmed": {"format": format_name, "size_bytes": len(raw_bytes)},
            "reported": {},
            "computed": {},
            "unknown": list(unknown_derivatives) + ["origin_scene_if_not_supplied"],
        },
        "analysis_scene": {"provided": False, "origin": "not_selected"},
        "origin_scene": {"provided": False, "origin": "not_selected"},
    }
    return data


def create_source(
    store: ExperimentStore,
    content: str | bytes,
    *,
    fmt: Optional[str] = None,
    origin: str = "upload",
    max_bytes: Optional[int] = None,
    analysis_scene: Optional[dict] = None,
    origin_scene: Optional[dict] = None,
    kind: str = "import",
    metadata: Optional[dict] = None,
) -> dict:
    """Создаёт независимый источник и архивирует оригинал без путей сервера."""
    limit = int(max_bytes if max_bytes is not None else store.max_import_bytes)
    parsed = parse_source_content(content, fmt=fmt, max_bytes=limit, origin=origin)
    source_id = f"src_{uuid.uuid4().hex[:12]}"
    original_text = parsed["original_content"]
    manager = ArtifactManager(store)
    try:
        published = manager.publish(
            source_id,
            "original",
            original_text.encode("utf-8"),
            name=f"original.{parsed['format']}",
            owner_type="source",
        )
        parsed["original_artifact"] = {
            "rel_path": published["rel_path"],
            "size": published["size"],
            "sha256": published["sha256"],
        }
    except Exception as exc:
        raise ExperimentError("EXPORT_FAILED", f"Не удалось сохранить оригинал импорта: {exc}", "file") from exc
    if analysis_scene is not None:
        parsed["analysis_scene"] = {
            "provided": True,
            "origin": "analysis_scene_separate_from_origin",
            "scene": copy.deepcopy(analysis_scene),
        }
    if origin_scene is not None:
        parsed["origin_scene"] = {
            "provided": True,
            "origin": "origin_scene",
            "scene": copy.deepcopy(origin_scene),
        }
    if metadata:
        parsed["metadata"] = copy.deepcopy(metadata)
    return store.save_source(
        source_id,
        kind,
        origin=origin,
        data=parsed,
        available=True,
        confirmed=parsed["provenance"]["confirmed"],
        reported=parsed["provenance"]["reported"],
        computed=parsed["provenance"]["computed"],
        unknown=parsed["provenance"]["unknown"],
    )


def parse_saved_source(source: dict) -> dict:
    """Возвращает точку доступа к сохранённым рядам без обращения к файлам сервера."""
    data = source.get("data") or {}
    return {
        "source_id": source["source_id"],
        "format": data.get("format"),
        "times": list(data.get("times") or []),
        "positions": copy.deepcopy(data.get("positions") or []),
        "velocities": copy.deepcopy(data.get("velocities")),
        "accelerations": copy.deepcopy(data.get("accelerations")),
        "has_velocities": bool(data.get("has_velocities", False)),
        "has_accelerations": bool(data.get("has_accelerations", False)),
        "unknown_derivatives": list(data.get("unknown_derivatives") or []),
        "original_sha256": data.get("original_sha256"),
        "analysis_scene": copy.deepcopy(data.get("analysis_scene")),
        "origin_scene": copy.deepcopy(data.get("origin_scene")),
        "provenance": {
            "confirmed": copy.deepcopy(source.get("confirmed") or {}),
            "reported": copy.deepcopy(source.get("reported") or {}),
            "computed": copy.deepcopy(source.get("computed") or {}),
            "unknown": list(source.get("unknown") or []),
        },
    }


def display_trajectory_to_capture(
    message: Any,
    *,
    capture_id: str,
    received_at: Optional[float] = None,
    publisher: str = "",
    publishers: Optional[list[str]] = None,
    self_published: bool = False,
) -> dict:
    """Сохраняет пассивный предпросмотр DisplayTrajectory со всеми сегментами."""
    raw = generic_message_to_dict(message)
    if not isinstance(raw, dict):
        raise ExperimentError("INVALID_CAPTURE", "Сообщение DisplayTrajectory должно быть объектом", "message")
    raw_segments = raw.get("trajectory") or raw.get("trajectories") or []
    if not isinstance(raw_segments, list):
        raise ExperimentError("INVALID_CAPTURE", "Поле trajectory должно быть списком сегментов", "trajectory")
    segments = []
    for index, segment in enumerate(raw_segments):
        try:
            record = trajectory_to_dict(segment, version="raw", source="rviz_preview")
        except Exception as exc:
            raise ExperimentError(
                "INVALID_CAPTURE",
                f"Сегмент {index} DisplayTrajectory не является корректной траекторией: {exc}",
                f"trajectory[{index}]",
            ) from exc
        record["segment_index"] = index
        segments.append(record)
    stamp = time.time() if received_at is None else float(received_at)
    sec = int(math.floor(stamp))
    nanosec = int(round((stamp - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    message_hash = hashlib.sha256(
        json.dumps(raw, ensure_ascii=False, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()
    publisher_name = str(publisher or raw.get("publisher") or raw.get("model_id") or "unknown")
    publisher_list = sorted({str(item) for item in (publishers or []) if str(item)})
    if publisher_name and publisher_name not in publisher_list:
        publisher_list.append(publisher_name)
        publisher_list.sort()
    if self_published:
        return {
            "ignored": True,
            "reason": "Собственная публикация исключена из захвата",
            "message_hash": message_hash,
            "capture_id": str(capture_id),
        }
    return {
        "capture_id": str(capture_id),
        "item_id": f"cap_item_{uuid.uuid4().hex[:12]}",
        "received_at": {"sec": sec, "nanosec": nanosec, "unix_s": stamp},
        "message_hash": message_hash,
        "publisher": publisher_name,
        "publishers": publisher_list,
        "publisher_ambiguous": len(publisher_list) > 1,
        "segments": segments,
        "segment_count": len(segments),
        "trajectory_start": copy.deepcopy(raw.get("trajectory_start")),
        "robot_model_name": str(raw.get("model_id") or raw.get("robot_model_name") or ""),
        "raw_message": copy.deepcopy(raw),
        "source": "display_planned_path",
        "settings": {
            "known": False,
            "reason": "Настройки RViz, запрос и время планирования не подтверждены без достоверной связи с сообщением",
            "algorithm": None,
            "planning_time_s": None,
            "scene": None,
        },
        "confirmed": {
            "source": publisher_name,
            "received_at": {"sec": sec, "nanosec": nanosec, "unix_s": stamp},
            "message_hash": message_hash,
            "segment_count": len(segments),
        },
        "unknown": [
            "algorithm", "planning_time_s", "scene", "request_settings", "rviz_selection",
        ],
        "raw_preserved": True,
    }


class CaptureRegistry:
    """Сеансы пассивного захвата DisplayTrajectory без ретроспективной доставки."""

    def __init__(self, *, clock: Optional[Any] = None):
        self.clock = clock or time.time
        self._lock = threading.RLock()
        self._sessions: dict[str, dict] = {}
        self._order: list[str] = []

    def open_session(self) -> dict:
        with self._lock:
            capture_id = f"cap_{uuid.uuid4().hex[:12]}"
            now = float(self.clock())
            self._sessions[capture_id] = {
                "capture_id": capture_id,
                "opened_at": now,
                "closed_at": None,
                "active": True,
                "items": [],
                "publishers": set(),
                "publisher_ambiguous": False,
                "received_before_open": 0,
            }
            self._order.append(capture_id)
            return {
                "success": True,
                "capture_id": capture_id,
                "state": "open",
                "active": True,
                "opened_at": now,
                "items": [],
            }

    def record(
        self,
        capture_id: str,
        message: Any,
        *,
        received_at: Optional[float] = None,
        publisher: str = "",
        publishers: Optional[list[str]] = None,
        self_published: bool = False,
    ) -> Optional[dict]:
        """Записывает новое сообщение только в открытый сеанс; старое игнорируется."""
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            if not session["active"] or session["closed_at"] is not None:
                return None
            now = float(self.clock())
            item = display_trajectory_to_capture(
                message,
                capture_id=capture_id,
                received_at=now if received_at is None else received_at,
                publisher=publisher,
                publishers=sorted(session["publishers"]) + list(publishers or []),
                self_published=self_published,
            )
            if item.get("ignored"):
                session["received_before_open"] += 1
                return None
            # Достоверной привязки к запросу нет: сохраняем только подтверждённые поля.
            session["items"].append(item)
            for name in item.get("publishers") or []:
                session["publishers"].add(str(name))
            session["publisher_ambiguous"] = len(session["publishers"]) > 1
            for existing in session["items"]:
                existing["publishers"] = sorted(session["publishers"])
                existing["publisher_ambiguous"] = len(session["publishers"]) > 1
            return copy.deepcopy(item)

    def list_sessions(self) -> list[dict]:
        with self._lock:
            return [
                {
                    "capture_id": session["capture_id"],
                    "active": bool(session["active"]),
                    "opened_at": session["opened_at"],
                    "closed_at": session["closed_at"],
                    "item_count": len(session["items"]),
                    "publisher_ambiguous": bool(session["publisher_ambiguous"]),
                }
                for session in (self._sessions[key] for key in self._order)
            ]

    def list_items(self, capture_id: str, *, after_index: int = 0) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            items = copy.deepcopy(session["items"][max(0, int(after_index)):])
            return {
                "success": True,
                "capture_id": str(capture_id),
                "active": bool(session["active"]),
                "closed": session["closed_at"] is not None,
                "opened_at": session["opened_at"],
                "closed_at": session["closed_at"],
                "item_count": len(session["items"]),
                "publishers": sorted(session["publishers"]),
                "publisher_ambiguous": bool(session["publisher_ambiguous"]),
                "items": items,
            }

    def select(
        self,
        capture_id: str,
        *,
        item_index: Optional[int] = None,
        item_id: Optional[str] = None,
        publisher: Optional[str] = None,
    ) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            selected = None
            for index, item in enumerate(session["items"]):
                if item_id is not None and item["item_id"] == str(item_id):
                    selected = item
                    break
                if item_index is not None and index == int(item_index):
                    selected = item
                    break
            if selected is None:
                raise ExperimentError("CAPTURE_ITEM_NOT_FOUND", "Указанный предпросмотр не найден в сеансе захвата", "item")
            publishers = sorted(session["publishers"] or set(selected.get("publishers") or []))
            if len(publishers) > 1:
                if not publisher:
                    raise ExperimentError(
                        "CAPTURE_PUBLISHER_AMBIGUOUS",
                        "Получены сообщения от нескольких издателей; укажите publisher явно",
                        "publisher",
                    )
                if str(publisher) not in publishers:
                    raise ExperimentError(
                        "CAPTURE_PUBLISHER_NOT_FOUND",
                        f"Издатель '{publisher}' не найден среди издателей сеанса: {', '.join(publishers)}",
                        "publisher",
                    )
            chosen = copy.deepcopy(selected)
            chosen["selected"] = True
            chosen["selected_publisher"] = str(publisher) if publisher else chosen.get("publisher")
            chosen["selected_at"] = float(self.clock())
            chosen["publisher_ambiguous"] = len(publishers) > 1
            chosen["publishers"] = publishers
            return chosen

    def close_session(self, capture_id: str) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            if session["active"]:
                session["active"] = False
                session["closed_at"] = float(self.clock())
            return {
                "success": True,
                "capture_id": str(capture_id),
                "state": "closed",
                "active": False,
                "closed_at": session["closed_at"],
                "item_count": len(session["items"]),
                "publisher_ambiguous": bool(session["publisher_ambiguous"]),
            }


__all__ = [
    "DEFAULT_MAX_IMPORT_BYTES",
    "detect_format",
    "parse_source_content",
    "create_source",
    "parse_saved_source",
    "display_trajectory_to_capture",
    "CaptureRegistry",
]
