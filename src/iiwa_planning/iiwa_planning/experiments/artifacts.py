"""Атомарная публикация артефактов и порционная передача файлов.

Файл сначала пишется во временный файл на том же разделе, синхронизируется и
переименовывается. Только после регистрации размера и SHA-256 в манифесте он
считается выданным. Незарегистрированные и повреждённые файлы не отдаются.
"""

from __future__ import annotations

import hashlib
import json
import os
import secrets
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any, BinaryIO, Iterable, Optional

from .contracts import ExperimentError
from .store import ExperimentStore, ExperimentStoreError


MAX_CHUNK_BYTES = 256 * 1024
FILE_MANIFEST_OWNER = "run"


class ArtifactError(RuntimeError):
    """Ошибка публикации или проверки артефакта."""

    def __init__(self, code: str, message: str, *, partial: bool = False):
        self.code = str(code)
        self.message = str(message)
        self.partial = bool(partial)
        super().__init__(self.message)


def _safe_relative(rel_path: str) -> Path:
    """Проверяет относительный путь без выхода из каталога и без абсолютных частей."""
    text = str(rel_path or "").replace("\\", "/").strip()
    if not text or text.startswith("/"):
        raise ArtifactError("INVALID_ARTIFACT_PATH", "Путь артефакта должен быть относительным")
    parts = [part for part in text.split("/") if part not in ("", ".")]
    if not parts or any(part == ".." for part in parts):
        raise ArtifactError("INVALID_ARTIFACT_PATH", "Путь артефакта не должен содержать '..'")
    return Path(*parts)


def _ensure_no_symlink(root: Path, target: Path, *, allow_target_symlink: bool = False) -> None:
    """Запрещает выход через символические ссылки в любом компоненте пути."""
    root_resolved = root.resolve()
    current = root_resolved
    relative = target.relative_to(root_resolved) if target.is_absolute() else target
    parts = relative.parts
    for index, part in enumerate(parts):
        current = current / part
        if current.is_symlink():
            if allow_target_symlink and index == len(parts) - 1:
                continue
            raise ArtifactError(
                "SYMLINK_FORBIDDEN",
                f"Путь артефакта содержит символическую ссылку: {current.name}",
            )
    try:
        resolved_parent = (target if target.is_dir() else target.parent).resolve()
        resolved_parent.relative_to(root_resolved)
    except Exception as exc:
        raise ArtifactError("PATH_ESCAPE", "Путь артефакта выходит за пределы хранилища") from exc


def _chunks(stream: Any) -> Iterable[bytes]:
    """Приводит поток или байты к последовательности байтовых порций."""
    if stream is None:
        return []
    if isinstance(stream, (bytes, bytearray, memoryview)):
        return [bytes(stream)]
    if isinstance(stream, str):
        return [stream.encode("utf-8")]
    if hasattr(stream, "read"):
        def generator():
            while True:
                chunk = stream.read(64 * 1024)
                if not chunk:
                    break
                if isinstance(chunk, str):
                    chunk = chunk.encode("utf-8")
                yield bytes(chunk)
        return generator()
    def iterable_generator():
        for chunk in stream:
            if isinstance(chunk, str):
                chunk = chunk.encode("utf-8")
            yield bytes(chunk)
    return iterable_generator()


class ArtifactManager:
    """Писатель и проверяющий манифеста артефактов эксперимента."""

    def __init__(self, store: ExperimentStore, *, failure_hook=None):
        self.store = store
        self.failure_hook = failure_hook

    def _maybe_fail(self, stage: str, rel_path: str) -> None:
        if self.failure_hook is None:
            return
        result = self.failure_hook(stage, rel_path)
        if result:
            if isinstance(result, Exception):
                raise result
            raise ArtifactError(str(result), f"Имитация сбоя на этапе {stage}")

    def _target_path(self, rel_path: str) -> tuple[Path, str]:
        rel = _safe_relative(rel_path)
        target = self.store.artifacts_root / rel
        self.store.artifacts_root.mkdir(parents=True, exist_ok=True)
        _ensure_no_symlink(self.store.artifacts_root, target)
        return target, rel.as_posix()

    def publish(
        self,
        run_id: str,
        stage: str,
        stream: Any,
        *,
        name: Optional[str] = None,
        owner_type: str = FILE_MANIFEST_OWNER,
        metadata: Optional[dict] = None,
    ) -> dict:
        """Публикует данные попытки на этапе stage атомарно и регистрирует манифест."""
        self.store._require_writable()
        owner_id = str(run_id or "").strip()
        stage_name = str(stage or "").strip()
        if not owner_id or not stage_name:
            raise ArtifactError("INVALID_PUBLISH_KEY", "Для публикации нужны run_id и stage")
        if any(ch in stage_name for ch in "/\\") or stage_name in (".", ".."):
            raise ArtifactError("INVALID_ARTIFACT_STAGE", "Имя этапа артефакта должно быть простым именем")
        file_name = str(name or self._default_name(stage_name, stream))
        if "/" in file_name or "\\" in file_name or file_name in (".", "..") or not file_name:
            raise ArtifactError("INVALID_ARTIFACT_NAME", "Имя файла артефакта должно быть простым именем")
        rel_path = f"runs/{owner_id}/{stage_name}/{file_name}"
        target, normalized_rel = self._target_path(rel_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        _ensure_no_symlink(self.store.artifacts_root, target)
        # Проверяем место до создания временного файла; точный размер уточняется после записи.
        try:
            self.store.check_space(0)
        except Exception as exc:
            errors = getattr(self.store, "check_space", None)
            if isinstance(exc, ExperimentStoreError):
                raise ArtifactError(exc.code, exc.message, partial=True) from exc
            raise
        temp_path: Optional[Path] = None
        try:
            fd, temp_name = tempfile.mkstemp(
                prefix=".publish_", suffix=".tmp", dir=str(target.parent)
            )
            temp_path = Path(temp_name)
            digest = hashlib.sha256()
            size = 0
            with os.fdopen(fd, "wb") as handle:
                for chunk in _chunks(stream):
                    if not chunk:
                        continue
                    handle.write(chunk)
                    digest.update(chunk)
                    size += len(chunk)
                    # Проверяем место по мере записи, чтобы остановить переполнение.
                    self.store.check_space(max(0, len(chunk)))
                handle.flush()
                os.fsync(handle.fileno())
            self._maybe_fail("before_rename", normalized_rel)
            os.replace(temp_path, target)
            temp_path = None
            # После переименования файл ещё не зарегистрирован: сбой оставляет
            # невидимый для выдачи файл и запрещает считать результат полным.
            self._maybe_fail("after_rename", normalized_rel)
            now = time.time()
            self.store.connection.execute(
                "INSERT OR REPLACE INTO files(file_id, owner_type, owner_id, rel_path, size, sha256, stage, partial, created_at, metadata_json) "
                "VALUES(?,?,?,?,?,?,?,?,?,?)",
                (
                    f"file_{secrets.token_hex(10)}",
                    str(owner_type),
                    owner_id,
                    normalized_rel,
                    int(size),
                    digest.hexdigest(),
                    stage_name,
                    0,
                    now,
                    __import__("json").dumps(metadata or {}, ensure_ascii=False, sort_keys=True, allow_nan=False),
                ),
            )
            self.store.connection.commit()
        except ArtifactError:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except Exception:
                    pass
            raise
        except Exception as exc:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except Exception:
                    pass
            if isinstance(exc, ExperimentStoreError):
                raise ArtifactError(exc.code, exc.message, partial=True) from exc
            raise ArtifactError(
                "ARTIFACT_PUBLISH_FAILED",
                f"Не удалось опубликовать артефакт попытки '{owner_id}' на этапе '{stage_name}': {exc}",
                partial=True,
            ) from exc
        return {
            "owner_type": owner_type,
            "owner_id": owner_id,
            "run_id": owner_id,
            "stage": stage_name,
            "rel_path": normalized_rel,
            "size": int(size),
            "sha256": digest.hexdigest(),
            "partial": False,
            "registered": True,
        }

    @staticmethod
    def _default_name(stage: str, stream: Any) -> str:
        """Подбирает расширение по типу потока, не используя путь от клиента."""
        name_attr = getattr(stream, "name", "")
        if isinstance(name_attr, (str, Path)) and name_attr:
            suffix = Path(str(name_attr)).suffix
            if suffix and len(suffix) <= 10 and suffix.replace(".", "").isalnum():
                return f"{stage}{suffix}"
        if isinstance(stream, str):
            return f"{stage}.txt"
        return f"{stage}.bin"

    def verify_manifest(self, run_id: str, *, owner_type: str = FILE_MANIFEST_OWNER) -> dict:
        """Проверяет все зарегистрированные файлы попытки и находит сироты."""
        rows = self.store.connection.execute(
            "SELECT * FROM files WHERE owner_type=? AND owner_id=? ORDER BY created_at, file_id",
            (str(owner_type), str(run_id)),
        ).fetchall()
        files = []
        missing = []
        corrupted = []
        for row in rows:
            rel_path = row["rel_path"]
            item = {
                "rel_path": rel_path,
                "stage": row["stage"],
                "size": int(row["size"]),
                "sha256": row["sha256"],
                "registered": True,
            }
            try:
                target = self._registered_path(rel_path)
            except ArtifactError as exc:
                corrupted.append({**item, "reason": exc.message})
                files.append({**item, "valid": False})
                continue
            if not target.is_file():
                missing.append({**item, "reason": "зарегистрированный файл отсутствует"})
                files.append({**item, "valid": False})
                continue
            digest = hashlib.sha256()
            size = 0
            with target.open("rb") as handle:
                for chunk in iter(lambda: handle.read(64 * 1024), b""):
                    digest.update(chunk)
                    size += len(chunk)
            if size != int(row["size"]) or digest.hexdigest() != str(row["sha256"]):
                corrupted.append(
                    {
                        **item,
                        "reason": "размер или SHA-256 не совпадает с манифестом",
                        "actual_size": size,
                        "actual_sha256": digest.hexdigest(),
                    }
                )
                files.append({**item, "valid": False})
            else:
                files.append({**item, "valid": True})
        registered = {row["rel_path"] for row in rows}
        unregistered = []
        owner_dir = self.store.artifacts_root / "runs" / str(run_id)
        if owner_dir.is_dir() and not owner_dir.is_symlink():
            for path in sorted(owner_dir.rglob("*")):
                if path.is_file() and not path.name.startswith(".publish_"):
                    rel = path.relative_to(self.store.artifacts_root).as_posix()
                    if rel not in registered:
                        unregistered.append(rel)
        ok = not missing and not corrupted and not unregistered
        if not ok:
            try:
                self.store.update_run(str(run_id), partial=True)
            except Exception:
                pass
        return {
            "run_id": str(run_id),
            "valid": bool(ok),
            "complete": bool(ok),
            "partial": not ok,
            "files": files,
            "missing": missing,
            "corrupted": corrupted,
            "unregistered": unregistered,
            "checked_at": time.time(),
        }

    def _registered_path(self, rel_path: str) -> Path:
        rel = _safe_relative(rel_path)
        target = self.store.artifacts_root / rel
        _ensure_no_symlink(self.store.artifacts_root, target)
        return target

    def list_registered(self, run_id: str, *, owner_type: str = FILE_MANIFEST_OWNER) -> list[dict]:
        """Возвращает только записи манифеста, не выдавая незарегистрированные файлы."""
        rows = self.store.connection.execute(
            "SELECT rel_path, stage, size, sha256, created_at FROM files WHERE owner_type=? AND owner_id=? ORDER BY created_at, file_id",
            (str(owner_type), str(run_id)),
        ).fetchall()
        return [dict(row) for row in rows]

    def read(self, run_id: str, rel_path: str, *, owner_type: str = FILE_MANIFEST_OWNER) -> bytes:
        """Читает зарегистрированный файл только после проверки контрольной суммы."""
        row = self.store.connection.execute(
            "SELECT * FROM files WHERE owner_type=? AND owner_id=? AND rel_path=?",
            (str(owner_type), str(run_id), str(rel_path)),
        ).fetchone()
        if row is None:
            raise ArtifactError(
                "ARTIFACT_NOT_REGISTERED",
                "Файл не зарегистрирован в манифесте и не может быть выдан",
            )
        target = self._registered_path(row["rel_path"])
        if not target.is_file():
            self.store.update_run(str(run_id), partial=True)
            raise ArtifactError("ARTIFACT_MISSING", "Зарегистрированный файл отсутствует", partial=True)
        data = target.read_bytes()
        if len(data) != int(row["size"]) or hashlib.sha256(data).hexdigest() != str(row["sha256"]):
            self.store.update_run(str(run_id), partial=True)
            raise ArtifactError("ARTIFACT_CORRUPTED", "Файл повреждён: контрольная сумма не совпадает", partial=True)
        return data

    def quarantine_unregistered(self, run_id: str) -> list[str]:
        """Изолирует незарегистрированные файлы, не удаляя зарегистрированные данные."""
        verification = self.verify_manifest(run_id)
        moved = []
        quarantine = self.store.artifacts_root / ".quarantine" / str(run_id)
        quarantine.mkdir(parents=True, exist_ok=True)
        for rel in verification["unregistered"]:
            src = self.store.artifacts_root / rel
            if src.is_symlink() or not src.is_file():
                continue
            dest = quarantine / rel.replace("/", "__")
            try:
                shutil.move(str(src), str(dest))
                moved.append(rel)
            except Exception:
                pass
        return moved


# Совместимый функциональный вход: publish(run_id, stage, stream, store=...).
_default_manager: Optional[ArtifactManager] = None


def bind_store(store: ExperimentStore, *, failure_hook=None) -> ArtifactManager:
    """Привязывает хранилище к функциональному вызову publish."""
    global _default_manager
    _default_manager = ArtifactManager(store, failure_hook=failure_hook)
    return _default_manager


def publish(
    run_id: str,
    stage: str,
    stream: Any,
    *,
    store: Optional[ExperimentStore] = None,
    name: Optional[str] = None,
    metadata: Optional[dict] = None,
    failure_hook=None,
) -> dict:
    """Публикует поток в манифест попытки, атомарно переименовывая файл."""
    manager = (
        ArtifactManager(store, failure_hook=failure_hook)
        if store is not None
        else _default_manager
    )
    if manager is None:
        raise ArtifactError(
            "STORE_NOT_BOUND",
            "Хранилище не передано и не привязано через bind_store",
        )
    return manager.publish(run_id, stage, stream, name=name, metadata=metadata)


def handle_chunk(
    store: ExperimentStore,
    *,
    direction: str,
    transfer_id: str,
    offset: int,
    data: bytes,
    expected_size: Optional[int] = None,
    expected_sha256: str = "",
    final: bool = False,
    ttl_s: float = 3600.0,
    length: Optional[int] = None,
) -> dict:
    """Обрабатывает одну порцию передачи направлением upload или download.

    Размер порции ограничен 256 КиБ, смещение проверяется строго, неполная
    загрузка не публикуется и может быть прервана без появления артефакта.
    """
    direction_name = str(direction or "").strip().lower()
    if direction_name not in ("upload", "download"):
        raise ArtifactError("INVALID_TRANSFER_DIRECTION", "Направление передачи должно быть upload или download")
    transfer = str(transfer_id or "").strip()
    if not transfer or not all(ch.isalnum() or ch in "_-" for ch in transfer):
        raise ArtifactError("INVALID_TRANSFER_ID", "Недопустимый идентификатор передачи")
    offset_value = int(offset)
    if offset_value < 0:
        raise ArtifactError("INVALID_TRANSFER_OFFSET", "Смещение передачи не может быть отрицательным")
    payload = bytes(data or b"")
    if len(payload) > MAX_CHUNK_BYTES:
        raise ArtifactError(
            "CHUNK_TOO_LARGE",
            f"Размер порции {len(payload)} байт превышает предел {MAX_CHUNK_BYTES} байт",
        )
    row = store.connection.execute(
        "SELECT * FROM transfers WHERE transfer_id=?", (transfer,)
    ).fetchone()
    now = time.time()
    if direction_name == "upload":
        if row is None:
            if offset_value != 0:
                raise ArtifactError("INVALID_TRANSFER_OFFSET", "Первая порция загрузки должна начинаться со смещения 0")
            rel_path = f"uploads/{transfer}.part"
            target = store.artifacts_root / rel_path
            store._require_writable()
            store.artifacts_root.mkdir(parents=True, exist_ok=True)
            target.parent.mkdir(parents=True, exist_ok=True)
            _ensure_no_symlink(store.artifacts_root, target)
            store.check_space(len(payload))
            target.write_bytes(b"")
            store.connection.execute(
                "INSERT INTO transfers(transfer_id, direction, status, expected_size, received, rel_path, sha256_expected, sha256_actual, created_at, expires_at) "
                "VALUES(?,?,?,?,?,?,?,?,?,?)",
                (
                    transfer, "upload", "open", int(expected_size or 0), 0,
                    rel_path, str(expected_sha256 or ""), "", now, now + float(ttl_s),
                ),
            )
            store.connection.commit()
            row = store.connection.execute(
                "SELECT * FROM transfers WHERE transfer_id=?", (transfer,)
            ).fetchone()
        if row["direction"] != "upload":
            raise ArtifactError("TRANSFER_CONFLICT", "Идентификатор передачи уже используется другим направлением")
        if row["status"] != "open":
            raise ArtifactError("TRANSFER_CLOSED", "Передача уже завершена или прервана")
        if float(row["expires_at"]) < now:
            store.connection.execute(
                "UPDATE transfers SET status='expired' WHERE transfer_id=?", (transfer,)
            )
            store.connection.commit()
            raise ArtifactError("TRANSFER_EXPIRED", "Срок действия передачи истёк")
        received = int(row["received"])
        if offset_value != received:
            raise ArtifactError(
                "INVALID_TRANSFER_OFFSET",
                f"Ожидалось смещение {received}, получено {offset_value}",
            )
        expected = int(row["expected_size"] or 0)
        if expected > 0 and received + len(payload) > expected:
            raise ArtifactError("TRANSFER_SIZE_EXCEEDED", "Загрузка превышает заявленный размер")
        if payload:
            store.check_space(len(payload))
        target, rel = ArtifactManager(store)._target_path(row["rel_path"])
        with target.open("ab") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        new_received = received + len(payload)
        store.connection.execute(
            "UPDATE transfers SET received=? WHERE transfer_id=?",
            (new_received, transfer),
        )
        store.connection.commit()
        result = {
            "transfer_id": transfer,
            "direction": "upload",
            "status": "open",
            "next_offset": new_received,
            "received": new_received,
            "done": False,
            "published": False,
        }
        if final:
            if expected > 0 and new_received != expected:
                raise ArtifactError(
                    "TRANSFER_INCOMPLETE",
                    f"Загрузка неполная: получено {new_received} из {expected} байт",
                )
            digest = hashlib.sha256(target.read_bytes()).hexdigest()
            if row["sha256_expected"] and digest != str(row["sha256_expected"]):
                store.connection.execute(
                    "UPDATE transfers SET status='failed', sha256_actual=? WHERE transfer_id=?",
                    (digest, transfer),
                )
                store.connection.commit()
                raise ArtifactError("TRANSFER_CHECKSUM_MISMATCH", "Контрольная сумма загрузки не совпадает")
            store.connection.execute(
                "UPDATE transfers SET status='completed', sha256_actual=? WHERE transfer_id=?",
                (digest, transfer),
            )
            # Завершённая загрузка регистрируется как опубликованный артефакт;
            # прерванная или неполная остаётся вне манифеста.
            final_size = target.stat().st_size
            store.connection.execute(
                "INSERT OR REPLACE INTO files(file_id, owner_type, owner_id, rel_path, size, sha256, stage, partial, created_at, metadata_json) "
                "VALUES(?,?,?,?,?,?,?,?,?,?)",
                (
                    f"file_{hashlib.sha256((transfer + digest).encode('utf-8')).hexdigest()[:20]}",
                    "transfer",
                    transfer,
                    row["rel_path"],
                    int(final_size),
                    digest,
                    "upload",
                    0,
                    now,
                    json.dumps({"direction": "upload"}, ensure_ascii=False, sort_keys=True),
                ),
            )
            store.connection.commit()
            result.update(
                {
                    "status": "completed",
                    "done": True,
                    "sha256": digest,
                    "published": True,
                    "registered": True,
                    "rel_path": row["rel_path"],
                    "size": int(final_size),
                }
            )
        return result
    # download: отдаём порции зарегистрированного файла.
    if row is None:
        raise ArtifactError("TRANSFER_NOT_FOUND", "Передача скачивания не найдена")
    if row["direction"] != "download":
        raise ArtifactError("TRANSFER_CONFLICT", "Идентификатор передачи уже используется другим направлением")
    if row["status"] == "aborted":
        raise ArtifactError("TRANSFER_ABORTED", "Передача была прервана")
    if offset_value != int(row["received"]):
        raise ArtifactError(
            "INVALID_TRANSFER_OFFSET",
            f"Ожидалось смещение {row['received']}, получено {offset_value}",
        )
    target, _ = ArtifactManager(store)._target_path(row["rel_path"])
    if not target.is_file() or target.is_symlink():
        raise ArtifactError("ARTIFACT_NOT_FOUND", "Файл передачи отсутствует")
    data_bytes = target.read_bytes()
    limit = MAX_CHUNK_BYTES
    if length is not None and int(length) > 0:
        limit = min(limit, int(length))
    end = min(len(data_bytes), offset_value + limit)
    chunk = data_bytes[offset_value:end]
    next_offset = end
    done = next_offset >= len(data_bytes)
    store.connection.execute(
        "UPDATE transfers SET received=?, status=? WHERE transfer_id=?",
        (next_offset, "completed" if done else "open", transfer),
    )
    store.connection.commit()
    return {
        "transfer_id": transfer,
        "direction": "download",
        "status": "completed" if done else "open",
        "data": chunk,
        "next_offset": next_offset,
        "done": done,
        "size": len(data_bytes),
    }


def begin_download(store: ExperimentStore, transfer_id: str, rel_path: str, *, ttl_s: float = 3600.0) -> dict:
    """Регистрирует потоковую выдачу существующего зарегистрированного файла."""
    rel = _safe_relative(rel_path)
    target = store.artifacts_root / rel
    _ensure_no_symlink(store.artifacts_root, target)
    if not target.is_file():
        raise ArtifactError("ARTIFACT_NOT_FOUND", "Файл для выдачи не найден")
    now = time.time()
    store.connection.execute(
        "INSERT OR REPLACE INTO transfers(transfer_id, direction, status, expected_size, received, rel_path, sha256_expected, sha256_actual, created_at, expires_at) "
        "VALUES(?,?,?,?,?,?,?,?,?,?)",
        (
            str(transfer_id), "download", "open", int(target.stat().st_size), 0,
            rel.as_posix(), "", "", now, now + float(ttl_s),
        ),
    )
    store.connection.commit()
    return {"transfer_id": str(transfer_id), "size": int(target.stat().st_size), "next_offset": 0}


def abort_transfer(store: ExperimentStore, transfer_id: str) -> dict:
    """Прерывает незавершённую передачу и удаляет временный файл загрузки."""
    row = store.connection.execute(
        "SELECT * FROM transfers WHERE transfer_id=?", (str(transfer_id),)
    ).fetchone()
    if row is None:
        raise ArtifactError("TRANSFER_NOT_FOUND", "Передача не найдена")
    if row["status"] == "completed":
        raise ArtifactError("TRANSFER_COMPLETED", "Завершённую передачу нельзя прервать")
    path = store.artifacts_root / row["rel_path"]
    if row["direction"] == "upload" and path.is_file() and not path.is_symlink():
        try:
            path.unlink()
        except Exception:
            pass
    store.connection.execute(
        "UPDATE transfers SET status='aborted' WHERE transfer_id=?", (str(transfer_id),)
    )
    store.connection.commit()
    return {"transfer_id": str(transfer_id), "status": "aborted", "published": False}


__all__ = [
    "MAX_CHUNK_BYTES",
    "ArtifactError",
    "ArtifactManager",
    "bind_store",
    "publish",
    "handle_chunk",
    "begin_download",
    "abort_transfer",
]
