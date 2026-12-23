"""Версионированное локальное хранилище экспериментов на SQLite.

Один писатель, транзакции назначения слотов и поколения продолжений исключают
повторную выдачу активной попытки. Крупные данные публикуются отдельными
файлами через ``artifacts.py``; в SQLite хранятся индексы, состояния и
контрольные суммы.
"""

from __future__ import annotations

import base64
import copy
import functools
import json
import math
import os
import shutil
import sqlite3
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Optional

from .contracts import ExperimentError, Outcome


STORE_SCHEMA_VERSION = 1
SUPPORTED_STORE_VERSIONS = {1}


class ExperimentStoreError(RuntimeError):
    """Ошибка хранилища с машинным кодом и русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)

    def to_dict(self) -> dict:
        return {"code": self.code, "message": self.message}


def _json_dump(value: Any) -> str:
    """Строгий JSON с сортировкой ключей и без NaN."""
    return json.dumps(_clean_json(value), ensure_ascii=False, sort_keys=True, allow_nan=False)


def _clean_json(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): _clean_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean_json(v) for v in value]
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value


def _json_load(text: Optional[str], default: Any) -> Any:
    if not text:
        return copy.deepcopy(default)
    try:
        return json.loads(text)
    except Exception:
        return copy.deepcopy(default)


class _LockedConnection:
    """Прокси соединения SQLite с общей блокировкой владельца."""

    def __init__(self, connection: sqlite3.Connection, lock: threading.RLock):
        object.__setattr__(self, "_connection", connection)
        object.__setattr__(self, "_lock", lock)

    def __getattr__(self, name: str):
        attribute = getattr(object.__getattribute__(self, "_connection"), name)
        if callable(attribute):
            lock = object.__getattribute__(self, "_lock")

            @functools.wraps(attribute)
            def synchronized(*args, **kwargs):
                with lock:
                    return attribute(*args, **kwargs)

            return synchronized
        return attribute

    def __setattr__(self, name: str, value: Any) -> None:
        setattr(object.__getattribute__(self, "_connection"), name, value)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        return False


class ExperimentStore:
    """Единственный писатель локального архива экспериментов."""

    def __init__(
        self,
        root: str | Path,
        *,
        quota_bytes: Optional[int] = None,
        reserve_bytes: int = 0,
        max_import_bytes: int = 16 * 1024 * 1024,
        read_only: bool = False,
    ):
        self._lock = threading.RLock()
        self.root = Path(root).expanduser().resolve()
        self.artifacts_root = self.root / "artifacts"
        self.db_path = self.root / "experiments.sqlite3"
        self.quota_bytes = int(quota_bytes) if quota_bytes is not None else None
        self.reserve_bytes = int(reserve_bytes or 0)
        self.max_import_bytes = int(max_import_bytes or 16 * 1024 * 1024)
        self.read_only = bool(read_only)
        if not self.read_only:
            self.root.mkdir(parents=True, exist_ok=True)
            self.artifacts_root.mkdir(parents=True, exist_ok=True)
        elif not self.db_path.is_file():
            raise ExperimentStoreError("STORE_NOT_FOUND", f"Хранилище не найдено: {self.root}")
        self.connection = _LockedConnection(
            sqlite3.connect(
                str(self.db_path), check_same_thread=False, timeout=30.0
            ),
            self._lock,
        )
        self.connection.row_factory = sqlite3.Row
        self._closed = False
        self._initialize()

    def close(self) -> None:
        """Закрывает соединение SQLite."""
        if not self._closed:
            try:
                self.connection.close()
            finally:
                self._closed = True

    def __enter__(self) -> "ExperimentStore":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _initialize(self) -> None:
        """Проверяет или создаёт версию схемы, запрещая запись в чужую версию."""
        cursor = self.connection.cursor()
        version = None
        try:
            version = int(cursor.execute("PRAGMA user_version").fetchone()[0])
            has_meta = bool(
                cursor.execute(
                    "SELECT name FROM sqlite_master WHERE type='table' AND name='meta'"
                ).fetchone()
            )
        except sqlite3.DatabaseError as exc:
            raise ExperimentStoreError("CORRUPT_STORE", f"Файл хранилища повреждён: {exc}") from exc
        if version == 0 and not has_meta:
            if self.read_only:
                raise ExperimentStoreError("STORE_NOT_INITIALIZED", "Хранилище ещё не инициализировано")
            self._create_schema()
            return
        if version not in SUPPORTED_STORE_VERSIONS:
            if self.read_only:
                # Чтение совместимо только с известными таблицами; запись запрещена.
                self.write_protection_reason = (
                    f"Версия хранилища {version} новее поддерживаемой {STORE_SCHEMA_VERSION}"
                )
                return
            raise ExperimentStoreError(
                "UNSUPPORTED_STORE_VERSION",
                f"Версия хранилища {version} не поддерживается (ожидается {STORE_SCHEMA_VERSION}); запись запрещена",
            )
        self.write_protection_reason = ""

    def _require_writable(self) -> None:
        if self.read_only:
            raise ExperimentStoreError("STORE_READ_ONLY", "Хранилище открыто только для чтения")
        if getattr(self, "write_protection_reason", ""):
            raise ExperimentStoreError("STORE_VERSION_MISMATCH", self.write_protection_reason)

    def _create_schema(self) -> None:
        """Создаёт таблицы версии 1 и индексы фильтров/активного слота."""
        self.connection.executescript(
            """
            CREATE TABLE IF NOT EXISTS meta (
                key TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );
            CREATE TABLE IF NOT EXISTS snapshots (
                snapshot_id TEXT PRIMARY KEY,
                version TEXT UNIQUE,
                created_at REAL NOT NULL,
                sha256 TEXT NOT NULL,
                data_json TEXT NOT NULL,
                complete INTEGER NOT NULL DEFAULT 1,
                missing_json TEXT NOT NULL DEFAULT '[]',
                parent_id TEXT
            );
            CREATE TABLE IF NOT EXISTS preparations (
                preparation_id TEXT PRIMARY KEY,
                fingerprint TEXT NOT NULL,
                created_at REAL NOT NULL,
                expires_at REAL NOT NULL,
                plan_json TEXT NOT NULL,
                used INTEGER NOT NULL DEFAULT 0
            );
            CREATE TABLE IF NOT EXISTS experiments (
                experiment_id TEXT PRIMARY KEY,
                parent_id TEXT,
                name TEXT NOT NULL DEFAULT '',
                description TEXT NOT NULL DEFAULT '',
                tags_json TEXT NOT NULL DEFAULT '[]',
                status TEXT NOT NULL DEFAULT 'created',
                created_at REAL NOT NULL,
                finished_at REAL,
                fingerprint TEXT NOT NULL DEFAULT '',
                plan_id TEXT,
                config_json TEXT NOT NULL DEFAULT '{}',
                cancelled INTEGER NOT NULL DEFAULT 0,
                generation INTEGER NOT NULL DEFAULT 1,
                owner_task_id TEXT,
                updated_at REAL NOT NULL
            );
            CREATE TABLE IF NOT EXISTS series (
                series_id TEXT PRIMARY KEY,
                experiment_id TEXT NOT NULL,
                series_index INTEGER NOT NULL DEFAULT 0,
                status TEXT NOT NULL DEFAULT 'pending',
                created_at REAL NOT NULL,
                finished_at REAL,
                revision INTEGER NOT NULL DEFAULT 0,
                epoch INTEGER NOT NULL DEFAULT 0,
                snapshot_id TEXT,
                config_json TEXT NOT NULL DEFAULT '{}',
                partial INTEGER NOT NULL DEFAULT 0,
                cancelled INTEGER NOT NULL DEFAULT 0,
                FOREIGN KEY(experiment_id) REFERENCES experiments(experiment_id)
            );
            CREATE TABLE IF NOT EXISTS slots (
                slot_id TEXT PRIMARY KEY,
                experiment_id TEXT NOT NULL,
                series_id TEXT NOT NULL,
                slot_index INTEGER NOT NULL,
                case_id TEXT NOT NULL DEFAULT '',
                variant_id TEXT NOT NULL DEFAULT '',
                pipeline TEXT NOT NULL DEFAULT '',
                planner_id TEXT NOT NULL DEFAULT '',
                repeat INTEGER NOT NULL DEFAULT 1,
                order_index INTEGER NOT NULL DEFAULT 0,
                state TEXT NOT NULL DEFAULT 'not_started',
                active_run_id TEXT,
                retry_of TEXT,
                warmup INTEGER NOT NULL DEFAULT 0,
                generation INTEGER NOT NULL DEFAULT 1,
                conditions_key TEXT NOT NULL DEFAULT '',
                fingerprint TEXT NOT NULL DEFAULT '',
                FOREIGN KEY(experiment_id) REFERENCES experiments(experiment_id),
                FOREIGN KEY(series_id) REFERENCES series(series_id)
            );
            CREATE UNIQUE INDEX IF NOT EXISTS idx_slots_one_active_run
                ON slots(slot_id) WHERE active_run_id IS NOT NULL;
            CREATE INDEX IF NOT EXISTS idx_slots_experiment ON slots(experiment_id, order_index);
            CREATE INDEX IF NOT EXISTS idx_slots_series ON slots(series_id, slot_index);
            CREATE TABLE IF NOT EXISTS runs (
                run_id TEXT PRIMARY KEY,
                experiment_id TEXT NOT NULL,
                series_id TEXT NOT NULL,
                slot_id TEXT NOT NULL,
                case_id TEXT NOT NULL DEFAULT '',
                variant_id TEXT NOT NULL DEFAULT '',
                pipeline TEXT NOT NULL DEFAULT '',
                planner_id TEXT NOT NULL DEFAULT '',
                operation_id TEXT NOT NULL DEFAULT '',
                repeat INTEGER NOT NULL DEFAULT 1,
                order_index INTEGER NOT NULL DEFAULT 0,
                outcome TEXT NOT NULL DEFAULT 'NOT_STARTED',
                stage TEXT NOT NULL DEFAULT 'not_run',
                code TEXT NOT NULL DEFAULT '',
                message TEXT NOT NULL DEFAULT '',
                planning_time_s REAL,
                duration_s REAL,
                retry_of TEXT,
                warmup INTEGER NOT NULL DEFAULT 0,
                partial INTEGER NOT NULL DEFAULT 0,
                source_kind TEXT NOT NULL DEFAULT 'benchmark',
                run_version INTEGER NOT NULL DEFAULT 1,
                started_at REAL,
                finished_at REAL,
                data_json TEXT NOT NULL DEFAULT '{}'
            );
            CREATE INDEX IF NOT EXISTS idx_runs_experiment ON runs(experiment_id, order_index);
            CREATE INDEX IF NOT EXISTS idx_runs_series ON runs(series_id, order_index);
            CREATE INDEX IF NOT EXISTS idx_runs_filter ON runs(experiment_id, pipeline, planner_id, outcome, source_kind);
            CREATE TABLE IF NOT EXISTS tasks (
                task_id TEXT PRIMARY KEY,
                kind TEXT NOT NULL,
                experiment_id TEXT NOT NULL DEFAULT '',
                series_id TEXT NOT NULL DEFAULT '',
                state TEXT NOT NULL DEFAULT 'queued',
                created_at REAL NOT NULL,
                updated_at REAL NOT NULL,
                payload_json TEXT NOT NULL DEFAULT '{}',
                result_json TEXT NOT NULL DEFAULT '{}'
            );
            CREATE INDEX IF NOT EXISTS idx_tasks_state ON tasks(state, updated_at);
            CREATE TABLE IF NOT EXISTS sources (
                source_id TEXT PRIMARY KEY,
                kind TEXT NOT NULL,
                origin TEXT NOT NULL DEFAULT '',
                created_at REAL NOT NULL,
                data_json TEXT NOT NULL DEFAULT '{}',
                available INTEGER NOT NULL DEFAULT 1,
                confirmed_json TEXT NOT NULL DEFAULT '{}',
                reported_json TEXT NOT NULL DEFAULT '{}',
                computed_json TEXT NOT NULL DEFAULT '{}',
                unknown_json TEXT NOT NULL DEFAULT '[]'
            );
            CREATE INDEX IF NOT EXISTS idx_sources_kind ON sources(kind, created_at);
            CREATE TABLE IF NOT EXISTS analyses (
                analysis_id TEXT PRIMARY KEY,
                experiment_id TEXT NOT NULL DEFAULT '',
                series_id TEXT NOT NULL DEFAULT '',
                created_at REAL NOT NULL,
                analysis_version TEXT NOT NULL DEFAULT '1',
                params_json TEXT NOT NULL DEFAULT '{}',
                source_ids_json TEXT NOT NULL DEFAULT '[]',
                tables_json TEXT NOT NULL DEFAULT '{}',
                complete INTEGER NOT NULL DEFAULT 1,
                parent_id TEXT
            );
            CREATE INDEX IF NOT EXISTS idx_analyses_experiment ON analyses(experiment_id, created_at);
            CREATE TABLE IF NOT EXISTS files (
                file_id TEXT PRIMARY KEY,
                owner_type TEXT NOT NULL,
                owner_id TEXT NOT NULL,
                rel_path TEXT NOT NULL,
                size INTEGER NOT NULL DEFAULT 0,
                sha256 TEXT NOT NULL DEFAULT '',
                stage TEXT NOT NULL DEFAULT '',
                partial INTEGER NOT NULL DEFAULT 0,
                created_at REAL NOT NULL,
                metadata_json TEXT NOT NULL DEFAULT '{}',
                UNIQUE(owner_type, owner_id, rel_path)
            );
            CREATE INDEX IF NOT EXISTS idx_files_owner ON files(owner_type, owner_id);
            CREATE TABLE IF NOT EXISTS generations (
                experiment_id TEXT NOT NULL,
                generation INTEGER NOT NULL,
                status TEXT NOT NULL DEFAULT 'active',
                owner_task_id TEXT,
                created_at REAL NOT NULL,
                finished_at REAL,
                PRIMARY KEY(experiment_id, generation)
            );
            CREATE TABLE IF NOT EXISTS transfers (
                transfer_id TEXT PRIMARY KEY,
                direction TEXT NOT NULL,
                status TEXT NOT NULL DEFAULT 'open',
                expected_size INTEGER NOT NULL DEFAULT 0,
                received INTEGER NOT NULL DEFAULT 0,
                rel_path TEXT NOT NULL,
                sha256_expected TEXT NOT NULL DEFAULT '',
                sha256_actual TEXT NOT NULL DEFAULT '',
                created_at REAL NOT NULL,
                expires_at REAL NOT NULL
            );
            """
        )
        self.connection.execute(
            "INSERT OR REPLACE INTO meta(key, value) VALUES('schema_version', ?)",
            (str(STORE_SCHEMA_VERSION),),
        )
        self.connection.execute(f"PRAGMA user_version = {STORE_SCHEMA_VERSION}")
        self.connection.commit()

    def _begin(self) -> None:
        self._require_writable()
        self.connection.execute("BEGIN IMMEDIATE")

    def _commit(self) -> None:
        self.connection.commit()

    def _rollback(self) -> None:
        try:
            self.connection.rollback()
        except Exception:
            pass

    @property
    def schema_version(self) -> int:
        """Версия схемы из заголовка SQLite."""
        row = self.connection.execute("PRAGMA user_version").fetchone()
        return int(row[0]) if row is not None else 0

    def storage_info(self) -> dict:
        """Логическое имя хранилища, версия и политика объёма без путей сервера."""
        used = sum(
            int(row["size"])
            for row in self.connection.execute("SELECT size FROM files").fetchall()
        )
        free = None
        try:
            free = int(shutil.disk_usage(self.root).free)
        except Exception:
            pass
        return {
            "logical_name": "local-experiments",
            "schema_version": self.schema_version,
            "quota_bytes": self.quota_bytes,
            "reserve_bytes": self.reserve_bytes,
            "used_bytes": used,
            "free_bytes": free,
            "max_import_bytes": self.max_import_bytes,
            "auto_delete": False,
        }

    def check_space(self, additional_bytes: int) -> None:
        """Проверяет квоту и свободное место до публикации файлов."""
        additional = max(0, int(additional_bytes))
        if self.quota_bytes is not None:
            used = sum(
                int(row["size"])
                for row in self.connection.execute("SELECT size FROM files").fetchall()
            )
            if used + additional + self.reserve_bytes > self.quota_bytes:
                raise ExperimentStoreError(
                    "DISK_QUOTA_EXCEEDED",
                    f"Недостаточно квоты хранилища: требуется {additional} байт, "
                    f"свободно {max(0, self.quota_bytes - used - self.reserve_bytes)} байт",
                )
        try:
            free = int(shutil.disk_usage(self.root).free)
        except Exception:
            return
        if free - self.reserve_bytes < additional:
            raise ExperimentStoreError(
                "DISK_SPACE_EXHAUSTED",
                "Недостаточно свободного места на диске для записи результатов",
            )

    # ----------------------- Снимки сцен -----------------------

    def save_snapshot(
        self,
        snapshot_id: str,
        *,
        version: Optional[str] = None,
        sha256: str,
        data: dict,
        created_at: Optional[float] = None,
        complete: bool = True,
        missing: Optional[list[str]] = None,
        parent_id: Optional[str] = None,
    ) -> dict:
        """Сохраняет неизменяемый снимок сцены или помечает неполноту."""
        self._require_writable()
        created = float(created_at if created_at is not None else time.time())
        missing_list = [str(item) for item in (missing or [])]
        if missing_list:
            complete = False
        try:
            self.connection.execute(
                "INSERT INTO snapshots(snapshot_id, version, created_at, sha256, data_json, complete, missing_json, parent_id) "
                "VALUES(?,?,?,?,?,?,?,?)",
                (
                    str(snapshot_id),
                    str(version) if version is not None else None,
                    created,
                    str(sha256),
                    _json_dump(data),
                    1 if complete else 0,
                    _json_dump(missing_list),
                    parent_id,
                ),
            )
            self.connection.commit()
        except sqlite3.IntegrityError as exc:
            self.connection.rollback()
            raise ExperimentStoreError("SNAPSHOT_EXISTS", f"Версия снимка уже существует: {snapshot_id}/{version}") from exc
        return self.get_snapshot(snapshot_id)

    def get_snapshot(self, snapshot_id: str) -> Optional[dict]:
        """Читает снимок по внутреннему идентификатору или версии."""
        row = self.connection.execute(
            "SELECT * FROM snapshots WHERE snapshot_id=? OR version=? ORDER BY created_at DESC LIMIT 1",
            (str(snapshot_id), str(snapshot_id)),
        ).fetchone()
        if row is None:
            return None
        return {
            "snapshot_id": row["snapshot_id"],
            "version": row["version"],
            "created_at": row["created_at"],
            "sha256": row["sha256"],
            "data": _json_load(row["data_json"], {}),
            "complete": bool(row["complete"]),
            "missing": _json_load(row["missing_json"], []),
            "parent_id": row["parent_id"],
        }

    def list_snapshots(self) -> list[dict]:
        """Список версий библиотеки сцен в устойчивом порядке."""
        rows = self.connection.execute(
            "SELECT snapshot_id FROM snapshots ORDER BY created_at, snapshot_id"
        ).fetchall()
        return [self.get_snapshot(row["snapshot_id"]) for row in rows]

    # ----------------------- Подготовки -----------------------

    def record_preparation(self, plan: dict) -> dict:
        """Сохраняет подготовленный план на ограниченный срок."""
        self._require_writable()
        self.connection.execute(
            "INSERT OR REPLACE INTO preparations(preparation_id, fingerprint, created_at, expires_at, plan_json, used) "
            "VALUES(?,?,?,?,?,0)",
            (
                str(plan["preparation_id"]),
                str(plan["fingerprint"]),
                float(plan.get("created_at", time.time())),
                float(plan.get("expires_at", time.time())),
                _json_dump(plan),
            ),
        )
        self.connection.commit()
        return copy.deepcopy(plan)

    def get_preparation(self, preparation_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT plan_json FROM preparations WHERE preparation_id=?",
            (str(preparation_id),),
        ).fetchone()
        return _json_load(row["plan_json"], None) if row is not None else None

    # ----------------------- Эксперименты, серии, слоты -----------------------

    def create_experiment(
        self,
        experiment_id: str,
        *,
        plan_id: str = "",
        fingerprint: str = "",
        name: str = "",
        description: str = "",
        tags: Optional[list[str]] = None,
        parent_id: Optional[str] = None,
        config: Optional[dict] = None,
        created_at: Optional[float] = None,
        generation: int = 1,
    ) -> dict:
        """Создаёт запись эксперимента; идентификаторы выдаёт владелец."""
        self._require_writable()
        now = float(created_at if created_at is not None else time.time())
        self.connection.execute(
            "INSERT INTO experiments(experiment_id, parent_id, name, description, tags_json, status, created_at, fingerprint, plan_id, config_json, generation, updated_at) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                str(experiment_id),
                parent_id,
                str(name or ""),
                str(description or ""),
                _json_dump(list(tags or [])),
                "created",
                now,
                str(fingerprint or ""),
                str(plan_id or ""),
                _json_dump(config or {}),
                int(generation),
                now,
            ),
        )
        self.connection.commit()
        return self.get_experiment(experiment_id)

    def get_experiment(self, experiment_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM experiments WHERE experiment_id=?",
            (str(experiment_id),),
        ).fetchone()
        if row is None:
            return None
        return {
            "experiment_id": row["experiment_id"],
            "parent_id": row["parent_id"],
            "name": row["name"],
            "description": row["description"],
            "tags": _json_load(row["tags_json"], []),
            "status": row["status"],
            "created_at": row["created_at"],
            "finished_at": row["finished_at"],
            "fingerprint": row["fingerprint"],
            "plan_id": row["plan_id"],
            "config": _json_load(row["config_json"], {}),
            "cancelled": bool(row["cancelled"]),
            "generation": int(row["generation"]),
            "owner_task_id": row["owner_task_id"],
            "updated_at": row["updated_at"],
        }

    def update_experiment(self, experiment_id: str, **fields) -> Optional[dict]:
        """Обновляет поля эксперимента в одной транзакции."""
        self._require_writable()
        allowed = {
            "status", "finished_at", "cancelled", "generation", "owner_task_id",
            "name", "description", "tags", "config", "fingerprint",
        }
        unknown = set(fields) - allowed
        if unknown:
            raise ExperimentStoreError("INVALID_FIELD", f"Неизвестные поля эксперимента: {', '.join(sorted(unknown))}")
        if not fields:
            return self.get_experiment(experiment_id)
        clauses = []
        values: list[Any] = []
        for key, value in fields.items():
            if key == "tags":
                clauses.append("tags_json=?")
                values.append(_json_dump(value))
            elif key == "config":
                clauses.append("config_json=?")
                values.append(_json_dump(value))
            elif key in ("cancelled",):
                clauses.append(f"{key}=?")
                values.append(1 if value else 0)
            else:
                clauses.append(f"{key}=?")
                values.append(value)
        clauses.append("updated_at=?")
        values.append(time.time())
        values.append(str(experiment_id))
        self.connection.execute(
            f"UPDATE experiments SET {', '.join(clauses)} WHERE experiment_id=?",
            values,
        )
        self.connection.commit()
        return self.get_experiment(experiment_id)

    def list_experiments(
        self,
        *,
        limit: int = 50,
        cursor: Optional[str] = None,
        operation_id: Optional[str] = None,
        scene_version: Optional[str] = None,
        planner: Optional[str] = None,
        outcome: Optional[str] = None,
        source: Optional[str] = None,
        segment: Optional[str] = None,
    ) -> dict:
        """Постраничный список экспериментов с устойчивым курсором."""
        limit = max(1, min(int(limit or 50), 200))
        offset = decode_cursor(cursor)
        rows = self.connection.execute(
            "SELECT * FROM experiments ORDER BY created_at, experiment_id"
        ).fetchall()
        items = []
        for row in rows:
            exp = self.get_experiment(row["experiment_id"])
            if operation_id and not any(
                run["operation_id"] == operation_id for run in self.list_runs(exp["experiment_id"], limit=10000)["items"]
            ):
                continue
            if planner and not any(
                f"{run['pipeline']}/{run['planner_id']}" == planner
                for run in self.list_runs(exp["experiment_id"], limit=10000)["items"]
            ):
                continue
            if outcome and not any(
                run["outcome"] == outcome for run in self.list_runs(exp["experiment_id"], limit=10000)["items"]
            ):
                continue
            if source and run_source_placeholder(source):
                continue
            if scene_version and min(
                {
                    str(run.get("revision", "")) for run in []
                } | set()
            ) and scene_version not in str(exp.get("config", {})):
                continue
            items.append(exp)
        page = items[offset: offset + limit]
        next_cursor = encode_cursor(offset + limit) if offset + limit < len(items) else None
        return {
            "items": page,
            "total": len(items),
            "limit": limit,
            "next_cursor": next_cursor,
            "revision": self.revision(),
        }

    def create_series(
        self,
        series_id: str,
        experiment_id: str,
        *,
        series_index: int = 0,
        snapshot_id: Optional[str] = None,
        config: Optional[dict] = None,
        revision: int = 0,
        epoch: int = 0,
        created_at: Optional[float] = None,
    ) -> dict:
        """Создаёт серию внутри эксперимента."""
        self._require_writable()
        now = float(created_at if created_at is not None else time.time())
        self.connection.execute(
            "INSERT INTO series(series_id, experiment_id, series_index, status, created_at, revision, epoch, snapshot_id, config_json) "
            "VALUES(?,?,?,?,?,?,?,?,?)",
            (
                str(series_id),
                str(experiment_id),
                int(series_index),
                "pending",
                now,
                int(revision),
                int(epoch),
                snapshot_id,
                _json_dump(config or {}),
            ),
        )
        self.connection.commit()
        return self.get_series(series_id)

    def get_series(self, series_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM series WHERE series_id=?",
            (str(series_id),),
        ).fetchone()
        if row is None:
            return None
        return {
            "series_id": row["series_id"],
            "experiment_id": row["experiment_id"],
            "series_index": int(row["series_index"]),
            "status": row["status"],
            "created_at": row["created_at"],
            "finished_at": row["finished_at"],
            "revision": int(row["revision"]),
            "epoch": int(row["epoch"]),
            "snapshot_id": row["snapshot_id"],
            "config": _json_load(row["config_json"], {}),
            "partial": bool(row["partial"]),
            "cancelled": bool(row["cancelled"]),
        }

    def update_series(self, series_id: str, **fields) -> Optional[dict]:
        """Обновляет статус и признаки серии."""
        self._require_writable()
        allowed = {"status", "finished_at", "partial", "cancelled", "config", "snapshot_id"}
        unknown = set(fields) - allowed
        if unknown:
            raise ExperimentStoreError("INVALID_FIELD", f"Неизвестные поля серии: {', '.join(sorted(unknown))}")
        if not fields:
            return self.get_series(series_id)
        clauses = []
        values: list[Any] = []
        for key, value in fields.items():
            if key == "config":
                clauses.append("config_json=?")
                values.append(_json_dump(value))
            elif key in ("partial", "cancelled"):
                clauses.append(f"{key}=?")
                values.append(1 if value else 0)
            else:
                clauses.append(f"{key}=?")
                values.append(value)
        values.append(str(series_id))
        self.connection.execute(
            f"UPDATE series SET {', '.join(clauses)} WHERE series_id=?",
            values,
        )
        self.connection.commit()
        return self.get_series(series_id)

    def list_series(self, experiment_id: str) -> list[dict]:
        rows = self.connection.execute(
            "SELECT series_id FROM series WHERE experiment_id=? ORDER BY series_index, created_at",
            (str(experiment_id),),
        ).fetchall()
        return [self.get_series(row["series_id"]) for row in rows]

    def create_slot(
        self,
        slot_id: str,
        experiment_id: str,
        series_id: str,
        *,
        slot_index: int = 0,
        case_id: str = "",
        variant_id: str = "",
        pipeline: str = "",
        planner_id: str = "",
        repeat: int = 1,
        order_index: int = 0,
        conditions_key: str = "",
        fingerprint: str = "",
        generation: int = 1,
        warmup: bool = False,
    ) -> dict:
        """Сохраняет слот в очереди эксперимента."""
        self._require_writable()
        self.connection.execute(
            "INSERT INTO slots(slot_id, experiment_id, series_id, slot_index, case_id, variant_id, pipeline, planner_id, repeat, order_index, state, generation, conditions_key, fingerprint, warmup) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                str(slot_id),
                str(experiment_id),
                str(series_id),
                int(slot_index),
                str(case_id or ""),
                str(variant_id or ""),
                str(pipeline or ""),
                str(planner_id or ""),
                int(repeat),
                int(order_index),
                "not_started",
                int(generation),
                str(conditions_key or ""),
                str(fingerprint or ""),
                1 if warmup else 0,
            ),
        )
        self.connection.commit()
        return self.get_slot(slot_id)

    def get_slot(self, slot_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM slots WHERE slot_id=?", (str(slot_id),)
        ).fetchone()
        if row is None:
            return None
        data = dict(row)
        data["warmup"] = bool(data["warmup"])
        return data

    def list_slots(self, experiment_id: str, *, series_id: Optional[str] = None) -> list[dict]:
        if series_id:
            rows = self.connection.execute(
                "SELECT slot_id FROM slots WHERE experiment_id=? AND series_id=? ORDER BY order_index, slot_index",
                (str(experiment_id), str(series_id)),
            ).fetchall()
        else:
            rows = self.connection.execute(
                "SELECT slot_id FROM slots WHERE experiment_id=? ORDER BY order_index, slot_index",
                (str(experiment_id),),
            ).fetchall()
        return [self.get_slot(row["slot_id"]) for row in rows]

    def assign_slot(
        self,
        slot_id: str,
        run_id: str,
        *,
        generation: Optional[int] = None,
        retry_of: Optional[str] = None,
    ) -> dict:
        """Атомарно назначает один активный запуск слоту в текущем поколении."""
        self._begin()
        try:
            row = self.connection.execute(
                "SELECT * FROM slots WHERE slot_id=?", (str(slot_id),)
            ).fetchone()
            if row is None:
                raise ExperimentStoreError("SLOT_NOT_FOUND", f"Слот '{slot_id}' не найден")
            if row["active_run_id"] is not None:
                raise ExperimentStoreError(
                    "SLOT_ALREADY_ACTIVE",
                    f"У слота '{slot_id}' уже есть активный исполнитель '{row['active_run_id']}'",
                )
            if row["state"] in ("succeeded", "failed", "timeout", "cancelled", "terminal"):
                raise ExperimentStoreError(
                    "SLOT_TERMINAL",
                    f"Слот '{slot_id}' уже завершён с исходом '{row['state']}'",
                )
            current_generation = int(row["generation"])
            if generation is not None and int(generation) != current_generation:
                raise ExperimentStoreError(
                    "GENERATION_MISMATCH",
                    f"Поколение {generation} не совпадает с текущим поколением слота {current_generation}",
                )
            self.connection.execute(
                "UPDATE slots SET active_run_id=?, state='active', retry_of=COALESCE(?, retry_of) WHERE slot_id=? AND active_run_id IS NULL",
                (str(run_id), retry_of, str(slot_id)),
            )
            self.connection.execute(
                "UPDATE series SET status='running' WHERE series_id=? AND status IN ('pending','created')",
                (row["series_id"],),
            )
            self._commit()
        except Exception:
            self._rollback()
            raise
        return self.get_slot(slot_id)

    def finish_slot(
        self,
        slot_id: str,
        *,
        run_id: Optional[str] = None,
        outcome: str,
        allowed_active_run_id: Optional[str] = None,
        retry_of: Optional[str] = None,
    ) -> dict:
        """Завершает слот; гонка с отменой разрешается одной транзакцией."""
        self._begin()
        try:
            row = self.connection.execute(
                "SELECT * FROM slots WHERE slot_id=?", (str(slot_id),)
            ).fetchone()
            if row is None:
                raise ExperimentStoreError("SLOT_NOT_FOUND", f"Слот '{slot_id}' не найден")
            active_run = row["active_run_id"]
            if allowed_active_run_id is not None and active_run != str(allowed_active_run_id):
                # Завершение уже прерванного слота не должно затирать результат.
                if row["state"] in ("succeeded", "failed", "timeout", "cancelled"):
                    self._commit()
                    return self.get_slot(slot_id)
                raise ExperimentStoreError(
                    "ACTIVE_RUN_MISMATCH",
                    f"Слот '{slot_id}' принадлежит другому активному запуску",
                )
            state_map = {
                Outcome.SUCCESS: "succeeded",
                Outcome.FAILED: "failed",
                Outcome.TIMEOUT: "timeout",
                Outcome.CANCELLED: "cancelled",
                Outcome.ABORTED: "failed",
                Outcome.INTERRUPTED: "failed",
            }
            state_value = state_map.get(str(outcome), "failed")
            self.connection.execute(
                "UPDATE slots SET active_run_id=NULL, state=?, retry_of=COALESCE(?, retry_of) WHERE slot_id=?",
                (state_value, retry_of, str(slot_id)),
            )
            if run_id:
                existing = self.connection.execute(
                    "SELECT run_id FROM runs WHERE run_id=?", (str(run_id),)
                ).fetchone()
                if existing is None:
                    self._insert_run_locked(run_id=run_id, slot=dict(row), outcome=str(outcome))
                else:
                    self.connection.execute(
                        "UPDATE runs SET outcome=?, partial=0 WHERE run_id=?",
                        (str(outcome), str(run_id)),
                    )
            all_rows = self.connection.execute(
                "SELECT state FROM slots WHERE series_id=?", (row["series_id"],)
            ).fetchall()
            if all(r["state"] in ("succeeded", "failed", "timeout", "cancelled") for r in all_rows):
                series_row = self.connection.execute(
                    "SELECT cancelled FROM series WHERE series_id=?", (row["series_id"],)
                ).fetchone()
                partial_flag = 1 if (
                    bool(series_row and series_row["cancelled"])
                    or any(r["state"] == "cancelled" for r in all_rows)
                ) else 0
                self.connection.execute(
                    "UPDATE series SET status='completed', finished_at=?, partial=? WHERE series_id=?",
                    (time.time(), partial_flag, row["series_id"]),
                )
            self._commit()
        except Exception:
            self._rollback()
            raise
        return self.get_slot(slot_id)

    def _insert_run_locked(self, *, run_id: str, slot: dict, outcome: str, extra: Optional[dict] = None) -> None:
        payload = copy.deepcopy(slot.get("run_data") if isinstance(slot, dict) else None) or {}
        payload.update(extra or {})
        self.connection.execute(
            "INSERT INTO runs(run_id, experiment_id, series_id, slot_id, case_id, variant_id, pipeline, planner_id, repeat, order_index, outcome, data_json, warmup, retry_of) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                str(run_id),
                slot["experiment_id"],
                slot["series_id"],
                slot["slot_id"],
                slot.get("case_id", ""),
                slot.get("variant_id", ""),
                slot.get("pipeline", ""),
                slot.get("planner_id", ""),
                int(slot.get("repeat", 1)),
                int(slot.get("order_index", 0)),
                str(outcome),
                _json_dump(payload),
                1 if slot.get("warmup") else 0,
                slot.get("retry_of"),
            ),
        )

    def create_run(
        self,
        run_id: str,
        experiment_id: str,
        series_id: str,
        slot_id: str,
        *,
        case_id: str = "",
        variant_id: str = "",
        pipeline: str = "",
        planner_id: str = "",
        operation_id: str = "",
        repeat: int = 1,
        order_index: int = 0,
        data: Optional[dict] = None,
        started_at: Optional[float] = None,
        source_kind: str = "benchmark",
        warmup: bool = False,
        retry_of: Optional[str] = None,
    ) -> dict:
        """Создаёт запись попытки до запуска расчёта."""
        self._require_writable()
        now = float(started_at if started_at is not None else time.time())
        self.connection.execute(
            "INSERT INTO runs(run_id, experiment_id, series_id, slot_id, case_id, variant_id, pipeline, planner_id, operation_id, repeat, order_index, outcome, stage, data_json, started_at, source_kind, warmup, retry_of) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                str(run_id), str(experiment_id), str(series_id), str(slot_id),
                str(case_id or ""), str(variant_id or ""), str(pipeline or ""),
                str(planner_id or ""), str(operation_id or ""), int(repeat),
                int(order_index), Outcome.NOT_STARTED, "not_run", _json_dump(data or {}),
                now, str(source_kind or "benchmark"), 1 if warmup else 0, retry_of,
            ),
        )
        self.connection.commit()
        return self.get_run(run_id)

    def update_run(self, run_id: str, **fields) -> Optional[dict]:
        """Обновляет запись попытки, сохраняя исходные данные в data_json."""
        self._require_writable()
        allowed = {
            "outcome", "stage", "code", "message", "planning_time_s", "duration_s",
            "partial", "finished_at", "data", "operation_id", "source_kind",
        }
        unknown = set(fields) - allowed
        if unknown:
            raise ExperimentStoreError("INVALID_FIELD", f"Неизвестные поля попытки: {', '.join(sorted(unknown))}")
        row = self.connection.execute(
            "SELECT data_json FROM runs WHERE run_id=?", (str(run_id),)
        ).fetchone()
        if row is None:
            return None
        clauses = []
        values: list[Any] = []
        for key, value in fields.items():
            if key == "data":
                current = _json_load(row["data_json"], {})
                current.update(copy.deepcopy(value or {}))
                clauses.append("data_json=?")
                values.append(_json_dump(current))
            elif key == "partial":
                clauses.append("partial=?")
                values.append(1 if value else 0)
            else:
                clauses.append(f"{key}=?")
                values.append(value)
        values.append(str(run_id))
        self.connection.execute(
            f"UPDATE runs SET {', '.join(clauses)} WHERE run_id=?", values
        )
        self.connection.commit()
        return self.get_run(run_id)

    def get_run(self, run_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM runs WHERE run_id=?", (str(run_id),)
        ).fetchone()
        if row is None:
            return None
        return self._run_row_to_dict(row)

    def _run_row_to_dict(self, row: sqlite3.Row) -> dict:
        data = dict(row)
        payload = _json_load(data.pop("data_json", "{}"), {})
        result = {
            "run_id": data["run_id"],
            "experiment_id": data["experiment_id"],
            "series_id": data["series_id"],
            "slot_id": data["slot_id"],
            "case_id": data["case_id"],
            "variant_id": data["variant_id"],
            "pipeline": data["pipeline"],
            "planner_id": data["planner_id"],
            "operation_id": data["operation_id"],
            "repeat": int(data["repeat"]),
            "order": int(data["order_index"]),
            "outcome": data["outcome"],
            "stage": data["stage"],
            "code": data["code"],
            "message": data["message"],
            "planning_time_s": data["planning_time_s"],
            "duration_s": data["duration_s"],
            "retry_of": data["retry_of"],
            "warmup": bool(data["warmup"]),
            "partial": bool(data["partial"]),
            "source_kind": data["source_kind"],
            "run_version": int(data["run_version"]),
            "started_at": data["started_at"],
            "finished_at": data["finished_at"],
        }
        result.update(payload)
        return result

    def list_runs(
        self,
        experiment_id: Optional[str] = None,
        *,
        series_id: Optional[str] = None,
        limit: int = 100,
        cursor: Optional[str] = None,
        operation_id: Optional[str] = None,
        scene_version: Optional[str] = None,
        planner: Optional[str] = None,
        variant_id: Optional[str] = None,
        source: Optional[str] = None,
        outcome: Optional[str] = None,
        segment: Optional[str] = None,
    ) -> dict:
        """Список попыток с фильтрами и устойчивой пагинацией."""
        limit = max(1, min(int(limit or 100), 500))
        offset = decode_cursor(cursor)
        clauses = []
        values: list[Any] = []
        if experiment_id:
            clauses.append("experiment_id=?")
            values.append(str(experiment_id))
        if series_id:
            clauses.append("series_id=?")
            values.append(str(series_id))
        if planner:
            if "/" in planner:
                pipeline, planner_id = planner.split("/", 1)
                clauses.append("pipeline=? AND planner_id=?")
                values.extend([pipeline, planner_id])
            else:
                clauses.append("planner_id=?")
                values.append(planner)
        if variant_id:
            clauses.append("variant_id=?")
            values.append(str(variant_id))
        if outcome:
            clauses.append("outcome=?")
            values.append(str(outcome))
        if source:
            clauses.append("source_kind=?")
            values.append(str(source))
        if operation_id:
            clauses.append("operation_id=?")
            values.append(str(operation_id))
        where = (" WHERE " + " AND ".join(clauses)) if clauses else ""
        rows = self.connection.execute(
            f"SELECT * FROM runs{where} ORDER BY experiment_id, order_index, run_id",
            values,
        ).fetchall()
        all_items = [self._run_row_to_dict(row) for row in rows]
        if scene_version:
            all_items = [
                item for item in all_items
                if str((item.get("snapshot") or {}).get("version", "")) == str(scene_version)
                or str((item.get("scene") or {}).get("version", "")) == str(scene_version)
            ]
        if segment:
            all_items = [
                item for item in all_items
                if any(
                    str(seg.get("name", "")) == str(segment)
                    for seg in (item.get("segments") or [])
                )
            ]
        page = all_items[offset: offset + limit]
        next_cursor = encode_cursor(offset + limit) if offset + limit < len(all_items) else None
        return {
            "items": page,
            "total": len(all_items),
            "limit": limit,
            "next_cursor": next_cursor,
            "revision": self.revision(),
        }

    def experiment_progress(self, experiment_id: str) -> dict:
        """Счётчики слотов по состояниям и исходы попыток."""
        slots = self.list_slots(experiment_id)
        counts = {
            "total": len(slots),
            "not_started": 0,
            "pending": 0,
            "active": 0,
            "succeeded": 0,
            "failed": 0,
            "timeout": 0,
            "cancelled": 0,
            "interrupted": 0,
            "warmup": 0,
            "retries": 0,
        }
        for slot in slots:
            state = str(slot["state"])
            counts[state] = counts.get(state, 0) + 1
            if slot.get("warmup"):
                counts["warmup"] += 1
            if slot.get("retry_of"):
                counts["retries"] += 1
        runs = self.list_runs(experiment_id, limit=10000)["items"]
        outcomes: dict[str, int] = {}
        for run in runs:
            key = str(run["outcome"])
            outcomes[key] = outcomes.get(key, 0) + 1
        series = self.list_series(experiment_id)
        return {
            **counts,
            "outcomes": outcomes,
            "series_count": len(series),
            "series_ids": [item["series_id"] for item in series],
            "runs_total": len(runs),
        }

    # ----------------------- Задачи и поколения -----------------------

    def create_task(
        self,
        task_id: str,
        kind: str,
        *,
        experiment_id: str = "",
        series_id: str = "",
        state: str = "queued",
        payload: Optional[dict] = None,
        created_at: Optional[float] = None,
    ) -> dict:
        self._require_writable()
        now = float(created_at if created_at is not None else time.time())
        self.connection.execute(
            "INSERT INTO tasks(task_id, kind, experiment_id, series_id, state, created_at, updated_at, payload_json, result_json) "
            "VALUES(?,?,?,?,?,?,?,?,?)",
            (
                str(task_id), str(kind), str(experiment_id or ""), str(series_id or ""),
                str(state), now, now, _json_dump(payload or {}), _json_dump({}),
            ),
        )
        self.connection.commit()
        return self.get_task(task_id)

    def update_task(self, task_id: str, **fields) -> Optional[dict]:
        self._require_writable()
        allowed = {"state", "result", "payload", "experiment_id", "series_id"}
        unknown = set(fields) - allowed
        if unknown:
            raise ExperimentStoreError("INVALID_FIELD", f"Неизвестные поля задачи: {', '.join(sorted(unknown))}")
        clauses = []
        values: list[Any] = []
        for key, value in fields.items():
            if key == "result":
                clauses.append("result_json=?")
                values.append(_json_dump(value))
            elif key == "payload":
                clauses.append("payload_json=?")
                values.append(_json_dump(value))
            else:
                clauses.append(f"{key}=?")
                values.append(value)
        clauses.append("updated_at=?")
        values.append(time.time())
        values.append(str(task_id))
        self.connection.execute(
            f"UPDATE tasks SET {', '.join(clauses)} WHERE task_id=?", values
        )
        self.connection.commit()
        return self.get_task(task_id)

    def list_tasks(
        self,
        *,
        kind: Optional[str] = None,
        experiment_id: Optional[str] = None,
        state: Optional[str] = None,
    ) -> list[dict]:
        """Список задач из журнала владельца для восстановления после рестарта."""
        clauses = []
        values: list[Any] = []
        if kind:
            clauses.append("kind=?")
            values.append(str(kind))
        if experiment_id:
            clauses.append("experiment_id=?")
            values.append(str(experiment_id))
        if state:
            clauses.append("state=?")
            values.append(str(state))
        where = (" WHERE " + " AND ".join(clauses)) if clauses else ""
        rows = self.connection.execute(
            f"SELECT task_id FROM tasks{where} ORDER BY created_at, task_id", values
        ).fetchall()
        return [self.get_task(row["task_id"]) for row in rows]

    def update_slot(self, slot_id: str, **fields) -> Optional[dict]:
        """Обновляет состояние слота в транзакции (используется координатором)."""
        self._begin()
        try:
            allowed = {"state", "active_run_id", "retry_of", "generation", "warmup"}
            unknown = set(fields) - allowed
            if unknown:
                raise ExperimentStoreError(
                    "INVALID_FIELD",
                    f"Неизвестные поля слота: {', '.join(sorted(unknown))}",
                )
            if fields:
                clauses = []
                values: list[Any] = []
                for key, value in fields.items():
                    if key == "warmup":
                        clauses.append("warmup=?")
                        values.append(1 if value else 0)
                    else:
                        clauses.append(f"{key}=?")
                        values.append(value)
                values.append(str(slot_id))
                self.connection.execute(
                    f"UPDATE slots SET {', '.join(clauses)} WHERE slot_id=?", values
                )
            self._commit()
        except Exception:
            self._rollback()
            raise
        return self.get_slot(slot_id)

    def get_task(self, task_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM tasks WHERE task_id=?", (str(task_id),)
        ).fetchone()
        if row is None:
            return None
        return {
            "task_id": row["task_id"],
            "kind": row["kind"],
            "experiment_id": row["experiment_id"],
            "series_id": row["series_id"],
            "state": row["state"],
            "created_at": row["created_at"],
            "updated_at": row["updated_at"],
            "payload": _json_load(row["payload_json"], {}),
            "result": _json_load(row["result_json"], {}),
        }

    def claim_generation(
        self,
        experiment_id: str,
        task_id: str,
        *,
        expected_fingerprint: Optional[str] = None,
        allow_cancelled: bool = False,
    ) -> dict:
        """Выдаёт исключительное право продолжения нового поколения.

        Два одновременных continue получают только одного владельца; проигравший
        получает конфликт состояния ``GENERATION_BUSY``.
        """
        self._begin()
        try:
            row = self.connection.execute(
                "SELECT * FROM experiments WHERE experiment_id=?",
                (str(experiment_id),),
            ).fetchone()
            if row is None:
                raise ExperimentStoreError("EXPERIMENT_NOT_FOUND", f"Эксперимент '{experiment_id}' не найден")
            if bool(row["cancelled"]) and not allow_cancelled:
                raise ExperimentStoreError(
                    "EXPERIMENT_CANCELLED",
                    "Эксперимент отменён пользователем; автоматическое возобновление запрещено, используйте repeat",
                )
            if expected_fingerprint is not None and str(expected_fingerprint) != str(row["fingerprint"]):
                raise ExperimentStoreError(
                    "FINGERPRINT_MISMATCH",
                    "Отпечаток условий эксперимента не совпадает с требуемым для продолжения",
                )
            active_generation = self.connection.execute(
                "SELECT generation, owner_task_id FROM generations WHERE experiment_id=? AND status='active'",
                (str(experiment_id),),
            ).fetchone()
            if active_generation is not None and active_generation["owner_task_id"] not in (None, "", str(task_id)):
                raise ExperimentStoreError(
                    "GENERATION_BUSY",
                    f"Эксперимент '{experiment_id}' уже продолжает задача "
                    f"'{active_generation['owner_task_id']}'",
                )
            generation = int(row["generation"]) + 1
            now = time.time()
            self.connection.execute(
                "UPDATE experiments SET generation=?, owner_task_id=?, status='running', updated_at=? WHERE experiment_id=?",
                (generation, str(task_id), now, str(experiment_id)),
            )
            self.connection.execute(
                "UPDATE generations SET status='finished', finished_at=? WHERE experiment_id=? AND status='active'",
                (now, str(experiment_id)),
            )
            self.connection.execute(
                "INSERT INTO generations(experiment_id, generation, status, owner_task_id, created_at) VALUES(?,?,?,?,?)",
                (str(experiment_id), generation, "active", str(task_id), now),
            )
            # Слоты незавершённых поколений переходят в новое поколение,
            # активные и прерванные сохраняют противоречивый исход отдельно.
            active_slots = self.connection.execute(
                "SELECT slot_id, active_run_id FROM slots WHERE experiment_id=? AND state='active'",
                (str(experiment_id),),
            ).fetchall()
            for slot in active_slots:
                self.connection.execute(
                    "UPDATE slots SET retry_of=COALESCE(retry_of, active_run_id), "
                    "state='interrupted', active_run_id=NULL WHERE slot_id=?",
                    (slot["slot_id"],),
                )
                self.connection.execute(
                    "UPDATE runs SET outcome='INTERRUPTED', partial=1, finished_at=? WHERE slot_id=? AND outcome IN ('NOT_STARTED')",
                    (now, slot["slot_id"]),
                )
            self.connection.execute(
                "UPDATE slots SET generation=? WHERE experiment_id=? AND state NOT IN ('succeeded','failed','timeout','cancelled')",
                (generation, str(experiment_id)),
            )
            self.connection.execute(
                "UPDATE series SET status='partial', partial=1 WHERE experiment_id=? AND status!='completed'",
                (str(experiment_id),),
            )
            self._commit()
        except Exception:
            self._rollback()
            raise
        return {
            "experiment_id": str(experiment_id),
            "generation": generation,
            "owner_task_id": str(task_id),
            "claimed_at": now,
        }

    def release_generation(self, experiment_id: str, generation: int, *, status: str = "completed") -> None:
        """Завершает владение поколением после остановки исполнителя."""
        self._begin()
        try:
            self.connection.execute(
                "UPDATE generations SET status=?, finished_at=? WHERE experiment_id=? AND generation=? AND status='active'",
                (str(status), time.time(), str(experiment_id), int(generation)),
            )
            self._commit()
        except Exception:
            self._rollback()
            raise

    # ----------------------- Источники и анализы -----------------------

    def save_source(self, source_id: str, kind: str, *, origin: str = "", data: Optional[dict] = None, available: bool = True, confirmed: Optional[dict] = None, reported: Optional[dict] = None, computed: Optional[dict] = None, unknown: Optional[list[str]] = None, created_at: Optional[float] = None) -> dict:
        self._require_writable()
        now = float(created_at if created_at is not None else time.time())
        self.connection.execute(
            "INSERT OR REPLACE INTO sources(source_id, kind, origin, created_at, data_json, available, confirmed_json, reported_json, computed_json, unknown_json) "
            "VALUES(?,?,?,?,?,?,?,?,?,?)",
            (
                str(source_id), str(kind), str(origin or ""), now,
                _json_dump(data or {}), 1 if available else 0,
                _json_dump(confirmed or {}), _json_dump(reported or {}),
                _json_dump(computed or {}), _json_dump(unknown or []),
            ),
        )
        self.connection.commit()
        return self.get_source(source_id)

    def get_source(self, source_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM sources WHERE source_id=?", (str(source_id),)
        ).fetchone()
        if row is None:
            return None
        return {
            "source_id": row["source_id"],
            "kind": row["kind"],
            "origin": row["origin"],
            "created_at": row["created_at"],
            "data": _json_load(row["data_json"], {}),
            "available": bool(row["available"]),
            "confirmed": _json_load(row["confirmed_json"], {}),
            "reported": _json_load(row["reported_json"], {}),
            "computed": _json_load(row["computed_json"], {}),
            "unknown": _json_load(row["unknown_json"], []),
        }

    def list_sources(self, *, limit: int = 100, cursor: Optional[str] = None, kind: Optional[str] = None) -> dict:
        offset = decode_cursor(cursor)
        limit = max(1, min(int(limit or 100), 500))
        if kind:
            rows = self.connection.execute(
                "SELECT source_id FROM sources WHERE kind=? ORDER BY created_at, source_id",
                (str(kind),),
            ).fetchall()
        else:
            rows = self.connection.execute(
                "SELECT source_id FROM sources ORDER BY created_at, source_id"
            ).fetchall()
        items = [self.get_source(row["source_id"]) for row in rows]
        page = items[offset: offset + limit]
        return {
            "items": page,
            "total": len(items),
            "limit": limit,
            "next_cursor": encode_cursor(offset + limit) if offset + limit < len(items) else None,
        }

    def save_analysis(self, analysis_id: str, *, experiment_id: str = "", series_id: str = "", params: Optional[dict] = None, source_ids: Optional[list[str]] = None, tables: Optional[dict] = None, complete: bool = True, parent_id: Optional[str] = None, analysis_version: str = "1", created_at: Optional[float] = None) -> dict:
        self._require_writable()
        now = float(created_at if created_at is not None else time.time())
        self.connection.execute(
            "INSERT OR REPLACE INTO analyses(analysis_id, experiment_id, series_id, created_at, analysis_version, params_json, source_ids_json, tables_json, complete, parent_id) "
            "VALUES(?,?,?,?,?,?,?,?,?,?)",
            (
                str(analysis_id), str(experiment_id or ""), str(series_id or ""), now,
                str(analysis_version), _json_dump(params or {}),
                _json_dump(list(source_ids or [])), _json_dump(tables or {}),
                1 if complete else 0, parent_id,
            ),
        )
        self.connection.commit()
        return self.get_analysis(analysis_id)

    def get_analysis(self, analysis_id: str) -> Optional[dict]:
        row = self.connection.execute(
            "SELECT * FROM analyses WHERE analysis_id=?", (str(analysis_id),)
        ).fetchone()
        if row is None:
            return None
        return {
            "analysis_id": row["analysis_id"],
            "experiment_id": row["experiment_id"],
            "series_id": row["series_id"],
            "created_at": row["created_at"],
            "analysis_version": row["analysis_version"],
            "params": _json_load(row["params_json"], {}),
            "source_ids": _json_load(row["source_ids_json"], []),
            "tables": _json_load(row["tables_json"], {}),
            "complete": bool(row["complete"]),
            "parent_id": row["parent_id"],
        }

    def revision(self) -> int:
        """Ревизия базы для устойчивых снимков пагинации."""
        return int(self.connection.execute("PRAGMA data_version").fetchone()[0])


def _synchronized_store_method(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)

    return wrapper


for _attribute_name, _attribute in list(ExperimentStore.__dict__.items()):
    if _attribute_name == "__init__":
        continue
    if isinstance(_attribute, property):
        setattr(
            ExperimentStore,
            _attribute_name,
            property(
                _synchronized_store_method(_attribute.fget) if _attribute.fget else None,
                _attribute.fset,
                _attribute.fdel,
            ),
        )
    elif callable(_attribute) and not _attribute_name.startswith("__"):
        setattr(
            ExperimentStore,
            _attribute_name,
            _synchronized_store_method(_attribute),
        )


def encode_cursor(offset: int) -> str:
    """Непрозрачный курсор по смещению в устойчивом порядке."""
    return base64.urlsafe_b64encode(f"v1:{int(offset)}".encode("ascii")).decode("ascii")


def decode_cursor(cursor: Optional[str]) -> int:
    """Разбирает курсор; повреждённый курсор отклоняется."""
    if not cursor:
        return 0
    try:
        raw = base64.urlsafe_b64decode(str(cursor).encode("ascii")).decode("ascii")
        version, value = raw.split(":", 1)
        if version != "v1":
            raise ValueError("version")
        offset = int(value)
        if offset < 0:
            raise ValueError("negative")
        return offset
    except Exception as exc:
        raise ExperimentStoreError("INVALID_CURSOR", "Некорректный курсор пагинации") from exc


def run_source_placeholder(source: str) -> bool:
    """Служебная проверка отсутствующего источника для фильтра списка."""
    return False


def store_error_from_exception(exc: Exception) -> dict:
    """Преобразует ошибку хранилища в REST-словарь."""
    if isinstance(exc, (ExperimentStoreError, ExperimentError)):
        code = getattr(exc, "code", "STORE_ERROR")
        return {"code": code, "message": str(exc)}
    return {"code": "STORE_ERROR", "message": f"Ошибка хранилища: {exc}"}


__all__ = [
    "STORE_SCHEMA_VERSION",
    "SUPPORTED_STORE_VERSIONS",
    "ExperimentStore",
    "ExperimentStoreError",
    "encode_cursor",
    "decode_cursor",
    "store_error_from_exception",
]
