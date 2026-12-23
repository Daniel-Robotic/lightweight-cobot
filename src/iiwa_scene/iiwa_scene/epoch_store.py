"""Устойчивое хранилище монотонных эпох сцены.

Счётчик эпох хранится вне дерева сборки, переживает пересборку и смену
процесса, резервирует значение до публикации и запрещает повторную выдачу
после аварии или восстановления устаревшей резервной копии.
"""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import tempfile
from pathlib import Path

# Первая эпоха после миграции с uint32-клиентов и предел точного JSON-числа.
FIRST_EPOCH = 4294967296
MAX_JSON_INTEGER = 9007199254740991
STATE_FILE = "epochs.json"
HIGHWATER_FILE = "epochs.highwater"
LOCK_FILE = "epoch.lock"
MARKER_FILE = "initialized"


class EpochStoreError(RuntimeError):
    """Отказ хранилища эпох с машинным кодом и русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)


def _canonical(payload: dict) -> bytes:
    """Каноническое JSON-представление полезной нагрузки для контрольной суммы."""
    body = {key: value for key, value in payload.items() if key != "checksum"}
    return json.dumps(
        body, sort_keys=True, separators=(",", ":"), ensure_ascii=False
    ).encode("utf-8")


def _seal(payload: dict) -> dict:
    """Добавляет контрольную сумму SHA-256 к записи хранилища."""
    sealed = dict(payload)
    sealed["checksum"] = hashlib.sha256(_canonical(payload)).hexdigest()
    return sealed


def _verify(payload: dict, name: str) -> None:
    """Проверяет контрольную сумму и структуру записи хранилища."""
    if not isinstance(payload, dict):
        raise EpochStoreError(
            "EPOCH_STORE_CORRUPTED",
            f"Файл счётчика эпох '{name}' повреждён: ожидался JSON-объект.",
        )
    checksum = str(payload.get("checksum") or "")
    if not checksum or checksum != hashlib.sha256(_canonical(payload)).hexdigest():
        raise EpochStoreError(
            "EPOCH_STORE_CORRUPTED",
            f"Файл счётчика эпох '{name}' повреждён: контрольная сумма не совпадает.",
        )


def _atomic_write(path: Path, payload: dict) -> None:
    """Атомарно записывает JSON-файл с синхронизацией файла и каталога."""
    data = json.dumps(payload, sort_keys=True, ensure_ascii=False).encode("utf-8") + b"\n"
    directory = path.parent
    fd = -1
    tmp_path = ""
    try:
        fd, tmp_path = tempfile.mkstemp(
            prefix=f".{path.name}.", suffix=".tmp", dir=str(directory)
        )
        os.write(fd, data)
        os.fsync(fd)
        os.close(fd)
        fd = -1
        os.replace(tmp_path, path)
        tmp_path = ""
        try:
            dir_fd = os.open(str(directory), os.O_RDONLY)
            try:
                os.fsync(dir_fd)
            finally:
                os.close(dir_fd)
        except OSError:
            pass
    except EpochStoreError:
        raise
    except OSError as exc:
        raise EpochStoreError(
            "EPOCH_STORE_IO",
            f"Не удалось записать файл счётчика эпох '{path}': {exc}",
        ) from exc
    finally:
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass
        if tmp_path:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass


def _read_json(path: Path, required_name: str) -> dict:
    """Читает и проверяет JSON-файл счётчика эпох."""
    try:
        raw = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise EpochStoreError(
            "EPOCH_STORE_CORRUPTED",
            f"Файл счётчика эпох '{path}' недоступен: {exc}",
        ) from exc
    try:
        payload = json.loads(raw)
    except Exception as exc:
        raise EpochStoreError(
            "EPOCH_STORE_CORRUPTED",
            f"Файл счётчика эпох '{path}' повреждён: {exc}",
        ) from exc
    _verify(payload, required_name)
    return payload


def _nonnegative_int(payload: dict, key: str, name: str) -> int:
    """Извлекает неотрицательное целое поле записи хранилища."""
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise EpochStoreError(
            "EPOCH_STORE_CORRUPTED",
            f"Файл счётчика эпох '{name}' повреждён: поле '{key}' должно быть "
            "неотрицательным целым числом.",
        )
    return int(value)


class EpochStore:
    """Эксклюзивный владелец устойчивого счётчика эпох экземпляра сцены."""

    def __init__(
        self,
        directory: str | os.PathLike,
        *,
        base_epoch: int = FIRST_EPOCH,
        max_epoch: int = MAX_JSON_INTEGER,
    ) -> None:
        self.directory = Path(directory)
        self._base_epoch = int(base_epoch)
        self._max_epoch = int(max_epoch)
        if self._base_epoch <= 0 or self._max_epoch < self._base_epoch:
            raise ValueError("Некорректные границы диапазона эпох")
        if self._base_epoch > self._max_epoch:
            raise EpochStoreError(
                "EPOCH_EXHAUSTED",
                "Диапазон допустимых эпох сцены исчерпан.",
            )
        self._lock_fd: int | None = None
        self._state: dict | None = None
        self._closed = False
        self._open()

    # ------------------------------------------------------------------
    # Блокировка, инициализация и чтение
    # ------------------------------------------------------------------

    def _open(self) -> None:
        """Захватывает исключительную блокировку и читает или создаёт хранилище."""
        try:
            existed = self.directory.exists()
            if existed and not self.directory.is_dir():
                raise EpochStoreError(
                    "EPOCH_STORE_IO",
                    f"Путь хранилища эпох не является каталогом: {self.directory}",
                )
            self.directory.mkdir(parents=True, exist_ok=True)
            entries = {item.name for item in self.directory.iterdir()} if existed else set()
        except EpochStoreError:
            raise
        except OSError as exc:
            raise EpochStoreError(
                "EPOCH_STORE_IO",
                f"Не удалось подготовить каталог хранилища эпох '{self.directory}': {exc}",
            ) from exc

        lock_path = self.directory / LOCK_FILE
        try:
            fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR, 0o600)
        except OSError as exc:
            raise EpochStoreError(
                "EPOCH_STORE_IO",
                f"Не удалось открыть файл блокировки хранилища эпох '{lock_path}': {exc}",
            ) from exc
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            try:
                os.close(fd)
            except OSError:
                pass
            raise EpochStoreError(
                "EPOCH_STORE_BUSY",
                "Хранилище эпох сцены уже занято другим владельцем: "
                f"исключительная блокировка '{lock_path}' недоступна ({exc}).",
            ) from exc
        try:
            os.ftruncate(fd, 0)
            os.write(fd, f"{os.getpid()}\n".encode("ascii"))
            os.fsync(fd)
        except OSError:
            pass
        self._lock_fd = fd

        try:
            state_path = self.directory / STATE_FILE
            high_path = self.directory / HIGHWATER_FILE
            marker_path = self.directory / MARKER_FILE
            has_any = any(
                name in entries
                for name in (STATE_FILE, HIGHWATER_FILE, MARKER_FILE)
            )
            if not has_any:
                # Полностью пустой каталог — первичная инициализация нового
                # хранилища. Штатный запуск существующего хранилища без
                # счётчика не переинициализирует его молча.
                self._initialize_new(state_path, high_path, marker_path)
            else:
                if not marker_path.is_file():
                    raise EpochStoreError(
                        "EPOCH_STORE_CORRUPTED",
                        "Хранилище эпох сцены повреждено: отсутствует отметка "
                        f"инициализации '{marker_path}'; автоматическая инициализация запрещена.",
                    )
                if not state_path.is_file():
                    raise EpochStoreError(
                        "EPOCH_STORE_CORRUPTED",
                        "Хранилище эпох сцены повреждено: отсутствует файл счётчика "
                        f"'{state_path}'; автоматическая инициализация запрещена.",
                    )
                if not high_path.is_file():
                    raise EpochStoreError(
                        "EPOCH_STORE_CORRUPTED",
                        "Невозможно доказать верхнюю границу эпох: отсутствует "
                        f"независимый файл границы '{high_path}'.",
                    )
                state = _read_json(state_path, STATE_FILE)
                high = _read_json(high_path, HIGHWATER_FILE)
                committed = _nonnegative_int(state, "committed", STATE_FILE)
                high_committed = _nonnegative_int(high, "committed", HIGHWATER_FILE)
                if committed < high_committed:
                    raise EpochStoreError(
                        "EPOCH_STORE_CORRUPTED",
                        "Восстановленная копия счётчика эпох устарела: "
                        f"committed={committed} меньше доказанной верхней границы {high_committed}.",
                    )
                if committed > self._max_epoch:
                    raise EpochStoreError(
                        "EPOCH_EXHAUSTED",
                        f"Сохранённая эпоха {committed} выходит за допустимый предел "
                        f"{self._max_epoch}.",
                    )
                pending = state.get("pending")
                processed = state.get("processed")
                if processed is None:
                    processed = {}
                if not isinstance(processed, dict):
                    raise EpochStoreError(
                        "EPOCH_STORE_CORRUPTED",
                        "Файл счётчика эпох повреждён: поле 'processed' должно быть словарём.",
                    )
                if pending is not None:
                    if not isinstance(pending, dict):
                        raise EpochStoreError(
                            "EPOCH_STORE_CORRUPTED",
                            "Файл счётчика эпох повреждён: поле 'pending' должно быть словарём.",
                        )
                    pending_epoch = _nonnegative_int(pending, "epoch", STATE_FILE)
                    if pending_epoch > self._max_epoch:
                        raise EpochStoreError(
                            "EPOCH_EXHAUSTED",
                            f"Зарезервированная эпоха {pending_epoch} выходит за предел "
                            f"{self._max_epoch}.",
                        )
                    # Процесс мог завершиться после резервирования до публикации:
                    # пропуск значения между сеансами допустим, повтор — запрещён.
                    committed = max(committed, pending_epoch)
                    pending = None
                if committed > high_committed:
                    # Прерванная запись между state и highwater: верхняя граница
                    # восстанавливается по более новому подтверждённому значению.
                    high_committed = committed
                    _atomic_write(
                        high_path,
                        _seal({"version": 1, "committed": high_committed}),
                    )
                self._state = {
                    "version": 1,
                    "committed": committed,
                    "pending": pending,
                    "processed": {str(k): int(v) for k, v in processed.items()},
                }
                if committed != _nonnegative_int(state, "committed", STATE_FILE) or pending is not None:
                    self._write_state()
        except Exception:
            self.close()
            raise

    def _initialize_new(self, state_path: Path, high_path: Path, marker_path: Path) -> None:
        """Однократно создаёт новое хранилище с исходной границей миграции."""
        initial = int(self._base_epoch) - 1
        try:
            marker_path.write_text("1\n", encoding="utf-8")
            try:
                dir_fd = os.open(str(self.directory), os.O_RDONLY)
                try:
                    os.fsync(dir_fd)
                finally:
                    os.close(dir_fd)
            except OSError:
                pass
        except OSError as exc:
            raise EpochStoreError(
                "EPOCH_STORE_IO",
                f"Не удалось инициализировать хранилище эпох '{self.directory}': {exc}",
            ) from exc
        self._state = {
            "version": 1,
            "committed": initial,
            "pending": None,
            "processed": {},
        }
        self._write_state()
        _atomic_write(high_path, _seal({"version": 1, "committed": initial}))

    def _write_state(self) -> None:
        """Записывает текущее состояние счётчика с контрольной суммой."""
        assert self._state is not None
        payload = {
            "version": 1,
            "committed": int(self._state["committed"]),
            "pending": self._state.get("pending"),
            "processed": dict(self._state.get("processed") or {}),
        }
        _atomic_write(self.directory / STATE_FILE, _seal(payload))

    def _write_highwater(self, committed: int) -> None:
        """Записывает независимую верхнюю границу выданных эпох."""
        _atomic_write(
            self.directory / HIGHWATER_FILE,
            _seal({"version": 1, "committed": int(committed)}),
        )

    def _check_open(self) -> None:
        if self._closed or self._state is None:
            raise EpochStoreError(
                "EPOCH_STORE_IO",
                "Хранилище эпох сцены уже закрыто.",
            )

    # ------------------------------------------------------------------
    # Операции резервирования
    # ------------------------------------------------------------------

    @property
    def committed(self) -> int:
        """Последняя подтверждённая (выданная) эпоха."""
        self._check_open()
        return int(self._state["committed"])

    @property
    def pending(self) -> dict | None:
        """Зарезервированная, но ещё не подтверждённая операция сброса."""
        self._check_open()
        pending = self._state.get("pending")
        return dict(pending) if isinstance(pending, dict) else None

    def last_reserved(self) -> int:
        """Наибольшее выданное или зарезервированное значение."""
        self._check_open()
        value = int(self._state["committed"])
        pending = self._state.get("pending")
        if isinstance(pending, dict):
            value = max(value, int(pending["epoch"]))
        return value

    def _next_value(self) -> int:
        """Возвращает следующее строго большее значение и проверяет предел."""
        candidate = self.last_reserved() + 1
        if candidate > self._max_epoch:
            raise EpochStoreError(
                "EPOCH_EXHAUSTED",
                f"Диапазон эпох сцены исчерпан: следующее значение {candidate} "
                f"превышает точный предел {self._max_epoch}.",
            )
        return candidate

    def reserve_startup(self, request_id: str = "startup") -> int:
        """Резервирует новую эпоху для запуска владельца сцены."""
        self._check_open()
        candidate = self._next_value()
        self._state["committed"] = candidate
        self._state["pending"] = None
        if request_id:
            self._remember_processed(request_id, candidate)
        self._write_state()
        self._write_highwater(candidate)
        return candidate

    def reserve_reset(self, request_id: str) -> int:
        """Резервирует эпоху для нового сброса до физического воздействия."""
        self._check_open()
        request_id = str(request_id or "").strip()
        if not request_id:
            raise EpochStoreError(
                "INVALID_OPERATION",
                "Для резервирования эпохи сброса требуется идентификатор операции.",
            )
        processed = self._state.get("processed") or {}
        if request_id in processed:
            return int(processed[request_id])
        pending = self._state.get("pending")
        if isinstance(pending, dict):
            if str(pending.get("request_id") or "") == request_id:
                return int(pending["epoch"])
            raise EpochStoreError(
                "RESET_IN_PROGRESS",
                "Другой управляемый сброс мира уже выполняется или ожидает подтверждения.",
            )
        candidate = self._next_value()
        self._state["pending"] = {"epoch": candidate, "request_id": request_id}
        self._write_state()
        return candidate

    def commit_reset(self, request_id: str) -> int:
        """Подтверждает зарезервированную эпоху сброса ровно один раз."""
        self._check_open()
        request_id = str(request_id or "").strip()
        processed = self._state.get("processed") or {}
        if request_id and request_id in processed:
            return int(processed[request_id])
        pending = self._state.get("pending")
        if not isinstance(pending, dict):
            raise EpochStoreError(
                "INVALID_OPERATION",
                "Нет зарезервированного сброса мира для подтверждения эпохи.",
            )
        if str(pending.get("request_id") or "") != request_id:
            raise EpochStoreError(
                "RESET_IN_PROGRESS",
                "Подтверждение сброса относится к другой операции.",
            )
        candidate = int(pending["epoch"])
        self._state["committed"] = candidate
        self._state["pending"] = None
        self._remember_processed(request_id, candidate)
        self._write_state()
        self._write_highwater(candidate)
        return candidate

    def abort_reset(self, request_id: str) -> bool:
        """Снимает резервирование при доказанном отказе без изменения мира."""
        self._check_open()
        request_id = str(request_id or "").strip()
        pending = self._state.get("pending")
        if not isinstance(pending, dict):
            return False
        if str(pending.get("request_id") or "") != request_id:
            return False
        # Значение не возвращается в оборот: пропуск между сеансами допустим,
        # но повторная выдача уже зарезервированного числа запрещена. При
        # явном отказе без изменения мира эпоха сцены не меняется.
        self._state["pending"] = None
        self._write_state()
        return True

    def processed_epoch(self, request_id: str) -> int | None:
        """Возвращает эпоху ранее обработанного запроса сброса, если она есть."""
        self._check_open()
        processed = self._state.get("processed") or {}
        value = processed.get(str(request_id or "").strip())
        return int(value) if value is not None else None

    def _remember_processed(self, request_id: str, epoch: int) -> None:
        """Запоминает ограниченное число последних идентификаторов сброса."""
        if not request_id:
            return
        processed = dict(self._state.get("processed") or {})
        processed[str(request_id)] = int(epoch)
        if len(processed) > 64:
            # Сохраняем самые новые записи по значению эпохи.
            ordered = sorted(processed.items(), key=lambda item: item[1])
            processed = dict(ordered[-64:])
        self._state["processed"] = processed

    def close(self) -> None:
        """Освобождает эксклюзивную блокировку хранилища."""
        if self._closed:
            return
        self._closed = True
        fd = self._lock_fd
        self._lock_fd = None
        if fd is not None:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                pass
            try:
                os.close(fd)
            except OSError:
                pass

    def __enter__(self) -> "EpochStore":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass
