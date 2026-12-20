"""Локальное разрешение ресурсов Gzweb внутри разрешённых корней пакетов.

Ресурсы отдаются только из установленных share-каталогов ROS-пакетов,
перечисленных в разделе visualization; произвольные пути и выход за пределы
корней через '..' или символические ссылки запрещены.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional
from urllib.parse import unquote

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)


@dataclass(frozen=True)
class AssetRoot:
    """Разрешённый корень ресурсов и связанное имя ROS-пакета."""

    spec: str
    package: str
    root: Path


@dataclass(frozen=True)
class ResolvedAsset:
    """Найденный локальный ресурс и его содержимое."""

    uri: str
    path: Path
    data: bytes
    text_frame: bool


class AssetResolver:
    """Разрешает package://, относительные и абсолютные URI в локальные файлы."""

    def __init__(self, root_specs: List[str]):
        self.roots: List[AssetRoot] = []
        self._by_package: Dict[str, AssetRoot] = {}
        for spec in root_specs:
            root = self._resolve_root_spec(spec)
            self.roots.append(root)
            self._by_package[root.package] = root

    @staticmethod
    def _resolve_root_spec(spec: str) -> AssetRoot:
        """Превращает pkg://пакет/подкаталог в абсолютный разрешённый корень."""
        text = str(spec or "").strip()
        if not text.startswith("pkg://"):
            raise ValueError(
                f"Корень ресурсов должен иметь вид pkg://<пакет>[/<каталог>]: {spec!r}"
            )
        rest = text[len("pkg://") :]
        package, _, relative = rest.partition("/")
        if not package:
            raise ValueError(f"В корне ресурсов не указан пакет: {spec!r}")
        try:
            share = Path(get_package_share_directory(package)).resolve()
        except PackageNotFoundError as exc:
            raise ValueError(
                f"Пакет ресурсов '{package}' не установлен в окружении ROS: {exc}"
            ) from exc
        root = (share / relative).resolve() if relative else share
        if not root.is_dir():
            raise ValueError(f"Каталог ресурсов не найден: {root} (из {spec!r})")
        return AssetRoot(spec=text, package=package, root=root)

    def _is_allowed(self, path: Path) -> bool:
        """Проверяет, что канонический путь лежит внутри разрешённого корня."""
        try:
            canonical = path.resolve(strict=True)
        except OSError:
            return False
        for item in self.roots:
            try:
                if canonical == item.root or canonical.is_relative_to(item.root):
                    return canonical.is_file()
            except ValueError:
                continue
        return False

    def resolve_path(self, uri: str) -> Optional[Path]:
        """Возвращает локальный файл для URI или None, если доступ запрещён."""
        raw = str(uri or "").strip()
        if not raw or "\x00" in raw:
            return None
        # Декодируем %XX, но не разрешаем управляющие последовательности.
        try:
            decoded = unquote(raw)
        except Exception:
            return None
        if "\x00" in decoded:
            return None

        candidates: List[Path] = []
        if decoded.startswith("package://"):
            rest = decoded[len("package://") :]
            package, _, relative = rest.partition("/")
            root = self._by_package.get(package)
            if root is None:
                return None
            if root.root.name == package and not relative:
                return None
            # package://iiwa_description/meshes/... относится к share пакета.
            try:
                share = Path(get_package_share_directory(package)).resolve()
            except PackageNotFoundError:
                return None
            candidates.append(share / relative)
        elif decoded.startswith("model://"):
            rest = decoded[len("model://") :]
            candidates.extend(self._relative_candidates(rest))
        elif decoded.startswith("file://"):
            candidates.append(Path(decoded[len("file://") :]))
        elif decoded.startswith("/"):
            candidates.append(Path(decoded))
        else:
            candidates.extend(self._relative_candidates(decoded))

        for candidate in candidates:
            try:
                resolved = candidate.resolve(strict=True)
            except OSError:
                continue
            if self._is_allowed(resolved):
                return resolved
        return None

    def _relative_candidates(self, relative: str) -> List[Path]:
        """Строит кандидатов для относительного URI внутри корней пакетов."""
        candidates: List[Path] = []
        for item in self.roots:
            # Вариант 1: iiwa_description/meshes/... относительно share.
            candidates.append(item.root.parent / relative)
            # Вариант 2: путь уже относительно корня пакета.
            candidates.append(item.root / relative)
        return candidates

    def resolve(self, uri: str) -> Optional[ResolvedAsset]:
        """Читает локальный ресурс; текст OBJ отдаётся строковым кадром."""
        path = self.resolve_path(uri)
        if path is None:
            return None
        try:
            data = path.read_bytes()
        except OSError:
            return None
        suffix = path.suffix.lower()
        # Gzweb 3.0.2 передаёт содержимое OBJ в OBJLoader.parse как строку;
        # для локальных OBJ отдаём gz.msgs.StringMsg, чтобы не менять библиотеку.
        text_frame = suffix in (".obj", ".mtl")
        return ResolvedAsset(uri=str(uri), path=path, data=data, text_frame=text_frame)
