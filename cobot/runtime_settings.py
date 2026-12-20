"""Единый резолвер настроек запуска для CLI cobot.

CLI передаёт временные переопределения режима, среды и отображения в общий
загрузчик iiwa_utils.setting_loader, не изменяя пользовательский YAML-файл.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, Mapping, Optional

if TYPE_CHECKING:
    from iiwa_utils.setting_loader import Settings


def _ensure_workspace_ament_prefixes() -> None:
    """Добавляет префиксы установленного workspace в AMENT_PREFIX_PATH.

    При запуске установленного CLI без source install/setup.bash ament_index
    не видит локальные пакеты (iiwa_config и др.). Находим их префиксы в
    каталоге install проекта и добавляем в начало пути поиска, сохраняя
    существующие префиксы ROS.
    """
    project_root = Path(__file__).resolve().parent.parent
    roots = []
    override = os.environ.get("COBOT_WORKSPACE_INSTALL", "").strip()
    if override:
        roots.append(Path(override))
    roots.append(project_root / "install")
    prefixes = []
    for install_root in roots:
        if not install_root.is_dir():
            continue
        for entry in sorted(install_root.iterdir()):
            if (
                entry.is_dir()
                and (entry / "share" / "ament_index" / "resource_index" / "packages").is_dir()
            ):
                value = str(entry)
                if value not in prefixes:
                    prefixes.append(value)
    if not prefixes:
        return
    current = [
        part
        for part in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
        if part
    ]
    updated = prefixes + [part for part in current if part not in prefixes]
    os.environ["AMENT_PREFIX_PATH"] = os.pathsep.join(updated)


def _load_setting_loader():
    """Импортирует загрузчик настроек из окружения ROS или исходников проекта.

    CLI устанавливается редактируемо и должен открывать справку и базовые
    команды без предварительного source install/setup.bash. Если пакет
    iiwa_utils ещё не виден в PYTHONPATH, используем его исходники рядом с
    репозиторием.
    """
    _ensure_workspace_ament_prefixes()
    try:
        from iiwa_utils import setting_loader

        return setting_loader
    except ModuleNotFoundError as exc:
        if exc.name not in {"iiwa_utils", "iiwa_utils.setting_loader"}:
            raise
        source_root = Path(__file__).resolve().parent.parent / "src" / "iiwa_utils"
        if (source_root / "iiwa_utils" / "setting_loader.py").is_file():
            sys.path.insert(0, str(source_root))
            from iiwa_utils import setting_loader

            return setting_loader
        raise RuntimeError(
            "Не найден модуль iiwa_utils. Соберите workspace и выполните "
            "source install/setup.bash либо запустите cobot local-setup."
        ) from exc


def cli_overrides(
    *,
    mode: Optional[str] = None,
    backend: Optional[str] = None,
    viewer: Optional[str] = None,
) -> Dict[str, str]:
    """Формирует временные переопределения runtime из аргументов CLI."""
    result: Dict[str, str] = {}
    if mode is not None:
        result["runtime.mode"] = str(mode)
    if backend is not None:
        result["runtime.backend"] = str(backend)
    if viewer is not None:
        result["runtime.viewer"] = str(viewer)
    return result


def resolve_settings(
    settings_path: str | Path,
    *,
    mode: Optional[str] = None,
    backend: Optional[str] = None,
    viewer: Optional[str] = None,
    overrides: Optional[Mapping[str, Any]] = None,
    check_files: bool = True,
) -> Settings:
    """Возвращает эффективные настройки с учётом CLI-переопределений."""
    combined: Dict[str, Any] = dict(overrides or {})
    combined.update(cli_overrides(mode=mode, backend=backend, viewer=viewer))
    setting_loader = _load_setting_loader()
    return setting_loader.build_settings(
        str(settings_path),
        check_files=check_files,
        overrides=combined,
    )


def resolve_runtime_settings(
    settings_path: str | Path,
    *,
    mode: Optional[str] = None,
    backend: Optional[str] = None,
    viewer: Optional[str] = None,
    overrides: Optional[Mapping[str, Any]] = None,
    check_files: bool = True,
) -> Settings:
    """Псевдоним resolve_settings для явного вызова из команд CLI."""
    return resolve_settings(
        settings_path,
        mode=mode,
        backend=backend,
        viewer=viewer,
        overrides=overrides,
        check_files=check_files,
    )
