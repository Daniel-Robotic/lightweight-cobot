"""Единый резолвер настроек запуска для CLI cobot.

CLI передаёт временные переопределения режима, среды и отображения в общий
загрузчик iiwa_utils.setting_loader, не изменяя пользовательский YAML-файл.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Mapping, Optional

from iiwa_utils import setting_loader
from iiwa_utils.setting_loader import Settings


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
