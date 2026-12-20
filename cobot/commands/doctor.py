"""Диагностика окружения запуска: настройки, компоненты и занятые порты.

Каждая обнаруженная проблема выводится на русском с причиной и действием,
после чего команда возвращает ненулевой код.
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path
from typing import List, Tuple

from cobot import process, runtime_settings, ui
from cobot.commands import instance as inst
from cobot.ui import done

_ISSUE = Tuple[str, str]


def _executable_issue(name: str, purpose: str, action: str) -> _ISSUE:
    """Формирует пару причина/действие для отсутствующего исполняемого файла."""
    return (
        f"Отсутствует компонент {name} ({purpose}).",
        action,
    )


def _check_components(settings, viewer: str, mode: str) -> List[_ISSUE]:
    """Проверяет обязательные компоненты выбранной среды и визуализации."""
    issues: List[_ISSUE] = []
    backend = settings.runtime.backend
    if backend == "local":
        if not Path("/opt/ros/jazzy/setup.bash").is_file():
            issues.append((
                "Не установлен ROS 2 Jazzy (/opt/ros/jazzy/setup.bash отсутствует).",
                "Выполните cobot local-setup и активируйте окружение source /opt/ros/jazzy/setup.bash.",
            ))
        if shutil.which("ros2") is None:
            issues.append((
                "Отсутствует компонент ros2 (ROS 2 CLI не найден в PATH).",
                "Активируйте окружение ROS 2: source /opt/ros/jazzy/setup.bash.",
            ))
        if shutil.which("colcon") is None:
            issues.append((
                "Отсутствует компонент colcon (сборка рабочей области недоступна).",
                "Установите python3-colcon-common-extensions или выполните cobot local-setup.",
            ))
        if mode == "simulation" and shutil.which("gz") is None:
            issues.append((
                "Отсутствует компонент Gazebo Harmonic gz (симулятор не найден в PATH).",
                "Установите ros-jazzy-ros-gz и активируйте окружение ROS 2.",
            ))
    elif backend == "docker":
        if shutil.which("docker") is None:
            issues.append((
                "Отсутствует компонент docker (Docker не найден в PATH).",
                "Установите Docker и выполните cobot docker-setup.",
            ))
    if viewer == "web" and mode == "simulation":
        try:
            import importlib.util

            if importlib.util.find_spec("iiwa_visualization") is None and not (
                inst.PROJECT_DIR / "src" / "iiwa_visualization"
            ).is_dir():
                issues.append((
                    "Отсутствует компонент сцены браузера iiwa_visualization (этап 13).",
                    "Выполните cobot rebuild и убедитесь, что пакет iiwa_visualization установлен.",
                ))
        except Exception:
            pass
    if viewer == "gui" and not inst.display_available():
        issues.append((
            "Для режима gui не найден графический дисплей (DISPLAY/WAYLAND_DISPLAY).",
            "Задайте DISPLAY или используйте режим --web либо --headless.",
        ))
    return issues


def _check_ports(settings, viewer: str, mode: str) -> List[_ISSUE]:
    """Проверяет занятость портов web, сцены браузера и Foxglove."""
    issues: List[_ISSUE] = []
    checks = []
    if settings.web.enabled:
        checks.append(("web", settings.web.host, settings.web.port, "web.port"))
    if viewer == "web" and mode == "simulation" and settings.web.enabled:
        checks.append(("сцена браузера", "0.0.0.0", inst.visualization_port(settings), "visualization.server.port"))
    if settings.foxglove.enabled:
        checks.append(
            ("foxglove", settings.foxglove.address, settings.foxglove.port, "foxglove.port")
        )
    for name, host, port, key in checks:
        if not process.port_is_free(host, int(port)):
            issues.append((
                f"Порт {port} ({name}) уже занят другим процессом.",
                f"Остановите процесс на порту {port} (cobot stop или ss -ltnp) "
                f"либо измените {key} в cobot-setting.yaml.",
            ))
    return issues


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду doctor."""
    parser = subparsers.add_parser(
        "doctor",
        help="проверить настройки, компоненты и занятость портов",
    )
    parser.add_argument(
        "--settings",
        default=None,
        help="путь к файлу настроек (по умолчанию cobot-setting.yaml)",
    )
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды doctor."""
    config_path = inst.settings_path(args)
    issues: List[_ISSUE] = []
    settings = None
    try:
        settings = runtime_settings.resolve_settings(config_path, check_files=True)
    except Exception as exc:
        issues.append((
            f"Настройки запуска некорректны: {exc}",
            "Исправьте cobot-setting.yaml или укажите существующий файл через --settings.",
        ))

    if settings is not None:
        viewer = settings.runtime.viewer
        mode = settings.runtime.mode
        issues.extend(_check_components(settings, viewer, mode))
        issues.extend(_check_ports(settings, viewer, mode))

    if issues:
        ui.header("Диагностика окружения", "обнаружены проблемы")
        for reason, action in issues:
            ui.info(f"[bold red]Причина:[/bold red] {reason}")
            ui.info(f"[yellow]Действие:[/yellow] {action}")
        done(False, f"Обнаружено проблем: {len(issues)}")
        raise SystemExit(1)

    done(True, "Диагностика пройдена: настройки, компоненты и порты в порядке")
