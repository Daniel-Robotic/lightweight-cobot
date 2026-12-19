"""Запуск проекта: предсказуемый выбор среды, режима и визуализации.

Без --interactive CLI использует значения конфигурации и аргументов, не задавая
вопросов и не читая stdin. Режим реального робота требует явного --real в
текущем вызове; при конфликтующих ключах запуск отклоняется до старта.
Для изолированных контрактных проверок обеих сред поддерживается тестовый
адаптер COBOT_LAUNCH_ADAPTER.
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import socket
import subprocess
import sys
import time
import uuid
import webbrowser
from pathlib import Path
from typing import Any, Dict, List, Optional

from cobot import process, runtime_settings, ui
from cobot.commands import instance as inst
from cobot.ui import done, header

_PROJECT_DIR = inst.PROJECT_DIR
_CONFIG_PATH = inst.DEFAULT_CONFIG_PATH
_INSTALL_DIR = _PROJECT_DIR / "install"
_JAZZY_DIR = Path("/opt/ros/jazzy")
_CONFIG_IN_CONTAINER = "/ros2_ws/cobot-setting.yaml"

# Кандидаты локальных Docker-образов без привязки к устаревшему симулятору.
_CONTROLLER_IMAGES = [
    "lwc-local:ros-iiwa7-jazzy",
    "evilfisru/lwc:iiwa-jazzy",
    "evilfisru/lwc:iiwa-jazzy-dev",
]


def _fail(message: str, code: int = 2) -> None:
    """Печатает русскую причину отказа и завершает CLI с ненулевым кодом."""
    ui.error(message)
    raise SystemExit(code)


def _validate_flags(args: argparse.Namespace) -> None:
    """Проверяет конфликтующие ключи до разрешения настроек и запуска процессов."""
    if getattr(args, "simulate", False) and getattr(args, "real", False):
        _fail(
            "Ключи --simulate и --real взаимоисключающие: выберите режим "
            "симуляции или явный запуск реального робота."
        )
    viewer_flags = [
        name
        for name, value in (
            ("--web", getattr(args, "web", False)),
            ("--gui", getattr(args, "gui", False)),
            ("--headless", getattr(args, "headless", False)),
        )
        if value
    ]
    if len(viewer_flags) > 1:
        _fail(
            f"Ключи {', '.join(viewer_flags)} несовместимы между собой: "
            "выберите один режим визуализации."
        )


def _load_base_settings(config_path: Path) -> Any:
    """Загружает и проверяет исходные настройки до любых действий."""
    try:
        return runtime_settings.resolve_settings(config_path, check_files=True)
    except Exception as exc:
        _fail(f"Настройки запуска отклонены: {exc}")
        raise AssertionError("недостижимо")


def _detect_gpu() -> str:
    """Возвращает тип доступного GPU: nvidia, mesa или software."""
    if shutil.which("nvidia-smi"):
        if subprocess.run(["nvidia-smi"], capture_output=True).returncode == 0:
            return "nvidia"
    if Path("/dev/dri").exists():
        return "mesa"
    return "software"


def _docker_images() -> set[str]:
    """Возвращает множество локальных Docker-образов вида repository:tag."""
    result = subprocess.run(
        ["docker", "images", "--format", "{{.Repository}}:{{.Tag}}"],
        capture_output=True,
        text=True,
    )
    return set(result.stdout.strip().splitlines())


def _find_image(candidates: List[str]) -> Optional[str]:
    """Возвращает первый найденный локально образ из списка кандидатов."""
    available = _docker_images()
    for image in candidates:
        if image in available:
            return image
    return None


def _camera_label(entry: Any) -> str:
    """Формирует короткую подпись камеры для интерактивного меню."""
    path = Path(str(entry.path))
    return path.stem or path.name


def _interactive_choices(
    args: argparse.Namespace,
    settings: Any,
    *,
    backend: str,
    mode: str,
    viewer: str,
) -> Optional[Dict[str, Any]]:
    """Задаёт вопросы меню --interactive и возвращает выбранные параметры запуска."""
    backend_options = ["Локально (нативный ROS 2)", "Docker"]
    backend_default = backend_options[1] if backend == "docker" else backend_options[0]
    backend_choice = ui.select("Среда запуска:", backend_options, backend_default)
    if backend_choice is None:
        return None
    selected_backend = "docker" if backend_choice == "Docker" else "local"

    mode_options = ["Симуляция Gazebo", "Реальный робот"]
    mode_default = mode_options[1] if mode == "real" else mode_options[0]
    mode_choice = ui.select("Режим оборудования:", mode_options, mode_default)
    if mode_choice is None:
        return None
    selected_mode = "real" if mode_choice == "Реальный робот" else "simulation"
    real_confirmed = False
    if selected_mode == "real":
        if not ui.confirm(
            "Подтвердить запуск реального робота (подключение к FRI)?",
            default=False,
        ):
            ui.info("[yellow]Запуск реального робота отменён.[/yellow]")
            return None
        real_confirmed = True

    viewer_options = [
        "web — сцена в браузере",
        "gui — окна и RViz",
        "headless — без окон и браузера",
    ]
    viewer_default = next(
        (item for item in viewer_options if item.startswith(viewer + " ")),
        viewer_options[0],
    )
    viewer_choice = ui.select("Визуализация:", viewer_options, viewer_default)
    if viewer_choice is None:
        return None
    selected_viewer = viewer_choice.split(" ", 1)[0]

    api_enabled = ui.confirm(
        "Включить API /api/v1?",
        default=bool(settings.web.enabled) and not getattr(args, "no_api", False),
    )

    entries = list(settings.digital_twin.gazebo.camera_entries)
    selected_entries: List[Any] = []
    if entries:
        labels = [_camera_label(entry) for entry in entries]
        defaults = [] if getattr(args, "no_cameras", False) else labels
        selected_labels = ui.multiselect(
            "Какие камеры включить? (доступны обе камеры)",
            labels,
            defaults=defaults,
        )
        if selected_labels is None:
            return None
        for entry in entries:
            if _camera_label(entry) in selected_labels:
                selected_entries.append(entry)
    else:
        ui.note("В настройках нет активных камер.")

    rviz_default = bool(getattr(args, "rviz", False)) and selected_viewer != "headless"
    rviz = ui.confirm("Включить RViz?", default=rviz_default)
    if selected_viewer == "headless":
        rviz = False

    foxglove_enabled = ui.confirm(
        "Включить Foxglove bridge?",
        default=bool(settings.foxglove.enabled),
    )

    return {
        "backend": selected_backend,
        "mode": selected_mode,
        "real_confirmed": real_confirmed,
        "viewer": selected_viewer,
        "api_enabled": bool(api_enabled),
        "camera_entries": selected_entries,
        "rviz": bool(rviz),
        "foxglove_enabled": bool(foxglove_enabled),
    }


def _resolve_effective_settings(
    config_path: Path,
    args: argparse.Namespace,
    base_settings: Any,
) -> Dict[str, Any]:
    """Собирает параметры запуска и перепроверяет эффективные настройки."""
    backend = getattr(args, "mode", None) or base_settings.runtime.backend
    if backend not in ("local", "docker"):
        _fail(f"Недопустимая среда запуска: {backend!r} (допустимо local или docker).")

    if getattr(args, "simulate", False):
        mode = "simulation"
    elif getattr(args, "real", False):
        mode = "real"
    else:
        mode = base_settings.runtime.mode

    if getattr(args, "web", False):
        viewer = "web"
    elif getattr(args, "gui", False):
        viewer = "gui"
    elif getattr(args, "headless", False):
        viewer = "headless"
    else:
        viewer = base_settings.runtime.viewer

    if not getattr(args, "interactive", False):
        if mode == "real" and not getattr(args, "real", False):
            _fail(
                "В настройках указан реальный режим робота без явного "
                "подтверждения в текущем вызове. Запуск отклонён без "
                "подключения к FRI; укажите --real или выберите --simulate."
            )

    original_entries = list(base_settings.digital_twin.gazebo.camera_entries)
    real_confirmed = bool(getattr(args, "real", False))
    rviz = bool(getattr(args, "rviz", False))
    api_enabled = bool(base_settings.web.enabled)
    foxglove_enabled = bool(base_settings.foxglove.enabled)
    selected_entries = list(original_entries)
    if getattr(args, "no_cameras", False):
        selected_entries = []
    if getattr(args, "no_api", False):
        api_enabled = False

    # restart без новых ключей восстанавливает сохранённый выбор экземпляра,
    # но реальный режим всё равно требует явного --real в текущем вызове.
    restore = getattr(args, "_restore", None)
    explicit_flags = any((
        getattr(args, "simulate", False),
        getattr(args, "real", False),
        getattr(args, "web", False),
        getattr(args, "gui", False),
        getattr(args, "headless", False),
        getattr(args, "rviz", False),
        getattr(args, "no_cameras", False),
        getattr(args, "no_api", False),
        getattr(args, "interactive", False),
        getattr(args, "mode", None) is not None,
    ))
    if isinstance(restore, dict) and not explicit_flags:
        backend = str(restore.get("backend") or backend)
        mode = str(restore.get("mode") or mode)
        viewer = str(restore.get("viewer") or viewer)
        api_enabled = bool(restore.get("api_enabled", api_enabled))
        foxglove_enabled = bool(restore.get("foxglove_enabled", foxglove_enabled))
        rviz = bool(restore.get("rviz", rviz))
        saved_cameras = restore.get("cameras")
        if isinstance(saved_cameras, list):
            if not saved_cameras:
                selected_entries = []
            else:
                saved_set = {str(item) for item in saved_cameras}
                selected_entries = [
                    entry for entry in original_entries if str(entry.path) in saved_set
                ]
        if mode == "real" and not getattr(args, "real", False):
            _fail(
                "Сохранённый экземпляр работал в реальном режиме. Для повторного "
                "запуска требуется явное подтверждение --real; иначе укажите --simulate."
            )

    if getattr(args, "interactive", False):
        choices = _interactive_choices(
            args,
            base_settings,
            backend=backend,
            mode=mode,
            viewer=viewer,
        )
        if choices is None:
            ui.note("Запуск отменён.")
            raise SystemExit(0)
        backend = choices["backend"]
        mode = choices["mode"]
        viewer = choices["viewer"]
        api_enabled = choices["api_enabled"]
        selected_entries = choices["camera_entries"]
        rviz = choices["rviz"]
        foxglove_enabled = choices["foxglove_enabled"]
        real_confirmed = choices["real_confirmed"]

    if getattr(args, "no_cameras", False):
        selected_entries = []

    if viewer == "gui" and not inst.display_available():
        _fail(
            "Для режима --gui не найден графический дисплей (DISPLAY или "
            "WAYLAND_DISPLAY). Задайте дисплей, используйте --web или --headless.",
            code=1,
        )

    overrides: Dict[str, Any] = {
        "runtime.mode": mode,
        "runtime.backend": backend,
        "runtime.viewer": viewer,
        "web.enabled": api_enabled,
        "foxglove.enabled": foxglove_enabled,
    }
    cameras_override = None
    if getattr(args, "no_cameras", False) or len(selected_entries) != len(original_entries) or getattr(args, "interactive", False):
        cameras_override = [
            {
                "path": str(entry.path),
                "enabled": True,
                "points_enabled": bool(entry.points_enabled) if entry.points_enabled is not None else True,
            }
            for entry in selected_entries
        ]
    if cameras_override is not None:
        overrides["digital_twin.gazebo.cameras"] = cameras_override

    try:
        settings = runtime_settings.resolve_settings(
            config_path,
            overrides=overrides,
            check_files=True,
        )
    except Exception as exc:
        _fail(f"Настройки запуска отклонены: {exc}")

    camera_paths = [str(entry.path) for entry in settings.digital_twin.gazebo.camera_entries]
    return {
        "settings": settings,
        "backend": backend,
        "mode": mode,
        "viewer": viewer,
        "api_enabled": bool(settings.web.enabled),
        "foxglove_enabled": bool(settings.foxglove.enabled),
        "rviz": bool(rviz) and viewer != "headless",
        "real_confirmed": real_confirmed,
        "cameras": camera_paths,
        "saved": {
            "backend": backend,
            "mode": mode,
            "viewer": viewer,
            "api_enabled": bool(settings.web.enabled),
            "foxglove_enabled": bool(settings.foxglove.enabled),
            "rviz": bool(rviz) and viewer != "headless",
            "no_cameras": not camera_paths,
            "cameras": camera_paths,
            "real_confirmed": real_confirmed,
        },
    }


def _check_ports(settings: Any, viewer: str, mode: str) -> None:
    """Проверяет занятость портов до запуска процессов."""
    services: List[tuple[str, str, int, str]] = []
    if settings.web.enabled:
        services.append(("web", settings.web.host, settings.web.port, "web.port"))
    if viewer == "web" and mode == "simulation" and settings.web.enabled:
        services.append(
            ("visualization", "0.0.0.0", inst.visualization_port(), "server.port")
        )
    if settings.foxglove.enabled:
        services.append(
            ("foxglove", settings.foxglove.address, settings.foxglove.port, "foxglove.port")
        )
    for name, host, port, key in services:
        if not process.port_is_free(host, port):
            _fail(
                f"Порт {port} ({name}) уже занят другим процессом. "
                f"Остановите его (cobot stop) или измените {key} в настройках.",
                code=1,
            )


def _local_command(settings: Any, effective_path: Path, rviz: bool, visualization: bool) -> str:
    """Формирует команду локального запуска ros2 launch."""
    ros_cmd = (
        "ros2 launch iiwa_bringup iiwa.launch.py "
        f"setting:={shlex.quote(str(effective_path))} "
        f"runtime_mode:={settings.runtime.mode} "
        f"runtime_backend:={settings.runtime.backend} "
        f"runtime_viewer:={settings.runtime.viewer} "
        f"rviz:{'=true' if rviz else '=false'} "
        f"visualization:{'=true' if visualization else '=false'}"
    )
    return (
        f"source {_JAZZY_DIR}/setup.bash && "
        f"source {_INSTALL_DIR}/setup.bash && "
        f"exec {ros_cmd}"
    )


def _docker_command(
    settings: Any,
    *,
    container_name: str,
    instance_id: str,
    effective_path: Path,
    image: str,
    viewer: str,
    rviz: bool,
    visualization: bool,
) -> List[str]:
    """Формирует команду запуска контейнера с уникальным именем экземпляра."""
    ros_cmd = (
        "source /ros2_ws/install/setup.bash && "
        "exec ros2 launch iiwa_bringup iiwa.launch.py "
        f"setting:={_CONFIG_IN_CONTAINER} "
        f"runtime_mode:={settings.runtime.mode} "
        f"runtime_backend:={settings.runtime.backend} "
        f"runtime_viewer:={settings.runtime.viewer} "
        f"rviz:{'=true' if rviz else '=false'} "
        f"visualization:{'=true' if visualization else '=false'}"
    )
    cmd = [
        "docker", "run", "--rm",
        "--name", container_name,
        "--label", f"cobot.instance={instance_id}",
        "--network", "host",
        "--hostname", socket.gethostname(),
        "-e", "USER=root",
        "-v", f"{effective_path}:{_CONFIG_IN_CONTAINER}:ro",
    ]
    if viewer == "gui":
        gpu = _detect_gpu()
        cmd += [
            "-e", f"DISPLAY={os.environ.get('DISPLAY', ':0')}",
            "-e", "QT_X11_NO_MITSHM=1",
            "-v", "/tmp/.X11-unix:/tmp/.X11-unix:rw",
        ]
        if gpu == "nvidia":
            cmd += [
                "--gpus", "all",
                "-e", "NVIDIA_VISIBLE_DEVICES=all",
                "-e", "NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute",
            ]
        elif gpu == "mesa":
            cmd += ["--device", "/dev/dri"]
        else:
            cmd += [
                "-e", "LIBGL_ALWAYS_SOFTWARE=1",
                "-e", "GALLIUM_DRIVER=llvmpipe",
            ]
    cmd += [image, "bash", "-c", ros_cmd]
    return cmd


def _real_preflight(backend: str, mode: str) -> None:
    """Проверяет наличие компонентов реальной среды до запуска."""
    if backend == "local":
        if not (_JAZZY_DIR / "setup.bash").is_file():
            _fail(
                "ROS 2 Jazzy не найден в /opt/ros/jazzy. "
                "Выполните cobot local-setup или выберите другой режим.",
                code=1,
            )
        if not (_INSTALL_DIR / "setup.bash").is_file():
            _fail(
                "Рабочая область не собрана (нет install/setup.bash). "
                "Выполните cobot rebuild или cobot local-setup.",
                code=1,
            )
        if mode == "simulation" and not shutil.which("gz"):
            _fail(
                "Не найден исполняемый файл Gazebo Harmonic (gz). "
                "Установите ros-jazzy-ros-gz и активируйте окружение ROS 2.",
                code=1,
            )
    else:
        if not shutil.which("docker"):
            _fail(
                "Docker не установлен или отсутствует в PATH. "
                "Установите Docker или выберите локальную среду local.",
                code=1,
            )


def _child_environment(viewer: str, instance_id: str) -> Dict[str, str]:
    """Готовит окружение дочернего процесса с учётом режима визуализации."""
    env = os.environ.copy()
    if viewer != "gui":
        env.pop("DISPLAY", None)
        env.pop("WAYLAND_DISPLAY", None)
    env["COBOT_INSTANCE_ID"] = instance_id
    return env


def _remove_instance_files(instance_id: str, inst_dir: Optional[Path] = None) -> None:
    """Удаляет временные файлы экземпляра, не затрагивая чужие данные."""
    if inst_dir is None:
        inst_dir = process.state_root() / "instances" / instance_id
    if inst_dir.exists():
        shutil.rmtree(inst_dir, ignore_errors=True)


def _open_browser(url: str) -> None:
    """Пытается открыть браузер с адресом сцены в неблокирующем режиме."""
    try:
        webbrowser.open(url)
    except Exception:
        pass


def add_run_arguments(parser: argparse.ArgumentParser) -> None:
    """Добавляет общие аргументы командам run и restart."""
    parser.add_argument(
        "mode",
        nargs="?",
        choices=["local", "docker"],
        default=None,
        help="среда запуска: local или docker (по умолчанию из настроек)",
    )
    parser.add_argument(
        "--settings",
        default=None,
        help="путь к файлу настроек (по умолчанию cobot-setting.yaml)",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="запустить симуляцию Gazebo",
    )
    parser.add_argument(
        "--real",
        action="store_true",
        help="явно подтвердить запуск реального робота через FRI",
    )
    parser.add_argument("--web", action="store_true", help="визуализация web (сцена в браузере)")
    parser.add_argument("--gui", action="store_true", help="визуализация с окнами и RViz")
    parser.add_argument("--headless", action="store_true", help="без окон и браузера")
    parser.add_argument("--rviz", action="store_true", help="запустить RViz")
    parser.add_argument("--no-cameras", action="store_true", help="отключить обе камеры")
    parser.add_argument("--no-api", action="store_true", help="отключить API /api/v1")
    parser.add_argument(
        "--interactive",
        action="store_true",
        help="открыть меню выбора среды, режима, визуализации и компонентов",
    )


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду run."""
    parser = subparsers.add_parser(
        "run",
        help="запуск симуляции Gazebo или реального робота (local или docker)",
    )
    add_run_arguments(parser)
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды run: проверка режимов, подготовка и запуск экземпляра."""
    _validate_flags(args)
    config_path = inst.settings_path(args)
    base_settings = _load_base_settings(config_path)
    resolved = _resolve_effective_settings(config_path, args, base_settings)
    settings = resolved["settings"]
    backend = resolved["backend"]
    mode = resolved["mode"]
    viewer = resolved["viewer"]
    rviz = resolved["rviz"]
    api_enabled = resolved["api_enabled"]
    foxglove_enabled = resolved["foxglove_enabled"]

    adapter = inst.adapter_command()
    if adapter is None:
        _real_preflight(backend, mode)

    _check_ports(settings, viewer, mode)

    existing = process.read_instance_state()
    if existing is not None:
        if process.process_is_owned(
            int(existing.get("pid", 0)),
            existing.get("starttime"),
            existing.get("instance_id"),
        ):
            _fail(
                f"Экземпляр уже запущен (PID {existing.get('pid')}). "
                "Сначала остановите его командой cobot stop.",
                code=1,
            )
        stale_id = existing.get("instance_id")
        if stale_id:
            _remove_instance_files(str(stale_id), Path(str(existing.get("instance_dir", ""))))
        process.remove_instance_state()

    instance_id = uuid.uuid4().hex[:12]
    inst_dir = process.instance_dir(instance_id)
    effective_path = inst_dir / "effective-settings.yaml"
    request_path = inst_dir / "request.json"
    log_file = process.log_dir() / f"{instance_id}.log"
    effective_path.write_text(inst.settings_to_yaml_text(settings), encoding="utf-8")

    visualization_enabled = bool(
        viewer == "web" and mode == "simulation" and api_enabled
    )
    viz_port = inst.visualization_port()
    browser_url = (
        f"http://127.0.0.1:{viz_port}/"
        if viewer == "web" and mode == "simulation" and api_enabled
        else None
    )
    browser_should_open = bool(browser_url and viewer == "web")

    container_name = f"lwc-{instance_id}"
    kill_fn = None
    if adapter is not None:
        command: List[str] = [*adapter, str(request_path)]
        process_kind = "adapter"
    elif backend == "local":
        bash_command = _local_command(settings, effective_path, rviz, visualization_enabled)
        command = ["/bin/bash", "-c", bash_command]
        process_kind = "local"
    else:
        image = _find_image(_CONTROLLER_IMAGES)
        if image is None:
            _remove_instance_files(instance_id, inst_dir)
            _fail(
                "Локальный Docker-образ проекта не найден. "
                "Выполните cobot docker-setup или выберите local.",
                code=1,
            )
        command = _docker_command(
            settings,
            container_name=container_name,
            instance_id=instance_id,
            effective_path=effective_path,
            image=image,
            viewer=viewer,
            rviz=rviz,
            visualization=visualization_enabled,
        )
        process_kind = "docker"
        kill_fn = lambda: subprocess.run(
            ["docker", "kill", container_name], capture_output=True
        )

    settings_dict: Dict[str, Any] = settings.to_dict()
    digital_twin = settings_dict.get("digital_twin")
    if isinstance(digital_twin, dict):
        gazebo = digital_twin.get("gazebo")
        if isinstance(gazebo, dict):
            gazebo.pop("camera_entries", None)

    request = {
        "instance_id": instance_id,
        "backend": backend,
        "mode": mode,
        "viewer": viewer,
        "config_path": str(config_path),
        "effective_settings_path": str(effective_path),
        "effective_settings": settings_dict,
        "cameras": resolved["cameras"],
        "web": {
            "enabled": bool(settings.web.enabled),
            "host": str(settings.web.host),
            "port": int(settings.web.port),
        },
        "foxglove": {
            "enabled": bool(foxglove_enabled),
            "port": int(settings.foxglove.port),
        },
        "visualization": {
            "enabled": visualization_enabled,
            "port": int(viz_port),
        },
        "rviz": bool(rviz),
        "browser": {
            "url": browser_url,
            "should_open": browser_should_open,
        },
        "real_confirmed": bool(resolved["real_confirmed"]),
        "command": command,
    }
    request_path.write_text(
        json.dumps(request, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    ports = {
        key: value
        for key, value in {
            "web": int(settings.web.port) if settings.web.enabled else None,
            "visualization": int(viz_port) if visualization_enabled else None,
            "foxglove": int(settings.foxglove.port) if foxglove_enabled else None,
        }.items()
        if value is not None
    }

    child_env = _child_environment(viewer, instance_id)
    try:
        proc = process.spawn(
            command,
            env=child_env,
            cwd=str(_PROJECT_DIR),
            new_session=True,
            kill_fn=kill_fn,
        )
    except Exception as exc:
        _remove_instance_files(instance_id, inst_dir)
        _fail(f"Не удалось запустить экземпляр: {exc}", code=1)
        raise AssertionError("недостижимо")

    state = {
        "instance_id": instance_id,
        "project_dir": str(_PROJECT_DIR),
        "backend": backend,
        "mode": mode,
        "viewer": viewer,
        "process_kind": process_kind,
        "pid": proc.pid,
        "pgid": os.getpgid(proc.pid),
        "sid": os.getsid(proc.pid),
        "starttime": process.proc_start_time(proc.pid),
        "container": container_name if process_kind == "docker" else None,
        "ports": ports,
        "port_hosts": {
            "web": str(settings.web.host),
            "visualization": "0.0.0.0",
            "foxglove": str(settings.foxglove.address),
        },
        "api": {
            "enabled": bool(settings.web.enabled),
            "host": "127.0.0.1",
            "port": int(settings.web.port),
        },
        "browser_url": browser_url,
        "browser_opened": bool(browser_should_open and process_kind != "adapter"),
        "signals": ["SIGTERM", "SIGKILL"],
        "log_file": str(log_file),
        "request_file": str(request_path),
        "effective_settings": str(effective_path),
        "instance_dir": str(inst_dir),
        "config_path": str(config_path),
        "saved": resolved["saved"],
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    process.write_instance_state(state)

    label = "симуляция Gazebo" if mode == "simulation" else "реальный робот"
    header(f"Запуск: {label} ({backend}, {viewer})")
    if str(config_path) != str(_CONFIG_PATH):
        ui.note(f"Настройки: {config_path}")
    if browser_url:
        ui.note(f"Сцена в браузере: {browser_url}")
    ui.note("Нажмите Ctrl-C чтобы остановить")
    if process_kind != "adapter" and browser_should_open and browser_url:
        _open_browser(browser_url)

    rc = 0
    try:
        with open(log_file, "w", encoding="utf-8") as log_handle:
            log_handle.write(
                f"Экземпляр {instance_id}: {backend}, {mode}, {viewer}\n"
            )
            log_handle.flush()
            if proc.stdout is not None:
                for line in proc.stdout:
                    text = line.rstrip("\n")
                    log_handle.write(text + "\n")
                    log_handle.flush()
                    if text:
                        ui.info(f"[dim]{process._escape(text)}[/dim]")
            proc.wait()
            rc = int(proc.returncode or 0)
    finally:
        process.remove_instance_state(instance_id)
        _remove_instance_files(instance_id, inst_dir)

    ok = rc in (0, -2, -15, 130, 143)
    done(ok, "Остановлено" if ok else f"Запуск завершился с кодом {rc}")
    if not ok:
        raise SystemExit(1)
