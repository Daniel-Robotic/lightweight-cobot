from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

from cobot import container_runtime as runtime
from cobot import process, ui
from cobot.ui import done
from cobot.process import StepProgress

_PROJECT_DIR = Path(__file__).parent.parent.parent
_DOCKER_DIR = _PROJECT_DIR / "docker"

# Репозиторий Docker Hub по умолчанию и локальный префикс образов при локальной сборке.
_DEFAULT_HUB_REPO = runtime.DEFAULT_HUB_REPO
_DEFAULT_PREFIX = runtime.DEFAULT_IMAGE_PREFIX

# Образы должны собираться в этом порядке, потому что каждый основан на предыдущем.
_CONTROLLER_CHAIN = ["ros-core", "ros-base", runtime.BASE_IMAGE_NAME]
# Симуляционный образ с Gazebo достраивает базовый образ lwc.
_GAZEBO_CHAIN = [*_CONTROLLER_CHAIN, runtime.GAZEBO_IMAGE_NAME]

# Сопоставляет каждый образ с образом-родителем; None — базовый Ubuntu.
_IMAGE_PARENT: dict[str, str | None] = {
    "ros-core": None,
    "ros-base": "ros-core",
    runtime.BASE_IMAGE_NAME: "ros-base",
    runtime.GAZEBO_IMAGE_NAME: runtime.BASE_IMAGE_NAME,
}

# Эти образы требуют полный исходный код проекта как контекст сборки.
_NEEDS_PROJECT_CTX = {runtime.BASE_IMAGE_NAME, runtime.GAZEBO_IMAGE_NAME}


@dataclass
class _Config:
    ros_version: str
    variant: str
    source: str
    build_type: str
    image_prefix: str
    hub_repo: str


def _build_image(
    name: str,
    tag: str,
    dockerfile: Path,
    ctx: Path,
    p: StepProgress,
    lo: float,
    hi: float,
    parent_tag: Optional[str],
    build_type: str,
    revision: str,
    version: str,
) -> bool:
    """Собирает один Docker-образ, транслируя вывод и продвигая прогресс-бар.

    Дописывает OCI-метки ревизии и версии рабочей копии, чтобы CLI мог
    отклонить несовпадающий образ до запуска.
    """
    p.raw(f"[cyan]▸[/cyan] Сборка [bold]{name}[/bold]...")
    env = {**os.environ, "DOCKER_BUILDKIT": "0"}
    cmd = [
        "docker",
        "build",
        "-t",
        tag,
        "-f",
        str(dockerfile),
        "--build-arg",
        f"BUILD_TYPE={build_type}",
        "--build-arg",
        f"REVISION={revision}",
        "--build-arg",
        f"VERSION={version}",
    ]
    if parent_tag:
        cmd += ["--build-arg", f"IMAGE={parent_tag}"]
    cmd.append(str(ctx))

    def on_line(s: str) -> None:
        if s:
            p.log(s)
        m = re.match(r"Step (\d+)/(\d+) :", s)
        if m:
            step, total = int(m.group(1)), int(m.group(2))
            p.set(lo + step / total * (hi - lo), f"{name}: шаг {step}/{total}")

    rc = process.stream(cmd, env=env, on_line=on_line)
    if rc in (-9, -15):
        return False
    if rc == 0:
        p.raw(f"[green]✓[/green] {name}")
        return True
    p.raw(f"[red]Сборка не удалась:[/red] {tag}")
    return False


def _pull_image(name: str, tag: str, p: StepProgress, lo: float, hi: float) -> bool:
    """Скачивает Docker-образ, отслеживая прогресс по числу завершённых слоёв."""
    p.raw(f"[cyan]▸[/cyan] Скачивание [bold]{name}[/bold]  ({tag})...")
    layers_total = 0
    layers_done = 0

    def on_line(s: str) -> None:
        nonlocal layers_total, layers_done
        if s:
            p.log(s)
        if "Pulling fs layer" in s or "Waiting" in s:
            layers_total += 1
        elif "Pull complete" in s or "Already exists" in s:
            layers_done += 1
            if layers_total > 0:
                p.set(lo + layers_done / layers_total * (hi - lo), f"{name}: слои")

    rc = process.stream(["docker", "pull", tag], on_line=on_line)
    if rc in (-9, -15):
        return False
    if rc == 0:
        p.raw(f"[green]✓[/green] {name}")
        return True
    p.raw(f"[red]Скачивание не удалось:[/red] {tag}")
    return False


def _execute(cfg: _Config) -> bool:
    """Собирает или скачивает образы выбранного варианта по цепочке."""
    chain = _GAZEBO_CHAIN if cfg.variant == "gazebo" else _CONTROLLER_CHAIN
    n = len(chain)
    ok = True
    fail_msg = ""

    if cfg.source == "build":
        try:
            revision = runtime.project_revision(_PROJECT_DIR)
            version = runtime.project_version()
        except Exception as exc:
            ui.error(f"Не удалось определить ревизию или версию проекта: {exc}")
            done(False, "Сборка образов невозможна")
            return False
        title = f"Сборка {n} образ(ов) — ROS {cfg.ros_version} — {cfg.build_type}"
        with StepProgress(title) as p:
            for i, name in enumerate(chain):
                lo, hi = i / n * 100, (i + 1) / n * 100
                p.set(lo, f"Образ {i + 1}/{n}: {name}")
                tag = runtime.image_reference(cfg.image_prefix, name, cfg.ros_version)
                dockerfile = _DOCKER_DIR / cfg.ros_version / name / "Dockerfile"
                if not dockerfile.exists():
                    ok, fail_msg = False, f"Dockerfile не найден: {dockerfile}"
                    break
                ctx = _PROJECT_DIR if name in _NEEDS_PROJECT_CTX else dockerfile.parent
                parent_name = _IMAGE_PARENT.get(name)
                parent_tag = (
                    runtime.image_reference(cfg.image_prefix, parent_name, cfg.ros_version)
                    if parent_name
                    else None
                )
                if not _build_image(
                    name,
                    tag,
                    dockerfile,
                    ctx,
                    p,
                    lo,
                    hi,
                    parent_tag,
                    cfg.build_type,
                    revision,
                    version,
                ):
                    ok, fail_msg = False, f"Сборка образа {name} не удалась"
                    break
            if ok:
                p.set(100, "Готово")
        done(
            ok,
            f"Образы готовы: {cfg.image_prefix}:<name>-{cfg.ros_version}"
            if ok
            else fail_msg,
        )
        return ok
    else:
        names = (
            [runtime.BASE_IMAGE_NAME, runtime.GAZEBO_IMAGE_NAME]
            if cfg.variant == "gazebo"
            else [runtime.BASE_IMAGE_NAME]
        )
        total = len(names)
        with StepProgress(
            f"Скачивание из {cfg.hub_repo} — ROS {cfg.ros_version}"
        ) as p:
            for i, name in enumerate(names):
                lo, hi = i / total * 100, (i + 1) / total * 100
                full_ref = runtime.hub_reference(
                    cfg.hub_repo, name, cfg.ros_version, cfg.build_type
                )
                p.set(lo, f"Образ {i + 1}/{total}: {name}")
                if not _pull_image(name, full_ref, p, lo, hi):
                    ok, fail_msg = False, f"Скачивание {full_ref} не удалось"
                    break
            if ok:
                p.set(100, "Готово")
        done(
            ok,
            f"Образы готовы: {cfg.hub_repo}"
            if ok
            else fail_msg,
        )
        return ok


def _discover_versions() -> List[str]:
    """Возвращает версии ROS из docker/ (jazzy первым). По умолчанию ["jazzy"]."""
    if not _DOCKER_DIR.exists():
        return ["jazzy"]
    dirs = sorted(d.name for d in _DOCKER_DIR.iterdir() if d.is_dir())
    if "jazzy" in dirs:
        dirs = ["jazzy"] + [d for d in dirs if d != "jazzy"]
    return dirs or ["jazzy"]


def _choose(
    explicit: Optional[str],
    noninteractive: bool,
    question: str,
    options: List[str],
    default: str,
) -> Optional[str]:
    """Берёт значение из флага, а при его отсутствии спрашивает пользователя."""
    if explicit is not None:
        if explicit not in options:
            ui.error(
                f"Недопустимое значение {question!r}: {explicit!r}; "
                f"допустимо: {', '.join(options)}"
            )
            sys.exit(2)
        return explicit
    if noninteractive:
        return default
    return ui.select(question, options, default)


def register(subparsers: argparse._SubParsersAction) -> None:
    p = subparsers.add_parser(
        "docker-setup", help="собрать или скачать Docker-образы KUKA iiwa7"
    )
    p.add_argument(
        "--source",
        choices=["pull", "build"],
        default=None,
        help="источник образа: pull — скачать из Docker Hub, build — собрать локально",
    )
    p.add_argument(
        "--variant",
        choices=["controller", "gazebo"],
        default=None,
        help="вариант образов: controller — базовый lwc, gazebo — lwc с Gazebo",
    )
    p.add_argument(
        "--ros-version",
        default=None,
        help="версия ROS 2 (по умолчанию из docker/, jazzy)",
    )
    p.add_argument(
        "--build-type",
        choices=["release", "dev"],
        default=None,
        help="тип сборки образов",
    )
    p.add_argument(
        "--prefix",
        default=None,
        help="локальный префикс тегов образов при сборке",
    )
    p.add_argument(
        "--hub-repo",
        default=None,
        help="репозиторий Docker Hub при скачивании",
    )
    p.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    if not shutil.which("docker"):
        ui.error("Docker не установлен или отсутствует в PATH.")
        sys.exit(1)

    ui.header("Настройка Docker", "сборка или скачивание образов KUKA iiwa7")

    versions = _discover_versions()
    default_version = "jazzy" if "jazzy" in versions else versions[0]
    explicit_ros = getattr(args, "ros_version", None)
    explicit_source = getattr(args, "source", None)
    explicit_variant = getattr(args, "variant", None)
    explicit_build = getattr(args, "build_type", None)
    explicit_prefix = getattr(args, "prefix", None)
    explicit_hub = getattr(args, "hub_repo", None)
    noninteractive = any(
        value is not None
        for value in (
            explicit_ros,
            explicit_source,
            explicit_variant,
            explicit_build,
            explicit_prefix,
            explicit_hub,
        )
    )

    if explicit_ros is not None:
        if explicit_ros not in versions:
            ui.error(
                f"Неизвестная версия ROS {explicit_ros!r}; доступно: {', '.join(versions)}"
            )
            sys.exit(2)
        ros_version = explicit_ros
    else:
        chosen = _choose(
            None, noninteractive, "Версия ROS:", versions, default_version
        )
        if chosen is None:
            return
        ros_version = chosen

    source_label = _choose(
        {
            "pull": "Скачать с Docker Hub",
            "build": "Собрать локально",
        }.get(explicit_source or ""),
        noninteractive,
        "Источник:",
        ["Скачать с Docker Hub", "Собрать локально"],
        "Скачать с Docker Hub",
    )
    if source_label is None:
        return
    source = "build" if source_label == "Собрать локально" else "pull"

    variant_labels = {
        "controller": "Только контроллер — ros-core, ros-base, lwc",
        "gazebo": "Контроллер и симуляция Gazebo — ros-core, ros-base, lwc, lwc-gazebo",
    }
    variant_label = _choose(
        variant_labels.get(explicit_variant or ""),
        noninteractive,
        "Что установить:",
        list(variant_labels.values()),
        variant_labels["controller"],
    )
    if variant_label is None:
        return
    variant = "gazebo" if variant_label == variant_labels["gazebo"] else "controller"

    build_type = _choose(
        explicit_build,
        noninteractive,
        "Тип сборки:",
        ["release", "dev"],
        "release",
    )
    if build_type is None:
        return

    image_prefix, hub_repo = _DEFAULT_PREFIX, _DEFAULT_HUB_REPO
    if source == "pull":
        if explicit_hub is not None:
            hub_repo = explicit_hub
        elif noninteractive:
            hub_repo = _DEFAULT_HUB_REPO
        else:
            v = ui.text("Репозиторий Docker Hub:", _DEFAULT_HUB_REPO)
            if v is None:
                return
            hub_repo = v
    else:
        if explicit_prefix is not None:
            image_prefix = explicit_prefix
        elif noninteractive:
            image_prefix = _DEFAULT_PREFIX
        else:
            v = ui.text("Префикс образов:", _DEFAULT_PREFIX)
            if v is None:
                return
            image_prefix = v

    cfg = _Config(
        ros_version=ros_version,
        variant=variant,
        source=source,
        build_type=build_type,
        image_prefix=image_prefix,
        hub_repo=hub_repo,
    )
    if not _execute(cfg):
        sys.exit(1)
