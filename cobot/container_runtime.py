"""Общие сведения о Docker-образах, ревизиях и графических ускорителях.

Модуль не зависит от ROS и Docker CLI при импорте: он проверяет метки OCI
образа через ``docker inspect``, вычисляет ревизию и версию рабочей копии,
а также определяет доступный протокол GPU (NVIDIA, Intel, AMD или CPU).
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path
from typing import Any, Callable, Dict, Mapping, Optional, Sequence

PROJECT_DIR = Path(__file__).parent.parent
DEFAULT_IMAGE_PREFIX = "lwc-local"
DEFAULT_HUB_REPO = "evilfisru/lwc"
BASE_IMAGE_NAME = "lwc"
GAZEBO_IMAGE_NAME = "lwc-gazebo"
REVISION_LABEL = "org.opencontainers.image.revision"
VERSION_LABEL = "org.opencontainers.image.version"


class ImageIdentityError(RuntimeError):
    """Ошибка несовпадения выбранного Docker-образа с рабочей копией."""


def project_revision(project_dir: Path = PROJECT_DIR) -> str:
    """Возвращает полную ревизию HEAD рабочей копии проекта."""
    env_revision = os.environ.get("COBOT_PROJECT_REVISION", "").strip()
    if env_revision:
        return env_revision
    result = subprocess.run(
        ["git", "-C", str(project_dir), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=30.0,
    )
    if result.returncode != 0:
        raise RuntimeError(
            "Не удалось определить ревизию рабочей копии проекта через git: "
            f"{result.stderr.strip() or 'команда завершилась с ошибкой'}"
        )
    revision = result.stdout.strip()
    if not revision:
        raise RuntimeError("Пустая ревизия рабочей копии проекта")
    return revision


def project_version() -> str:
    """Возвращает версию проекта так же, как команда cobot version."""
    from cobot.commands.version import _version

    return _version()


def image_reference(prefix: str, name: str, ros_version: str) -> str:
    """Формирует тег локального или удалённого образа вида prefix:name-version."""
    return f"{prefix}:{name}-{ros_version}"


def hub_reference(repo: str, name: str, ros_version: str, build_type: str) -> str:
    """Формирует ссылку на образ в Docker Hub с учётом типа сборки."""
    suffix = "-dev" if build_type == "dev" else ""
    return f"{repo}:{name}-{ros_version}{suffix}"


def image_labels(ref: str, *, timeout: float = 30.0) -> Optional[Dict[str, str]]:
    """Возвращает OCI-метки образа или None, если образ не найден."""
    result = subprocess.run(
        ["docker", "image", "inspect", "--format", "{{json .Config.Labels}}", ref],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )
    if result.returncode != 0:
        return None
    raw = result.stdout.strip()
    if not raw or raw == "null":
        return {}
    try:
        labels = json.loads(raw)
    except ValueError:
        return {}
    return labels if isinstance(labels, dict) else {}


def _variant_title(ref: str) -> tuple[str, str]:
    """Возвращает русское название варианта и подсказку выбора для тега образа."""
    if GAZEBO_IMAGE_NAME in ref:
        return (
            "симуляционный образ с Gazebo",
            "вариант «Контроллер и симуляция Gazebo»",
        )
    return (
        "базовый образ без симулятора",
        "вариант «Только контроллер»",
    )


def verify_image_identity(
    ref: str,
    *,
    revision: Optional[str] = None,
    version: Optional[str] = None,
) -> Dict[str, str]:
    """Проверяет OCI-метки revision и version выбранного образа.

    Возвращает метки образа при совпадении либо выбрасывает ImageIdentityError
    с русским объяснением и предложением получить или пересобрать именно
    нужный образ. Смена YAML-настроек не влияет на эту проверку.
    """
    expected_revision = revision if revision is not None else project_revision()
    expected_version = version if version is not None else project_version()
    labels = image_labels(ref)
    if labels is None:
        raise ImageIdentityError(
            f"Выбранный Docker-образ {ref} не найден локально. "
            f"Получите его из реестра или пересоберите именно {ref}: "
            "выполните cobot docker-setup и выберите сборку или скачивание "
            f"({_variant_title(ref)[1]})."
        )
    actual_revision = str(labels.get(REVISION_LABEL, "") or "")
    actual_version = str(labels.get(VERSION_LABEL, "") or "")
    reasons: list[str] = []
    if actual_revision != expected_revision:
        reasons.append(
            f"ревизия образа {actual_revision or 'не указана'} вместо ожидаемой "
            f"{expected_revision}"
        )
    if actual_version != expected_version:
        reasons.append(
            f"версия образа {actual_version or 'не указана'} вместо ожидаемой "
            f"{expected_version}"
        )
    if reasons:
        variant_name, variant_hint = _variant_title(ref)
        raise ImageIdentityError(
            f"Выбранный Docker-образ {ref} ({variant_name}) не совпадает с рабочей "
            f"копией проекта: {'; '.join(reasons)}. "
            f"Получите подходящий образ {ref} из реестра или пересоберите именно "
            f"этот образ из текущей рабочей копии: выполните cobot docker-setup "
            f"и выберите {variant_hint}."
        )
    return labels


def container_owned(container: str, instance_id: Optional[str] = None) -> bool:
    """Проверяет, что Docker-контейнер принадлежит указанному экземпляру."""
    if not container:
        return False
    result = subprocess.run(
        [
            "docker",
            "inspect",
            "--format",
            '{{index .Config.Labels "cobot.instance"}}',
            container,
        ],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if result.returncode != 0:
        return False
    if instance_id is None:
        return bool(result.stdout.strip())
    return result.stdout.strip() == str(instance_id)


def stop_container(
    container: str,
    *,
    instance_id: Optional[str] = None,
    grace: float = 5.0,
    remove: bool = True,
) -> bool:
    """Останавливает и при необходимости удаляет только собственный контейнер.

    Сначала контейнеру отправляется SIGTERM через docker stop, затем при
    необходимости он удаляется. Чужие контейнеры не затрагиваются.
    """
    if not container:
        return False
    if not container_owned(container, instance_id):
        return False
    subprocess.run(
        [
            "docker",
            "stop",
            "--signal=SIGINT",
            "-t",
            str(int(max(0, grace))),
            container,
        ],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if remove:
        subprocess.run(
            ["docker", "rm", "-f", container],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
    return True


def _vendor_kind(sys_drm: Path) -> tuple[str, list[str]]:
    """Определяет тип доступного DRI-устройства по идентификаторам PCI."""
    kinds: list[str] = []
    render_nodes: list[str] = []
    if sys_drm.is_dir():
        for entry in sorted(sys_drm.glob("renderD*")):
            vendor_file = entry / "device" / "vendor"
            vendor = ""
            try:
                vendor = vendor_file.read_text(encoding="utf-8").strip().lower()
            except OSError:
                vendor = ""
            render_nodes.append(entry.name)
            if vendor == "0x10de":
                kinds.append("nvidia")
            elif vendor == "0x8086":
                kinds.append("intel")
            elif vendor == "0x1002":
                kinds.append("amd")
    for preferred in ("nvidia", "intel", "amd"):
        if preferred in kinds:
            return preferred, render_nodes
    if render_nodes:
        return "intel", render_nodes
    return "cpu", render_nodes


def detect_gpu_profile(
    *,
    env: Optional[Mapping[str, str]] = None,
    dev_dir: Path = Path("/dev/dri"),
    sys_drm: Path = Path("/sys/class/drm"),
    which: Callable[[str], Optional[str]] = shutil.which,
    run: Callable[..., subprocess.CompletedProcess] = subprocess.run,
) -> Dict[str, Any]:
    """Возвращает протокол доступного GPU или резервного CPU-пути.

    Поддерживаются NVIDIA (--gpus all и драйверные переменные), Intel и AMD
    (проброс /dev/dri), а также программный CPU-путь llvmpipe без GPU.
    Переменная COBOT_GPU_MODE позволяет принудительно выбрать auto, cpu,
    nvidia, intel или amd для воспроизводимого протокола проверки.
    """
    current_env = dict(os.environ if env is None else env)
    forced = str(current_env.get("COBOT_GPU_MODE", "auto")).strip().lower()
    software_env = {
        "LIBGL_ALWAYS_SOFTWARE": "1",
        "GALLIUM_DRIVER": "llvmpipe",
    }
    if forced in ("cpu", "software", "llvmpipe"):
        return {"kind": "cpu", "docker_args": [], "env": software_env}

    nvidia_smi = which("nvidia-smi")
    nvidia_ok = False
    if forced == "nvidia":
        nvidia_ok = True
    elif forced == "auto" and nvidia_smi:
        try:
            result = run([nvidia_smi], capture_output=True, timeout=10.0)
            nvidia_ok = result.returncode == 0
        except Exception:
            nvidia_ok = False
    if nvidia_ok:
        return {
            "kind": "nvidia",
            "docker_args": ["--gpus", "all"],
            "env": {
                "NVIDIA_VISIBLE_DEVICES": "all",
                "NVIDIA_DRIVER_CAPABILITIES": "graphics,utility,compute",
            },
        }

    has_dri = dev_dir.is_dir() and any(dev_dir.glob("renderD*"))
    if not has_dri:
        return {"kind": "cpu", "docker_args": [], "env": software_env}

    kind, _nodes = _vendor_kind(sys_drm)
    if forced in ("intel", "amd"):
        kind = forced
    if kind == "nvidia" and forced == "auto":
        # DRI-узел NVIDIA без nvidia-smi не даёт официального протокола --gpus.
        return {"kind": "cpu", "docker_args": [], "env": software_env}
    if kind in ("intel", "amd"):
        return {
            "kind": kind,
            "docker_args": ["--device", str(dev_dir)],
            "env": {},
        }
    return {"kind": "cpu", "docker_args": [], "env": software_env}
