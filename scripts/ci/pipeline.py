#!/usr/bin/env python3
"""Общие сценарии сборки и доставки Lightweight Cobot.

Один и тот же набор команд вызывается адаптерами GitHub Actions и GitVerse:
- ``plan`` — вычисляет событие, доверенность, метки образов и разрешение
  публикации; запрос из форка, сбой обязательной проверки и GitVerse никогда
  не получают рабочие теги;
- ``build`` — собирает оба образа (lwc и lwc-gazebo) локально без публикации;
- ``load`` — загружает ранее собранные архивы образов для проверок;
- ``publish`` — только GitHub, доверенное событие push dev/master или
  релизного тега: одна сборка, перенос одного OCI-манифеста в Docker Hub и
  GHCR, сверка digest; при отказе второго реестра статус помечается
  неполным, повтор (``--resume``) использует исходный digest без пересборки.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ROS_VERSION = "jazzy"
DEFAULT_IMAGE_PREFIX = "lwc-local"
DEFAULT_HUB_REPO = "evilfisru/lwc"
DEFAULT_GHCR_TEMPLATE = "ghcr.io/{owner}/lightweight-cobot"
DEFAULT_OWNER = "Daniel-Robotic"
IMAGE_NAMES = ("lwc", "lwc-gazebo")
BUILD_CHAIN = ("ros-core", "ros-base", "lwc", "lwc-gazebo")
IMAGE_PARENTS = {
    "ros-core": None,
    "ros-base": "ros-core",
    "lwc": "ros-base",
    "lwc-gazebo": "lwc",
}
PROJECT_CONTEXT_IMAGES = {"lwc", "lwc-gazebo"}
RELEASE_TAG_RE = re.compile(r"^v\d+\.\d+\.\d+$")
DIGEST_RE = re.compile(r"sha256:[0-9a-f]{64}")


class PipelineError(RuntimeError):
    """Ошибка общего сценария сборки и доставки с русским объяснением."""


def _print(message: str) -> None:
    print(message, flush=True)


def _timestamp() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def _write_json(path: Path, payload: Any) -> None:
    """Записывает JSON-файл атомарно, создавая родительский каталог."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(tmp, path)


def _project_version(project_root: Path = PROJECT_ROOT) -> str:
    setup_py = Path(project_root) / "setup.py"
    if setup_py.is_file():
        match = re.search(
            r'version\s*=\s*["\']([^"\']+)["\']',
            setup_py.read_text(encoding="utf-8"),
        )
        if match:
            return match.group(1)
    return "unknown"


def _git_head(project_root: Path = PROJECT_ROOT) -> str:
    result = subprocess.run(
        ["git", "-C", str(project_root), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=30.0,
    )
    if result.returncode != 0 or not result.stdout.strip():
        raise PipelineError(
            "Не удалось определить ревизию HEAD через git: "
            + (result.stderr.strip() or "пустой ответ")
        )
    return result.stdout.strip()


def _image_reference(prefix: str, name: str, ros_version: str) -> str:
    """Формирует локальную ссылку образа в стиле cobot docker-setup."""
    return f"{prefix}:{name}-{ros_version}"


def _normalize_repo(repo: Any) -> str:
    """Приводит OCI-репозиторий (host[:port]/path) к нижнему регистру.

    Docker/OCI-ссылки не допускают заглавные буквы в имени репозитория;
    owner GitHub (например Daniel-Robotic) и пользовательские --*-repo
    могут прийти в смешанном регистре.
    """
    return str(repo or "").strip().lower()


def _event_kind(event: str, ref: str) -> Tuple[str, Optional[str]]:
    """Определяет вид события: pull_request, dev, master, release или other."""
    normalized = str(event or "").strip().lower()
    if normalized in ("pull_request", "merge_request"):
        return "pull_request", None
    if normalized == "push":
        if ref == "refs/heads/dev":
            return "dev", None
        if ref == "refs/heads/master":
            return "master", None
        if ref.startswith("refs/tags/"):
            tag = ref[len("refs/tags/") :]
            if RELEASE_TAG_RE.fullmatch(tag):
                return "release", tag
        return "other", None
    return "other", None


def _variant_tags(
    kind: str,
    revision: str,
    release_tag: Optional[str],
    variant: str,
) -> List[str]:
    """Возвращает метки образа по событию и варианту (lwc или lwc-gazebo)."""
    suffix = "-gazebo" if variant == "lwc-gazebo" else ""
    stable = f"jazzy{suffix}"
    sha_tag = f"sha-{revision}{suffix}"
    if kind == "dev":
        return [f"{stable}-dev", sha_tag]
    if kind == "master":
        return [stable, sha_tag]
    if kind == "release" and release_tag:
        return [f"{release_tag}{suffix}", stable, sha_tag]
    return []


def build_plan(
    *,
    platform: str,
    event: str,
    ref: str,
    revision: str,
    version: str,
    owner: str = DEFAULT_OWNER,
    is_fork: bool = False,
    repository_fork: bool = False,
    mandatory_failed: bool = False,
    dockerhub_repo: str = DEFAULT_HUB_REPO,
    ghcr_repo: Optional[str] = None,
    ros_version: str = DEFAULT_ROS_VERSION,
    image_prefix: str = DEFAULT_IMAGE_PREFIX,
) -> Dict[str, Any]:
    """Строит план сборки и доставки без обращения к секретам и реестрам."""
    platform = str(platform).strip().lower()
    if platform not in ("github", "gitverse"):
        raise PipelineError(f"Неизвестная площадка: {platform!r}")
    if not revision or not re.fullmatch(r"[0-9a-fA-F]{7,40}", revision):
        raise PipelineError(f"Некорректная ревизия SHA: {revision!r}")
    kind, release_tag = _event_kind(event, ref)
    trusted = not is_fork and not repository_fork
    mandatory_checks_passed = not mandatory_failed
    verification_only = platform == "gitverse"

    reasons: List[str] = []
    if verification_only:
        reasons.append(
            "GitVerse только проверяет ту же ревизию и ничего не публикует и не перезаписывает"
        )
    if kind == "pull_request":
        reasons.append("запрос на слияние не публикует рабочие теги")
    if is_fork:
        reasons.append("запрос из форка не получает секреты публикации")
    if repository_fork:
        reasons.append("репозиторий-форк не выпускает рабочие теги")
    if mandatory_failed:
        reasons.append("обязательные проверки не пройдены")
    if kind == "other":
        reasons.append("событие не относится к dev, master или релизному тегу vX.Y.Z")
    if kind in ("pull_request", "other") and not is_fork and not mandatory_failed and not verification_only:
        reasons.append("публикация разрешена только для push dev, master и релизных тегов")

    publish_allowed = (
        platform == "github"
        and trusted
        and mandatory_checks_passed
        and kind in ("dev", "master", "release")
    )
    blocked_reason = "" if publish_allowed else "; ".join(reasons)

    owner_value = str(owner or DEFAULT_OWNER).strip()
    ghcr_target = _normalize_repo(ghcr_repo) or _normalize_repo(
        DEFAULT_GHCR_TEMPLATE.format(owner=owner_value)
    )
    dockerhub_target = _normalize_repo(dockerhub_repo or DEFAULT_HUB_REPO)
    images: List[Dict[str, Any]] = []
    for name in IMAGE_NAMES:
        tags = _variant_tags(kind, revision, release_tag, name) if publish_allowed else []
        images.append(
            {
                "name": name,
                "variant": "gazebo" if name == "lwc-gazebo" else "base",
                "local_ref": _image_reference(image_prefix, name, ros_version),
                "tags": tags,
            }
        )

    return {
        "schema": "release-plan-v1",
        "platform": platform,
        "event": str(event),
        "kind": kind,
        "ref": ref,
        "release_tag": release_tag,
        "revision": revision,
        "version": version,
        "ros_version": ros_version,
        "build_type": "dev" if kind == "dev" else "release",
        "owner": owner,
        "is_fork": bool(is_fork),
        "repository_fork": bool(repository_fork),
        "trusted": bool(trusted),
        "mandatory_checks_passed": bool(mandatory_checks_passed),
        "verification_only": bool(verification_only),
        "publish_allowed": bool(publish_allowed),
        "blocked_reason": blocked_reason,
        "registries": {
            "dockerhub": dockerhub_target,
            "ghcr": ghcr_target,
        },
        "images": images,
    }


def _cmd_plan(args: argparse.Namespace) -> int:
    revision = args.revision or os.environ.get("GITHUB_SHA") or _git_head()
    plan = build_plan(
        platform=args.platform,
        event=args.event or os.environ.get("GITHUB_EVENT_NAME") or "push",
        ref=args.ref or os.environ.get("GITHUB_REF") or "",
        revision=revision,
        version=args.version or _project_version(),
        owner=args.owner or os.environ.get("GITHUB_REPOSITORY_OWNER") or DEFAULT_OWNER,
        is_fork=bool(args.is_fork),
        repository_fork=bool(args.repository_fork),
        mandatory_failed=bool(args.mandatory_failed),
        dockerhub_repo=args.dockerhub_repo,
        ghcr_repo=args.ghcr_repo,
        ros_version=args.ros_version,
        image_prefix=args.prefix,
    )
    if args.assert_no_publish:
        tags = [tag for image in plan["images"] for tag in image["tags"]]
        if plan["publish_allowed"] or tags:
            raise PipelineError(
                "Нарушен запрет публикации для этой площадки или события: "
                f"publish_allowed={plan['publish_allowed']}, теги={tags}"
            )
        _print(
            "Проверка без публикации подтверждена: площадка "
            f"{plan['platform']} ничего не публикует и не перезаписывает."
        )
    if args.output:
        _write_json(Path(args.output), plan)
    if args.github_output:
        output_path = Path(args.github_output)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        lines = [
            f"revision={plan['revision']}",
            f"version={plan['version']}",
            f"build_type={plan['build_type']}",
            f"publish_allowed={'true' if plan['publish_allowed'] else 'false'}",
        ]
        with open(output_path, "a", encoding="utf-8") as handle:
            for line in lines:
                handle.write(line + "\n")
    _print(
        f"План: площадка={plan['platform']}, событие={plan['kind']}, "
        f"ревизия={plan['revision']}, публикация="
        f"{'разрешена' if plan['publish_allowed'] else 'запрещена'}."
    )
    if plan["blocked_reason"]:
        _print(f"Причина блокировки: {plan['blocked_reason']}")
    return 0


def _run_build(
    *,
    project_root: Path,
    ros_version: str,
    revision: str,
    version: str,
    build_type: str,
    prefix: str,
) -> None:
    if not shutil.which("docker"):
        raise PipelineError("Docker не найден в PATH; локальная сборка образов невозможна.")
    env = {**os.environ, "DOCKER_BUILDKIT": "0"}
    for name in BUILD_CHAIN:
        local_ref = _image_reference(prefix, name, ros_version)
        dockerfile = (
            project_root / "docker" / ros_version / name / "Dockerfile"
        ).resolve()
        if not dockerfile.is_file():
            raise PipelineError(f"Не найден Dockerfile: {dockerfile}")
        context = project_root if name in PROJECT_CONTEXT_IMAGES else dockerfile.parent
        parent = IMAGE_PARENTS[name]
        command = [
            "docker",
            "build",
            "-t",
            local_ref,
            "-f",
            str(dockerfile),
            "--build-arg",
            f"REVISION={revision}",
            "--build-arg",
            f"VERSION={version}",
            "--build-arg",
            f"BUILD_TYPE={build_type}",
        ]
        if parent:
            command.extend(
                [
                    "--build-arg",
                    f"IMAGE={_image_reference(prefix, parent, ros_version)}",
                ]
            )
        command.append(str(context))
        _print(f"Сборка образа {name} ({local_ref}) без публикации...")
        result = subprocess.run(command, env=env)
        if result.returncode != 0:
            raise PipelineError(
                f"Сборка образа {name} завершилась с кодом {result.returncode}."
            )


def _image_id(local_ref: str) -> str:
    result = subprocess.run(
        ["docker", "image", "inspect", "--format", "{{.Id}}", local_ref],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=30.0,
    )
    if result.returncode != 0:
        return ""
    return result.stdout.strip()


def _cmd_build(args: argparse.Namespace) -> int:
    project_root = Path(args.project_root).resolve()
    revision = args.revision or _git_head(project_root)
    version = args.version or _project_version(project_root)
    output_dir = Path(args.output_dir).resolve()
    metadata_path = (
        Path(args.metadata).resolve()
        if args.metadata
        else output_dir / "build-metadata.json"
    )
    _run_build(
        project_root=project_root,
        ros_version=args.ros_version,
        revision=revision,
        version=version,
        build_type=args.build_type,
        prefix=args.prefix,
    )
    images_dir = output_dir / "images"
    images_dir.mkdir(parents=True, exist_ok=True)
    images: List[Dict[str, Any]] = []
    for name in IMAGE_NAMES:
        local_ref = _image_reference(args.prefix, name, args.ros_version)
        archive_rel = Path("images") / f"{name}.tar"
        archive_path = output_dir / archive_rel
        _print(f"Сохранение образа {name} в {archive_path}...")
        saved = subprocess.run(
            ["docker", "save", "-o", str(archive_path), local_ref],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        if saved.returncode != 0:
            raise PipelineError(
                f"Не удалось сохранить образ {local_ref}: {saved.stderr.strip()}"
            )
        images.append(
            {
                "name": name,
                "local_ref": local_ref,
                "archive": archive_rel.as_posix(),
                "image_id": _image_id(local_ref),
            }
        )
    metadata = {
        "schema": "build-metadata-v1",
        "revision": revision,
        "version": version,
        "ros_version": args.ros_version,
        "build_type": args.build_type,
        "prefix": args.prefix,
        "images": images,
    }
    _write_json(metadata_path, metadata)
    _print(
        "Оба образа собраны без публикации: "
        + ", ".join(item["local_ref"] for item in images)
    )
    _print(f"Метаданные сборки: {metadata_path}")
    return 0


def _cmd_load(args: argparse.Namespace) -> int:
    metadata_path = Path(args.metadata).resolve()
    if not metadata_path.is_file():
        raise PipelineError(f"Нет метаданных сборки: {metadata_path}")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    for item in metadata.get("images") or []:
        archive = metadata_path.parent / str(item["archive"])
        if not archive.is_file():
            raise PipelineError(f"Нет архива образа {item.get('name')}: {archive}")
        _print(f"Загрузка образа {item.get('name')} из {archive}...")
        result = subprocess.run(
            ["docker", "load", "-i", str(archive)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        if result.returncode != 0:
            raise PipelineError(
                f"Не удалось загрузить образ {item.get('name')}: {result.stderr.strip()}"
            )
    _print("Образы для проверок загружены.")
    return 0


def _is_loopback_ref(ref: str) -> bool:
    host = ref.split("/", 1)[0]
    if ":" in host:
        host = host.rsplit(":", 1)[0]
    return host in ("localhost", "127.0.0.1", "::1", "[::1]")


def _insecure_flag(refs: List[str], forced: bool) -> List[str]:
    if forced or any(_is_loopback_ref(ref) for ref in refs):
        return ["--insecure"]
    return []


def _crane(
    command: str,
    args: List[str],
    *,
    insecure: bool,
    timeout: float = 120.0,
) -> subprocess.CompletedProcess[str]:
    if not shutil.which("crane"):
        raise PipelineError(
            "Не установлен crane: он нужен для публикации и переноса OCI-манифеста "
            "без пересборки. Установите crane или добавьте шаг установки в задание."
        )
    cmd = ["crane", command]
    if insecure:
        cmd.append("--insecure")
    cmd.extend(args)
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def _crane_push(
    archive: Path, target: str, *, insecure: bool
) -> str:
    if not archive.is_file():
        raise PipelineError(f"Нет архива собранного образа: {archive}")
    result = _crane("push", [str(archive), target], insecure=insecure, timeout=300.0)
    output = result.stdout + "\n" + result.stderr
    if result.returncode != 0:
        raise PipelineError(
            f"Не удалось отправить образ {target}: {output.strip()[-1500:]}"
        )
    match = None
    for candidate in DIGEST_RE.findall(output):
        match = candidate
    if not match:
        digest = _crane_digest(target, insecure=insecure)
        if not digest:
            raise PipelineError(f"Не удалось определить digest образа {target}.")
        return digest
    return match


def _crane_copy(source: str, target: str, *, insecure: bool) -> None:
    result = _crane("copy", [source, target], insecure=insecure, timeout=300.0)
    if result.returncode != 0:
        output = (result.stdout + "\n" + result.stderr).strip()
        raise PipelineError(
            f"Не удалось перенести манифест {source} в {target}: {output[-1500:]}"
        )


def _crane_digest(ref: str, *, insecure: bool) -> str:
    result = _crane("digest", [ref], insecure=insecure, timeout=60.0)
    if result.returncode != 0:
        output = (result.stdout + "\n" + result.stderr).strip()
        raise PipelineError(f"Не удалось получить digest {ref}: {output[-1200:]}")
    digest = result.stdout.strip().splitlines()[-1].strip() if result.stdout.strip() else ""
    if not DIGEST_RE.fullmatch(digest):
        raise PipelineError(f"Реестр вернул некорректный digest для {ref}: {digest!r}")
    return digest


def _tag_digest(repo: str, tag: str, *, insecure: bool) -> Optional[str]:
    try:
        return _crane_digest(f"{repo}:{tag}", insecure=insecure)
    except PipelineError:
        return None


def _check_remote_revision(
    remote_url: str, ref: str, expected_revision: str
) -> None:
    """Проверяет, что удалённая ссылка всё ещё указывает на ожидаемую ревизию."""
    if not remote_url:
        raise PipelineError("Не задан удалённый репозиторий для проверки ревизии SHA.")
    result = subprocess.run(
        ["git", "ls-remote", remote_url, ref],
        cwd=str(PROJECT_ROOT),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=60.0,
    )
    if result.returncode != 0:
        raise PipelineError(
            f"Не удалось прочитать ревизию {ref} из {remote_url}: "
            f"{result.stderr.strip() or 'команда завершилась с ошибкой'}"
        )
    exact: Optional[str] = None
    peeled: Optional[str] = None
    for line in result.stdout.splitlines():
        parts = line.split()
        if len(parts) != 2:
            continue
        sha, name = parts
        if name == ref:
            exact = sha
        elif name == f"{ref}^{{}}":
            peeled = sha
    current = peeled or exact
    if not current:
        raise PipelineError(
            f"Ссылка {ref} не найдена в удалённом репозитории {remote_url}."
        )
    if current != expected_revision:
        raise PipelineError(
            "Устаревшая публикация отклонена: удалённая ссылка "
            f"{ref} указывает на {current}, ожидалась ревизия {expected_revision}. "
            "Повторите запуск для актуальной ревизии."
        )


def _status_marker_files(status_file: Path) -> Tuple[Path, Path]:
    return (
        status_file.parent / "PUBLICATION_INCOMPLETE",
        status_file.parent / "PUBLICATION_COMPLETE",
    )


def _save_status(status_file: Path, status: Dict[str, Any]) -> None:
    status["updated_at"] = _timestamp()
    _write_json(status_file, status)
    incomplete_marker, complete_marker = _status_marker_files(status_file)
    if status.get("complete"):
        if incomplete_marker.exists():
            incomplete_marker.unlink()
        complete_marker.write_text(
            json.dumps(
                {
                    "marker": "PUBLICATION_COMPLETE",
                    "revision": status.get("revision"),
                    "ref": status.get("ref"),
                    "digests": {
                        name: image.get("digest")
                        for name, image in (status.get("images") or {}).items()
                    },
                },
                ensure_ascii=False,
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
    elif status.get("incomplete"):
        if complete_marker.exists():
            complete_marker.unlink()
        incomplete_marker.write_text(
            json.dumps(
                {
                    "marker": "PUBLICATION_INCOMPLETE",
                    "revision": status.get("revision"),
                    "ref": status.get("ref"),
                    "errors": status.get("errors") or [],
                },
                ensure_ascii=False,
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )


def _digest_comparison(status: Dict[str, Any]) -> Dict[str, Any]:
    checked = 0
    mismatches: List[str] = []
    ok = True
    for name, image in (status.get("images") or {}).items():
        expected = image.get("digest")
        targets = image.get("targets") or {}
        primary_tags = (targets.get("primary") or {}).get("tags") or {}
        secondary_tags = (targets.get("secondary") or {}).get("tags") or {}
        for tag in image.get("tags") or []:
            first = (primary_tags.get(tag) or {}).get("digest")
            second = (secondary_tags.get(tag) or {}).get("digest")
            checked += 1
            if not expected or first != expected or second != expected or first != second:
                ok = False
                mismatches.append(
                    f"{name}:{tag}: исходный {expected}, первый {first}, второй {second}"
                )
    return {"ok": ok and checked > 0, "checked": checked, "mismatches": mismatches}


def _mark_incomplete(
    status_file: Path,
    status: Dict[str, Any],
    errors: List[str],
) -> int:
    status["complete"] = False
    status["incomplete"] = True
    status["release_success"] = False
    status["marker"] = "PUBLICATION_INCOMPLETE"
    status["errors"] = [item for item in errors if item]
    status["digest_comparison"] = _digest_comparison(status)
    _save_status(status_file, status)
    _print("Публикация помечена неполной (PUBLICATION_INCOMPLETE):")
    for error in status["errors"]:
        _print(f"- {error}")
    _print("Релиз не объявлен успешным. Повтор --resume использует исходный digest без пересборки.")
    return 1


def _finish_success(
    status_file: Path,
    status: Dict[str, Any],
) -> int:
    comparison = _digest_comparison(status)
    if not comparison["ok"]:
        return _mark_incomplete(
            status_file,
            status,
            [
                "Digest в двух реестрах не совпал: "
                + "; ".join(comparison["mismatches"] or ["проверка не выполнена"])
            ],
        )
    status["complete"] = True
    status["incomplete"] = False
    status["release_success"] = True
    status["marker"] = "PUBLICATION_COMPLETE"
    status["errors"] = []
    status["digest_comparison"] = comparison
    _save_status(status_file, status)
    for name, image in (status.get("images") or {}).items():
        _print(f"Образ {name}: digest {image.get('digest')} подтверждён в обоих реестрах.")
    _print(
        f"Публикация завершена успешно: ревизия {status.get('revision')}, "
        f"сверено тегов {comparison['checked']}."
    )
    return 0


def _publish_local_plan(
    *,
    plan: Dict[str, Any],
    args: argparse.Namespace,
    status_file: Path,
    status: Dict[str, Any],
    primary_repo: str,
    secondary_repo: str,
    metadata_path: Path,
) -> int:
    primary_repo = _normalize_repo(primary_repo)
    secondary_repo = _normalize_repo(secondary_repo)
    if not metadata_path.is_file():
        raise PipelineError(f"Нет метаданных сборки для публикации: {metadata_path}")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    if metadata.get("revision") != plan["revision"]:
        raise PipelineError(
            "Ревизия собранных образов не совпадает с ревизией публикации: "
            f"{metadata.get('revision')} != {plan['revision']}"
        )
    metadata_images = {
        str(item.get("name")): item for item in metadata.get("images") or []
    }
    errors: List[str] = []
    for image in plan["images"]:
        name = image["name"]
        tags = list(image["tags"])
        if not tags:
            continue
        meta = metadata_images.get(name)
        image_status: Dict[str, Any] = {
            "name": name,
            "digest": None,
            "digest_original": None,
            "source_ref": None,
            "tags": tags,
            "targets": {
                "primary": {"repo": primary_repo, "tags": {}, "complete": False},
                "secondary": {"repo": secondary_repo, "tags": {}, "complete": False},
            },
            "complete": False,
        }
        status["images"][name] = image_status
        if meta is None:
            errors.append(f"{name}: в метаданных сборки отсутствует образ")
            _save_status(status_file, status)
            continue
        archive = metadata_path.parent / str(meta.get("archive", ""))
        if not archive.is_file():
            errors.append(f"{name}: нет архива собранного образа {archive}")
            _save_status(status_file, status)
            continue

        # Одна сборка: первый тег первичного реестра получает манифест из архива.
        first_tag = tags[0]
        try:
            primary_insecure = bool(
                _insecure_flag([f"{primary_repo}:{first_tag}"], args.insecure)
            )
            digest = _crane_push(
                archive,
                f"{primary_repo}:{first_tag}",
                insecure=primary_insecure,
            )
            image_status["digest"] = digest
            image_status["digest_original"] = digest
            image_status["source_ref"] = f"{primary_repo}@{digest}"
            primary_target = image_status["targets"]["primary"]
            actual = _crane_digest(
                f"{primary_repo}:{first_tag}", insecure=primary_insecure
            )
            if actual != digest:
                raise PipelineError(
                    f"Digest после отправки не совпал: {actual} != {digest}"
                )
            primary_target["tags"][first_tag] = {"digest": actual, "matches": True}
            for tag in tags[1:]:
                _crane_copy(
                    f"{primary_repo}@{digest}",
                    f"{primary_repo}:{tag}",
                    insecure=primary_insecure,
                )
                actual = _crane_digest(
                    f"{primary_repo}:{tag}", insecure=primary_insecure
                )
                if actual != digest:
                    raise PipelineError(
                        f"Digest тега {tag} после переноса не совпал: {actual} != {digest}"
                    )
                primary_target["tags"][tag] = {"digest": actual, "matches": True}
            primary_target["complete"] = True
        except Exception as exc:  # noqa: BLE001 - фиксируем причину в статусе
            errors.append(f"{name}: первый реестр {primary_repo}: {exc}")
            _save_status(status_file, status)
            continue
        _save_status(status_file, status)

        # Второй реестр получает тот же OCI-манифест по исходному digest.
        try:
            secondary_insecure = bool(
                _insecure_flag([f"{secondary_repo}:{first_tag}"], args.insecure)
            )
            secondary_target = image_status["targets"]["secondary"]
            for tag in tags:
                _crane_copy(
                    f"{primary_repo}@{image_status['digest']}",
                    f"{secondary_repo}:{tag}",
                    insecure=secondary_insecure,
                )
                actual = _crane_digest(
                    f"{secondary_repo}:{tag}", insecure=secondary_insecure
                )
                if actual != image_status["digest"]:
                    raise PipelineError(
                        f"Digest тега {tag} во втором реестре не совпал: "
                        f"{actual} != {image_status['digest']}"
                    )
                secondary_target["tags"][tag] = {"digest": actual, "matches": True}
            secondary_target["complete"] = True
            image_status["complete"] = True
        except Exception as exc:  # noqa: BLE001 - фиксируем частичный отказ
            errors.append(f"{name}: второй реестр {secondary_repo}: {exc}")
            _save_status(status_file, status)
            continue
        _save_status(status_file, status)

    status["digest_comparison"] = _digest_comparison(status)
    if errors:
        return _mark_incomplete(status_file, status, errors)
    return _finish_success(status_file, status)


def _resume_publish(
    *,
    plan: Dict[str, Any],
    args: argparse.Namespace,
    status_file: Path,
    status: Dict[str, Any],
    primary_repo: str,
    secondary_repo: str,
) -> int:
    errors: List[str] = []
    primary_repo = _normalize_repo(primary_repo)
    secondary_repo = _normalize_repo(secondary_repo)
    status["resumed"] = True
    status["digest_reused"] = True
    status["build_performed"] = False
    status["primary_repo"] = primary_repo
    status["secondary_repo"] = secondary_repo
    for image in plan["images"]:
        name = image["name"]
        tags = list(image["tags"])
        if not tags:
            continue
        image_status = (status.get("images") or {}).get(name)
        if not isinstance(image_status, dict):
            errors.append(f"{name}: в статусе нет записи об образе")
            continue
        digest = image_status.get("digest")
        if not digest:
            errors.append(
                f"{name}: в статусе нет исходного digest первого реестра; "
                "повтор невозможен без исходной публикации"
            )
            continue
        image_status["tags"] = tags
        targets = image_status.setdefault("targets", {})
        primary_target = targets.setdefault(
            "primary", {"repo": primary_repo, "tags": {}, "complete": False}
        )
        secondary_target = targets.setdefault(
            "secondary", {"repo": secondary_repo, "tags": {}, "complete": False}
        )
        primary_target["repo"] = primary_repo
        secondary_target["repo"] = secondary_repo
        primary_target.setdefault("tags", {})
        secondary_target.setdefault("tags", {})
        primary_insecure = bool(_insecure_flag([f"{primary_repo}:{tags[0]}"], args.insecure))
        secondary_insecure = bool(
            _insecure_flag([f"{secondary_repo}:{tags[0]}"], args.insecure)
        )

        try:
            for tag in tags:
                current = _tag_digest(
                    primary_repo, tag, insecure=primary_insecure
                )
                if current != digest:
                    _crane_copy(
                        f"{primary_repo}@{digest}",
                        f"{primary_repo}:{tag}",
                        insecure=primary_insecure,
                    )
                    current = _crane_digest(
                        f"{primary_repo}:{tag}", insecure=primary_insecure
                    )
                if current != digest:
                    raise PipelineError(
                        f"Digest тега {tag} не совпал с исходным: {current} != {digest}"
                    )
                primary_target["tags"][tag] = {"digest": current, "matches": True}
            primary_target["complete"] = True
        except Exception as exc:  # noqa: BLE001
            errors.append(f"{name}: первый реестр {primary_repo}: {exc}")
            _save_status(status_file, status)
            continue

        try:
            for tag in tags:
                current = _tag_digest(
                    secondary_repo, tag, insecure=secondary_insecure
                )
                if current != digest:
                    _crane_copy(
                        f"{primary_repo}@{digest}",
                        f"{secondary_repo}:{tag}",
                        insecure=secondary_insecure,
                    )
                    current = _crane_digest(
                        f"{secondary_repo}:{tag}", insecure=secondary_insecure
                    )
                if current != digest:
                    raise PipelineError(
                        f"Digest тега {tag} во втором реестре не совпал: "
                        f"{current} != {digest}"
                    )
                secondary_target["tags"][tag] = {"digest": current, "matches": True}
            secondary_target["complete"] = True
            image_status["complete"] = True
        except Exception as exc:  # noqa: BLE001
            errors.append(f"{name}: второй реестр {secondary_repo}: {exc}")
            _save_status(status_file, status)
            continue
        _save_status(status_file, status)

    status["digest_comparison"] = _digest_comparison(status)
    if errors:
        return _mark_incomplete(status_file, status, errors)
    return _finish_success(status_file, status)


def _resolve_publish_inputs(
    args: argparse.Namespace, status: Optional[Dict[str, Any]] = None
) -> Tuple[str, str, str, str]:
    event = args.event or (status.get("event") if status else None) or os.environ.get(
        "GITHUB_EVENT_NAME"
    ) or "push"
    ref = args.ref or (status.get("ref") if status else None) or os.environ.get("GITHUB_REF") or ""
    revision = args.revision or (status.get("revision") if status else None) or os.environ.get(
        "GITHUB_SHA"
    ) or _git_head()
    version = args.version or (status.get("version") if status else None) or _project_version()
    return str(event), str(ref), str(revision), str(version)


def _validate_publish_plan(
    plan: Dict[str, Any], args: argparse.Namespace
) -> None:
    if plan["platform"] != "github" or plan["verification_only"]:
        raise PipelineError(
            "Публикация разрешена только на GitHub; GitVerse только проверяет ревизию "
            "и ничего не публикует и не перезаписывает."
        )
    if not plan["trusted"]:
        raise PipelineError(
            "Публикация запрещена: недоверенный код (запрос из форка или форк-репозиторий) "
            "не получает секреты и не выпускает рабочие теги."
        )
    if not plan["mandatory_checks_passed"]:
        raise PipelineError(
            "Публикация запрещена: обязательные проверки не подтверждены, новые рабочие "
            "теги не выпускаются."
        )
    if not plan["publish_allowed"]:
        raise PipelineError(
            "Публикация запрещена: "
            + (plan.get("blocked_reason") or "событие не разрешает выпуск.")
        )
    expected = args.expected_sha or plan["revision"]
    if expected != plan["revision"]:
        raise PipelineError(
            f"Ожидаемая ревизия {expected} не совпадает с ревизией плана {plan['revision']}."
        )
    _check_remote_revision(args.remote_url, plan["ref"], expected)


def _cmd_publish(args: argparse.Namespace) -> int:
    status_file = Path(args.status_file).resolve()
    status: Optional[Dict[str, Any]] = None
    if args.resume:
        if not status_file.is_file():
            raise PipelineError(
                f"Нет файла статуса неполной публикации для повтора: {status_file}"
            )
        status = json.loads(status_file.read_text(encoding="utf-8"))
        if status.get("schema") != "publication-status-v1":
            raise PipelineError(
                f"Неизвестная схема файла статуса: {status.get('schema')!r}"
            )
        if status.get("revision") and args.revision and args.revision != status.get("revision"):
            raise PipelineError(
                "Ревизия повтора не совпадает с ревизией исходной публикации."
            )
        if status.get("ref") and args.ref and args.ref != status.get("ref"):
            raise PipelineError(
                "Ссылка повтора не совпадает со ссылкой исходной публикации."
            )
        if status.get("event") and args.event and args.event != status.get("event"):
            raise PipelineError(
                "Событие повтора не совпадает с событием исходной публикации."
            )

    event, ref, revision, version = _resolve_publish_inputs(args, status)
    plan = build_plan(
        platform=args.platform,
        event=event,
        ref=ref,
        revision=revision,
        version=version,
        owner=args.owner or os.environ.get("GITHUB_REPOSITORY_OWNER") or DEFAULT_OWNER,
        is_fork=bool(args.is_fork),
        repository_fork=bool(args.repository_fork),
        mandatory_failed=bool(args.mandatory_failed),
        dockerhub_repo=args.dockerhub_repo,
        ghcr_repo=args.ghcr_repo,
        ros_version=args.ros_version,
        image_prefix=args.prefix,
    )
    # Проверка доверенности, обязательных проверок и актуальности SHA выполняется
    # до любого обращения к реестрам.
    _validate_publish_plan(plan, args)

    primary_arg = _normalize_repo(args.primary_repo)
    secondary_arg = _normalize_repo(args.secondary_repo)
    status_primary = _normalize_repo(status.get("primary_repo")) if status else ""
    status_secondary = _normalize_repo(status.get("secondary_repo")) if status else ""

    if args.resume:
        assert status is not None
        primary_repo = primary_arg or status_primary or plan["registries"]["dockerhub"]
        secondary_repo = (
            secondary_arg
            or status_secondary
            or plan["registries"]["ghcr"]
        )
        if status_primary and primary_repo != status_primary:
            raise PipelineError(
                "Первый реестр повтора не совпадает с реестром исходной публикации."
            )
        if status_secondary and secondary_repo != status_secondary:
            raise PipelineError(
                "Второй реестр повтора не совпадает с реестром исходной публикации."
            )
        return _resume_publish(
            plan=plan,
            args=args,
            status_file=status_file,
            status=status,
            primary_repo=primary_repo,
            secondary_repo=secondary_repo,
        )

    if not args.metadata:
        raise PipelineError("Для новой публикации нужен --metadata с описанием сборки.")
    primary_repo = primary_arg or plan["registries"]["dockerhub"]
    secondary_repo = secondary_arg or plan["registries"]["ghcr"]
    status = {
        "schema": "publication-status-v1",
        "complete": False,
        "incomplete": True,
        "release_success": False,
        "marker": "PUBLICATION_INCOMPLETE",
        "platform": plan["platform"],
        "event": event,
        "kind": plan["kind"],
        "ref": ref,
        "revision": revision,
        "version": version,
        "owner": plan["owner"],
        "primary_repo": primary_repo,
        "secondary_repo": secondary_repo,
        "started_at": _timestamp(),
        "updated_at": _timestamp(),
        "resumed": False,
        "build_performed": False,
        "digest_reused": False,
        "images": {},
        "errors": [],
        "digest_comparison": {"ok": False, "checked": 0, "mismatches": []},
    }
    _print(
        f"Публикация общих образов: площадка GitHub, событие {plan['kind']}, "
        f"ревизия {revision}, первичный реестр {primary_repo}, второй {secondary_repo}."
    )
    return _publish_local_plan(
        plan=plan,
        args=args,
        status_file=status_file,
        status=status,
        primary_repo=primary_repo,
        secondary_repo=secondary_repo,
        metadata_path=Path(args.metadata).resolve(),
    )


def _add_common_plan_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--platform", choices=["github", "gitverse"], default="github")
    parser.add_argument("--event", default=None, help="событие workflow или площадки")
    parser.add_argument("--ref", default=None, help="полная ссылка git")
    parser.add_argument("--revision", default=None, help="ревизия SHA")
    parser.add_argument("--version", default=None, help="версия проекта")
    parser.add_argument("--owner", default=None, help="владелец репозитория GitHub")
    parser.add_argument("--ros-version", default=DEFAULT_ROS_VERSION)
    parser.add_argument("--prefix", default=DEFAULT_IMAGE_PREFIX)
    parser.add_argument("--dockerhub-repo", default=DEFAULT_HUB_REPO)
    parser.add_argument("--ghcr-repo", default=None)
    parser.add_argument("--is-fork", action="store_true", help="запрос из форка")
    parser.add_argument("--repository-fork", action="store_true", help="форк-репозиторий")
    parser.add_argument(
        "--mandatory-failed",
        action="store_true",
        help="обязательная проверка завершилась сбоем",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Общие сценарии сборки и доставки Lightweight Cobot"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    plan_parser = sub.add_parser("plan", help="вычислить план, метки и разрешение публикации")
    _add_common_plan_arguments(plan_parser)
    plan_parser.add_argument("--output", default=None)
    plan_parser.add_argument("--github-output", default=None)
    plan_parser.add_argument(
        "--assert-no-publish",
        action="store_true",
        help="завершиться ошибкой, если план допускает публикацию",
    )
    plan_parser.set_defaults(handler=_cmd_plan)

    build_parser = sub.add_parser("build", help="собрать оба образа без публикации")
    build_parser.add_argument("--project-root", default=str(PROJECT_ROOT))
    build_parser.add_argument("--ros-version", default=DEFAULT_ROS_VERSION)
    build_parser.add_argument("--revision", default=None)
    build_parser.add_argument("--version", default=None)
    build_parser.add_argument("--build-type", choices=["release", "dev"], default="release")
    build_parser.add_argument("--prefix", default=DEFAULT_IMAGE_PREFIX)
    build_parser.add_argument("--output-dir", default=str(PROJECT_ROOT / "dist" / "images"))
    build_parser.add_argument("--metadata", default=None)
    build_parser.set_defaults(handler=_cmd_build)

    load_parser = sub.add_parser("load", help="загрузить собранные архивы образов")
    load_parser.add_argument("--metadata", required=True)
    load_parser.set_defaults(handler=_cmd_load)

    publish_parser = sub.add_parser(
        "publish", help="опубликовать один OCI-манифест в оба реестра и сверить digest"
    )
    _add_common_plan_arguments(publish_parser)
    publish_parser.add_argument("--metadata", default=None)
    publish_parser.add_argument("--status-file", default="dist/publication/status.json")
    publish_parser.add_argument("--primary-repo", default=None)
    publish_parser.add_argument("--secondary-repo", default=None)
    publish_parser.add_argument("--remote-url", default="origin")
    publish_parser.add_argument("--expected-sha", default=None)
    publish_parser.add_argument(
        "--resume",
        action="store_true",
        help="повторить неполную публикацию по исходному digest без пересборки",
    )
    publish_parser.add_argument(
        "--insecure",
        action="store_true",
        help="разрешить HTTP-реестр (например локальный тестовый)",
    )
    publish_parser.set_defaults(handler=_cmd_publish)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.handler(args))
    except PipelineError as exc:
        print(f"Ошибка: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
