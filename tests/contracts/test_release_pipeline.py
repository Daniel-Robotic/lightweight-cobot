"""Контрактные тесты этапа 17: сборка и доставка.

Проверяются три сценария спецификации release-pipeline на реальных
изолированных Docker-сборках, локальном OCI registry и разборе workflow:
- «События»: запрос на слияние (в том числе из форка) либо сбой обязательной
  проверки не даёт доступа к секретам публикации и не выпускает новые
  рабочие теги; адаптеры GitHub и GitVerse проверяют события запроса на
  слияние, dev, master и релизные теги, GitVerse ничего не публикует.
- «Метки»: стабильные jazzy/jazzy-gazebo, суффикс -dev для dev, vX.Y.Z и
  sha-<коммит> с суффиксом -gazebo для второго варианта; проверенный релиз
  на GitHub публикует один и тот же OCI-манифест в оба реестра с одинаковым
  digest, GitVerse ничего не перезаписывает.
- «Частичный отказ»: второй реестр отказал — публикация помечена неполной,
  релиз не объявлен успешным, повтор использует исходный digest без
  пересборки.
"""

from __future__ import annotations

import copy
import fnmatch
import hashlib
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import pytest
import yaml


REPO = Path(__file__).resolve().parents[2]
PIPELINE = REPO / "scripts" / "ci" / "pipeline.py"
VALIDATOR = REPO / "scripts" / "ci" / "validate_workflows.py"
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
GITHUB_WORKFLOW = REPO / ".github" / "workflows" / "release.yml"
DOCS_WORKFLOW = REPO / ".github" / "workflows" / "docs.yml"
GITVERSE_WORKFLOW = REPO / ".gitverse" / "workflows" / "ci.yml"
SETUP_ROS_SCRIPT = REPO / "scripts" / "ci" / "setup_ros.sh"
REVISION = "a" * 40
VERSION = "2026.06.11"
HUB_REPO = "evilfisru/lwc"
GHCR_REPO = "ghcr.io/daniel-robotic/lightweight-cobot"


class WorkflowLoader(yaml.SafeLoader):
    """Загрузчик YAML, сохраняющий ключ on и логические значения true/false."""


def _construct_bool(loader: yaml.SafeLoader, node: yaml.Node) -> Any:
    value = loader.construct_scalar(node)
    if value in ("on", "off", "yes", "no"):
        return value
    return value in ("true", "True", "TRUE", "1")


WorkflowLoader.add_constructor("tag:yaml.org,2002:bool", _construct_bool)


def _load_workflow(path: Path) -> dict[str, Any]:
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=WorkflowLoader)
    assert isinstance(data, dict), f"Workflow не является YAML-объектом: {path}"
    return data


def _run(
    args: list[str],
    *,
    cwd: Path = REPO,
    env: Optional[dict[str, str]] = None,
    timeout: float = 180.0,
    input_text: Optional[str] = None,
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        args,
        cwd=str(cwd),
        env=env,
        input=input_text,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _workflow_expr_strings(node: Any) -> list[str]:
    """Возвращает все строковые значения YAML, содержащие выражения."""
    found: list[str] = []
    if isinstance(node, str):
        if "${{" in node:
            found.append(node)
    elif isinstance(node, dict):
        for value in node.values():
            found.extend(_workflow_expr_strings(value))
    elif isinstance(node, list):
        for item in node:
            found.extend(_workflow_expr_strings(item))
    return found


def _contains_registry_secret(node: Any) -> list[str]:
    """Находит ссылки на secrets в произвольной части workflow."""
    found: list[str] = []
    if isinstance(node, str):
        if "secrets." in node:
            found.append(node)
    elif isinstance(node, dict):
        for value in node.values():
            found.extend(_contains_registry_secret(value))
    elif isinstance(node, list):
        for item in node:
            found.extend(_contains_registry_secret(item))
    return found


def _all_strings(node: Any) -> list[str]:
    found: list[str] = []
    if isinstance(node, str):
        found.append(node)
    elif isinstance(node, dict):
        for value in node.values():
            found.extend(_all_strings(value))
    elif isinstance(node, list):
        for item in node:
            found.extend(_all_strings(item))
    return found


@dataclass
class Registry:
    """Запущенный локальный OCI registry на базе crane registry serve."""

    host: str
    port: int
    proc: subprocess.Popen[str]
    log_path: Path

    @property
    def url(self) -> str:
        return f"{self.host}:{self.port}"

    def stop(self) -> None:
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=3.0)

    def utils_tags(self, repository: str) -> list[str]:
        result = _run(
            ["crane", "ls", "--insecure", f"{self.url}/{repository}"],
            timeout=30.0,
        )
        if result.returncode != 0:
            return []
        return sorted(item for item in result.stdout.splitlines() if item.strip())

    def digest(self, repository: str, tag: str) -> Optional[str]:
        result = _run(
            [
                "crane",
                "digest",
                "--insecure",
                f"{self.url}/{repository}:{tag}",
            ],
            timeout=30.0,
        )
        if result.returncode != 0:
            return None
        value = result.stdout.strip()
        return value if value.startswith("sha256:") else None


def _start_registry(log_dir: Path, *, port: Optional[int] = None) -> Registry:
    assert shutil.which("crane"), (
        "Для контрактной проверки публикации нужен crane "
        "(локальный OCI registry и перенос манифеста)"
    )
    port = int(port if port is not None else _free_port())
    log_path = log_dir / f"registry-{port}.log"
    handle = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        ["crane", "registry", "serve", "--address", f"127.0.0.1:{port}"],
        stdout=handle,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            handle.close()
            raise AssertionError(
                f"Локальный OCI registry завершился до готовности: "
                f"{log_path.read_text(encoding='utf-8', errors='replace')}"
            )
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/v2/", timeout=0.5) as response:
                if response.status == 200:
                    return Registry(host="127.0.0.1", port=port, proc=proc, log_path=log_path)
        except Exception:
            time.sleep(0.1)
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    handle.close()
    raise AssertionError(f"Локальный OCI registry не ответил на /v2/: {log_path}")


@pytest.fixture(scope="session")
def git_remote(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Any]:
    """Создаёт локальный git-репозиторий с bare-remote и refs dev/master/tag."""
    root = tmp_path_factory.mktemp("release_git_remote")
    source = root / "source"
    bare = root / "remote.git"
    source.mkdir()
    _git = ["git", "-c", "user.name=Проверка", "-c", "user.email=check@example.invalid"]
    assert _run(["git", "init", "-b", "dev", str(source)]).returncode == 0
    (source / "marker.txt").write_text("исходник\n", encoding="utf-8")
    assert _run([*_git, "add", "marker.txt"], cwd=source).returncode == 0
    assert _run([*_git, "commit", "-m", "Исходная ревизия"], cwd=source).returncode == 0
    revision = _run(["git", "rev-parse", "HEAD"], cwd=source).stdout.strip()
    assert re.fullmatch(r"[0-9a-f]{40}", revision)
    assert _run(["git", "init", "--bare", str(bare)]).returncode == 0
    assert _run(["git", "remote", "add", "origin", str(bare)], cwd=source).returncode == 0
    assert _run(["git", "push", "origin", "HEAD:refs/heads/dev"], cwd=source).returncode == 0
    assert _run(["git", "push", "origin", "HEAD:refs/heads/master"], cwd=source).returncode == 0
    assert _run([*_git, "tag", "v1.2.3"], cwd=source).returncode == 0
    assert _run(["git", "push", "origin", "refs/tags/v1.2.3"], cwd=source).returncode == 0
    return {"source": source, "bare": bare, "revision": revision, "git": _git}


@pytest.fixture(scope="session")
def other_git_remote(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Any]:
    """Создаёт второй remote с другой ревизией для проверки устаревшей публикации."""
    root = tmp_path_factory.mktemp("release_git_remote_other")
    source = root / "source"
    bare = root / "remote.git"
    source.mkdir()
    git = ["git", "-c", "user.name=Проверка", "-c", "user.email=check@example.invalid"]
    assert _run(["git", "init", "-b", "master", str(source)]).returncode == 0
    (source / "marker.txt").write_text("другая ревизия\n", encoding="utf-8")
    assert _run([*git, "add", "marker.txt"], cwd=source).returncode == 0
    assert _run([*git, "commit", "-m", "Другая ревизия"], cwd=source).returncode == 0
    revision = _run(["git", "rev-parse", "HEAD"], cwd=source).stdout.strip()
    assert _run(["git", "init", "--bare", str(bare)]).returncode == 0
    assert _run(["git", "remote", "add", "origin", str(bare)], cwd=source).returncode == 0
    assert _run(["git", "push", "origin", "HEAD:refs/heads/master"], cwd=source).returncode == 0
    return {"source": source, "bare": bare, "revision": revision}


def _write_tiny_project(root: Path) -> None:
    """Создаёт минимальный проект с теми же Dockerfile-цепочками, что и в репозитории."""
    for relative in (
        "docker/jazzy/ros-core/Dockerfile",
        "docker/jazzy/ros-base/Dockerfile",
        "docker/jazzy/lwc/Dockerfile",
        "docker/jazzy/lwc-gazebo/Dockerfile",
    ):
        (root / relative).parent.mkdir(parents=True, exist_ok=True)
    (root / "docker/jazzy/ros-core/Dockerfile").write_text(
        "FROM scratch\n"
        "ARG REVISION=unknown\n"
        "ARG VERSION=unknown\n"
        'LABEL org.opencontainers.image.revision="${REVISION}" \\\n'
        '      org.opencontainers.image.version="${VERSION}"\n'
        "COPY root.txt /root.txt\n",
        encoding="utf-8",
    )
    (root / "docker/jazzy/ros-core/root.txt").write_text("ros-core\n", encoding="utf-8")
    (root / "docker/jazzy/ros-base/Dockerfile").write_text(
        "ARG IMAGE=lwc-local:ros-core-jazzy\n"
        "FROM ${IMAGE}\n"
        "ARG REVISION=unknown\n"
        "ARG VERSION=unknown\n"
        'LABEL org.opencontainers.image.revision="${REVISION}" \\\n'
        '      org.opencontainers.image.version="${VERSION}"\n'
        "COPY base.txt /base.txt\n",
        encoding="utf-8",
    )
    (root / "docker/jazzy/ros-base/base.txt").write_text("ros-base\n", encoding="utf-8")
    (root / "docker/jazzy/lwc/Dockerfile").write_text(
        "ARG IMAGE=lwc-local:ros-base-jazzy\n"
        "FROM ${IMAGE}\n"
        "ARG REVISION=unknown\n"
        "ARG VERSION=unknown\n"
        "ARG BUILD_TYPE=release\n"
        'LABEL org.opencontainers.image.revision="${REVISION}" \\\n'
        '      org.opencontainers.image.version="${VERSION}"\n'
        "COPY lwc.txt /lwc.txt\n",
        encoding="utf-8",
    )
    (root / "lwc.txt").write_text("lwc\n", encoding="utf-8")
    (root / "docker/jazzy/lwc-gazebo/Dockerfile").write_text(
        "ARG IMAGE=lwc-local:lwc-jazzy\n"
        "FROM ${IMAGE}\n"
        "ARG REVISION=unknown\n"
        "ARG VERSION=unknown\n"
        "ARG BUILD_TYPE=release\n"
        'LABEL org.opencontainers.image.revision="${REVISION}" \\\n'
        '      org.opencontainers.image.version="${VERSION}"\n'
        "COPY gazebo.txt /gazebo.txt\n",
        encoding="utf-8",
    )
    (root / "gazebo.txt").write_text("lwc-gazebo\n", encoding="utf-8")


@pytest.fixture(scope="session")
def tiny_build(
    tmp_path_factory: pytest.TempPathFactory, git_remote: dict[str, Any]
) -> dict[str, Any]:
    """Реально собирает оба образа общим скриптом без публикации."""
    root = tmp_path_factory.mktemp("release_tiny_project")
    project = root / "project"
    project.mkdir()
    _write_tiny_project(project)
    output_dir = root / "dist"
    metadata = output_dir / "build-metadata.json"
    prefix = f"lwc-ci-test-{os.getpid()}"
    result = _run(
        [
            sys.executable,
            str(PIPELINE),
            "build",
            "--project-root",
            str(project),
            "--output-dir",
            str(output_dir),
            "--metadata",
            str(metadata),
            "--prefix",
            prefix,
            "--revision",
            git_remote["revision"],
            "--version",
            VERSION,
            "--build-type",
            "release",
        ],
        timeout=300.0,
    )
    assert result.returncode == 0, (
        "Общий скрипт сборки образов завершился ошибкой.\n"
        f"stdout:\n{result.stdout[-4000:]}\nstderr:\n{result.stderr[-4000:]}"
    )
    assert metadata.is_file(), f"Скрипт сборки не создал метаданные: {metadata}"
    data = json.loads(metadata.read_text(encoding="utf-8"))
    return {
        "project": project,
        "output_dir": output_dir,
        "metadata": metadata,
        "prefix": prefix,
        "revision": git_remote["revision"],
        "data": data,
    }


@pytest.fixture
def registry_pair(tmp_path: Path):
    """Два независимых локальных OCI registry для публикации."""
    first = _start_registry(tmp_path)
    second = _start_registry(tmp_path)
    try:
        yield first, second
    finally:
        second.stop()
        first.stop()


def _plan(tmp_path: Path, *args: str) -> dict[str, Any]:
    output = tmp_path / f"plan-{time.monotonic_ns()}.json"
    result = _run(
        [
            sys.executable,
            str(PIPELINE),
            "plan",
            "--output",
            str(output),
            *args,
        ],
        timeout=60.0,
    )
    assert result.returncode == 0, (
        "Скрипт планирования завершился ошибкой.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    return json.loads(output.read_text(encoding="utf-8"))


def _images_by_name(plan: dict[str, Any]) -> dict[str, dict[str, Any]]:
    images = plan.get("images")
    assert isinstance(images, list) and len(images) == 2, plan
    return {str(item["name"]): item for item in images}


def _tags_for_plan(plan: dict[str, Any], name: str) -> set[str]:
    image = _images_by_name(plan)[name]
    tags = image.get("tags")
    assert isinstance(tags, list), image
    return set(str(tag) for tag in tags)


def _publish_args(
    *,
    registry_primary: str,
    registry_secondary: str,
    metadata: Path,
    status_file: Path,
    remote: Path,
    ref: str,
    revision: str,
    event: str = "push",
    platform: str = "github",
    primary_path: str = "test/lwc",
    secondary_path: str = "test/lightweight-cobot",
    extra: Optional[list[str]] = None,
) -> list[str]:
    args = [
        sys.executable,
        str(PIPELINE),
        "publish",
        "--platform",
        platform,
        "--event",
        event,
        "--ref",
        ref,
        "--revision",
        revision,
        "--version",
        VERSION,
        "--owner",
        "Daniel-Robotic",
        "--primary-repo",
        f"{registry_primary}/{primary_path}",
        "--secondary-repo",
        f"{registry_secondary}/{secondary_path}",
        "--metadata",
        str(metadata),
        "--status-file",
        str(status_file),
        "--remote-url",
        str(remote),
        "--expected-sha",
        revision,
    ]
    args.extend(extra or [])
    return args


def _event_tags(revision: str, kind: str) -> dict[str, set[str]]:
    sha = f"sha-{revision}"
    if kind == "dev":
        return {
            "lwc": {"jazzy-dev", sha},
            "lwc-gazebo": {"jazzy-gazebo-dev", f"{sha}-gazebo"},
        }
    if kind == "master":
        return {
            "lwc": {"jazzy", sha},
            "lwc-gazebo": {"jazzy-gazebo", f"{sha}-gazebo"},
        }
    if kind == "release":
        return {
            "lwc": {"v1.2.3", "jazzy", sha},
            "lwc-gazebo": {"v1.2.3-gazebo", "jazzy-gazebo", f"{sha}-gazebo"},
        }
    raise AssertionError(f"Неизвестный вид события: {kind}")


# ---------------------------------------------------------------------------
# «События» и синтаксис адаптеров
# ---------------------------------------------------------------------------


def test_workflow_syntax_events_secrets_and_shared_scripts() -> None:
    """Workflow обеих площадок: события, checkout, Docker, артефакты, секреты."""
    assert GITHUB_WORKFLOW.is_file(), f"Нет workflow GitHub: {GITHUB_WORKFLOW}"
    assert GITVERSE_WORKFLOW.is_file(), f"Нет workflow GitVerse: {GITVERSE_WORKFLOW}"
    assert VALIDATOR.is_file(), f"Нет проверки синтаксиса workflow: {VALIDATOR}"
    validated = _run([sys.executable, str(VALIDATOR)], timeout=60.0)
    assert validated.returncode == 0, (
        "Проверка синтаксиса workflow завершилась ошибкой.\n"
        f"stdout:\n{validated.stdout}\nstderr:\n{validated.stderr}"
    )
    assert CYRILLIC.search(validated.stdout), validated.stdout

    for path in (GITHUB_WORKFLOW, GITVERSE_WORKFLOW):
        workflow = _load_workflow(path)
        events = workflow.get("on")
        assert isinstance(events, dict), f"Нет описания событий в {path}: {events!r}"
        assert "pull_request" in events, f"Нет события запроса на слияние: {path}"
        assert "pull_request_target" not in events, (
            f"Нельзя использовать pull_request_target с секретами: {path}"
        )
        push = events.get("push")
        assert isinstance(push, dict), f"Нет события push в {path}: {push!r}"
        branches = push.get("branches") or []
        assert "dev" in branches and "master" in branches, (
            f"Не проверяются dev и master в {path}: {branches}"
        )
        tags = push.get("tags") or []
        assert any(
            fnmatch.fnmatch("v1.2.3", str(pattern)) for pattern in tags
        ), f"Нет шаблона релизных тегов vX.Y.Z в {path}: {tags}"

        jobs = workflow.get("jobs")
        assert isinstance(jobs, dict) and jobs, f"Нет заданий в {path}"
        for job_name, job in jobs.items():
            assert isinstance(job, dict), (path, job_name)
            assert job.get("runs-on"), f"Задание {job_name} без runs-on: {path}"
            steps = job.get("steps") or []
            uses = [str(step.get("uses", "")) for step in steps if isinstance(step, dict)]
            if job_name != "publish":
                assert any(item.startswith("actions/checkout@") for item in uses), (
                    f"В задании {job_name} ({path}) нет checkout"
                )
        strings = _all_strings(workflow)
        assert any(item.startswith("actions/upload-artifact@") for item in strings), (
            f"Нет загрузки артефактов в {path}"
        )
        assert any(item.startswith("actions/download-artifact@") for item in strings), (
            f"Нет скачивания артефактов в {path}"
        )
        assert any("scripts/ci/" in item for item in strings), (
            f"Адаптер {path} не вызывает общие сценарии scripts/ci"
        )

        expressions = _workflow_expr_strings(workflow)
        for expr_string in expressions:
            assert expr_string.count("${{") == expr_string.count("}}"), (
                f"Несбалансированные выражения в {path}: {expr_string}"
            )
            for match in re.finditer(r"\$\{\{(.*?)\}\}", expr_string, re.S):
                body = match.group(1).strip()
                assert body, f"Пустое выражение в {path}"
                assert body.count("(") == body.count(")"), (
                    f"Несбалансированные скобки в выражении {path}: {body}"
                )
                quotes = body.count("'")
                assert quotes % 2 == 0, (
                    f"Несбалансированные кавычки в выражении {path}: {body}"
                )

    github = _load_workflow(GITHUB_WORKFLOW)
    github_jobs = github["jobs"]
    github_text = GITHUB_WORKFLOW.read_text(encoding="utf-8")
    assert "docker" in github_text.lower(), "Workflow GitHub не использует Docker"
    permissions = github.get("permissions") or {}
    assert permissions.get("contents") == "read", (
        f"Верхние права GitHub должны быть только на чтение: {permissions}"
    )
    concurrency = github.get("concurrency")
    assert isinstance(concurrency, dict), "Нет ограничения конкурентных запусков"
    assert "github.ref" in str(concurrency.get("group", "")), (
        f"Группа конкурентности не учитывает ref: {concurrency}"
    )

    publish_job = github_jobs.get("publish")
    assert isinstance(publish_job, dict), "Нет отдельного задания публикации GitHub"
    publish_if = str(publish_job.get("if", ""))
    for needle in (
        "github.server_url == 'https://github.com'",
        "github.event_name == 'push'",
        "!github.event.repository.fork",
    ):
        assert needle in publish_if, (
            f"Условие публикации не содержит {needle!r}: {publish_if}"
        )
    publish_needs = publish_job.get("needs") or []
    if isinstance(publish_needs, str):
        publish_needs = [publish_needs]
    for required in ("quality", "colcon", "build", "checks", "intentional-failure"):
        assert required in publish_needs, (
            f"Публикация не ждёт обязательную проверку {required}: {publish_needs}"
        )
    publish_concurrency = publish_job.get("concurrency") or {}
    assert publish_concurrency.get("cancel-in-progress") is True, (
        f"Публикация не отменяет устаревшие запуски: {publish_concurrency}"
    )
    assert publish_job.get("permissions", {}).get("packages") == "write", (
        "Задание публикации должно иметь право packages: write"
    )
    publish_strings = _all_strings(publish_job)
    assert any("scripts/ci/pipeline.py" in item and "publish" in item for item in publish_strings), (
        "Публикация должна вызывать общий скрипт scripts/ci/pipeline.py publish"
    )
    assert any("--expected-sha" in item for item in publish_strings), (
        "Публикация должна передавать ожидаемую ревизию SHA"
    )
    secrets_refs = _contains_registry_secret(publish_job)
    assert secrets_refs, "Задание публикации не получает секреты реестров"

    all_secret_owners: dict[str, list[str]] = {}
    for job_name, job in github_jobs.items():
        refs = _contains_registry_secret(job)
        if refs:
            all_secret_owners[job_name] = refs
    assert set(all_secret_owners) == {"publish"}, (
        "Секреты публикации доступны вне доверенного задания publish: "
        f"{sorted(all_secret_owners)}"
    )
    top_refs = _contains_registry_secret(
        {key: value for key, value in github.items() if key != "jobs"}
    )
    assert not top_refs, f"Секреты указаны на уровне всего workflow: {top_refs}"

    gitverse = _load_workflow(GITVERSE_WORKFLOW)
    assert not _contains_registry_secret(gitverse), (
        "Workflow GitVerse не должен обращаться к секретам"
    )
    gitverse_strings = _all_strings(gitverse)
    joined_gitverse = "\n".join(gitverse_strings)
    for forbidden in ("docker login", HUB_REPO, "ghcr.io"):
        assert forbidden not in joined_gitverse, (
            f"Workflow GitVerse не должен выполнять публикацию/перезапись: {forbidden}"
        )
    assert "--platform gitverse" in joined_gitverse, (
        "Workflow GitVerse должен передавать площадку gitverse в общий план"
    )


def _shell_commands(text: str) -> list[str]:
    """Объединяет продолжения строк shell-скрипта, отбрасывая комментарии."""
    commands: list[str] = []
    buffer: list[str] = []
    for raw in text.splitlines():
        stripped = raw.strip()
        if not buffer and (not stripped or stripped.startswith("#")):
            continue
        if stripped.endswith("\\"):
            buffer.append(stripped[:-1].rstrip())
            continue
        buffer.append(stripped)
        command = " ".join(part for part in buffer if part).strip()
        buffer = []
        if command:
            commands.append(command)
    if buffer:
        commands.append(" ".join(part for part in buffer if part).strip())
    return commands


def _installs_pytest_before_intentional_failure(steps: list[Any]) -> bool:
    script_index = None
    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            continue
        if "scripts/ci/intentional_failure.py" in str(step.get("run", "")):
            script_index = index
            break
    if script_index is None:
        return False
    for step in steps[:script_index]:
        if not isinstance(step, dict):
            continue
        tokens = str(step.get("run", "")).split()
        has_pip = any("pip" in token for token in tokens)
        has_install = any(token in ("install", "--upgrade") for token in tokens)
        has_pytest = any(
            token == "pytest" or token.startswith("pytest=") for token in tokens
        )
        if has_pip and has_install and has_pytest:
            return True
    return False


def test_publish_skips_without_dockerhub_secrets_and_guards_registry_steps() -> None:
    """Без секретов Docker Hub публикация пропускается без входа в реестры."""
    github = _load_workflow(GITHUB_WORKFLOW)
    jobs = github.get("jobs")
    assert isinstance(jobs, dict), "Нет заданий в workflow GitHub"
    publish = jobs.get("publish")
    assert isinstance(publish, dict), "Нет задания publish в workflow GitHub"
    publish_env = publish.get("env")
    assert isinstance(publish_env, dict), (
        "В publish не задан job-level env с секретами Docker Hub"
    )
    assert publish_env.get("DOCKERHUB_USERNAME") == (
        "${{ secrets.DOCKERHUB_USERNAME }}"
    ), f"Неверный publish.env.DOCKERHUB_USERNAME: {publish_env}"
    assert publish_env.get("DOCKERHUB_TOKEN") == "${{ secrets.DOCKERHUB_TOKEN }}", (
        f"Неверный publish.env.DOCKERHUB_TOKEN: {publish_env}"
    )
    top_env = github.get("env")
    assert not _contains_registry_secret(top_env), (
        "Секреты Docker Hub не должны задаваться в env на уровне всего workflow"
    )
    steps = [
        step for step in (publish.get("steps") or []) if isinstance(step, dict)
    ]

    def _has_dockerhub_guard(step: dict[str, Any]) -> bool:
        for pattern in (
            r"env\.DOCKERHUB_USERNAME\s*!=\s*''",
            r"env\.DOCKERHUB_TOKEN\s*!=\s*''",
        ):
            if not re.search(pattern, str(step.get("if", ""))):
                return False
        return True

    guarded_steps: list[str] = []
    for step in steps:
        uses = str(step.get("uses", ""))
        run = str(step.get("run", ""))
        is_download = (
            uses.startswith("actions/download-artifact@")
            and str((step.get("with") or {}).get("name", "")) == "build-images"
        )
        is_login = "docker login" in run
        is_crane = "crane" in run and "go-containerregistry" in run
        is_publish = "scripts/ci/pipeline.py" in run and "publish" in run
        if is_download or is_login or is_crane or is_publish:
            assert _has_dockerhub_guard(step), (
                "Шаг публикации должен пропускаться без секретов Docker Hub "
                f"(env.DOCKERHUB_USERNAME/TOKEN не пустые): {step.get('name')}"
            )
            guarded_steps.append(str(step.get("name", "")))
    assert len(guarded_steps) >= 5, (
        f"Не найдены все шаги публикации для проверки условия: {guarded_steps}"
    )

    notices = []
    for step in steps:
        run = str(step.get("run", ""))
        if "::notice" not in run and "::warning" not in run:
            continue
        condition = str(step.get("if", ""))
        if (
            re.search(r"env\.DOCKERHUB_USERNAME\s*==\s*''", condition)
            and re.search(r"env\.DOCKERHUB_TOKEN\s*==\s*''", condition)
            and ("Пропущ" in run or "пропущ" in run)
            and "секрет" in run.lower()
        ):
            notices.append(step)
    assert notices, (
        "При отсутствии секретов Docker Hub в publish должно быть "
        "notice/warning о пропуске публикации"
    )

    status_uploads = [
        step
        for step in steps
        if str(step.get("uses", "")).startswith("actions/upload-artifact@")
        and str((step.get("with") or {}).get("name", "")) == "publication-status"
    ]
    assert status_uploads, "В publish нет загрузки статуса публикации"
    assert "always()" in str(status_uploads[0].get("if", "")), (
        "Загрузка статуса публикации должна выполняться с if: always()"
    )


def test_workflows_pin_ubuntu_24_04_and_install_pytest_for_intentional_failure() -> None:
    """CI закреплён за Ubuntu 24.04, а намеренный отказ ставит pytest заранее."""
    for path in (GITHUB_WORKFLOW, DOCS_WORKFLOW, GITVERSE_WORKFLOW):
        workflow = _load_workflow(path)
        jobs = workflow.get("jobs")
        assert isinstance(jobs, dict) and jobs, f"Нет заданий в {path}"
        for job_name, job in jobs.items():
            assert isinstance(job, dict), (path, job_name)
            assert job.get("runs-on") == "ubuntu-24.04", (
                f"Задание {job_name} в {path} должно быть закреплено за "
                f"ubuntu-24.04, а не {job.get('runs-on')!r}"
            )
        assert "ubuntu-latest" not in path.read_text(encoding="utf-8"), (
            f"Workflow {path} не должен использовать плавающий ubuntu-latest"
        )
    for path in (GITHUB_WORKFLOW, GITVERSE_WORKFLOW):
        workflow = _load_workflow(path)
        job = workflow["jobs"].get("intentional-failure")
        assert isinstance(job, dict), f"Нет задания intentional-failure в {path}"
        steps = job.get("steps")
        assert isinstance(steps, list), (path, steps)
        assert _installs_pytest_before_intentional_failure(steps), (
            f"В {path} перед scripts/ci/intentional_failure.py не устанавливается "
            "pytest: без него скрипт падает без JUnit failure"
        )


def test_setup_ros_adds_repository_before_installing_ros_packages() -> None:
    """setup_ros.sh не ставит ROS/colcon/rosdep до подключения ROS-репозитория."""
    assert SETUP_ROS_SCRIPT.is_file(), f"Нет скрипта подготовки ROS: {SETUP_ROS_SCRIPT}"
    text = SETUP_ROS_SCRIPT.read_text(encoding="utf-8")
    commands = _shell_commands(text)
    repo_indexes = [
        index
        for index, command in enumerate(commands)
        if "packages.ros.org/ros2/ubuntu" in command
    ]
    assert repo_indexes, "setup_ros.sh не подключает ROS apt-репозиторий"
    repo_index = repo_indexes[0]
    assert any("ros.key" in command for command in commands[:repo_index]), (
        "Ключ ROS должен добавляться до подключения ROS-репозитория"
    )

    install_indexes = [
        index
        for index, command in enumerate(commands)
        if re.search(r"\bapt-get\s+install\b", command)
    ]
    assert len(install_indexes) >= 2, (
        "setup_ros.sh должен отдельно ставить предпосылки и ROS-пакеты: "
        f"{install_indexes}"
    )
    prerequisites = ("curl", "gnupg2", "ca-certificates", "lsb-release",
                     "software-properties-common", "python3-pip")
    ros_packages = (
        "ros-jazzy-ros-base",
        "python3-colcon-common-extensions",
        "python3-colcon-mixin",
        "python3-rosdep",
    )
    prerequisite_indexes = [index for index in install_indexes if index < repo_index]
    assert prerequisite_indexes, (
        "До подключения ROS-репозитория должны ставиться базовые предпосылки"
    )
    prerequisite_command = commands[prerequisite_indexes[0]]
    for package in prerequisites:
        assert re.search(rf"(?<![\w-]){re.escape(package)}(?![\w-])", prerequisite_command), (
            f"В установке предпосылок нет пакета {package}: {prerequisite_command}"
        )
    for package in ros_packages:
        assert package not in prerequisite_command, (
            f"ROS-пакет {package} пытается установиться до ROS-репозитория: "
            f"{prerequisite_command}"
        )

    for package in ros_packages:
        install_command_indexes = [
            index
            for index in install_indexes
            if package in commands[index]
        ]
        assert install_command_indexes, f"setup_ros.sh не устанавливает {package}"
        for index in install_command_indexes:
            assert index > repo_index, (
                f"Пакет {package} устанавливается до подключения ROS-репозитория"
            )
            assert any(
                re.search(r"\bapt-get\s+update\b", commands[between])
                for between in range(repo_index + 1, index)
            ), (
                f"Перед установкой {package} после подключения ROS-репозитория "
                "нет apt-get update"
            )

    assert re.search(
        r"if \[\[\s*!\s*-f\s+[^\]]*20-default\.list\s*\]\][\s\S]*?rosdep init",
        text,
    ), "rosdep init должен выполняться только при отсутствии уже созданного списка"


def test_colcon_script_disables_nounset_around_ros_setup_source() -> None:
    """colcon.sh обязан отключать set -u на время source setup.bash ROS 2."""
    colcon_script = REPO / "scripts" / "ci" / "colcon.sh"
    assert colcon_script.is_file(), f"Нет скрипта сборки colcon: {colcon_script}"
    lines = [
        line.strip()
        for line in colcon_script.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    source_indexes = [
        index
        for index, line in enumerate(lines)
        if re.match(r"^(source|\.)\s+", line)
        and ("setup.bash" in line or "SETUP_FILE" in line)
    ]
    assert source_indexes, "colcon.sh не подключает setup.bash ROS 2"
    for index in source_indexes:
        assert any(
            line in ("set +u", "set +o nounset") for line in lines[:index]
        ), "colcon.sh подключает setup.bash при включённом set -u"
        assert any(
            line in ("set -u", "set -o nounset") for line in lines[index + 1 :]
        ), "colcon.sh не возвращает set -u после source setup.bash"


def test_setup_ros_preinstalls_root_pip_packages_for_rosdep() -> None:
    """setup_ros.sh создаёт pip RECORD для fastapi/starlette/fastmcp от root."""
    assert SETUP_ROS_SCRIPT.is_file(), f"Нет скрипта подготовки ROS: {SETUP_ROS_SCRIPT}"
    text = SETUP_ROS_SCRIPT.read_text(encoding="utf-8")
    commands = _shell_commands(text)
    preinstalls = [
        command
        for command in commands
        if re.search(r"\bpip3?\s+install\b", command)
        and "--ignore-installed" in command
    ]
    assert preinstalls, (
        "setup_ros.sh не выполняет предустановку pip-пакетов с --ignore-installed "
        "перед rosdep install"
    )
    for command in preinstalls:
        assert re.match(
            r"^(?:\$SUDO|sudo)\s+(?:python3\s+-m\s+)?pip3?\s+install\b",
            command,
        ), f"Предустановка pip-пакетов должна выполняться от root: {command}"
        assert "--break-system-packages" in command, (
            f"Нет --break-system-packages в предустановке pip-пакетов: {command}"
        )
        for package, constraint in (
            ("fastapi", ">=0.100.0"),
            ("starlette", ">=0.27.0"),
            ("fastmcp", None),
        ):
            assert package in command, (
                f"В предустановке pip-пакетов нет {package}: {command}"
            )
            if constraint is not None:
                assert constraint in command, (
                    f"Для {package} не указано ограничение {constraint}: {command}"
                )
    top_level = [
        line
        for line in text.splitlines()
        if not line.startswith((" ", "\t"))
        and re.match(
            r"^(?:\$SUDO|sudo)\s+(?:python3\s+-m\s+)?pip3?\s+install\b",
            line,
        )
    ]
    assert top_level, (
        "Предустановка pip-пакетов должна выполняться вне ветки if/else, "
        "чтобы работать и при повторном запуске с уже установленным ROS"
    )


def test_setup_ros_installs_project_dependencies_via_rosdep() -> None:
    """setup_ros.sh ставит зависимости package.xml через rosdep с PIP_BREAK."""
    assert SETUP_ROS_SCRIPT.is_file(), f"Нет скрипта подготовки ROS: {SETUP_ROS_SCRIPT}"
    text = SETUP_ROS_SCRIPT.read_text(encoding="utf-8")
    commands = _shell_commands(text)
    preinstall_indexes = [
        index
        for index, command in enumerate(commands)
        if re.search(r"\bpip3?\s+install\b", command)
        and "--ignore-installed" in command
        and "fastmcp" in command
    ]
    install_indexes = [
        index
        for index, command in enumerate(commands)
        if re.search(r"\brosdep\s+install\b", command)
        and "--from-paths" in command
    ]
    assert install_indexes, "setup_ros.sh не вызывает rosdep install по src"
    update_indexes = [
        index
        for index, command in enumerate(commands)
        if re.match(r"^rosdep\s+update\b", command)
    ]
    export_indexes = [
        index
        for index, command in enumerate(commands)
        if re.fullmatch(
            r"export\s+PIP_BREAK_SYSTEM_PACKAGES=[\"']?1[\"']?",
            command,
        )
    ]
    for index in install_indexes:
        command = commands[index]
        assert "--from-paths" in command and "/src" in command, (
            f"rosdep install должен обходить src проекта: {command}"
        )
        assert "ROOT_DIR" in command, (
            f"rosdep install должен использовать абсолютный ROOT_DIR/src: {command}"
        )
        assert "--ignore-src" in command, (
            f"rosdep install должен игнорировать пакеты из исходников: {command}"
        )
        assert re.search(r"(?:^|\s)-r(?:\s|$)", command), (
            f"rosdep install должен продолжать при ошибках флага -r: {command}"
        )
        assert re.search(r"(?:^|\s)-y(?:\s|$)", command), (
            f"rosdep install должен иметь флаг -y: {command}"
        )
        assert re.search(r"--rosdistro(?:=|\s+)jazzy\b", command), (
            f"rosdep install должен явно указывать --rosdistro jazzy: {command}"
        )
        assert any(update < index for update in update_indexes), (
            "rosdep install выполняется до rosdep update"
        )
        assert any(export < index for export in export_indexes), (
            "Перед rosdep install не экспортируется PIP_BREAK_SYSTEM_PACKAGES=1"
        )
        assert any(preinstall < index for preinstall in preinstall_indexes), (
            "root pip preinstall fastapi/starlette/fastmcp должен выполняться "
            "до rosdep install"
        )
    assert preinstall_indexes and install_indexes
    assert min(preinstall_indexes) < min(install_indexes)

    top_level_lines = [
        line for line in text.splitlines() if not line.startswith((" ", "\t"))
    ]
    assert any(
        line.startswith("if ")
        and "rosdep.yaml" in line
        and "sources.list.d" not in line
        for line in top_level_lines
    ), "Регистрация локального rosdep.yaml должна выполняться вне ветки установки ROS"
    assert any("50-kuka-local.list" in line for line in text.splitlines()), (
        "setup_ros.sh не регистрирует локальный rosdep.yaml"
    )
    assert any(
        line.startswith("if ") and "20-default.list" in line
        for line in top_level_lines
    ), "rosdep init должен выполняться вне ветки установки ROS с проверкой идемпотентности"
    assert any(
        re.match(r"^rosdep\s+update\b", line) for line in top_level_lines
    ), "rosdep update должен выполняться вне ветки установки ROS"


def test_setup_ros_creates_release_mixin_idempotently() -> None:
    """setup_ros.sh создаёт release.mixin для colcon build --mixin release."""
    assert SETUP_ROS_SCRIPT.is_file(), f"Нет скрипта подготовки ROS: {SETUP_ROS_SCRIPT}"
    text = SETUP_ROS_SCRIPT.read_text(encoding="utf-8")
    assert ".colcon/mixin/default" in text, (
        "setup_ros.sh должен использовать каталог миксинов colcon по умолчанию"
    )
    assert re.search(r"if \[\[\s*!\s*-f\s+[^\]]*release\.mixin\"?\s*\]\]", text), (
        "Создание release.mixin должно быть идемпотентным (проверка наличия файла)"
    )
    assert re.search(r"mkdir\s+-p\s+\"?\$\{?MIXIN_DIR\}?\"?", text), (
        "setup_ros.sh не создаёт каталог миксинов colcon"
    )
    assert "-DCMAKE_BUILD_TYPE=Release" in text, (
        "release.mixin должен задавать CMAKE_BUILD_TYPE=Release"
    )
    assert "release.mixin" in text, "setup_ros.sh не создаёт release.mixin"


def test_workflow_checks_restore_executable_bits_after_download() -> None:
    """После download-artifact в checks восстанавливаются права на запуск."""
    for path in (GITHUB_WORKFLOW, GITVERSE_WORKFLOW):
        workflow = _load_workflow(path)
        jobs = workflow.get("jobs")
        assert isinstance(jobs, dict), f"Нет заданий в {path}"
        checks = jobs.get("checks")
        assert isinstance(checks, dict), f"Нет задания checks в {path}"
        steps = checks.get("steps")
        assert isinstance(steps, list), f"Нет шагов checks в {path}"
        download_indexes = [
            index
            for index, step in enumerate(steps)
            if isinstance(step, dict)
            and str(step.get("uses", "")).startswith(
                "actions/download-artifact@"
            )
            and str((step.get("with") or {}).get("path", "")) == "install"
        ]
        assert download_indexes, (
            f"Job checks в {path} не скачивает собранный workspace в install"
        )
        check_index = next(
            (
                index
                for index, step in enumerate(steps)
                if isinstance(step, dict)
                and "scripts/ci/check.py" in str(step.get("run", ""))
            ),
            None,
        )
        assert check_index is not None, f"Job checks в {path} не запускает check.py"
        restore_found = False
        for step in steps[download_indexes[-1] + 1 : check_index]:
            if not isinstance(step, dict):
                continue
            run = str(step.get("run", ""))
            if (
                re.search(r"\bfind\s+install\b", run)
                and re.search(r"chmod\s+(?:[augo]*\+[a-zA-Z]*x)", run)
                and "lib/iiwa_" in run
            ):
                restore_found = True
                break
        assert restore_found, (
            f"Job checks в {path} не восстанавливает executable-биты "
            "скачанного workspace после download-artifact"
        )


def test_manifests_declare_moveit_stomp_planner() -> None:
    """Манифесты объявляют moveit_planners_stomp для STOMP-плагина MoveIt."""
    manifests = sorted((REPO / "src").glob("*/package.xml"))
    assert manifests, "Не найдены package.xml пакетов"
    declared: dict[str, set[str]] = {}
    for manifest in manifests:
        root = ET.parse(manifest).getroot()
        deps = {
            node.text.strip()
            for tag in ("depend", "build_depend", "exec_depend")
            for node in root.findall(tag)
            if node.text
        }
        declared[root.findtext("name", manifest.parent.name)] = deps
        if "moveit_planners_chomp" in deps:
            assert "moveit_planners_stomp" in deps, (
                f"В {manifest} объявлен moveit_planners_chomp, но нет "
                "moveit_planners_stomp: STOMP-плагин пропадёт на чистом runner"
            )
    assert "moveit_planners_stomp" in declared.get("iiwa_config", set()), (
        "iiwa_config/package.xml должен объявлять moveit_planners_stomp"
    )
    assert "moveit_planners_stomp" in declared.get("iiwa_planning", set()), (
        "iiwa_planning/package.xml должен объявлять moveit_planners_stomp"
    )


def test_setup_ros_installs_check_python_dependencies_globally() -> None:
    """Проверочные pip-зависимости ставятся в системный Python от root."""
    assert SETUP_ROS_SCRIPT.is_file(), f"Нет скрипта подготовки ROS: {SETUP_ROS_SCRIPT}"
    commands = _shell_commands(SETUP_ROS_SCRIPT.read_text(encoding="utf-8"))
    expected = ("pyyaml", "pytest", "httpx", "websockets", "rich", "ruamel.yaml")
    installs = [
        command
        for command in commands
        if "pyyaml" in command
        and "ruamel.yaml" in command
        and re.search(r"\bpip3?\s+install\b", command)
    ]
    assert installs, "setup_ros.sh не устанавливает проверочные pip-пакеты"
    for command in installs:
        assert re.match(
            r"^(?:\$SUDO|sudo)\s+python3\s+-m\s+pip\s+install\b",
            command,
        ), (
            "Проверочные pip-пакеты должны ставиться в системный Python от root "
            f"через $SUDO python3 -m pip: {command}"
        )
        assert "--break-system-packages" in command, (
            f"Нет --break-system-packages в установке проверочных зависимостей: {command}"
        )
        for package in expected:
            assert package in command, (
                f"В установке проверочных зависимостей нет {package}: {command}"
            )


def test_workflow_checks_use_system_python_without_setup_python() -> None:
    """Job checks использует системный Python с apt-пакетами ROS, не setup-python."""
    for path in (GITHUB_WORKFLOW, GITVERSE_WORKFLOW):
        workflow = _load_workflow(path)
        jobs = workflow.get("jobs")
        assert isinstance(jobs, dict), f"Нет заданий в {path}"
        checks = jobs.get("checks")
        assert isinstance(checks, dict), f"Нет задания checks в {path}"
        steps = checks.get("steps")
        assert isinstance(steps, list) and steps, f"Нет шагов checks в {path}"
        uses = [
            str(step.get("uses", ""))
            for step in steps
            if isinstance(step, dict)
        ]
        setup_python = [
            item for item in uses if item.startswith("actions/setup-python@")
        ]
        assert not setup_python, (
            f"Job checks в {path} не должен использовать actions/setup-python: "
            "изолированный Python не видит apt-пакеты ROS (lark и др.)"
        )
        runs = [
            str(step.get("run", ""))
            for step in steps
            if isinstance(step, dict)
        ]
        assert any("scripts/ci/setup_ros.sh" in run for run in runs), (
            f"Job checks в {path} не подготавливает ROS 2"
        )
        assert any("scripts/ci/check.py" in run for run in runs), (
            f"Job checks в {path} не запускает scripts/ci/check.py"
        )


def test_colcon_script_enables_pip_break_system_packages_for_rosdep() -> None:
    """rosdep install в colcon.sh получает PIP_BREAK_SYSTEM_PACKAGES=1."""
    colcon_script = REPO / "scripts" / "ci" / "colcon.sh"
    assert colcon_script.is_file(), f"Нет скрипта сборки colcon: {colcon_script}"
    lines = [
        line.strip()
        for line in colcon_script.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    install_indexes = [
        index
        for index, line in enumerate(lines)
        if re.search(r"\brosdep\s+install\b", line)
    ]
    assert install_indexes, "colcon.sh не вызывает rosdep install"
    for index in install_indexes:
        install_line = lines[index]
        inline = re.search(
            r"(?:^|\s)PIP_BREAK_SYSTEM_PACKAGES=[\"']?1[\"']?\s+"
            r"(?:\S+\s+)*rosdep\s+install\b",
            install_line,
        )
        exported = any(
            re.fullmatch(
                r"export\s+PIP_BREAK_SYSTEM_PACKAGES=[\"']?1[\"']?",
                line,
            )
            for line in lines[:index]
        )
        assert inline or exported, (
            "colcon.sh вызывает rosdep install без PIP_BREAK_SYSTEM_PACKAGES=1 "
            "в окружении (нужен export или inline-присваивание до rosdep): "
            f"{install_line}"
        )


def test_intentional_failure_script_confirms_failure_with_pytest(tmp_path: Path) -> None:
    """С установленным pytest намеренно падающий тест подтверждается с кодом 0."""
    report_path = tmp_path / "intentional-failure" / "report.json"
    result = _run(
        [
            sys.executable,
            str(REPO / "scripts" / "ci" / "intentional_failure.py"),
            "--report",
            str(report_path),
        ],
        timeout=120.0,
    )
    assert result.returncode == 0, (
        f"Скрипт намеренного отказа не подтвердил сбой:\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report.get("expected_failure_confirmed") is True, report
    assert report.get("junit_failure") is True, report
    assert report.get("returncode") != 0, report


def test_events_fork_mandatory_failure_and_stale_sha_block_publication(
    tmp_path: Path,
    registry_pair: tuple[Registry, Registry],
    tiny_build: dict[str, Any],
    git_remote: dict[str, Any],
    other_git_remote: dict[str, Any],
) -> None:
    """Форк, PR, сбой обязательной проверки, GitVerse и устаревший SHA не публикуют."""
    revision = git_remote["revision"]
    common = [
        "--revision",
        revision,
        "--version",
        VERSION,
        "--owner",
        "Daniel-Robotic",
    ]

    fork_pr = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "pull_request",
        "--ref",
        "refs/pull/7/merge",
        *common,
        "--is-fork",
    )
    assert fork_pr["trusted"] is False
    assert fork_pr["publish_allowed"] is False
    assert fork_pr["is_fork"] is True
    assert fork_pr["verification_only"] is False
    assert all(not _tags_for_plan(fork_pr, name) for name in ("lwc", "lwc-gazebo"))
    assert CYRILLIC.search(str(fork_pr.get("blocked_reason", ""))), fork_pr

    same_repo_pr = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "pull_request",
        "--ref",
        "refs/heads/dev",
        *common,
    )
    assert same_repo_pr["publish_allowed"] is False
    assert all(not _tags_for_plan(same_repo_pr, name) for name in ("lwc", "lwc-gazebo"))

    failed_check = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/heads/master",
        *common,
        "--mandatory-failed",
    )
    assert failed_check["publish_allowed"] is False
    assert failed_check["mandatory_checks_passed"] is False
    assert all(not _tags_for_plan(failed_check, name) for name in ("lwc", "lwc-gazebo"))

    fork_repo_push = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/heads/master",
        *common,
        "--repository-fork",
    )
    assert fork_repo_push["trusted"] is False
    assert fork_repo_push["publish_allowed"] is False
    assert all(not _tags_for_plan(fork_repo_push, name) for name in ("lwc", "lwc-gazebo"))

    gitverse = _plan(
        tmp_path,
        "--platform",
        "gitverse",
        "--event",
        "push",
        "--ref",
        "refs/heads/master",
        *common,
    )
    assert gitverse["verification_only"] is True
    assert gitverse["publish_allowed"] is False
    assert all(not _tags_for_plan(gitverse, name) for name in ("lwc", "lwc-gazebo"))

    primary, secondary = registry_pair
    status_file = tmp_path / "events-status.json"
    metadata = tiny_build["metadata"]

    fork_attempt = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            metadata=metadata,
            status_file=status_file,
            remote=git_remote["bare"],
            ref="refs/heads/master",
            revision=revision,
            event="pull_request",
            extra=["--is-fork"],
        )
    )
    assert fork_attempt.returncode != 0, (
        "Публикация для запроса из форка не была отклонена"
    )
    assert CYRILLIC.search(fork_attempt.stdout + fork_attempt.stderr), (
        fork_attempt.stdout + fork_attempt.stderr
    )
    assert primary.utils_tags("test/lwc") == [], (
        "Запрос из форка выпустил рабочие теги в первом реестре"
    )
    assert secondary.utils_tags("test/lightweight-cobot") == []

    failed_attempt = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            metadata=metadata,
            status_file=status_file,
            remote=git_remote["bare"],
            ref="refs/heads/master",
            revision=revision,
            extra=["--mandatory-failed"],
        )
    )
    assert failed_attempt.returncode != 0, (
        "Публикация после сбоя обязательной проверки не была отклонена"
    )
    assert primary.utils_tags("test/lwc") == [], (
        "Сбой обязательной проверки выпустил новые рабочие теги"
    )
    assert secondary.utils_tags("test/lightweight-cobot") == []

    stale_attempt = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            metadata=metadata,
            status_file=status_file,
            remote=other_git_remote["bare"],
            ref="refs/heads/master",
            revision=revision,
        )
    )
    assert stale_attempt.returncode != 0, (
        "Устаревшая публикация по несовпадающей ревизии SHA не была отклонена"
    )
    stale_output = stale_attempt.stdout + stale_attempt.stderr
    assert CYRILLIC.search(stale_output), stale_output
    assert primary.utils_tags("test/lwc") == [], (
        "Устаревшая публикация успела выпустить теги"
    )
    assert secondary.utils_tags("test/lightweight-cobot") == []


# ---------------------------------------------------------------------------
# «Метки» и сборка без публикации
# ---------------------------------------------------------------------------


def test_build_builds_both_images_without_publication(tiny_build: dict[str, Any]) -> None:
    """Общий скрипт собирает оба образа с метками ревизии/версии и не публикует их."""
    data = tiny_build["data"]
    assert data.get("schema") == "build-metadata-v1", data
    assert data.get("revision") == tiny_build["revision"]
    assert data.get("version") == VERSION
    assert data.get("build_type") == "release"
    images = {str(item["name"]): item for item in data.get("images", [])}
    assert set(images) == {"lwc", "lwc-gazebo"}, images
    for name, item in images.items():
        archive = tiny_build["output_dir"] / str(item["archive"])
        assert archive.is_file() and archive.stat().st_size > 0, (
            f"Нет архива собранного образа {name}: {archive}"
        )
        local_ref = str(item["local_ref"])
        inspect = _run(
            ["docker", "image", "inspect", "--format", "{{json .Config.Labels}}", local_ref],
            timeout=30.0,
        )
        assert inspect.returncode == 0, inspect.stderr
        labels = json.loads(inspect.stdout.strip())
        assert labels.get("org.opencontainers.image.revision") == data["revision"]
        assert labels.get("org.opencontainers.image.version") == VERSION


def test_labels_distinguish_stable_dev_and_release_tags(tmp_path: Path, git_remote: dict[str, Any]) -> None:
    """Метки различают jazzy/jazzy-gazebo, -dev, vX.Y.Z и sha-<коммит>-gazebo."""
    revision = git_remote["revision"]
    common = [
        "--revision",
        revision,
        "--version",
        VERSION,
        "--owner",
        "Daniel-Robotic",
    ]

    dev = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/heads/dev",
        *common,
    )
    assert dev["publish_allowed"] is True, dev
    assert _tags_for_plan(dev, "lwc") == _event_tags(revision, "dev")["lwc"]
    assert _tags_for_plan(dev, "lwc-gazebo") == _event_tags(revision, "dev")["lwc-gazebo"]
    assert "jazzy" not in _tags_for_plan(dev, "lwc")
    assert "jazzy-gazebo" not in _tags_for_plan(dev, "lwc-gazebo")

    master = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/heads/master",
        *common,
    )
    assert master["publish_allowed"] is True, master
    assert _tags_for_plan(master, "lwc") == _event_tags(revision, "master")["lwc"]
    assert _tags_for_plan(master, "lwc-gazebo") == _event_tags(revision, "master")["lwc-gazebo"]

    release = _plan(
        tmp_path,
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/tags/v1.2.3",
        *common,
    )
    assert release["publish_allowed"] is True, release
    assert release["kind"] == "release"
    assert _tags_for_plan(release, "lwc") == _event_tags(revision, "release")["lwc"]
    assert _tags_for_plan(release, "lwc-gazebo") == _event_tags(revision, "release")["lwc-gazebo"]

    registries = release.get("registries") or {}
    assert registries.get("dockerhub") == HUB_REPO, registries
    assert registries.get("ghcr") == GHCR_REPO, registries


def test_registry_repositories_are_normalized_to_lowercase(tmp_path: Path) -> None:
    """Owner и пользовательские репозитории приводятся к нижнему регистру OCI."""
    common = [
        "--platform",
        "github",
        "--event",
        "push",
        "--ref",
        "refs/heads/dev",
        "--revision",
        "a" * 40,
        "--version",
        VERSION,
    ]
    owner_plan = _plan(
        tmp_path,
        *common,
        "--owner",
        "Daniel-Robotic",
    )
    assert owner_plan["registries"] == {
        "dockerhub": HUB_REPO,
        "ghcr": "ghcr.io/daniel-robotic/lightweight-cobot",
    }, owner_plan["registries"]

    custom_plan = _plan(
        tmp_path,
        *common,
        "--owner",
        "Daniel-Robotic",
        "--dockerhub-repo",
        "EvilFisru/LWC",
        "--ghcr-repo",
        "GHCR.IO/Daniel-Robotic/Lightweight-Cobot",
    )
    assert custom_plan["registries"] == {
        "dockerhub": "evilfisru/lwc",
        "ghcr": "ghcr.io/daniel-robotic/lightweight-cobot",
    }, custom_plan["registries"]


# ---------------------------------------------------------------------------
# «Метки»: реальная публикация в тестовом пространстве и локальный registry
# ---------------------------------------------------------------------------


def test_verified_release_publishes_same_digest_to_both_registries(
    tmp_path: Path,
    registry_pair: tuple[Registry, Registry],
    tiny_build: dict[str, Any],
    git_remote: dict[str, Any],
) -> None:
    """Релиз GitHub: одинаковый digest в обоих реестрах, GitVerse ничего не пишет."""
    revision = git_remote["revision"]
    primary, secondary = registry_pair
    status_file = tmp_path / "publication" / "status.json"

    gitverse_attempt = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            metadata=tiny_build["metadata"],
            status_file=tmp_path / "gitverse-status.json",
            remote=git_remote["bare"],
            ref="refs/tags/v1.2.3",
            revision=revision,
            platform="gitverse",
        )
    )
    assert gitverse_attempt.returncode != 0, (
        "GitVerse не должен ничего публиковать или перезаписывать"
    )
    assert CYRILLIC.search(gitverse_attempt.stdout + gitverse_attempt.stderr)
    assert primary.utils_tags("test/lwc") == []
    assert secondary.utils_tags("test/lightweight-cobot") == []

    published = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            metadata=tiny_build["metadata"],
            status_file=status_file,
            remote=git_remote["bare"],
            ref="refs/tags/v1.2.3",
            revision=revision,
        ),
        timeout=180.0,
    )
    assert published.returncode == 0, (
        "Публикация проверенного релиза завершилась ошибкой.\n"
        f"stdout:\n{published.stdout[-4000:]}\nstderr:\n{published.stderr[-4000:]}"
    )
    status = json.loads(status_file.read_text(encoding="utf-8"))
    assert status.get("complete") is True, status
    assert status.get("incomplete") is False, status
    assert status.get("release_success") is True, status
    assert status.get("marker") == "PUBLICATION_COMPLETE", status
    assert (status_file.parent / "PUBLICATION_COMPLETE").is_file()
    assert not (status_file.parent / "PUBLICATION_INCOMPLETE").exists()

    expected = _event_tags(revision, "release")
    all_tags = sorted(expected["lwc"] | expected["lwc-gazebo"])
    assert primary.utils_tags("test/lwc") == all_tags
    assert secondary.utils_tags("test/lightweight-cobot") == all_tags

    status_images = status.get("images")
    assert isinstance(status_images, dict), status
    digests: dict[str, str] = {}
    for name in ("lwc", "lwc-gazebo"):
        image_status = status_images.get(name)
        assert isinstance(image_status, dict), status_images
        digest = str(image_status.get("digest", ""))
        assert digest.startswith("sha256:"), image_status
        digests[name] = digest
        for tag in sorted(expected[name]):
            first_digest = primary.digest("test/lwc", tag)
            second_digest = secondary.digest("test/lightweight-cobot", tag)
            assert first_digest == digest, (
                f"Digest {name}:{tag} в первом реестре не совпал с исходным: "
                f"{first_digest} != {digest}"
            )
            assert second_digest == digest, (
                f"Digest {name}:{tag} во втором реестре не совпал с исходным: "
                f"{second_digest} != {digest}"
            )
    assert digests["lwc"] != digests["lwc-gazebo"], (
        "Базовый и симуляционный образы должны иметь разные манифесты"
    )


def test_publish_normalizes_uppercase_registry_paths(
    tmp_path: Path,
    registry_pair: tuple[Registry, Registry],
    tiny_build: dict[str, Any],
    git_remote: dict[str, Any],
) -> None:
    """Верхний регистр в --primary/--secondary-repo не ломает OCI-ссылки."""
    revision = git_remote["revision"]
    primary, secondary = registry_pair
    status_file = tmp_path / "uppercase-status" / "status.json"
    published = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=secondary.url,
            primary_path="Test/LWC",
            secondary_path="Org/Lightweight-Cobot",
            metadata=tiny_build["metadata"],
            status_file=status_file,
            remote=git_remote["bare"],
            ref="refs/heads/dev",
            revision=revision,
        ),
        timeout=180.0,
    )
    assert published.returncode == 0, (
        "Публикация с репозиториями в верхнем регистре завершилась ошибкой.\n"
        f"stdout:\n{published.stdout[-4000:]}\nstderr:\n{published.stderr[-4000:]}"
    )
    status = json.loads(status_file.read_text(encoding="utf-8"))
    assert status.get("complete") is True, status
    assert status.get("release_success") is True, status
    assert status.get("primary_repo") == f"{primary.url}/test/lwc", status
    assert status.get("secondary_repo") == (
        f"{secondary.url}/org/lightweight-cobot"
    ), status
    expected = _event_tags(revision, "dev")
    for name in ("lwc", "lwc-gazebo"):
        digest = status["images"][name]["digest"]
        for tag in expected[name]:
            assert primary.digest("test/lwc", tag) == digest
            assert secondary.digest("org/lightweight-cobot", tag) == digest


# ---------------------------------------------------------------------------
# «Частичный отказ»
# ---------------------------------------------------------------------------


def test_partial_failure_marks_incomplete_and_resume_reuses_digest(
    tmp_path: Path,
    registry_pair: tuple[Registry, Registry],
    tiny_build: dict[str, Any],
    git_remote: dict[str, Any],
) -> None:
    """Второй реестр отказал: статус неполный, повтор без пересборки берёт digest."""
    revision = git_remote["revision"]
    primary, _secondary = registry_pair
    _secondary.stop()
    dead_port = _free_port()
    status_dir = tmp_path / "partial"
    status_file = status_dir / "status.json"

    failed = _run(
        _publish_args(
            registry_primary=primary.url,
            registry_secondary=f"127.0.0.1:{dead_port}",
            metadata=tiny_build["metadata"],
            status_file=status_file,
            remote=git_remote["bare"],
            ref="refs/heads/master",
            revision=revision,
        ),
        timeout=180.0,
    )
    assert failed.returncode != 0, "При отказе второго реестра публикация должна упасть"
    output = failed.stdout + failed.stderr
    assert CYRILLIC.search(output), output
    assert status_file.is_file(), f"Нет файла статуса публикации: {status_file}"
    status = json.loads(status_file.read_text(encoding="utf-8"))
    assert status.get("complete") is False, status
    assert status.get("incomplete") is True, status
    assert status.get("release_success") is False, status
    assert status.get("marker") == "PUBLICATION_INCOMPLETE", status
    assert status.get("errors"), "Неполная публикация должна содержать причину"
    marker = status_dir / "PUBLICATION_INCOMPLETE"
    assert marker.is_file(), "Нет явного маркера неполной публикации"
    assert not (status_dir / "PUBLICATION_COMPLETE").exists()

    expected = _event_tags(revision, "master")
    all_tags = sorted(expected["lwc"] | expected["lwc-gazebo"])
    assert primary.utils_tags("test/lwc") == all_tags

    original_digests: dict[str, str] = {}
    for name in ("lwc", "lwc-gazebo"):
        image_status = status["images"][name]
        digest = str(image_status.get("digest", ""))
        assert digest.startswith("sha256:"), image_status
        original_digests[name] = digest
        assert image_status.get("digest_original", digest) == digest
        for tag in expected[name]:
            assert primary.digest("test/lwc", tag) == digest

    # Запускаем второй реестр на прежнем адресе и запрещаем вызов docker,
    # чтобы подтвердить: повтор использует исходный digest без пересборки.
    second = _start_registry(tmp_path, port=dead_port)
    try:
        fake_bin = tmp_path / "fake-bin"
        fake_bin.mkdir()
        docker_trap = fake_bin / "docker"
        docker_trap.write_text(
            "#!/bin/sh\n"
            "echo 'docker не должен вызываться при повторе публикации' >&2\n"
            "exit 99\n",
            encoding="utf-8",
        )
        docker_trap.chmod(0o755)
        env = dict(os.environ)
        env["PATH"] = f"{fake_bin}{os.pathsep}{env.get('PATH', '')}"

        copied_dir = tmp_path / "no-archives"
        copied_dir.mkdir()
        (copied_dir / "build-metadata.json").write_text(
            json.dumps(
                {
                    "schema": "build-metadata-v1",
                    "revision": revision,
                    "version": VERSION,
                    "images": [
                        {"name": "lwc", "archive": "images/lwc.tar"},
                        {"name": "lwc-gazebo", "archive": "images/lwc-gazebo.tar"},
                    ],
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )

        resumed = _run(
            [
                sys.executable,
                str(PIPELINE),
                "publish",
                "--platform",
                "github",
                "--event",
                "push",
                "--ref",
                "refs/heads/master",
                "--revision",
                revision,
                "--version",
                VERSION,
                "--owner",
                "Daniel-Robotic",
                "--primary-repo",
                f"{primary.url}/Test/LWC",
                "--secondary-repo",
                f"{second.url}/TEST/Lightweight-Cobot",
                "--resume",
                "--status-file",
                str(status_file),
                "--remote-url",
                str(git_remote["bare"]),
                "--expected-sha",
                revision,
            ],
            env=env,
            timeout=180.0,
        )
        assert resumed.returncode == 0, (
            "Повтор публикации с исходным digest завершился ошибкой.\n"
            f"stdout:\n{resumed.stdout[-4000:]}\nstderr:\n{resumed.stderr[-4000:]}"
        )
        resumed_status = json.loads(status_file.read_text(encoding="utf-8"))
        assert resumed_status.get("complete") is True, resumed_status
        assert resumed_status.get("incomplete") is False, resumed_status
        assert resumed_status.get("release_success") is True, resumed_status
        assert resumed_status.get("marker") == "PUBLICATION_COMPLETE", resumed_status
        assert resumed_status.get("resumed") is True, resumed_status
        assert resumed_status.get("build_performed") is False, resumed_status
        assert resumed_status.get("digest_reused") is True, resumed_status
        assert resumed_status.get("primary_repo") == f"{primary.url}/test/lwc", resumed_status
        assert resumed_status.get("secondary_repo") == (
            f"{second.url}/test/lightweight-cobot"
        ), resumed_status
        assert not marker.exists(), "Маркер неполной публикации должен быть снят"
        assert (status_dir / "PUBLICATION_COMPLETE").is_file()

        for name in ("lwc", "lwc-gazebo"):
            digest = resumed_status["images"][name]["digest"]
            assert digest == original_digests[name], (
                "Повтор изменил исходный digest без пересборки"
            )
            for tag in expected[name]:
                assert primary.digest("test/lwc", tag) == original_digests[name]
                assert second.digest("test/lightweight-cobot", tag) == original_digests[name]
        assert second.utils_tags("test/lightweight-cobot") == all_tags
    finally:
        second.stop()


# ---------------------------------------------------------------------------
# CI01: независимая полнота проверок и допуск публикации
# ---------------------------------------------------------------------------


def _verification_module():
    """Импортирует проверяющий модуль scripts/ci/verification.py."""
    scripts = str(REPO / "scripts" / "ci")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    import verification  # type: ignore

    return verification


def _ci01_catalog() -> dict[str, Any]:
    """Синтетический утверждённый каталог для отрицательных проб CI01."""
    return {
        "schema": "independent-verification-catalog-v1",
        "baseline_revision": REVISION,
        "requirements": {
            "R-API": {"text": "Проверка API обязательна", "source": "CI01"},
            "R-RELEASE": {"text": "Проверка выпуска обязательна", "source": "CI01"},
        },
        "interfaces": {
            "rest": {
                "GET /api/v1/check": {
                    "source": "синтетический контракт CI01",
                    "cases": ["C-api"],
                }
            }
        },
        "legacy_pr_nodeids": ["tests/contracts/test_ci01_api.py::test_api"],
        "cases": [
            {
                "id": "C-api",
                "requirement": "R-API",
                "kind": "behavioral",
                "level": "pr",
                "family": "api",
                "nodeids": ["tests/contracts/test_ci01_api.py::test_api"],
                "source": "синтетический контракт CI01",
                "input": "Вызов API",
                "expectation": "Ответ 200",
                "tolerance": "Точное совпадение",
                "defect": "Удалить маршрут API",
                "observation": "JSON-план и JUnit",
                "cleanup": "Временный каталог",
            },
            {
                "id": "C-release",
                "requirement": "R-RELEASE",
                "kind": "integration",
                "level": "full",
                "family": "release",
                "nodeids": ["tests/contracts/test_ci01_release.py::test_release"],
                "source": "синтетический контракт CI01",
                "input": "Сценарий выпуска",
                "expectation": "Публикация только после полного плана",
                "tolerance": "Точный SHA и digest",
                "defect": "Убрать проверку выпуска",
                "observation": "JSON-план и итоговый отчёт",
                "cleanup": "Временный каталог",
            },
        ],
    }


def _ci01_valid_result(
    verification: Any,
    plan: dict[str, Any],
    part: dict[str, Any],
    *,
    run_id: str = "ci01-run",
    attempt: int = 1,
) -> dict[str, Any]:
    """Строит положительный результат части для синтетического плана."""
    nodeids = list(part["nodeids"])
    reports = []
    for nodeid in nodeids:
        for when in ("setup", "call", "teardown"):
            reports.append(
                {
                    "nodeid": nodeid,
                    "when": when,
                    "outcome": "passed",
                    "duration": 0.01,
                    "skipped": False,
                    "wasxfail": False,
                    "xfail": False,
                    "longrepr": "",
                }
            )
    return {
        "schema": "verification-part-result-v1",
        "part_id": part["part_id"],
        "plan_checksum": plan["plan_checksum"],
        "sha": plan["sha"],
        "run_id": run_id,
        "attempt": attempt,
        "seed": "1214",
        "part_checksum": part["checksum"],
        "nodeids": nodeids,
        "returncode": 0,
        "cancelled": False,
        "stages": {"collected": nodeids, "reports": reports, "exitstatus": 0},
        "junit": {
            "exists": True,
            "path": "junit.xml",
            "tests": [
                {
                    "nodeid": nodeid,
                    "name": nodeid.split("::", 1)[1],
                    "classname": nodeid.split("::", 1)[0][:-3].replace("/", "."),
                    "status": "passed",
                    "message": "",
                    "time": 0.01,
                }
                for nodeid in nodeids
            ],
            "counts": {
                "total": len(nodeids),
                "passed": len(nodeids),
                "failure": 0,
                "error": 0,
                "skipped": 0,
            },
        },
    }


def test_ci01_old_quality_misses_api_suite_removal_and_new_check_rejects_it(
    tmp_path: Path,
) -> None:
    """Старый quality.py проходит после удаления api из SUITES, новый контроль — нет."""
    project = tmp_path / "old-control"
    shutil.copytree(REPO / "scripts" / "ci", project / "scripts" / "ci")
    shutil.copytree(REPO / ".github", project / ".github")
    shutil.copytree(REPO / ".gitverse", project / ".gitverse")
    check_copy = project / "scripts" / "ci" / "check.py"
    text = check_copy.read_text(encoding="utf-8")
    altered = re.sub(
        r'    "api": \[\s*"tests/contracts/test_robot_api\.py",\s*'
        r'"tests/contracts/test_scene_objects\.py",?\s*\],\n',
        "",
        text,
        flags=re.S,
    )
    assert altered != text, "В стенде не удалось удалить набор api из check.py"
    check_copy.write_text(altered, encoding="utf-8")
    old_result = subprocess.run(
        [sys.executable, str(project / "scripts" / "ci" / "quality.py")],
        cwd=str(project),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=120,
    )
    assert old_result.returncode == 0, (
        "Старый контроль неожиданно отклонил удаление api из матрицы:\n"
        f"{old_result.stdout}\n{old_result.stderr}"
    )

    verification = _verification_module()
    catalog = _ci01_catalog()
    collected = sorted(
        nodeid for case in catalog["cases"] for nodeid in case["nodeids"]
    )
    assert verification.validate_catalog_coverage(
        REPO, catalog, collected, check_interfaces=False
    ) == []
    plan = verification.make_plan(
        catalog,
        collected,
        level="full",
        sha=REVISION,
        parts=2,
        run_id="ci01-run",
    )
    assert verification.validate_plan(plan, expected_sha=REVISION, catalog=catalog) == []
    # Одновременно убрать API-тест из плана, сохранив утверждённый каталог.
    tampered = copy.deepcopy(plan)
    api_node = "tests/contracts/test_ci01_api.py::test_api"
    for part in tampered["parts"]:
        part["nodeids"] = [item for item in part["nodeids"] if item != api_node]
        part["case_ids"] = [item for item in part["case_ids"] if item != "C-api"]
        part["checksum"] = verification.sha256_text(
            verification.canonical_json(
                {k: v for k, v in part.items() if k != "checksum"}
            )
        )
    tampered["required_nodeids"] = [item for item in tampered["required_nodeids"] if item != api_node]
    tampered["plan_checksum"] = verification.sha256_plan(tampered)
    issues = verification.validate_plan(
        tampered, expected_sha=REVISION, catalog=catalog
    )
    assert any(api_node in issue for issue in issues), issues
    # И удалить api из коллекции: каталог больше не покрывает требуемый набор.
    missing_api = verification.validate_catalog_coverage(
        REPO,
        catalog,
        [item for item in collected if item != api_node],
        check_interfaces=False,
    )
    assert any(api_node in issue for issue in missing_api), missing_api


def test_ci01_plan_results_aggregation_and_publication_gate(tmp_path: Path) -> None:
    """CI01: все виды недостачи отклоняются, полный положительный контроль разрешает имитацию."""
    verification = _verification_module()
    catalog = _ci01_catalog()
    nodeids = sorted(
        nodeid for case in catalog["cases"] for nodeid in case["nodeids"]
    )
    plan = verification.make_plan(
        catalog,
        nodeids,
        level="full",
        sha=REVISION,
        parts=2,
        run_id="ci01-run",
    )
    assert verification.validate_plan(plan, expected_sha=REVISION, catalog=catalog) == []
    results = [
        _ci01_valid_result(verification, plan, part) for part in plan["parts"]
    ]
    positive = verification.aggregate_results(
        plan,
        results,
        expected_sha=REVISION,
        expected_run_id="ci01-run",
        expected_attempt=1,
        catalog=catalog,
    )
    assert positive["ok"] is True and positive["issues"] == [], positive
    allowed, reason = verification.publication_gate(
        positive,
        platform="github",
        event="push",
        ref="refs/heads/dev",
        sha=REVISION,
        expected_sha=REVISION,
    )
    assert allowed is True, reason
    for kwargs in (
        {"platform": "gitverse", "event": "push", "ref": "refs/heads/dev"},
        {"platform": "github", "event": "pull_request", "ref": "refs/pull/1/merge"},
        {"platform": "github", "event": "push", "ref": "refs/heads/feature"},
        {"platform": "github", "event": "push", "ref": "refs/heads/dev", "sha": "b" * 40},
    ):
        params = {
            "platform": kwargs.get("platform", "github"),
            "event": kwargs.get("event", "push"),
            "ref": kwargs.get("ref", "refs/heads/dev"),
            "sha": kwargs.get("sha", REVISION),
            "expected_sha": REVISION,
        }
        blocked, _ = verification.publication_gate(positive, **params)
        assert blocked is False, params

    def issues_for(modified_plan: dict[str, Any], modified_results: list[dict[str, Any]]) -> list[str]:
        report = verification.aggregate_results(
            modified_plan,
            modified_results,
            expected_sha=REVISION,
            expected_run_id="ci01-run",
            expected_attempt=1,
            catalog=catalog,
        )
        assert report["ok"] is False, report
        return report["issues"]

    # Пустой JUnit.
    broken = copy.deepcopy(results)
    broken[0]["junit"] = {
        "exists": True,
        "path": "junit.xml",
        "tests": [],
        "counts": {"total": 0, "passed": 0, "failure": 0, "error": 0, "skipped": 0},
    }
    assert any("JUnit" in item for item in issues_for(plan, broken))
    # Потеряна часть.
    assert any("Отсутствует результат части" in item for item in issues_for(plan, results[:1]))
    # Подмена SHA и попытки.
    broken = copy.deepcopy(results)
    broken[0]["sha"] = "c" * 40
    assert any("SHA" in item for item in issues_for(plan, broken))
    broken = copy.deepcopy(results)
    broken[0]["attempt"] = 2
    assert any("попытк" in item for item in issues_for(plan, broken))
    # Skip, xfail, ошибка teardown, отмена.
    for mutation, marker in (
        ("skipped", "skipped"),
        ("wasxfail", "xfail"),
        ("failed", "teardown"),
    ):
        broken = copy.deepcopy(results)
        report_entry = next(
            item
            for item in broken[0]["stages"]["reports"]
            if item["when"] == ("teardown" if mutation == "failed" else "call")
        )
        if mutation == "skipped":
            report_entry["outcome"] = "skipped"
            report_entry["skipped"] = True
        elif mutation == "wasxfail":
            report_entry["wasxfail"] = True
            report_entry["outcome"] = "skipped"
        else:
            report_entry["outcome"] = "failed"
        problems = issues_for(plan, broken)
        assert problems, marker
    broken = copy.deepcopy(results)
    broken[0]["cancelled"] = True
    assert any("отмен" in item.lower() for item in issues_for(plan, broken))
    # Замена одного ID соседним при том же количестве.
    tampered = copy.deepcopy(plan)
    first_part = tampered["parts"][0]
    if len(first_part["nodeids"]) >= 2:
        first_part["nodeids"][0] = first_part["nodeids"][1]
    else:
        first_part["nodeids"] = tampered["parts"][1]["nodeids"][:1]
    first_part["checksum"] = verification.sha256_text(
        verification.canonical_json(
            {k: v for k, v in first_part.items() if k != "checksum"}
        )
    )
    tampered["plan_checksum"] = verification.sha256_plan(tampered)
    assert verification.validate_plan(tampered, expected_sha=REVISION) != []
    # Лишний несопоставленный тест в коллекции.
    extra = verification.validate_catalog_coverage(
        REPO,
        catalog,
        nodeids + ["tests/contracts/test_ci01_extra.py::test_extra"],
        check_interfaces=False,
    )
    assert any("отсутствует в каталоге" in item for item in extra), extra


def test_ci01_common_aggregator_works_for_both_platforms() -> None:
    """Один план и агрегатор принимают полный отчёт GitHub и GitVerse."""
    verification = _verification_module()
    catalog = _ci01_catalog()
    nodeids = sorted(
        nodeid for case in catalog["cases"] for nodeid in case["nodeids"]
    )
    for platform in ("github", "gitverse"):
        plan = verification.make_plan(
            catalog,
            nodeids,
            level="full",
            sha=REVISION,
            parts=1,
            run_id=f"ci01-{platform}",
            platform=platform,
        )
        results = [
            _ci01_valid_result(
                verification,
                plan,
                plan["parts"][0],
                run_id=f"ci01-{platform}",
            )
        ]
        report = verification.aggregate_results(
            plan,
            results,
            expected_sha=REVISION,
            expected_run_id=f"ci01-{platform}",
            expected_attempt=1,
            catalog=catalog,
        )
        assert report["ok"] is True, (platform, report)
        assert report["platform"] == platform, report


def test_ci01_nonzero_code_propagates_through_check_and_cobot_test(
    tmp_path: Path,
) -> None:
    """Ненулевой код падающей проверки доходит через check.py и cobot test."""
    project = tmp_path / "project"
    shutil.copytree(REPO / "scripts" / "ci", project / "scripts" / "ci")
    tests_dir = project / "tests"
    tests_dir.mkdir(parents=True)
    (tests_dir / "test_fail_ci01.py").write_text(
        "def test_fail_ci01():\n    assert False, 'намеренный отказ CI01'\n",
        encoding="utf-8",
    )
    check_copy = project / "scripts" / "ci" / "check.py"
    text = check_copy.read_text(encoding="utf-8")
    altered, count = re.subn(
        r"SUITES: Dict\[str, List\[str\]\] = \{.*?\n\}\n",
        "SUITES: Dict[str, List[str]] = {\n"
        '    "failing": ["tests/test_fail_ci01.py::test_fail_ci01"],\n'
        "}\n",
        text,
        count=1,
        flags=re.S,
    )
    assert count == 1, "Не удалось подменить SUITES в копии check.py"
    check_copy.write_text(altered, encoding="utf-8")
    check_result = subprocess.run(
        [
            sys.executable,
            str(check_copy),
            "--suite",
            "failing",
            "--artifacts",
            str(tmp_path / "check-artifacts"),
        ],
        cwd=str(project),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=120,
    )
    assert check_result.returncode != 0, (
        "check.py вернул ненулевой результат как успешный:\n"
        f"{check_result.stdout}\n{check_result.stderr}"
    )
    assert "завершился с кодом" in check_result.stderr, check_result.stderr

    failing_test = tmp_path / "test_fail_cobot_test.py"
    failing_test.write_text(
        "def test_fail_cobot_test():\n    assert False, 'намеренный отказ cobot test'\n",
        encoding="utf-8",
    )
    env = dict(os.environ)
    env["COBOT_STATE_DIR"] = str(tmp_path / "cobot-state")
    artifacts = tmp_path / "cobot-artifacts"
    cobot_result = subprocess.run(
        [
            sys.executable,
            "-m",
            "cobot.cli",
            "test",
            "--artifacts",
            str(artifacts),
            f"{failing_test}::test_fail_cobot_test",
        ],
        cwd=str(REPO),
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=180,
    )
    assert cobot_result.returncode != 0, (
        "cobot test вернул ненулевой результат как успешный:\n"
        f"{cobot_result.stdout}\n{cobot_result.stderr}"
    )
    reports = sorted(artifacts.rglob("report.json"))
    assert reports, f"cobot test не сохранил report.json в {artifacts}"
    report = json.loads(reports[-1].read_text(encoding="utf-8"))
    assert report["returncode"] != 0 and report["success"] is False, report
