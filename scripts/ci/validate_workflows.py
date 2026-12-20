#!/usr/bin/env python3
"""Проверка синтаксиса и контракта workflow GitHub Actions и GitVerse.

Проверяются YAML, баланс выражений ``${{ ... }}``, события запроса на
слияние, push dev/master и релизных тегов, наличие checkout, Docker и загрузки
артефактов, а также изоляция секретов публикации и отсутствие публикации в
адаптере GitVerse. Это статическая проверка; реальный исполнитель площадки
подтверждается отдельно.
"""

from __future__ import annotations

import fnmatch
import re
import sys
from pathlib import Path
from typing import Any, Dict, List


PROJECT_ROOT = Path(__file__).resolve().parents[2]
WORKFLOWS = [
    PROJECT_ROOT / ".github" / "workflows" / "docs.yml",
    PROJECT_ROOT / ".github" / "workflows" / "release.yml",
    PROJECT_ROOT / ".gitverse" / "workflows" / "ci.yml",
]
RELEASE_GITHUB = PROJECT_ROOT / ".github" / "workflows" / "release.yml"
RELEASE_GITVERSE = PROJECT_ROOT / ".gitverse" / "workflows" / "ci.yml"
HUB_REPO = "evilfisru/lwc"
RUNNER_IMAGE = "ubuntu-24.04"

try:
    import yaml
except ImportError as exc:  # pragma: no cover - диагностика окружения
    print(f"Ошибка: не установлен PyYAML ({exc}).", file=sys.stderr)
    raise SystemExit(1)


class WorkflowLoader(yaml.SafeLoader):
    """Загрузчик YAML, сохраняющий ключ on и логические значения true/false."""


def _construct_bool(loader: WorkflowLoader, node: yaml.Node) -> Any:
    value = loader.construct_scalar(node)
    if value in ("on", "off", "yes", "no"):
        return value
    return value in ("true", "True", "TRUE", "1")


WorkflowLoader.add_constructor("tag:yaml.org,2002:bool", _construct_bool)


class ValidationError(RuntimeError):
    """Ошибка синтаксиса или контракта workflow."""


def _load(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        raise ValidationError(f"Не найден файл workflow: {path}")
    text = path.read_text(encoding="utf-8")
    try:
        data = yaml.load(text, Loader=WorkflowLoader)
    except yaml.YAMLError as exc:
        raise ValidationError(f"Ошибка YAML в {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValidationError(f"Workflow {path} должен быть YAML-объектом.")
    if "name" not in data or not isinstance(data.get("name"), str):
        raise ValidationError(f"В workflow {path} не задано имя.")
    if "on" not in data:
        raise ValidationError(f"В workflow {path} не заданы события on.")
    jobs = data.get("jobs")
    if not isinstance(jobs, dict) or not jobs:
        raise ValidationError(f"В workflow {path} нет заданий jobs.")
    return data


def _strings(node: Any) -> List[str]:
    found: List[str] = []
    if isinstance(node, str):
        found.append(node)
    elif isinstance(node, dict):
        for value in node.values():
            found.extend(_strings(value))
    elif isinstance(node, list):
        for item in node:
            found.extend(_strings(item))
    return found


def _secret_refs(node: Any) -> List[str]:
    return [item for item in _strings(node) if "secrets." in item]


def _validate_expressions(path: Path, workflow: Dict[str, Any]) -> int:
    checked = 0
    for text in _strings(workflow):
        if "${{" not in text:
            continue
        if text.count("${{") != text.count("}}"):
            raise ValidationError(
                f"Несбалансированные выражения ${{{{ }}}} в {path}: {text}"
            )
        for match in re.finditer(r"\$\{\{(.*?)\}\}", text, re.S):
            checked += 1
            body = match.group(1).strip()
            if not body:
                raise ValidationError(f"Пустое выражение в {path}")
            if body.count("(") != body.count(")"):
                raise ValidationError(
                    f"Несбалансированные скобки выражения в {path}: {body}"
                )
            if body.count("'") % 2 != 0:
                raise ValidationError(
                    f"Несбалансированные кавычки выражения в {path}: {body}"
                )
            if body.count("[") != body.count("]"):
                raise ValidationError(
                    f"Несбалансированные квадратные скобки в {path}: {body}"
                )
            if "&&" in body and body.rstrip().endswith("&&"):
                raise ValidationError(
                    f"Незавершённое логическое выражение в {path}: {body}"
                )
            if "||" in body and body.rstrip().endswith("||"):
                raise ValidationError(
                    f"Незавершённое логическое выражение в {path}: {body}"
                )
    return checked


def _validate_runner(path: Path, job_name: str, job: Dict[str, Any]) -> None:
    runs_on = job.get("runs-on")
    if isinstance(runs_on, str):
        labels = [runs_on]
    elif isinstance(runs_on, list):
        labels = [str(item) for item in runs_on]
    else:
        labels = []
    if not labels:
        raise ValidationError(
            f"В задании {job_name} ({path}) не задан runs-on."
        )
    for label in labels:
        if label != RUNNER_IMAGE:
            raise ValidationError(
                f"В задании {job_name} ({path}) runs-on должен быть "
                f"закреплён за {RUNNER_IMAGE}, а не {label!r}: "
                "ubuntu-latest может указывать на неподдерживаемую ROS 2 Jazzy версию."
            )


def _intentional_failure_installs_pytest(path: Path, workflow: Dict[str, Any]) -> None:
    jobs = workflow.get("jobs")
    if not isinstance(jobs, dict):
        return
    job = jobs.get("intentional-failure")
    if not isinstance(job, dict):
        raise ValidationError(f"В {path} нет задания intentional-failure.")
    steps = [step for step in (job.get("steps") or []) if isinstance(step, dict)]
    script_index = None
    for index, step in enumerate(steps):
        if "scripts/ci/intentional_failure.py" in str(step.get("run", "")):
            script_index = index
            break
    if script_index is None:
        raise ValidationError(
            f"В {path} задание intentional-failure не запускает "
            "scripts/ci/intentional_failure.py."
        )
    for step in steps[:script_index]:
        tokens = str(step.get("run", "")).split()
        has_pip = any("pip" in token for token in tokens)
        has_install = any(token in ("install", "--upgrade") for token in tokens)
        has_pytest = any(token == "pytest" or token.startswith("pytest=") for token in tokens)
        if has_pip and has_install and has_pytest:
            return
    raise ValidationError(
        f"В {path} задание intentional-failure должно устанавливать pytest "
        "до запуска scripts/ci/intentional_failure.py: без pytest скрипт "
        "падает без JUnit failure."
    )


def _validate_checks_use_system_python(path: Path, workflow: Dict[str, Any]) -> None:
    jobs = workflow.get("jobs")
    if not isinstance(jobs, dict):
        return
    checks = jobs.get("checks")
    if not isinstance(checks, dict):
        raise ValidationError(f"В {path} нет задания checks.")
    for step in checks.get("steps") or []:
        if not isinstance(step, dict):
            continue
        uses = str(step.get("uses", ""))
        if uses.startswith("actions/setup-python@"):
            raise ValidationError(
                f"В {path} задание checks не должно использовать actions/setup-python: "
                "изолированный Python не видит apt-пакеты ROS (lark и другие)."
            )


def _validate_checks_restore_executables(path: Path, workflow: Dict[str, Any]) -> None:
    jobs = workflow.get("jobs")
    if not isinstance(jobs, dict):
        return
    checks = jobs.get("checks")
    if not isinstance(checks, dict):
        raise ValidationError(f"В {path} нет задания checks.")
    steps = [
        step for step in (checks.get("steps") or []) if isinstance(step, dict)
    ]
    download_index = None
    for index, step in enumerate(steps):
        uses = str(step.get("uses", ""))
        config = step.get("with") if isinstance(step.get("with"), dict) else {}
        if (
            uses.startswith("actions/download-artifact@")
            and str(config.get("path", "")) == "install"
        ):
            download_index = index
    if download_index is None:
        raise ValidationError(
            f"В {path} задание checks не скачивает собранный workspace в install."
        )
    check_index = next(
        (
            index
            for index, step in enumerate(steps)
            if "scripts/ci/check.py" in str(step.get("run", ""))
        ),
        None,
    )
    restore_index = None
    for index, step in enumerate(steps[download_index + 1 :], start=download_index + 1):
        if check_index is not None and index >= check_index:
            break
        run = str(step.get("run", ""))
        if (
            "find" in run
            and "install" in run
            and "chmod" in run
            and re.search(r"chmod\s+(?:[augo]*\+[a-zA-Z]*x)", run)
            and "lib" in run
        ):
            restore_index = index
            break
    if restore_index is None:
        raise ValidationError(
            f"В {path} задание checks не восстанавливает executable-биты "
            "скачанного workspace перед проверками "
            "(download-artifact@v4 теряет права на файлы в install)."
        )


def _job_has_checkout(job: Dict[str, Any]) -> bool:
    for step in job.get("steps") or []:
        if not isinstance(step, dict):
            continue
        if str(step.get("uses", "")).startswith("actions/checkout@"):
            return True
    return False


def _validate_release_events(path: Path, workflow: Dict[str, Any]) -> None:
    events = workflow.get("on")
    if not isinstance(events, dict):
        raise ValidationError(f"В {path} события on должны быть объектом.")
    if "pull_request" not in events:
        raise ValidationError(f"В {path} нет события pull_request (запрос на слияние).")
    if "pull_request_target" in events:
        raise ValidationError(
            f"В {path} запрещён pull_request_target: он даёт секреты недоверенному коду."
        )
    push = events.get("push")
    if not isinstance(push, dict):
        raise ValidationError(f"В {path} нет объекта push.")
    branches = [str(item) for item in (push.get("branches") or [])]
    if "dev" not in branches or "master" not in branches:
        raise ValidationError(
            f"В {path} push должен проверять ветки dev и master: {branches}"
        )
    tags = [str(item) for item in (push.get("tags") or [])]
    if not any(fnmatch.fnmatch("v1.2.3", pattern) for pattern in tags):
        raise ValidationError(
            f"В {path} нет шаблона релизных тегов vX.Y.Z: {tags}"
        )


def _validate_common_jobs(path: Path, workflow: Dict[str, Any]) -> None:
    jobs = workflow["jobs"]
    strings = _strings(workflow)
    if not any(item.startswith("actions/upload-artifact@") for item in strings):
        raise ValidationError(f"В {path} нет загрузки артефактов actions/upload-artifact.")
    if not any(item.startswith("actions/download-artifact@") for item in strings):
        raise ValidationError(f"В {path} нет скачивания артефактов actions/download-artifact.")
    if not any("scripts/ci/" in item for item in strings):
        raise ValidationError(f"Workflow {path} не вызывает общие сценарии scripts/ci.")
    for job_name, job in jobs.items():
        if not isinstance(job, dict):
            raise ValidationError(f"Задание {job_name} в {path} должно быть объектом.")
        if not job.get("runs-on"):
            raise ValidationError(f"В задании {job_name} ({path}) не задан runs-on.")
        _validate_runner(path, str(job_name), job)
        if job_name != "publish" and not _job_has_checkout(job):
            raise ValidationError(f"В задании {job_name} ({path}) нет checkout.")
        steps = job.get("steps")
        if steps is not None and not isinstance(steps, list):
            raise ValidationError(f"steps задания {job_name} в {path} должны быть списком.")


def _validate_publish_conditional_secrets(
    path: Path, workflow: Dict[str, Any], publish: Dict[str, Any]
) -> None:
    env = publish.get("env")
    if not isinstance(env, dict):
        raise ValidationError(
            f"В {path} у publish нет job-level env с секретами Docker Hub."
        )
    expected_env = {
        "DOCKERHUB_USERNAME": "secrets.DOCKERHUB_USERNAME",
        "DOCKERHUB_TOKEN": "secrets.DOCKERHUB_TOKEN",
    }
    for key, secret in expected_env.items():
        value = str(env.get(key, ""))
        if not re.fullmatch(
            r"\$\{\{\s*" + re.escape(secret) + r"\s*\}\}", value
        ):
            raise ValidationError(
                f"В {path} publish.env.{key} должен ссылаться на {secret}: {value!r}"
            )
    steps = [step for step in (publish.get("steps") or []) if isinstance(step, dict)]

    def _guarded(func) -> bool:
        for step in steps:
            if not func(step):
                continue
            condition = str(step.get("if", ""))
            has_username = re.search(
                r"env\.DOCKERHUB_USERNAME\s*!=\s*''", condition
            )
            has_token = re.search(r"env\.DOCKERHUB_TOKEN\s*!=\s*''", condition)
            if not (has_username and has_token):
                return False
        return True

    def _uses_prefix(step: Dict[str, Any], prefix: str) -> bool:
        return str(step.get("uses", "")).startswith(prefix)

    guards = {
        "скачивание образов": lambda step: _uses_prefix(
            step, "actions/download-artifact@"
        )
        and str(step.get("with", {}).get("name", "")) == "build-images",
        "вход в реестры": lambda step: "docker login" in str(step.get("run", "")),
        "установка crane": lambda step: "crane" in str(step.get("run", ""))
        and "go-containerregistry" in str(step.get("run", "")),
        "публикация pipeline.py publish": lambda step: "scripts/ci/pipeline.py"
        in str(step.get("run", ""))
        and "publish" in str(step.get("run", "")),
    }
    for label, predicate in guards.items():
        matched = [step for step in steps if predicate(step)]
        if not matched:
            raise ValidationError(
                f"В {path} publish не найден шаг «{label}»."
            )
        if not _guarded(predicate):
            raise ValidationError(
                f"В {path} шаг «{label}» в publish должен иметь условие "
                "env.DOCKERHUB_USERNAME != '' && env.DOCKERHUB_TOKEN != ''."
            )

    notice_found = False
    for step in steps:
        run = str(step.get("run", ""))
        if "::notice" not in run and "::warning" not in run:
            continue
        condition = str(step.get("if", ""))
        if (
            re.search(r"env\.DOCKERHUB_USERNAME\s*==\s*''", condition)
            and re.search(r"env\.DOCKERHUB_TOKEN\s*==\s*''", condition)
            and ("Пропущ" in run or "пропущ" in run)
            and ("секрет" in run.lower())
        ):
            notice_found = True
            break
    if not notice_found:
        raise ValidationError(
            f"В {path} publish нет notice/warning о пропуске публикации без "
            "секретов Docker Hub."
        )


def _validate_github_release(path: Path, workflow: Dict[str, Any]) -> None:
    _validate_release_events(path, workflow)
    _validate_common_jobs(path, workflow)
    _intentional_failure_installs_pytest(path, workflow)
    _validate_checks_use_system_python(path, workflow)
    _validate_checks_restore_executables(path, workflow)
    text = path.read_text(encoding="utf-8")
    if "docker" not in text.lower():
        raise ValidationError(f"Workflow {path} не использует Docker.")
    permissions = workflow.get("permissions")
    if not isinstance(permissions, dict) or permissions.get("contents") != "read":
        raise ValidationError(
            f"В {path} верхние permissions должны быть только contents: read."
        )
    concurrency = workflow.get("concurrency")
    if not isinstance(concurrency, dict) or "github.ref" not in str(
        concurrency.get("group", "")
    ):
        raise ValidationError(
            f"В {path} нет concurrency с группой по github.ref."
        )

    jobs = workflow["jobs"]
    publish = jobs.get("publish")
    if not isinstance(publish, dict):
        raise ValidationError(f"В {path} нет отдельного задания publish.")
    condition = str(publish.get("if", ""))
    required_condition = (
        "github.server_url == 'https://github.com'",
        "github.event_name == 'push'",
        "!github.event.repository.fork",
    )
    for needle in required_condition:
        if needle not in condition:
            raise ValidationError(
                f"Условие publish в {path} не содержит {needle!r}: {condition!r}"
            )
    needs = publish.get("needs") or []
    if isinstance(needs, str):
        needs = [needs]
    for required in ("quality", "colcon", "build", "checks", "intentional-failure"):
        if required not in needs:
            raise ValidationError(
                f"Публикация в {path} не ждёт обязательную проверку {required}: {needs}"
            )
    publish_concurrency = publish.get("concurrency")
    if not isinstance(publish_concurrency, dict):
        raise ValidationError(f"В {path} у publish нет собственного concurrency.")
    if publish_concurrency.get("cancel-in-progress") is not True:
        raise ValidationError(
            f"В {path} publish должен отменять устаревшие запуски (cancel-in-progress: true)."
        )
    publish_permissions = publish.get("permissions") or {}
    if publish_permissions.get("packages") != "write":
        raise ValidationError(
            f"В {path} publish должен иметь permissions.packages: write."
        )
    publish_strings = _strings(publish)
    if not any(
        "scripts/ci/pipeline.py" in item and "publish" in item
        for item in publish_strings
    ):
        raise ValidationError(
            f"В {path} publish должен вызывать общий scripts/ci/pipeline.py publish."
        )
    if not any("--expected-sha" in item for item in publish_strings):
        raise ValidationError(
            f"В {path} publish должен передавать --expected-sha для проверки ревизии."
        )
    if not _secret_refs(publish):
        raise ValidationError(f"В {path} publish не получает секреты реестров.")

    for job_name, job in jobs.items():
        if _secret_refs(job) and job_name != "publish":
            raise ValidationError(
                f"В {path} секреты публикации доступны вне задания publish: {job_name}"
            )
    top_level = {key: value for key, value in workflow.items() if key != "jobs"}
    if _secret_refs(top_level):
        raise ValidationError(
            f"В {path} секреты указаны на уровне всего workflow."
        )
    _validate_publish_conditional_secrets(path, workflow, publish)


def _validate_gitverse(path: Path, workflow: Dict[str, Any]) -> None:
    _validate_release_events(path, workflow)
    _validate_common_jobs(path, workflow)
    _intentional_failure_installs_pytest(path, workflow)
    _validate_checks_use_system_python(path, workflow)
    _validate_checks_restore_executables(path, workflow)
    if _secret_refs(workflow):
        raise ValidationError(f"Workflow GitVerse {path} не должен обращаться к секретам.")
    joined = "\n".join(_strings(workflow))
    for forbidden in ("docker login", HUB_REPO, "ghcr.io"):
        if forbidden in joined:
            raise ValidationError(
                f"Workflow GitVerse {path} не должен публиковать/перезаписывать: {forbidden}"
            )
    if "--platform gitverse" not in joined:
        raise ValidationError(
            f"Workflow GitVerse {path} должен передавать --platform gitverse."
        )
    if "publish" in (workflow.get("jobs") or {}):
        raise ValidationError(f"Workflow GitVerse {path} не должен иметь задание publish.")


def validate_all() -> Dict[str, Any]:
    expressions = 0
    summary: List[str] = []
    for path in WORKFLOWS:
        workflow = _load(path)
        expressions += _validate_expressions(path, workflow)
        if path == RELEASE_GITHUB:
            _validate_github_release(path, workflow)
            summary.append(f"{path.relative_to(PROJECT_ROOT)} (GitHub, событий и секретов проверены)")
        elif path == RELEASE_GITVERSE:
            _validate_gitverse(path, workflow)
            summary.append(f"{path.relative_to(PROJECT_ROOT)} (GitVerse, без публикации)")
        else:
            jobs = workflow.get("jobs") or {}
            for job_name, job in jobs.items():
                if isinstance(job, dict):
                    _validate_runner(path, str(job_name), job)
            summary.append(f"{path.relative_to(PROJECT_ROOT)} (существующий workflow сохранён)")
    return {"files": summary, "expressions": expressions}


def main() -> int:
    try:
        result = validate_all()
    except ValidationError as exc:
        print(f"Ошибка проверки workflow: {exc}", file=sys.stderr)
        return 1
    print(
        "Синтаксис workflow проверен: YAML, выражения, события, checkout, Docker, "
        f"ubuntu-24.04, установка pytest для намеренного отказа, "
        f"артефакты и изоляция секретов. Файлов: {len(result['files'])}, "
        f"выражений: {result['expressions']}."
    )
    for item in result["files"]:
        print(f"- {item}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
