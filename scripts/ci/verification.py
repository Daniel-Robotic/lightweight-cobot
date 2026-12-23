"""Независимая коллекция, каталог, планирование и сверка результатов CI.

Модуль не импортирует производственные узлы и не вычисляет ожидаемые
результаты через испытуемые функции. Он отвечает только за доказательства:
точный состав собранных pytest nodeid, соответствие утверждённому каталогу,
разбиение на части, проверку стадий setup/call/teardown и JUnit, а также
итоговый допуск публикации.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml


SCHEMA_CATALOG = "independent-verification-catalog-v1"
SCHEMA_PLAN = "verification-plan-v1"
SCHEMA_PART = "verification-part-result-v1"
SCHEMA_REPORT = "verification-final-report-v1"
LEVELS = ("pr", "full", "nightly")
KINDS = ("structural", "behavioral", "integration")
COUNTED_STAGES = ("setup", "call", "teardown")
CASE_FIELDS = (
    "id",
    "requirement",
    "kind",
    "level",
    "family",
    "nodeids",
    "source",
    "input",
    "expectation",
    "tolerance",
    "defect",
    "observation",
    "cleanup",
)
FORBIDDEN_TEXT = ("todo", "tbd", "fixme", "заполнить позже")
NODEID_RE = re.compile(r"^tests/[^\s]+\.py::[^\s]+$")
SHA_RE = re.compile(r"^[0-9a-f]{40}$")


class VerificationError(RuntimeError):
    """Ошибка независимой проверки с русской причиной."""


def _is_blank(value: Any) -> bool:
    if value is None:
        return True
    if isinstance(value, str):
        text = value.strip().lower()
        return not text or any(token in text for token in FORBIDDEN_TEXT)
    if isinstance(value, (list, tuple, dict)):
        return len(value) == 0
    return False


def canonical_json(payload: Any) -> str:
    """Возвращает канонический JSON для контрольных сумм."""
    return json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def sha256_text(text: str) -> str:
    """Считает SHA-256 строки в UTF-8."""
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def sha256_file(path: Path) -> str:
    """Считает SHA-256 файла."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sha256_plan(plan: Dict[str, Any]) -> str:
    """Считает контрольную сумму плана без поля plan_checksum."""
    payload = {key: value for key, value in plan.items() if key != "plan_checksum"}
    return sha256_text(canonical_json(payload))


def catalog_path(project_root: Path) -> Path:
    return Path(project_root) / "tests" / "verification" / "catalog.yaml"


def catalog_lock_path(project_root: Path) -> Path:
    return Path(project_root) / "tests" / "verification" / "catalog.sha256"


def catalog_digest(catalog: Dict[str, Any]) -> str:
    return sha256_text(canonical_json(catalog))


def verify_catalog_lock(project_root: Path, catalog: Dict[str, Any]) -> List[str]:
    """Сверяет каталог с доверенной контрольной суммой, утверждённой в PR."""
    path = catalog_lock_path(project_root)
    if not path.is_file():
        return [f"Нет утверждённой контрольной суммы каталога: {path}"]
    expected = path.read_text(encoding="utf-8").strip().split()[0] if path.read_text(encoding="utf-8").strip() else ""
    actual = catalog_digest(catalog)
    if expected != actual:
        return [
            f"Контрольная сумма каталога не совпадает с утверждённой: {actual} != {expected}"
        ]
    return []


def load_catalog(project_root: Path) -> Dict[str, Any]:
    """Загружает и проверяет tests/verification/catalog.yaml."""
    path = catalog_path(project_root)
    if not path.is_file():
        raise VerificationError(f"Не найден каталог независимой проверки: {path}")
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise VerificationError(f"Ошибка YAML каталога {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise VerificationError(f"Каталог {path} должен быть YAML-объектом.")
    if data.get("schema") != SCHEMA_CATALOG:
        raise VerificationError(
            f"Схема каталога {path} должна быть {SCHEMA_CATALOG!r}, "
            f"получено {data.get('schema')!r}."
        )
    sha = str(data.get("baseline_revision", ""))
    if not SHA_RE.fullmatch(sha):
        raise VerificationError(f"В каталоге {path} некорректная baseline_revision: {sha!r}.")
    cases = data.get("cases")
    if not isinstance(cases, list) or not cases:
        raise VerificationError(f"В каталоге {path} нет непустого списка cases.")
    ids: Dict[str, int] = {}
    nodeids: set[str] = set()
    for index, case in enumerate(cases):
        if not isinstance(case, dict):
            raise VerificationError(f"Случай #{index} в каталоге {path} должен быть объектом.")
        case_status = str(case.get("status", "active"))
        for field in CASE_FIELDS:
            if field not in case:
                raise VerificationError(
                    f"В каталоге {path} у случая #{index} отсутствует поле {field}."
                )
            if field == "nodeids" and case_status == "dependency_open":
                continue
            if _is_blank(case[field]):
                raise VerificationError(
                    f"В каталоге {path} у случая #{index} пустое или запрещённое поле {field}."
                )
        case_id = str(case["id"])
        if case_id in ids:
            raise VerificationError(f"Повторяющийся ID случая в каталоге {path}: {case_id}")
        ids[case_id] = index
        if case["kind"] not in KINDS:
            raise VerificationError(
                f"Некорректный kind у {case_id}: {case['kind']!r}, допустимо {KINDS}."
            )
        if case["level"] not in LEVELS:
            raise VerificationError(
                f"Некорректный level у {case_id}: {case['level']!r}, допустимо {LEVELS}."
            )
        status = str(case.get("status", "active"))
        if status not in ("active", "dependency_open"):
            raise VerificationError(
                f"У случая {case_id} неизвестный статус: {status!r}."
            )
        raw_nodeids = case["nodeids"]
        if not isinstance(raw_nodeids, list):
            raise VerificationError(f"У случая {case_id} nodeids должен быть списком.")
        if status == "dependency_open":
            if not str(case.get("dependency", "")).strip():
                raise VerificationError(
                    f"У случая {case_id} со статусом dependency_open не указана зависимость."
                )
            if raw_nodeids:
                raise VerificationError(
                    f"У случая {case_id} со статусом dependency_open nodeids должны быть пустыми."
                )
        else:
            if not raw_nodeids:
                raise VerificationError(
                    f"У случая {case_id} nodeids должен быть непустым списком."
                )
            for nodeid in raw_nodeids:
                text = str(nodeid)
                if not NODEID_RE.fullmatch(text):
                    raise VerificationError(
                        f"У случая {case_id} некорректный точный pytest nodeid: {nodeid!r}"
                    )
                nodeids.add(text)
    requirements = data.get("requirements")
    if not isinstance(requirements, dict) or not requirements:
        raise VerificationError(f"В каталоге {path} нет непустого словаря requirements.")
    for req_id, req in requirements.items():
        if _is_blank(req_id) or _is_blank(req):
            raise VerificationError(f"В каталоге {path} пустое требование {req_id!r}.")
        referenced = [case["id"] for case in cases if case["requirement"] == req_id]
        if not referenced:
            raise VerificationError(f"Требование {req_id} не подтверждено ни одним случаем.")
    for case in cases:
        if case["requirement"] not in requirements:
            raise VerificationError(
                f"Случай {case['id']} ссылается на неизвестное требование {case['requirement']!r}."
            )
    interfaces = data.get("interfaces")
    if not isinstance(interfaces, dict) or not interfaces:
        raise VerificationError(f"В каталоге {path} нет непустого словаря interfaces.")
    for kind, entries in interfaces.items():
        if not isinstance(entries, dict) or not entries:
            raise VerificationError(f"В каталоге {path} пустой раздел interfaces.{kind}.")
        for name, mapping in entries.items():
            if _is_blank(name) or not isinstance(mapping, dict):
                raise VerificationError(
                    f"В каталоге {path} некорректное описание интерфейса {kind}/{name}."
                )
            case_ids = mapping.get("cases")
            if not isinstance(case_ids, list) or not case_ids:
                raise VerificationError(
                    f"Интерфейс {kind}/{name} должен ссылаться на непустой список случаев."
                )
            for case_id in case_ids:
                if case_id not in ids:
                    raise VerificationError(
                        f"Интерфейс {kind}/{name} ссылается на неизвестный случай {case_id!r}."
                    )
            if _is_blank(mapping.get("source")):
                raise VerificationError(
                    f"Для интерфейса {kind}/{name} не указан источник."
                )
    legacy = data.get("legacy_pr_nodeids")
    if not isinstance(legacy, list) or not legacy:
        raise VerificationError(f"В каталоге {path} нет legacy_pr_nodeids.")
    for nodeid in legacy:
        if str(nodeid) not in nodeids:
            raise VerificationError(
                f"Старый PR nodeid не включён в случаи каталога: {nodeid}"
            )
    return data


def cases_by_id(catalog: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    return {str(case["id"]): case for case in catalog["cases"]}


def required_nodeids(catalog: Dict[str, Any], level: str) -> List[str]:
    """Возвращает отсортированные nodeid, обязательные для уровня."""
    if level not in LEVELS:
        raise VerificationError(f"Неизвестный уровень проверки: {level!r}")
    allowed = {"pr"} if level == "pr" else {"pr", "full"} if level == "full" else set(LEVELS)
    found: set[str] = set()
    for case in catalog["cases"]:
        if case["level"] in allowed:
            found.update(str(nodeid) for nodeid in case["nodeids"])
    if level in ("pr", "full", "nightly"):
        # Прежние восемь наборов сохраняются в PR независимо от группировки случаев.
        found.update(str(nodeid) for nodeid in catalog.get("legacy_pr_nodeids", []))
    return sorted(found)


def case_ids_for_nodeid(catalog: Dict[str, Any], nodeid: str) -> List[str]:
    return sorted(
        str(case["id"]) for case in catalog["cases"] if nodeid in case["nodeids"]
    )


def collect_pytest_nodeids(project_root: Path) -> Dict[str, Any]:
    """Запускает чистую коллекцию pytest с плагином и возвращает nodeid/ошибки."""
    project_root = Path(project_root)
    scripts = project_root / "scripts" / "ci"
    with tempfile.TemporaryDirectory(prefix="verification-collect-") as tmp:
        output = Path(tmp) / "collect.json"
        env = {k: v for k, v in os.environ.items() if k != "PYTEST_ADDOPTS"}
        env["PYTEST_COLLECT_JSON"] = str(output)
        env["PYTHONPATH"] = str(scripts) + os.pathsep + env.get("PYTHONPATH", "")
        cmd = [
            sys.executable,
            "-m",
            "pytest",
            "-q",
            "--collect-only",
            "-p",
            "no:cacheprovider",
            "-p",
            "pytest_collect_plugin",
            "tests",
        ]
        result = subprocess.run(
            cmd,
            cwd=str(project_root),
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=300,
        )
        payload = {
            "returncode": result.returncode,
            "stdout": result.stdout[-4000:],
            "stderr": result.stderr[-4000:],
            "nodeids": [],
            "errors": [],
            "deselected": [],
        }
        if output.is_file():
            try:
                payload.update(json.loads(output.read_text(encoding="utf-8")))
            except Exception as exc:
                payload["errors"].append(f"Не удалось прочитать коллекцию: {exc}")
        else:
            payload["errors"].append("Плагин коллекции не создал JSON.")
        if result.returncode != 0:
            payload["errors"].append(
                f"pytest --collect-only завершился с кодом {result.returncode}."
            )
        if payload.get("deselected"):
            payload["errors"].append(
                f"Неожиданный deselect при сборе: {len(payload['deselected'])}."
            )
        payload["nodeids"] = sorted(str(item) for item in payload.get("nodeids", []))
        return payload


def discover_interfaces(project_root: Path) -> Dict[str, Dict[str, str]]:
    """Собирает публичные интерфейсы из iiwa_msgs, REST/WS, MCP и CLI."""
    root = Path(project_root)
    found: Dict[str, Dict[str, str]] = {
        "ros": {},
        "rest": {},
        "ws": {},
        "mcp": {},
        "cli": {},
    }
    cmake = root / "src" / "iiwa_msgs" / "CMakeLists.txt"
    if cmake.is_file():
        text = cmake.read_text(encoding="utf-8")
        for match in re.finditer(r'"((?:msg|srv|action)/[^"\s]+\.(?:msg|srv|action))"', text):
            name = match.group(1)
            found["ros"][name] = "src/iiwa_msgs/CMakeLists.txt"
    mcp_files = sorted((root / "src" / "iiwa_web").rglob("*.py"))
    for path in mcp_files:
        text = path.read_text(encoding="utf-8", errors="replace")
        for match in re.finditer(
            r"@mcp\.tool\(\s*name\s*=\s*[\"']([^\"']+)[\"']",
            text,
            re.S,
        ):
            found["mcp"][match.group(1)] = str(path.relative_to(root))
    cli_path = root / "cobot" / "cli.py"
    if cli_path.is_file():
        text = cli_path.read_text(encoding="utf-8")
        # Группы команд объявлены в таблице _GROUPS.
        try:
            tree = ast.parse(text)
            for node in tree.body:
                if isinstance(node, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == "_GROUPS" for t in node.targets
                ):
                    value = ast.literal_eval(node.value)
                    for _, commands in value:
                        for command, _ in commands:
                            found["cli"][str(command)] = "cobot/cli.py"
        except Exception:
            pass
        for match in re.finditer(
            r'add_parser\(\s*["\']([a-z][a-z0-9_-]+)["\']', text
        ):
            found["cli"][match.group(1)] = "cobot/cli.py"
    windows_path = root / "cobot" / "commands" / "windows.py"
    if windows_path.is_file():
        for kind in ("gazebo", "rviz"):
            if f'"{kind}"' in windows_path.read_text(encoding="utf-8"):
                found["cli"][kind] = "cobot/commands/windows.py"
    # REST/WS: при отсутствии собранного приложения используется разбор декораторов.
    try:
        web_root = str((root / "src" / "iiwa_web").resolve())
        if web_root not in sys.path:
            sys.path.insert(0, web_root)
        from iiwa_web.main import create_app  # type: ignore

        app = create_app()
        for route in app.routes:
            path = str(getattr(route, "path", ""))
            if not path:
                continue
            methods = getattr(route, "methods", None)
            if methods:
                for method in sorted(str(item) for item in methods):
                    name = f"{method} {path}"
                    found["rest"][name] = "src/iiwa_web"
            elif "websocket" in route.__class__.__name__.lower():
                found["ws"][path] = "src/iiwa_web"
    except Exception:
        for path in sorted((root / "src" / "iiwa_web").rglob("*.py")):
            text = path.read_text(encoding="utf-8", errors="replace")
            relative = str(path.relative_to(root))
            prefix_match = re.search(
                r"APIRouter\([^)]*prefix\s*=\s*[\"']([^\"']+)[\"']",
                text,
                re.S,
            )
            prefix = prefix_match.group(1) if prefix_match else ""
            for match in re.finditer(
                r"@(router|app)\.(get|post|put|patch|delete)\(\s*[\"']([^\"']+)[\"']",
                text,
            ):
                route_path = prefix.rstrip("/") + "/" + match.group(3).lstrip("/")
                found["rest"][f"{match.group(2).upper()} {route_path}"] = relative
            for match in re.finditer(
                r"@(router|app)\.websocket\(\s*[\"']([^\"']+)[\"']", text
            ):
                route_path = prefix.rstrip("/") + "/" + match.group(2).lstrip("/")
                found["ws"][route_path] = relative
    return found


def validate_interfaces(project_root: Path, catalog: Dict[str, Any]) -> List[str]:
    issues: List[str] = []
    declared = catalog.get("interfaces") or {}
    actual = discover_interfaces(project_root)
    for kind, entries in actual.items():
        declared_kind = declared.get(kind)
        if not isinstance(declared_kind, dict):
            issues.append(f"В каталоге отсутствует раздел interfaces.{kind}.")
            continue
        for name in sorted(entries):
            if name not in declared_kind:
                issues.append(f"Неизвестный публичный интерфейс {kind}/{name}: нет решения в каталоге.")
    for kind, entries in declared.items():
        if not isinstance(entries, dict):
            continue
        known = actual.get(kind, {})
        for name in sorted(entries):
            if name not in known:
                # Устаревшая запись допускается только с явным решением.
                if not str(entries[name].get("decision", "")).strip():
                    issues.append(
                        f"Интерфейс {kind}/{name} отсутствует в проекте и не имеет явного решения."
                    )
    return issues


def validate_catalog_coverage(
    project_root: Path,
    catalog: Dict[str, Any],
    collected: Iterable[str],
    *,
    check_interfaces: bool = True,
) -> List[str]:
    issues: List[str] = []
    collected_set = {str(item) for item in collected}
    catalog_set = {
        str(nodeid) for case in catalog["cases"] for nodeid in case["nodeids"]
    }
    missing_from_catalog = sorted(collected_set - catalog_set)
    extra_in_catalog = sorted(catalog_set - collected_set)
    for nodeid in missing_from_catalog:
        issues.append(f"Собранный тест отсутствует в каталоге: {nodeid}")
    for nodeid in extra_in_catalog:
        issues.append(f"Каталог ссылается на несобранный тест: {nodeid}")
    if check_interfaces:
        issues.extend(validate_interfaces(project_root, catalog))
    return issues


def make_plan(
    catalog: Dict[str, Any],
    nodeids: Sequence[str],
    *,
    level: str,
    sha: str,
    parts: int,
    run_id: str,
    platform: str = "github",
) -> Dict[str, Any]:
    """Строит план запуска, сохраняя соответствие nodeid и ID случаев."""
    if not SHA_RE.fullmatch(sha):
        raise VerificationError(f"Некорректный SHA ревизии: {sha!r}")
    if level not in LEVELS:
        raise VerificationError(f"Неизвестный уровень: {level!r}")
    if parts < 1:
        raise VerificationError("Число частей должно быть положительным.")
    if platform not in ("github", "gitverse"):
        raise VerificationError(f"Неизвестная площадка плана: {platform!r}")
    required = sorted(set(str(item) for item in nodeids))
    if not required:
        raise VerificationError("План не содержит ни одного теста.")
    part_items: List[Dict[str, Any]] = []
    chunks: List[List[str]] = [[] for _ in range(parts)]
    for index, nodeid in enumerate(required):
        chunks[index % parts].append(nodeid)
    for index, chunk in enumerate(chunks, start=1):
        part = {
            "part_id": f"p{index}",
            "index": index,
            "nodeids": chunk,
            "case_ids": sorted(
                {
                    case_id
                    for nodeid in chunk
                    for case_id in case_ids_for_nodeid(catalog, nodeid)
                }
            ),
        }
        part["checksum"] = sha256_text(canonical_json(part))
        part_items.append(part)
    plan: Dict[str, Any] = {
        "schema": SCHEMA_PLAN,
        "platform": platform,
        "sha": sha,
        "level": level,
        "run_id": run_id,
        "parts_count": parts,
        "parts": part_items,
        "required_nodeids": required,
        "case_ids": sorted(
            {
                case_id
                for nodeid in required
                for case_id in case_ids_for_nodeid(catalog, nodeid)
            }
        ),
    }
    plan["plan_checksum"] = sha256_plan(plan)
    return plan


def validate_plan(
    plan: Dict[str, Any],
    *,
    expected_sha: Optional[str] = None,
    catalog: Optional[Dict[str, Any]] = None,
) -> List[str]:
    issues: List[str] = []
    if not isinstance(plan, dict) or plan.get("schema") != SCHEMA_PLAN:
        return [f"План должен иметь схему {SCHEMA_PLAN}."]
    if plan.get("plan_checksum") != sha256_plan(plan):
        issues.append("Контрольная сумма плана не совпадает.")
    sha = str(plan.get("sha", ""))
    if not SHA_RE.fullmatch(sha):
        issues.append(f"Некорректный SHA в плане: {sha!r}.")
    if expected_sha is not None and sha != expected_sha:
        issues.append(f"SHA плана {sha} не совпадает с ожидаемым {expected_sha}.")
    if plan.get("level") not in LEVELS:
        issues.append(f"Неизвестный уровень плана: {plan.get('level')!r}.")
    if plan.get("platform") not in ("github", "gitverse"):
        issues.append(f"Неизвестная площадка плана: {plan.get('platform')!r}.")
    parts = plan.get("parts")
    if not isinstance(parts, list) or not parts:
        return issues + ["В плане нет частей."]
    seen_nodeids: Dict[str, str] = {}
    seen_parts: set[str] = set()
    for part in parts:
        if not isinstance(part, dict):
            issues.append("Часть плана должна быть объектом.")
            continue
        part_id = str(part.get("part_id", ""))
        if not part_id or part_id in seen_parts:
            issues.append(f"Некорректный или повторный part_id: {part_id!r}.")
        seen_parts.add(part_id)
        if part.get("checksum") != sha256_text(
            canonical_json({k: v for k, v in part.items() if k != "checksum"})
        ):
            issues.append(f"Контрольная сумма части {part_id} не совпадает.")
        items = part.get("nodeids")
        if not isinstance(items, list) or not items:
            issues.append(f"Часть {part_id} не содержит тестов.")
            continue
        for nodeid in items:
            nodeid = str(nodeid)
            if nodeid in seen_nodeids:
                issues.append(
                    f"Тест {nodeid} повторяется в частях {seen_nodeids[nodeid]} и {part_id}."
                )
            seen_nodeids[nodeid] = part_id
    required = [str(item) for item in (plan.get("required_nodeids") or [])]
    if sorted(seen_nodeids) != sorted(set(required)):
        missing = sorted(set(required) - set(seen_nodeids))
        extra = sorted(set(seen_nodeids) - set(required))
        if missing:
            issues.append("В частях нет обязательных nodeid: " + ", ".join(missing))
        if extra:
            issues.append("В частях есть лишние nodeid: " + ", ".join(extra))
    if int(plan.get("parts_count", len(parts))) != len(parts):
        issues.append("Число частей в плане не совпадает с parts_count.")
    if catalog is not None:
        level = str(plan.get("level", ""))
        expected = required_nodeids(catalog, level)
        if sorted(required) != sorted(expected):
            missing = sorted(set(expected) - set(required))
            extra = sorted(set(required) - set(expected))
            if missing:
                issues.append(
                    "План не содержит обязательные для уровня nodeid: " + ", ".join(missing)
                )
            if extra:
                issues.append(
                    "План содержит nodeid вне утверждённого каталога: " + ", ".join(extra)
                )
        if level == "pr":
            legacy_missing = sorted(
                set(str(item) for item in catalog.get("legacy_pr_nodeids", []))
                - set(required)
            )
            if legacy_missing:
                issues.append(
                    "PR-план потерял прежние обязательные тесты: "
                    + ", ".join(legacy_missing)
                )
    return issues


def _stage_outcomes_for(raw: Dict[str, Any]) -> Dict[str, Dict[str, Dict[str, Any]]]:
    stages: Dict[str, Dict[str, Dict[str, Any]]] = {}
    reports = raw.get("reports")
    if not isinstance(reports, list):
        return stages
    for entry in reports:
        if not isinstance(entry, dict):
            continue
        nodeid = str(entry.get("nodeid", ""))
        when = str(entry.get("when", ""))
        if not nodeid or when not in COUNTED_STAGES:
            continue
        stages.setdefault(nodeid, {}).setdefault(when, []).append(entry)
    return stages


def validate_part_result(
    plan: Dict[str, Any],
    part: Dict[str, Any],
    result: Dict[str, Any],
    *,
    expected_run_id: Optional[str] = None,
    expected_attempt: Optional[int] = None,
    expected_sha: Optional[str] = None,
) -> List[str]:
    """Проверяет результат одной части по плану, стадиям и JUnit."""
    issues: List[str] = []
    if result.get("schema") != SCHEMA_PART:
        return [f"Результат части должен иметь схему {SCHEMA_PART}."]
    part_id = str(part.get("part_id", ""))
    expected_nodeids = [str(item) for item in part.get("nodeids", [])]
    if result.get("part_id") != part_id:
        issues.append(
            f"Результат части {result.get('part_id')!r} не соответствует части {part_id!r}."
        )
    if result.get("plan_checksum") != plan.get("plan_checksum"):
        issues.append("Контрольная сумма плана в результате части не совпадает.")
    if expected_sha is not None and result.get("sha") != expected_sha:
        issues.append(
            f"SHA результата {result.get('sha')!r} не совпадает с ожидаемым {expected_sha!r}."
        )
    if result.get("sha") != plan.get("sha"):
        issues.append("SHA результата части не совпадает с SHA плана.")
    if expected_run_id is not None and result.get("run_id") != expected_run_id:
        issues.append(
            f"run_id результата {result.get('run_id')!r} не совпадает с {expected_run_id!r}."
        )
    if expected_attempt is not None and int(result.get("attempt", -1)) != int(expected_attempt):
        issues.append(
            f"Номер попытки {result.get('attempt')!r} не совпадает с {expected_attempt!r}."
        )
    if result.get("returncode") != 0:
        issues.append(f"Pytest части завершился с кодом {result.get('returncode')!r}.")
    if result.get("cancelled") is True:
        issues.append("Часть отменена: отменённый workflow не даёт допуска.")
    raw = result.get("stages")
    if not isinstance(raw, dict):
        return issues + ["В результате части нет данных стадий pytest."]
    stages = _stage_outcomes_for(raw)
    listed = [str(item) for item in result.get("nodeids", [])]
    if sorted(listed) != sorted(expected_nodeids):
        issues.append("Состав nodeid результата не совпадает с планом части.")
    for nodeid in expected_nodeids:
        node_stages = stages.get(nodeid)
        if not isinstance(node_stages, dict):
            issues.append(f"Нет стадий результата для {nodeid}.")
            continue
        for stage in COUNTED_STAGES:
            entries = node_stages.get(stage) or []
            if len(entries) != 1:
                issues.append(
                    f"Для {nodeid} стадия {stage} должна встречаться ровно один раз, "
                    f"встречено {len(entries)}."
                )
                continue
            entry = entries[0]
            if entry.get("outcome") != "passed":
                issues.append(
                    f"Стадия {stage} для {nodeid} имеет исход {entry.get('outcome')!r}."
                )
            if entry.get("wasxfail") or entry.get("xfail"):
                issues.append(f"Для {nodeid} зафиксирован xfail/xpass на стадии {stage}.")
            if entry.get("skipped"):
                issues.append(f"Для {nodeid} зафиксирован skip на стадии {stage}.")
            duration = entry.get("duration")
            if not isinstance(duration, (int, float)) or duration < 0:
                issues.append(f"Некорректная длительность стадии {stage} для {nodeid}.")
    if any(
        str(nodeid) in stages for nodeid in set(stages) - set(expected_nodeids)
    ):
        issues.append("В результате есть лишние nodeid, отсутствующие в плане части.")
    junit = result.get("junit")
    if not isinstance(junit, dict):
        issues.append("В результате части нет сводки JUnit.")
    else:
        if not junit.get("exists"):
            issues.append("JUnit отсутствует или не разобран.")
        counts = junit.get("counts") or {}
        if int(counts.get("total", -1)) != len(expected_nodeids):
            issues.append(
                f"JUnit содержит {counts.get('total')!r} случаев вместо {len(expected_nodeids)}."
            )
        for key in ("failure", "error", "skipped"):
            if int(counts.get(key, 0) or 0) != 0:
                issues.append(f"В JUnit есть {key}: {counts.get(key)}.")
        if int(counts.get("passed", 0) or 0) != len(expected_nodeids):
            issues.append("Не все случаи JUnit имеют исход passed.")
        tests = junit.get("tests")
        if not isinstance(tests, list) or any(
            not isinstance(item, dict) or item.get("status") != "passed"
            for item in tests
        ):
            issues.append("JUnit содержит не только успешные случаи.")
    return issues


def aggregate_results(
    plan: Dict[str, Any],
    part_results: Sequence[Dict[str, Any]],
    *,
    expected_sha: Optional[str] = None,
    expected_run_id: Optional[str] = None,
    expected_attempt: Optional[int] = None,
    catalog: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Сверяет все части с планом и формирует итоговый отчёт."""
    issues = validate_plan(plan, expected_sha=expected_sha, catalog=catalog)
    parts = {str(part["part_id"]): part for part in (plan.get("parts") or [])}
    seen: Dict[str, Dict[str, Any]] = {}
    for result in part_results:
        part_id = str(result.get("part_id", "")) if isinstance(result, dict) else ""
        if part_id not in parts:
            issues.append(f"Результат ссылается на неизвестную часть {part_id!r}.")
            continue
        if part_id in seen:
            issues.append(f"Результат части {part_id} передан повторно.")
            continue
        seen[part_id] = result
        issues.extend(
            validate_part_result(
                plan,
                parts[part_id],
                result,
                expected_run_id=expected_run_id,
                expected_attempt=expected_attempt,
                expected_sha=expected_sha,
            )
        )
    for part_id in sorted(set(parts) - set(seen)):
        issues.append(f"Отсутствует результат части {part_id}.")
    report = {
        "schema": SCHEMA_REPORT,
        "platform": plan.get("platform"),
        "sha": plan.get("sha"),
        "level": plan.get("level"),
        "run_id": plan.get("run_id"),
        "attempt": expected_attempt,
        "plan_checksum": plan.get("plan_checksum"),
        "expected_nodeids": list(plan.get("required_nodeids") or []),
        "part_ids": sorted(seen),
        "issues": issues,
        "ok": not issues,
    }
    return report


def publication_gate(
    report: Dict[str, Any],
    *,
    platform: str,
    event: str,
    ref: str,
    sha: str,
    expected_sha: str,
) -> Tuple[bool, str]:
    """Разрешает только имитацию публикации при полном отчёте того же SHA."""
    if platform != "github":
        return False, "Публикация разрешена только для проверенного отчёта GitHub."
    if event != "push":
        return False, "Публикация разрешена только для доверенного события push."
    allowed_ref = (
        ref in ("refs/heads/dev", "refs/heads/master")
        or bool(re.fullmatch(r"refs/tags/v\d+\.\d+\.\d+", ref))
    )
    if not allowed_ref:
        return False, f"Недопустимая ссылка для публикации: {ref!r}."
    if sha != expected_sha:
        return False, "SHA ревизии не совпадает с ожидаемым для публикации."
    if not isinstance(report, dict) or report.get("schema") != SCHEMA_REPORT:
        return False, "Нет итогового отчёта независимой проверки."
    if report.get("ok") is not True or report.get("issues"):
        return False, "Итог независимой проверки неполный или неуспешный."
    if report.get("sha") != sha:
        return False, "Отчёт независимой проверки относится к другой ревизии."
    if report.get("level") not in ("full", "nightly"):
        return False, "Для публикации требуется полный или ночной уровень проверки."
    return True, "Итоговый отчёт подтверждает полный план этой ревизии."


def parse_junit_summary(path: Path) -> Dict[str, Any]:
    """Разбирает JUnit в компактную сводку для сверки с планом."""
    result: Dict[str, Any] = {
        "exists": False,
        "path": str(path),
        "tests": [],
        "counts": {"total": 0, "passed": 0, "failure": 0, "error": 0, "skipped": 0},
    }
    if not Path(path).is_file():
        return result
    try:
        root = ET.parse(path).getroot()
    except Exception as exc:
        result["parse_error"] = str(exc)
        return result
    result["exists"] = True
    counts = result["counts"]
    tests: List[Dict[str, Any]] = []
    for case in root.iter("testcase"):
        status = "passed"
        message = ""
        for tag in ("failure", "error", "skipped"):
            node = case.find(tag)
            if node is not None:
                status = tag
                message = str(node.get("message", "") or (node.text or ""))
                break
        name = str(case.get("name", ""))
        classname = str(case.get("classname", ""))
        nodeid = ""
        if name:
            module = classname.replace(".", "/") + ".py" if classname else ""
            nodeid = f"{module}::{name}" if module else name
        item = {
            "nodeid": nodeid,
            "name": name,
            "classname": classname,
            "status": status,
            "message": message[:1000],
            "time": float(case.get("time", "0") or 0),
        }
        tests.append(item)
        counts["total"] += 1
        counts[status] = counts.get(status, 0) + 1
    result["tests"] = tests
    return result


def _project_root_from_script() -> Path:
    return Path(__file__).resolve().parents[2]


def _read_json(path: str) -> Dict[str, Any]:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception as exc:
        raise VerificationError(f"Не удалось прочитать JSON {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise VerificationError(f"JSON {path} должен быть объектом.")
    return data


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Независимая коллекция, каталог и сверка результатов проверок"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    collect_parser = sub.add_parser("collect", help="собрать точный список pytest nodeid")
    collect_parser.add_argument("--output", required=True)
    collect_parser.add_argument("--project-root", default=None)

    validate_parser = sub.add_parser("validate", help="сверить каталог с коллекцией")
    validate_parser.add_argument("--collect-json", default=None)
    validate_parser.add_argument("--output", default=None)
    validate_parser.add_argument("--project-root", default=None)

    plan_parser = sub.add_parser("plan", help="построить план уровня")
    plan_parser.add_argument("--level", required=True, choices=LEVELS)
    plan_parser.add_argument("--platform", default="github", choices=["github", "gitverse"])
    plan_parser.add_argument("--sha", required=True)
    plan_parser.add_argument("--parts", type=int, default=4)
    plan_parser.add_argument("--run-id", required=True)
    plan_parser.add_argument("--collect-json", default=None)
    plan_parser.add_argument("--output", required=True)
    plan_parser.add_argument("--project-root", default=None)

    aggregate_parser = sub.add_parser("aggregate", help="сверить части и сформировать итог")
    aggregate_parser.add_argument("--plan", required=True)
    aggregate_parser.add_argument("--results", nargs="+", required=True)
    aggregate_parser.add_argument("--expected-sha", default=None)
    aggregate_parser.add_argument("--run-id", default=None)
    aggregate_parser.add_argument("--attempt", type=int, default=None)
    aggregate_parser.add_argument("--catalog", default=None)
    aggregate_parser.add_argument("--output", required=True)
    aggregate_parser.add_argument(
        "--require-complete",
        action="store_true",
        help="вернуть ненулевой код при любой недостаче",
    )

    lock_parser = sub.add_parser("lock", help="записать контрольную сумму каталога")
    lock_parser.add_argument("--output", default=None)
    lock_parser.add_argument("--project-root", default=None)

    gate_parser = sub.add_parser("gate", help="проверить допуск к публикации")
    gate_parser.add_argument("--report", required=True)
    gate_parser.add_argument("--platform", required=True)
    gate_parser.add_argument("--event", required=True)
    gate_parser.add_argument("--ref", required=True)
    gate_parser.add_argument("--sha", required=True)
    gate_parser.add_argument("--expected-sha", required=True)

    args = parser.parse_args(argv)
    try:
        if args.command == "collect":
            root = Path(args.project_root or _project_root_from_script()).resolve()
            payload = collect_pytest_nodeids(root)
            Path(args.output).parent.mkdir(parents=True, exist_ok=True)
            Path(args.output).write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            if payload["errors"]:
                for issue in payload["errors"]:
                    print(f"Ошибка коллекции: {issue}", file=sys.stderr)
                return 1
            print(f"Собрано тестов: {len(payload['nodeids'])}")
            return 0

        if args.command == "validate":
            root = Path(args.project_root or _project_root_from_script()).resolve()
            catalog = load_catalog(root)
            if args.collect_json:
                collected = _read_json(args.collect_json).get("nodeids", [])
            else:
                payload = collect_pytest_nodeids(root)
                if payload["errors"]:
                    raise VerificationError("; ".join(payload["errors"]))
                collected = payload["nodeids"]
            issues = verify_catalog_lock(root, catalog)
            issues.extend(validate_catalog_coverage(root, catalog, collected))
            payload = {
                "schema": "verification-collection-validation-v1",
                "ok": not issues,
                "collected": len(collected),
                "catalog": len(
                    {nodeid for case in catalog["cases"] for nodeid in case["nodeids"]}
                ),
                "issues": issues,
            }
            if args.output:
                Path(args.output).parent.mkdir(parents=True, exist_ok=True)
                Path(args.output).write_text(
                    json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8",
                )
            if issues:
                for issue in issues:
                    print(f"Нарушение каталога: {issue}", file=sys.stderr)
                return 1
            print(
                f"Каталог сверен с коллекцией: {payload['collected']} nodeid, "
                f"{len(catalog['cases'])} случаев."
            )
            return 0

        if args.command == "plan":
            root = Path(args.project_root or _project_root_from_script()).resolve()
            catalog = load_catalog(root)
            if args.collect_json:
                collected_payload = _read_json(args.collect_json)
                if collected_payload.get("errors"):
                    raise VerificationError(
                        "Коллекция содержит ошибки: " + "; ".join(collected_payload["errors"])
                    )
                collected = collected_payload.get("nodeids", [])
            else:
                collected_payload = collect_pytest_nodeids(root)
                if collected_payload["errors"]:
                    raise VerificationError("; ".join(collected_payload["errors"]))
                collected = collected_payload["nodeids"]
            issues = verify_catalog_lock(root, catalog)
            issues.extend(validate_catalog_coverage(root, catalog, collected))
            if issues:
                raise VerificationError("; ".join(issues))
            allowed = required_nodeids(catalog, args.level)
            if args.level == "pr":
                missing_legacy = [
                    nodeid
                    for nodeid in catalog["legacy_pr_nodeids"]
                    if str(nodeid) not in set(allowed)
                ]
                if missing_legacy:
                    raise VerificationError(
                        "PR-план потерял прежние обязательные проверки: "
                        + ", ".join(str(item) for item in missing_legacy)
                    )
            plan = make_plan(
                catalog,
                allowed,
                level=args.level,
                sha=args.sha,
                parts=args.parts,
                run_id=args.run_id,
                platform=args.platform,
            )
            issues = validate_plan(plan, expected_sha=args.sha)
            if issues:
                raise VerificationError("; ".join(issues))
            Path(args.output).parent.mkdir(parents=True, exist_ok=True)
            Path(args.output).write_text(
                json.dumps(plan, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            print(
                f"План {args.level}: {len(plan['required_nodeids'])} nodeid, "
                f"{len(plan['parts'])} частей, SHA {args.sha}."
            )
            return 0

        if args.command == "lock":
            root = Path(args.project_root or _project_root_from_script()).resolve()
            catalog = load_catalog(root)
            digest = catalog_digest(catalog)
            target = Path(args.output) if args.output else catalog_lock_path(root)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(digest + "  catalog.yaml\n", encoding="utf-8")
            print(f"Контрольная сумма каталога: {digest}")
            return 0

        if args.command == "aggregate":
            plan = _read_json(args.plan)
            results = [_read_json(path) for path in args.results]
            catalog_obj = None
            if args.catalog:
                catalog_obj = load_catalog(Path(args.catalog))
            report = aggregate_results(
                plan,
                results,
                expected_sha=args.expected_sha,
                expected_run_id=args.run_id,
                expected_attempt=args.attempt,
                catalog=catalog_obj,
            )
            Path(args.output).parent.mkdir(parents=True, exist_ok=True)
            Path(args.output).write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            if report["issues"]:
                for issue in report["issues"]:
                    print(f"Недостача доказательств: {issue}", file=sys.stderr)
                if args.require_complete:
                    return 1
            print(
                f"Итог независимой проверки: {'OK' if report['ok'] else 'НЕПОЛНЫЙ'}, "
                f"частей {len(report['part_ids'])}."
            )
            return 0 if report["ok"] or not args.require_complete else 1

        if args.command == "gate":
            report = _read_json(args.report)
            allowed, reason = publication_gate(
                report,
                platform=args.platform,
                event=args.event,
                ref=args.ref,
                sha=args.sha,
                expected_sha=args.expected_sha,
            )
            print(reason)
            return 0 if allowed else 1
    except VerificationError as exc:
        print(f"Ошибка независимой проверки: {exc}", file=sys.stderr)
        return 1
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
