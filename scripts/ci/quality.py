#!/usr/bin/env python3
"""Общая проверка качества этапа «Сборка и доставка».

Проверяет компиляцию Python-модулей, синтаксис shell-скриптов, workflow
GitHub Actions и GitVerse, а также ключевые контракты плана выпуска:
форк, запрос на слияние, сбой обязательной проверки и GitVerse не выпускают
рабочие теги; метки различают варианты образов и события.
"""

from __future__ import annotations

import argparse
import json
import py_compile
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, List


SCRIPTS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPTS_DIR.parent.parent
sys.path.insert(0, str(SCRIPTS_DIR))

import pipeline  # noqa: E402
import validate_workflows  # noqa: E402


class QualityError(RuntimeError):
    """Ошибка проверки качества с русским объяснением."""


def _source_files() -> List[Path]:
    files: List[Path] = []
    for root in (PROJECT_ROOT / "cobot", SCRIPTS_DIR, PROJECT_ROOT / "tests"):
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*.py")):
            if "__pycache__" in path.parts:
                continue
            files.append(path)
    return files


def _check_python() -> int:
    files = _source_files()
    if not files:
        raise QualityError("Не найдены Python-файлы для проверки.")
    for path in files:
        try:
            py_compile.compile(str(path), doraise=True)
        except py_compile.PyCompileError as exc:
            raise QualityError(f"Синтаксическая ошибка Python в {path}: {exc}") from exc
    return len(files)


def _check_shell() -> int:
    scripts = sorted(SCRIPTS_DIR.glob("*.sh"))
    if not scripts:
        raise QualityError("В scripts/ci нет shell-сценариев.")
    checked = 0
    for script in scripts:
        result = subprocess.run(
            ["bash", "-n", str(script)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        if result.returncode != 0:
            raise QualityError(
                f"Синтаксическая ошибка shell в {script}: {result.stderr.strip()}"
            )
        checked += 1
    return checked


def _check_plans() -> None:
    revision = "a" * 40
    fork = pipeline.build_plan(
        platform="github",
        event="pull_request",
        ref="refs/pull/1/merge",
        revision=revision,
        version="test",
        is_fork=True,
    )
    if fork["publish_allowed"] or any(image["tags"] for image in fork["images"]):
        raise QualityError("Запрос из форка получил разрешение на публикацию.")
    failed = pipeline.build_plan(
        platform="github",
        event="push",
        ref="refs/heads/master",
        revision=revision,
        version="test",
        mandatory_failed=True,
    )
    if failed["publish_allowed"] or any(image["tags"] for image in failed["images"]):
        raise QualityError("Сбой обязательной проверки разрешил новые рабочие теги.")
    gitverse = pipeline.build_plan(
        platform="gitverse",
        event="push",
        ref="refs/heads/master",
        revision=revision,
        version="test",
    )
    if gitverse["publish_allowed"] or any(image["tags"] for image in gitverse["images"]):
        raise QualityError("GitVerse получил разрешение на публикацию.")
    release = pipeline.build_plan(
        platform="github",
        event="push",
        ref="refs/tags/v1.2.3",
        revision=revision,
        version="test",
    )
    tags = {image["name"]: set(image["tags"]) for image in release["images"]}
    expected = {
        "lwc": {"v1.2.3", "jazzy", f"sha-{revision}"},
        "lwc-gazebo": {"v1.2.3-gazebo", "jazzy-gazebo", f"sha-{revision}-gazebo"},
    }
    if tags != expected:
        raise QualityError(f"Метки релиза не соответствуют контракту: {tags} != {expected}")
    dev = pipeline.build_plan(
        platform="github",
        event="push",
        ref="refs/heads/dev",
        revision=revision,
        version="test",
    )
    dev_tags = {image["name"]: set(image["tags"]) for image in dev["images"]}
    if "jazzy" in dev_tags["lwc"] or "jazzy-dev" not in dev_tags["lwc"]:
        raise QualityError(f"Метки dev не соответствуют контракту: {dev_tags}")
    if "jazzy-gazebo-dev" not in dev_tags["lwc-gazebo"]:
        raise QualityError(f"Метки dev для Gazebo не соответствуют контракту: {dev_tags}")


def run_quality() -> dict[str, Any]:
    python_files = _check_python()
    shell_files = _check_shell()
    workflow_result = validate_workflows.validate_all()
    _check_plans()
    return {
        "schema": "quality-report-v1",
        "ok": True,
        "python_files": python_files,
        "shell_files": shell_files,
        "workflows": workflow_result,
        "plans": "события, метки и запреты публикации подтверждены",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Проверка качества этапа сборки и доставки")
    parser.add_argument("--report", default=None, help="куда записать JSON-отчёт")
    args = parser.parse_args()
    try:
        report = run_quality()
    except Exception as exc:  # noqa: BLE001 - единый русский вывод ошибок
        print(f"Проверка качества не пройдена: {exc}", file=sys.stderr)
        return 1
    if args.report:
        path = Path(args.report)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
    print(
        "Проверка качества пройдена: "
        f"Python-файлов {report['python_files']}, shell-скриптов {report['shell_files']}, "
        f"workflow {len(report['workflows']['files'])}, "
        f"выражений {report['workflows']['expressions']}; "
        "события, метки и запреты публикации подтверждены."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
