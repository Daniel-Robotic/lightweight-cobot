#!/usr/bin/env python3
"""Исполнение одной части плана независимой проверки с JSON стадий и JUnit."""

from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

SCRIPTS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPTS_DIR.parent.parent
sys.path.insert(0, str(SCRIPTS_DIR))

import verification  # noqa: E402


class PartError(RuntimeError):
    """Ошибка исполнения части плана."""


def _load_plan(path: Path, expected_sha: Optional[str]) -> Dict[str, Any]:
    try:
        plan = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise PartError(f"Не удалось прочитать план {path}: {exc}") from exc
    issues = verification.validate_plan(plan, expected_sha=expected_sha)
    if issues:
        raise PartError("; ".join(issues))
    return plan


def _select_part(plan: Dict[str, Any], part_id: Optional[str], part_index: Optional[int]) -> Dict[str, Any]:
    parts = plan.get("parts") or []
    if part_id is not None:
        found = [part for part in parts if str(part.get("part_id")) == str(part_id)]
        if len(found) != 1:
            raise PartError(f"Часть {part_id!r} не найдена в плане.")
        return found[0]
    if part_index is not None:
        found = [part for part in parts if int(part.get("index", -1)) == int(part_index)]
        if len(found) != 1:
            raise PartError(f"Часть с индексом {part_index!r} не найдена в плане.")
        return found[0]
    raise PartError("Не указана часть плана (--part-id или --part-index).")


def _command(project_root: Path, output_dir: Path, nodeids: Sequence[str]) -> List[str]:
    junit = output_dir / "junit.xml"
    stage_json = output_dir / "stages.json"
    env = {k: v for k, v in os.environ.items() if k != "PYTEST_ADDOPTS"}
    env["PYTEST_STAGE_JSON"] = str(stage_json)
    pytest_cmd = [
        sys.executable,
        "-m",
        "pytest",
        "-q",
        "--junitxml",
        str(junit),
        "-p",
        "no:cacheprovider",
        "-p",
        "pytest_stage_plugin",
        *nodeids,
    ]
    lines = ["set -e"]
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    install_setup = project_root / "install" / "setup.bash"
    if ros_setup.is_file():
        lines.append(f"source {shlex.quote(str(ros_setup))}")
    if install_setup.is_file():
        lines.append(f"source {shlex.quote(str(install_setup))}")
    lines.append("exec " + shlex.join(pytest_cmd))
    return ["/bin/bash", "--noprofile", "--norc", "-c", "\n".join(lines)]


def run_part(
    *,
    project_root: Path,
    plan_path: Path,
    part_id: Optional[str],
    part_index: Optional[int],
    run_id: str,
    attempt: int,
    seed: str,
    expected_sha: Optional[str],
    output_dir: Path,
) -> Dict[str, Any]:
    plan = _load_plan(plan_path, expected_sha)
    part = _select_part(plan, part_id, part_index)
    output_dir.mkdir(parents=True, exist_ok=True)
    nodeids = [str(item) for item in part.get("nodeids", [])]
    if not nodeids:
        raise PartError(f"Часть {part.get('part_id')} пуста.")
    env = {k: v for k, v in os.environ.items() if k != "PYTEST_ADDOPTS"}
    env["PYTHONPATH"] = str(SCRIPTS_DIR) + os.pathsep + env.get("PYTHONPATH", "")
    env["PYTEST_STAGE_JSON"] = str(output_dir / "stages.json")
    env["VERIFICATION_RUN_ID"] = str(run_id)
    env["VERIFICATION_ATTEMPT"] = str(attempt)
    env["VERIFICATION_SEED"] = str(seed)
    command = _command(project_root, output_dir, nodeids)
    proc = subprocess.run(
        command,
        cwd=str(project_root),
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=90 * 60,
    )
    log_path = output_dir / "output.log"
    log_path.write_text(
        f"$ {shlex.join(command)}\n\nSTDOUT:\n{proc.stdout}\n\nSTDERR:\n{proc.stderr}\n",
        encoding="utf-8",
    )
    stages: Dict[str, Any] = {}
    stages_path = output_dir / "stages.json"
    if stages_path.is_file():
        try:
            stages = json.loads(stages_path.read_text(encoding="utf-8"))
        except Exception as exc:
            raise PartError(f"Не удалось разобрать JSON стадий {stages_path}: {exc}") from exc
    junit = verification.parse_junit_summary(output_dir / "junit.xml")
    result: Dict[str, Any] = {
        "schema": verification.SCHEMA_PART,
        "part_id": str(part.get("part_id")),
        "plan_checksum": plan.get("plan_checksum"),
        "sha": plan.get("sha"),
        "run_id": run_id,
        "attempt": attempt,
        "seed": seed,
        "part_checksum": part.get("checksum"),
        "nodeids": nodeids,
        "returncode": int(proc.returncode),
        "cancelled": bool(os.environ.get("VERIFICATION_CANCELLED") == "1"),
        "stages": stages,
        "junit": junit,
    }
    (output_dir / "part-result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    issues = verification.validate_part_result(
        plan,
        part,
        result,
        expected_run_id=run_id,
        expected_attempt=attempt,
        expected_sha=expected_sha,
    )
    if issues:
        raise PartError("; ".join(issues))
    return result


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Исполнить часть плана независимой проверки")
    parser.add_argument("--plan", required=True)
    parser.add_argument("--part-id", default=None)
    parser.add_argument("--part-index", type=int, default=None)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--attempt", type=int, default=1)
    parser.add_argument("--seed", default="1214")
    parser.add_argument("--expected-sha", default=None)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--project-root", default=None)
    args = parser.parse_args(argv)
    try:
        run_part(
            project_root=Path(args.project_root or PROJECT_ROOT).resolve(),
            plan_path=Path(args.plan),
            part_id=args.part_id,
            part_index=args.part_index,
            run_id=args.run_id,
            attempt=args.attempt,
            seed=args.seed,
            expected_sha=args.expected_sha,
            output_dir=Path(args.output_dir).resolve(),
        )
    except PartError as exc:
        print(f"Ошибка части независимой проверки: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
