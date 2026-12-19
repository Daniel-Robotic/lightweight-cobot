"""Запуск автоматических проверок проекта по профилям через pytest.

Каждый запуск получает отдельный каталог артефактов: JUnit XML, журнал
вывода, версию и ревизию, ROS-логи, матрицу алгоритмов, сценарии торможения,
трассы и кадры при отказе. Для полных профилей отчёт сверяется с реестром
алгоритмов и обязательными сценариями остановки.
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

from cobot import process, ui
from cobot.commands import verification


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду test с профилями и артефактами."""
    parser = subparsers.add_parser(
        "test",
        help="запустить проверки проекта по профилю или через pytest",
    )
    parser.add_argument(
        "--profile",
        "--suite",
        "-p",
        dest="profile",
        default=None,
        help="профиль проверок: settings, state, cli, ros, browser, container, "
        "robustness, emergency, integration, all или contract",
    )
    parser.add_argument(
        "--list-profiles",
        action="store_true",
        help="показать доступные профили проверок и выйти",
    )
    parser.add_argument(
        "--artifacts",
        default=None,
        help="корневой каталог артефактов; каждый запуск получает отдельный подкаталог",
    )
    parser.add_argument(
        "--audit-report",
        default=None,
        help="проверить полноту существующего report.json без запуска тестов",
    )
    parser.add_argument(
        "--drop-result",
        action="append",
        default=[],
        metavar="ID",
        help="намеренно исключить результат алгоритма или сценария для проверки полноты",
    )
    parser.add_argument(
        "--require-completeness",
        action="store_true",
        help="требовать полный отчёт даже для неполного профиля",
    )
    parser.add_argument(
        "args",
        nargs=argparse.REMAINDER,
        help="аргументы pytest или профиль; по умолчанию tests/contracts",
    )
    parser.set_defaults(func=run)


def _project_dir() -> Path:
    """Возвращает корень проекта."""
    return Path(__file__).parent.parent.parent


def _print_profiles() -> None:
    """Печатает профили проверок на русском."""
    ui.header("Профили автоматической проверки", "cobot test")
    for name, data in verification.PROFILES.items():
        ui.info(f"[bold]{name}[/bold] — {data['title']}")
        ui.note(data["description"])
        if data.get("strict"):
            ui.note("Требует полного отчёта: все алгоритмы и сценарии останова.")
        ui.note("Проверки: " + ", ".join(str(item) for item in data["targets"]))
    ui.note(
        "Запуск: cobot test --profile <имя> [--artifacts <каталог>]. "
        "Произвольные аргументы pytest передаются без --profile."
    )


def _resolve_selection(
    args: argparse.Namespace,
) -> tuple[str | None, List[str], bool]:
    """Определяет профиль, цели pytest и строгость проверки полноты."""
    extra = list(getattr(args, "args", []) or [])
    profile = getattr(args, "profile", None)
    if profile:
        profile = str(profile).strip()
        if profile not in verification.PROFILES:
            ui.error(
                f"Неизвестный профиль проверок: {profile!r}. "
                f"Доступны: {', '.join(verification.PROFILES)}."
            )
            raise SystemExit(2)
    elif extra and extra[0] in verification.PROFILES and not Path(extra[0]).exists():
        profile = extra.pop(0)
    elif not extra:
        profile = "contract"
    else:
        profile = None
    strict = bool(getattr(args, "require_completeness", False))
    if profile and verification.PROFILES[profile].get("strict"):
        strict = True
    if getattr(args, "drop_result", None):
        strict = True
    return profile, extra, strict


def _artifact_root(args: argparse.Namespace) -> Path:
    """Возвращает корневой каталог артефактов запусков."""
    explicit = getattr(args, "artifacts", None)
    if explicit:
        return Path(str(explicit)).expanduser().resolve()
    env_value = os.environ.get("COBOT_TEST_ARTIFACTS", "").strip()
    if env_value:
        return Path(env_value).expanduser().resolve()
    return process.state_root() / "test-runs"


def _prepare_run_dir(root: Path) -> tuple[str, Path]:
    """Создаёт отдельный каталог запуска и его подкаталоги."""
    run_id = verification.make_run_id()
    run_dir = root / f"run-{run_id}"
    while run_dir.exists():
        run_id = verification.make_run_id()
        run_dir = root / f"run-{run_id}"
    for sub in (
        run_dir,
        run_dir / "ros_logs",
        run_dir / "results",
        run_dir / "failure_frames",
        run_dir / "screenshots",
        run_dir / "braking_traces",
        run_dir / "tmp",
    ):
        sub.mkdir(parents=True, exist_ok=True)
    return run_id, run_dir


def _pytest_arguments(
    profile: str | None,
    extra: List[str],
    junit_path: Path,
) -> List[str]:
    """Формирует аргументы pytest для профиля или произвольного запуска."""
    if profile:
        args = list(verification.PROFILES[profile]["targets"])
        args.extend(extra)
    else:
        args = list(extra)
    args.extend(
        [
            "--junitxml",
            str(junit_path),
            "-p",
            "no:cacheprovider",
            "-q",
        ]
    )
    return args


def _pytest_command(project_dir: Path, pytest_args: List[str]) -> List[str]:
    """Готовит команду pytest с загрузкой ROS 2 и собранного workspace."""
    pytest_cmd = [sys.executable, "-m", "pytest", *pytest_args]
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    install_setup = project_dir / "install" / "setup.bash"
    if not ros_setup.is_file() and not install_setup.is_file():
        return pytest_cmd
    lines = ["set -e"]
    if ros_setup.is_file():
        lines.append(f"source {shlex.quote(str(ros_setup))}")
    if install_setup.is_file():
        lines.append(f"source {shlex.quote(str(install_setup))}")
    lines.append("exec " + shlex.join(pytest_cmd))
    return ["/bin/bash", "--noprofile", "--norc", "-c", "\n".join(lines)]


def _run_streaming(
    command: List[str],
    *,
    env: Dict[str, str],
    cwd: Path,
    log_path: Path,
) -> int:
    """Запускает команду, дублируя вывод в журнал и консоль."""
    proc = process.spawn(command, env=env, cwd=str(cwd))
    try:
        with open(log_path, "w", encoding="utf-8") as log_handle:
            if proc.stdout is not None:
                for line in proc.stdout:
                    log_handle.write(line)
                    log_handle.flush()
                    if line.strip():
                        print(line, end="", flush=True)
            proc.wait()
        return int(proc.returncode or 0)
    except BaseException:
        if proc.poll() is None:
            process._kill_proc(proc)
        try:
            proc.wait(timeout=5.0)
        except Exception:
            pass
        raise


def _audit_existing_report(args: argparse.Namespace) -> None:
    """Проверяет полноту готового отчёта без запуска тестов."""
    path = Path(str(args.audit_report)).expanduser()
    if not path.is_file():
        ui.error(f"Файл отчёта не найден: {path}")
        raise SystemExit(1)
    try:
        report = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:
        ui.error(f"Не удалось прочитать отчёт {path}: {exc}")
        raise SystemExit(1)
    if not isinstance(report, dict):
        ui.error(f"Отчёт {path} должен быть JSON-объектом.")
        raise SystemExit(1)
    verification.apply_drop_results(
        report, list(getattr(args, "drop_result", []) or [])
    )
    audit = verification.audit_completeness(report, _project_dir())
    if not audit["ok"]:
        ui.header("Проверка полноты отчёта", "обнаружены пропуски")
        for issue in audit["issues"]:
            ui.error(issue)
        ui.done(False, f"Отчёт неполон: пропущено или не подтверждено {len(audit['issues'])}.")
        raise SystemExit(1)
    ui.done(
        True,
        f"Отчёт полон: подтверждено алгоритмов {len(audit['registry'])}, "
        f"сценариев торможения {len(audit['required_stop'])}.",
    )


def _collect_artifact_files(run_dir: Path) -> Dict[str, Any]:
    """Собирает трассы, ROS-логи, кадры и снимки в отдельные каталоги запуска."""
    # Трассы Motion Manager пишутся во временный каталог TMPDIR запуска.
    traces_source = run_dir / "tmp" / "iiwa_motion_traces"
    if traces_source.is_dir():
        target = run_dir / "braking_traces"
        target.mkdir(parents=True, exist_ok=True)
        for path in sorted(traces_source.glob("*.jsonl")):
            if path.is_file() and path.stat().st_size > 0:
                shutil.copy2(path, target / path.name)
    braking_traces = verification.relative_files(run_dir / "braking_traces")
    ros_logs = verification.relative_files(run_dir / "ros_logs")
    screenshots = verification.relative_files(run_dir / "screenshots")
    failure_frames = verification.relative_files(run_dir / "failure_frames")
    return {
        "braking_traces": braking_traces,
        "ros_logs": ros_logs,
        "screenshots": screenshots,
        "failure_frames": failure_frames,
    }


def run(args: argparse.Namespace) -> None:
    """Точка входа команды test."""
    if getattr(args, "list_profiles", False):
        _print_profiles()
        return
    if getattr(args, "audit_report", None):
        _audit_existing_report(args)
        return

    project_dir = _project_dir()
    profile, extra, strict = _resolve_selection(args)
    run_id, run_dir = _prepare_run_dir(_artifact_root(args))
    started_wall = time.time()
    started_mono = time.monotonic()
    version = verification.version_info(project_dir)
    verification.write_json(run_dir / "version.json", version)

    junit_path = run_dir / "junit.xml"
    pytest_args = _pytest_arguments(profile, extra, junit_path)
    command = _pytest_command(project_dir, pytest_args)

    env = os.environ.copy()
    env.update(
        {
            "COBOT_TEST_RUN_ID": run_id,
            "COBOT_TEST_PROFILE": profile or "custom",
            "COBOT_TEST_ARTIFACTS": str(run_dir),
            "COBOT_TEST_RESULTS_DIR": str(run_dir / "results"),
            "ROS_LOG_DIR": str(run_dir / "ros_logs"),
            "ROS_HOME": str(run_dir / "ros_home"),
            "TMPDIR": str(run_dir / "tmp"),
            "PYTHONUNBUFFERED": "1",
        }
    )

    title = (
        verification.PROFILES[profile]["title"]
        if profile
        else "Произвольные проверки pytest"
    )
    ui.header("Автоматическая проверка системы", title)
    ui.note(f"Запуск: {run_id}")
    ui.note(f"Артефакты: {run_dir}")

    rc = 1
    try:
        rc = _run_streaming(
            command,
            env=env,
            cwd=project_dir,
            log_path=run_dir / "output.log",
        )
    finally:
        pass

    # Проверяем, что после завершения pytest не осталось процессов этого запуска.
    orphans = verification.wait_marked_processes_absent(
        "COBOT_TEST_RUN_ID", run_id, timeout=2.0, terminate=True
    )

    junit = verification.parse_junit(junit_path)
    merged = verification.merge_contributions(run_dir)
    algorithm_results = list(merged["algorithms"].values())
    stop_results = list(merged["stop_scenarios"].values())
    drop_ids = list(getattr(args, "drop_result", []) or [])
    if drop_ids:
        drop_set = {str(item) for item in drop_ids}
        algorithm_results = [
            item for item in algorithm_results if str(item.get("id")) not in drop_set
        ]
        stop_results = [
            item for item in stop_results if str(item.get("id")) not in drop_set
        ]

    audit = verification.audit_completeness(
        {
            "algorithms": {"results": algorithm_results},
            "stop_scenarios": {"results": stop_results},
        },
        project_dir,
    )
    algorithm_matrix = {
        "registry": audit["registry"],
        "results": sorted(algorithm_results, key=lambda item: str(item.get("id", ""))),
        "missing": audit["missing_algorithms"],
        "failed": audit["failed_algorithms"],
        "complete": not audit["missing_algorithms"] and not audit["failed_algorithms"],
    }
    stop_scenarios = {
        "required": audit["required_stop"],
        "results": sorted(stop_results, key=lambda item: str(item.get("id", ""))),
        "missing": audit["missing_stop"],
        "failed": audit["failed_stop"],
        "complete": not audit["missing_stop"] and not audit["failed_stop"],
    }
    verification.write_json(run_dir / "algorithm_matrix.json", algorithm_matrix)
    verification.write_json(run_dir / "stop_scenarios.json", stop_scenarios)

    artifacts = _collect_artifact_files(run_dir)
    completeness_issues = list(audit["issues"]) if strict else []
    if strict and not audit["ok"]:
        ui.header("Проверка полноты отчёта", "обнаружены пропуски")
        for issue in audit["issues"]:
            ui.error(issue)
        if rc == 0:
            rc = 1
    if orphans:
        ui.error(
            "После запуска остались осиротевшие процессы: "
            + ", ".join(str(item["pid"]) for item in orphans)
        )
        if rc == 0:
            rc = 1

    finished_wall = time.time()
    duration = time.monotonic() - started_mono
    success = rc == 0 and not orphans and (not strict or audit["ok"])
    report = {
        "schema": "system-verification-report-v1",
        "run_id": run_id,
        "profile": profile or "custom",
        "title": title,
        "started_at": time.strftime(
            "%Y-%m-%dT%H:%M:%S%z", time.localtime(started_wall)
        ),
        "finished_at": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(finished_wall)),
        "duration_seconds": round(duration, 3),
        "command": command,
        "pytest_args": pytest_args,
        "returncode": rc,
        "success": success,
        "version": version,
        "junit": junit,
        "algorithms": {
            "registry": audit["registry"],
            "results": algorithm_matrix["results"],
            "missing": audit["missing_algorithms"],
            "failed": audit["failed_algorithms"],
            "complete": algorithm_matrix["complete"],
        },
        "stop_scenarios": {
            "required": audit["required_stop"],
            "results": stop_scenarios["results"],
            "missing": audit["missing_stop"],
            "failed": audit["failed_stop"],
            "complete": stop_scenarios["complete"],
        },
        "completeness": {
            "required": bool(strict),
            "ok": bool(audit["ok"]),
            "issues": completeness_issues or (audit["issues"] if strict else []),
        },
        "artifacts": {
            "root": str(run_dir),
            "junit": "junit.xml",
            "output_log": "output.log",
            "version": "version.json",
            "algorithm_matrix": "algorithm_matrix.json",
            "stop_scenarios": "stop_scenarios.json",
            "ros_logs": artifacts["ros_logs"],
            "braking_traces": artifacts["braking_traces"],
            "screenshots": artifacts["screenshots"],
            "failure_frames": artifacts["failure_frames"],
            "results_dir": verification.relative_files(run_dir / "results"),
        },
        "orphans": orphans,
        "intentional_dropped": sorted(str(item) for item in drop_ids),
    }
    verification.write_json(run_dir / "report.json", report)

    ui.note(f"JUnit: {junit_path}")
    ui.note(f"Отчёт: {run_dir / 'report.json'}")
    ui.note(f"Артефакты запуска: {run_dir}")
    counts = junit["counts"]
    ui.note(
        f"Проверок: {counts['total']} (успешно {counts['passed']}, "
        f"ошибок {counts['failure'] + counts['error']}, пропущено {counts['skipped']})"
    )
    if rc != 0:
        ui.error(f"Автоматическая проверка завершилась с кодом {rc}.")
        ui.done(False, "Проверка не пройдена")
        raise SystemExit(rc if 0 < rc < 256 else 1)
    ui.done(True, "Автоматическая проверка завершена")
