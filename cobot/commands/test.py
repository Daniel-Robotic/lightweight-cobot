"""Запуск локальных проверок проекта через pytest."""

from __future__ import annotations

import argparse
import sys

from cobot import process, ui


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду test."""
    parser = subparsers.add_parser("test", help="запустить проверки проекта через pytest")
    parser.add_argument(
        "args",
        nargs=argparse.REMAINDER,
        help="аргументы pytest; по умолчанию tests/contracts",
    )
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды test."""
    from pathlib import Path

    project_dir = Path(__file__).parent.parent.parent
    extra = list(getattr(args, "args", []) or [])
    if not extra:
        extra = ["tests/contracts"]
    ui.header("Проверки проекта", "pytest")
    rc = process.stream(
        [sys.executable, "-m", "pytest", "-q", *extra],
        cwd=str(project_dir),
    )
    if rc != 0:
        ui.error(f"Проверки завершились с кодом {rc}.")
        raise SystemExit(rc if rc > 0 else 1)
