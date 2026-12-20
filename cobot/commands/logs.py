"""Просмотр журнала текущего или последнего экземпляра проекта."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Optional

from cobot import process, ui


def _resolve_log(window=None) -> Optional[Path]:
    """Возвращает путь к журналу текущего либо последнего экземпляра."""
    state = process.read_instance_state()
    if state is not None:
        log_file = state.get("log_file")
        if window and log_file:
            log_file = Path(log_file).with_suffix(f".{window}.log")
        if log_file and Path(str(log_file)).is_file():
            return Path(str(log_file))
    directory = process.log_dir()
    files = sorted((p for p in directory.glob(f"*.{window}.log" if window else "*.log")
                    if window or len(p.suffixes) == 1), key=lambda path: path.stat().st_mtime, reverse=True)
    return files[0] if files else None


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду logs."""
    parser = subparsers.add_parser("logs", help="показать журнал экземпляра проекта")
    parser.add_argument(
        "-n",
        "--lines",
        type=int,
        default=200,
        help="сколько последних строк показать (по умолчанию 200)",
    )
    parser.add_argument("--path", action="store_true", help="показать только путь к журналу")
    parser.add_argument("--window", choices=("gazebo", "rviz"), help="журнал выбранного окна")
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды logs."""
    path = _resolve_log(args.window)
    if path is None:
        ui.info("Журнал экземпляра пока не создан.")
        return
    if getattr(args, "path", False):
        ui.info(str(path))
        return
    lines = max(0, int(getattr(args, "lines", 200) or 0))
    content = path.read_text(encoding="utf-8", errors="replace").splitlines()
    ui.note(f"Журнал: {path}")
    for line in content[-lines:] if lines else content:
        ui.info(line)
