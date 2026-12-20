"""Перезапуск экземпляра проекта: останов и запуск с теми же или новыми ключами."""

from __future__ import annotations

import argparse

from cobot import process, ui
from cobot.commands import run as run_command
from cobot.commands import stop as stop_command


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду restart с аргументами команды run."""
    parser = subparsers.add_parser(
        "restart",
        help="остановить текущий экземпляр и запустить новый",
    )
    run_command.add_run_arguments(parser)
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Сначала останавливает принадлежащий экземпляр, затем запускает новый."""
    run_command._validate_flags(args)
    ui.header("Перезапуск экземпляра")
    state = process.read_instance_state()
    if isinstance(state, dict) and isinstance(state.get("saved"), dict):
        args.settings = args.settings or state.get("config_path")
        args._restore = dict(state["saved"])
    code = stop_command.stop_running(quiet=False)
    if code != 0:
        raise SystemExit(code)
    run_command.run(args)
