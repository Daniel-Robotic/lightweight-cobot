"""Версия установленного пакета lightweight-cobot."""

from __future__ import annotations

import argparse
from importlib import metadata

from cobot import ui

_FALLBACK_VERSION = "2026.06.11"


def _version() -> str:
    """Возвращает версию пакета из метаданных или встроенное значение."""
    try:
        return metadata.version("lightweight-cobot")
    except metadata.PackageNotFoundError:
        return _FALLBACK_VERSION


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду version."""
    parser = subparsers.add_parser("version", help="показать версию cobot")
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Печатает версию CLI на русском."""
    ui.info(f"Lightweight Cobot (cobot), версия {_version()}")
