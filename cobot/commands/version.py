"""Версия установленного пакета lightweight-cobot."""

from __future__ import annotations

import argparse
from importlib import metadata
import re
from pathlib import Path

from cobot import ui

_FALLBACK_VERSION = "2026.06.11"


def _setup_version() -> str:
    """Читает объявленную версию из setup.py проекта, если он доступен."""
    setup_path = Path(__file__).resolve().parents[2] / "setup.py"
    if setup_path.is_file():
        match = re.search(
            r'version\s*=\s*["\']([^"\']+)["\']',
            setup_path.read_text(encoding="utf-8"),
        )
        if match:
            return match.group(1)
    return ""


def _version() -> str:
    """Возвращает версию проекта из setup.py или метаданных установленного пакета."""
    declared = _setup_version()
    if declared:
        return declared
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
