"""Pytest-плагин независимой коллекции nodeid для CI-проверки полноты."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import List


_COLLECTED: List[str] = []
_ERRORS: List[str] = []
_DESELECTED: List[str] = []


def pytest_collection_modifyitems(session, config, items) -> None:
    """Сохраняет точные nodeid после завершения сбора."""
    _COLLECTED.extend(str(item.nodeid) for item in items)


def pytest_deselected(items) -> None:
    """Фиксирует неожиданный deselect при сборе."""
    _DESELECTED.extend(str(item.nodeid) for item in items)


def pytest_collectreport(report) -> None:
    """Фиксирует ошибки сбора, включая ошибки импорта."""
    if report.failed:
        detail = str(getattr(report, "longrepr", "") or "")[:2000]
        _ERRORS.append(f"{report.nodeid}: {detail}")


def pytest_sessionfinish(session, exitstatus) -> None:
    """Записывает результат коллекции в JSON, указанный окружением."""
    output = os.environ.get("PYTEST_COLLECT_JSON", "").strip()
    if output:
        Path(output).write_text(
            json.dumps(
                {
                    "nodeids": sorted(set(_COLLECTED)),
                    "errors": list(_ERRORS),
                    "deselected": sorted(set(_DESELECTED)),
                    "exitstatus": int(exitstatus),
                },
                ensure_ascii=False,
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
