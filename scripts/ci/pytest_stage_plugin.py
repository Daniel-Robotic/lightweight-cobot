"""Pytest-плагин стадий setup/call/teardown для независимой сверки CI."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Dict, List


_REPORTS: List[Dict[str, Any]] = []
_COLLECTED: List[str] = []


def pytest_collection_modifyitems(session, config, items) -> None:
    _COLLECTED.extend(str(item.nodeid) for item in items)


def pytest_runtest_logreport(report) -> None:
    """Записывает исход каждой стадии каждого nodeid."""
    wasxfail = getattr(report, "wasxfail", None)
    entry: Dict[str, Any] = {
        "nodeid": str(report.nodeid),
        "when": str(report.when),
        "outcome": str(report.outcome),
        "duration": float(getattr(report, "duration", 0.0) or 0.0),
        "skipped": bool(getattr(report, "skipped", False)),
        "wasxfail": wasxfail is not None,
        "xfail": wasxfail is not None,
        "longrepr": str(getattr(report, "longrepr", "") or "")[:2000],
    }
    _REPORTS.append(entry)


def pytest_sessionfinish(session, exitstatus) -> None:
    output = os.environ.get("PYTEST_STAGE_JSON", "").strip()
    if output:
        Path(output).parent.mkdir(parents=True, exist_ok=True)
        Path(output).write_text(
            json.dumps(
                {
                    "collected": sorted(set(_COLLECTED)),
                    "reports": _REPORTS,
                    "exitstatus": int(exitstatus),
                },
                ensure_ascii=False,
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
