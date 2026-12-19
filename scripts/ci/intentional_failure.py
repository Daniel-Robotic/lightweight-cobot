#!/usr/bin/env python3
"""Проверка намеренного отказа: падающая проверка обязана дать ненулевой код.

Создаёт временный падающий тест pytest, запускает его и подтверждает, что
команда завершилась ошибкой и оставила JUnit с failure. Если тест внезапно
проходит, сценарий сам завершается ошибкой.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="Подтвердить намеренный отказ проверки")
    parser.add_argument(
        "--report",
        default="dist/intentional-failure/report.json",
        help="куда записать JSON-отчёт о намеренном отказе",
    )
    args = parser.parse_args()
    report_path = Path(args.report).resolve()
    work_dir = report_path.parent
    work_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="intentional-failure-") as tmp:
        tmp_path = Path(tmp)
        test_file = tmp_path / "test_intentional_failure.py"
        test_file.write_text(
            "def test_intentional_failure():\n"
            "    assert False, 'намеренный сбой проверки сборки и доставки'\n",
            encoding="utf-8",
        )
        junit_path = tmp_path / "junit.xml"
        result = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                "-q",
                str(test_file),
                "--junitxml",
                str(junit_path),
                "-p",
                "no:cacheprovider",
            ],
            cwd=str(tmp_path),
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        failure_xml = False
        if junit_path.is_file():
            tree = ET.parse(junit_path)
            failure_xml = bool(
                list(tree.getroot().iter("failure"))
                or list(tree.getroot().iter("error"))
            )
        report = {
            "schema": "intentional-failure-report-v1",
            "returncode": result.returncode,
            "expected_failure_confirmed": bool(
                result.returncode != 0 and failure_xml
            ),
            "junit_failure": bool(failure_xml),
            "output_tail": (result.stdout + "\n" + result.stderr)[-2000:],
        }
        report_path.write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
    if not report["expected_failure_confirmed"]:
        print(
            "Ошибка: намеренный сбой не подтверждён (проверка завершилась с кодом "
            f"{report['returncode']}, JUnit failure={report['junit_failure']}).",
            file=sys.stderr,
        )
        return 1
    print(
        "Намеренный отказ подтверждён: проверка завершилась с ненулевым кодом "
        f"{report['returncode']}, JUnit содержит failure. Отчёт: {report_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
