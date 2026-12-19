"""Состояние экземпляра проекта: процессы, порты, режим и адрес браузера."""

from __future__ import annotations

import argparse
import json
from typing import Any, Dict

from cobot import process, ui


def _status_data() -> Dict[str, Any]:
    """Формирует словарь состояния текущего экземпляра."""
    state = process.read_instance_state()
    if state is None:
        return {"running": False}
    owned = process.process_is_owned(
        int(state.get("pid", 0) or 0),
        state.get("starttime"),
        state.get("instance_id"),
    )
    if not owned:
        return {
            "running": False,
            "stale": True,
            "instance_id": state.get("instance_id"),
        }
    return {
        "running": True,
        "instance_id": state.get("instance_id"),
        "pid": state.get("pid"),
        "pgid": state.get("pgid"),
        "sid": state.get("sid"),
        "backend": state.get("backend"),
        "mode": state.get("mode"),
        "viewer": state.get("viewer"),
        "container": state.get("container"),
        "ports": state.get("ports") or {},
        "api": state.get("api") or {},
        "browser_url": state.get("browser_url"),
        "signals": state.get("signals") or [],
        "log_file": state.get("log_file"),
        "effective_settings": state.get("effective_settings"),
        "started_at": state.get("started_at"),
    }


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду status."""
    parser = subparsers.add_parser("status", help="показать состояние экземпляра проекта")
    parser.add_argument("--json", action="store_true", help="вывести состояние в JSON")
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды status."""
    data = _status_data()
    if getattr(args, "json", False):
        print(json.dumps(data, ensure_ascii=False))
        return
    if not data.get("running"):
        if data.get("stale"):
            ui.info("Запись экземпляра устарела: процесс уже не запущен.")
        else:
            ui.info("Активный экземпляр не запущен.")
        return
    ui.header("Состояние экземпляра", str(data.get("instance_id")))
    ui.info(f"  Процесс:       {data.get('pid')} ({data.get('backend')}, {data.get('mode')}, {data.get('viewer')})")
    ports = data.get("ports") or {}
    if ports:
        port_text = ", ".join(f"{name}={port}" for name, port in ports.items())
        ui.info(f"  Порты:         {port_text}")
    if data.get("browser_url"):
        ui.info(f"  Браузер:       {data.get('browser_url')}")
    if data.get("signals"):
        ui.info(f"  Сигналы:       {', '.join(data['signals'])}")
    if data.get("log_file"):
        ui.info(f"  Журнал:        {data.get('log_file')}")
