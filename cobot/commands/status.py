"""Состояние экземпляра проекта: процессы, порты, режим и окна."""

from __future__ import annotations

import argparse
import json
from typing import Any, Dict

from cobot import process, ui
from cobot.commands import windows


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
        "requested": state.get("requested", {}),
        "windows": windows.status(state),
        "domain": state.get("domain"),
        "partition": state.get("partition"),
        "world": state.get("world"),
        "resources": state.get("resources"),
        "image": state.get("image"),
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
    if data.get("partition"):
        ui.info(f"  Раздел Gazebo: {data.get('partition')}")
    if data.get("domain"):
        ui.info(f"  ROS_DOMAIN_ID: {data.get('domain')}")
    if data.get("world"):
        ui.info(f"  Мир:           {data.get('world')}")
    if data.get("resources"):
        ui.info(f"  Ресурсы GZ:    {data.get('resources')}")
    for kind, window in data["windows"].items():
        requested = "автозапуск" if data["requested"].get(kind) else "вручную"
        detail = "открыто" if window["open"] else window.get("error") or "закрыто"
        ui.info(f"  {kind} ({requested}): {detail}")
    if data.get("signals"):
        ui.info(f"  Сигналы:       {', '.join(data['signals'])}")
    if data.get("log_file"):
        ui.info(f"  Журнал:        {data.get('log_file')}")
