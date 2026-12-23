"""Подключение штатных окон к живому экземпляру, без запуска сервера."""

import fcntl
import json
import os
from pathlib import Path
import shlex
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

from cobot import container_runtime, process, ui
from cobot.commands import instance

KINDS = ("gazebo", "rviz")


def register(parsers):
    for kind in KINDS:
        parser = parsers.add_parser(kind, help=f"подключить окно {kind} к текущему экземпляру")
        parser.set_defaults(func=run, window=kind)


def run(args):
    if not attach(process.read_instance_state(), args.window):
        raise SystemExit(1)


def world_name(settings):
    world = ET.parse(settings.digital_twin.gazebo.world).find("world")
    if world is None or not world.get("name"):
        raise ValueError("В SDF отсутствует именованный мир Gazebo")
    return world.get("name")


def _live(state):
    return bool(state and state.get("instance_id") and state.get("starttime")
                and process.process_is_owned(state["pid"], state["starttime"], state["instance_id"]))


def _path(state, kind):
    return process.state_root() / "instances" / state["instance_id"] / f"{kind}.json"


def _read(state, kind):
    try:
        record = json.loads(_path(state, kind).read_text())
    except (OSError, ValueError):
        return {}
    if record.get("instance_id") != state["instance_id"] or record.get("kind") != kind:
        return {}
    return record


def _save(state, kind, **fields):
    path = _path(state, kind)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(dict(instance_id=state["instance_id"], kind=kind, **fields),
                              ensure_ascii=False))
    tmp.replace(path)


def _owned(state, record):
    if not _live(record) or record["pid"] == state["pid"]:
        return False
    try:
        env = Path(f"/proc/{record['pid']}/environ").read_bytes().split(b"\0")
        return f"COBOT_WINDOW={record['kind']}".encode() in env
    except OSError:
        return False


def status(state):
    result = {}
    for kind in KINDS:
        record = _read(state, kind)
        opened = _owned(state, record)
        if record.get("pid") and not opened:
            record["error"] = "Окно завершено; см. cobot logs --window " + kind
        result[kind] = {**record, "open": opened}
    return result


def _environment(state, kind):
    env = os.environ.copy()
    server = Path(f"/proc/{state['pid']}/environ").read_bytes()
    keys = ("ROS_", "RMW_", "CYCLONEDDS_", "FASTRTPS_", "GZ_", "AMENT_", "COLCON_")
    for key in list(env):
        if key.startswith(keys):
            del env[key]
    for pair in server.split(b"\0"):
        key, _, value = os.fsdecode(pair).partition("=")
        if key.startswith(keys) or key in ("PATH", "PYTHONPATH", "LD_LIBRARY_PATH"):
            env[key] = value
    env.update(COBOT_WINDOW=kind, COBOT_INSTANCE_ID=state["instance_id"],
               ROS_DOMAIN_ID=state["domain"], GZ_PARTITION=state["partition"])
    return env


def _commands(state, kind):
    """Проверка готовности и клиент работают в одной сети и публичном домене."""
    from cobot.commands.run import _gui_docker_args
    docker = state["backend"] == "docker"
    root = Path("/ros2_ws") if docker else Path(state["project_dir"])
    config = "/ros2_ws/cobot-setting.yaml" if docker else state["effective_settings"]
    prefix = f"source /opt/ros/jazzy/setup.bash && source {shlex.quote(str(root))}/install/setup.bash && "
    if kind == "gazebo":
        prefix += 'export GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix iiwa_description)/share:${GZ_SIM_RESOURCE_PATH:-}" && '
        robot_name = str(state.get("robot_name") or "iiwa7")
        # Ждём загрузку робота и всех начальных объектов сцены: иначе GUI
        # может подключиться до их спавна и не отобразить объекты.
        probe_parts = [
            "gz model --list 2>/dev/null | grep -qF -- "
            + shlex.quote(f"- {robot_name}")
        ]
        scene_object_count = int(state.get("scene_object_count") or 0)
        if scene_object_count > 0:
            probe_parts.append(
                "test \"$(gz model --list 2>/dev/null | grep -c 'iiwa_obstacle_')\" "
                f"-ge {scene_object_count}"
            )
        probe = " && ".join(probe_parts)
        client = "gz sim -g"
    else:
        probe = "ros2 topic list --no-daemon --spin-time 1 | grep -Ex '/(tf|robot_description)' | grep -c ."
        probe = f'test "$({probe})" = 2'
        client = "ros2 launch iiwa_bringup rviz.launch.py setting:=" + shlex.quote(config)
    if not docker:
        return ["bash", "-c", prefix + probe], ["bash", "-c", prefix + "exec " + client], None

    server = state["container"]
    identifier = state["instance_id"]
    name = f"{server}-{kind}"
    gpu = container_runtime.detect_gpu_profile()
    args = ["docker", "run", "--rm", "--name", name,
            "--label", f"cobot.instance={identifier}", "--label", f"cobot.window={kind}",
            "--network", "container:" + server, "--ipc", "container:" + server,
            "-e", "USER=root", "-e", "ROS_DOMAIN_ID=" + state["domain"],
            "-e", "GZ_PARTITION=" + state["partition"],
            "-v", f"{state['effective_settings']}:{config}:ro",
            *_gui_docker_args(), *gpu["docker_args"]]
    for key, value in gpu["env"].items():
        args.extend(["-e", f"{key}={value}"])
    return (["docker", "exec", server, "bash", "-c", prefix + probe],
            [*args, state["image"], "bash", "-c", prefix + "exec " + client], name)


def _ready(state, probe, env, kind):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        if not _live(state) or _path(state, kind).with_name("stopping").exists():
            raise RuntimeError("Экземпляр остановлен")
        try:
            if subprocess.run(probe, env=env, capture_output=True,
                              timeout=max(.01, deadline-time.monotonic())).returncode == 0:
                return
        except subprocess.TimeoutExpired:
            break
        time.sleep(.15)
    target = f"мир {state['world']}" if kind == "gazebo" else "TF и описание робота"
    raise RuntimeError(f"За 30 с недоступны {target}; проверьте cobot status и cobot logs")


def attach(state, kind):
    if not _live(state):
        ui.error("Нет живого экземпляра. Сначала выполните cobot run.")
        return False
    path = _path(state, kind)
    if not path.parent.is_dir() or not state.get("partition"):
        ui.error("Нет параметров подключения. Перезапустите экземпляр.")
        return False
    log_path = process.log_dir() / f"{state['instance_id']}.{kind}.log"
    try:
        lock_handle = path.with_suffix(".lock").open("a")
        log = log_path.open("a")
    except OSError as exc:
        ui.error(f"Не удалось открыть файлы окна {kind}: {exc}")
        return False
    with lock_handle as lock, log:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if _owned(state, _read(state, kind)):
            ui.info(f"Окно {kind} уже открыто.")
            return True
        try:
            if kind == "gazebo" and state["mode"] != "simulation":
                raise RuntimeError("Gazebo GUI доступен только в симуляции")
            if not instance.display_available():
                raise RuntimeError("Нет DISPLAY/WAYLAND_DISPLAY. Повторите команду из графической сессии")
            env = _environment(state, kind)
            probe, cmd, container = _commands(state, kind)
            _ready(state, probe, env, kind)
            if not _live(state) or path.with_name("stopping").exists():
                raise RuntimeError("Экземпляр остановлен")
            proc = subprocess.Popen(cmd, env=env, cwd=state["project_dir"],
                                    start_new_session=True, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT)
            _save(state, kind, pid=proc.pid, starttime=process.proc_start_time(proc.pid),
                  pgid=proc.pid, container=container, log=str(log_path))
            try:
                code = proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                threading.Thread(target=proc.wait, daemon=True).start()
                ui.info(f"Запущено окно {kind}; журнал: {log_path}")
                return True
            raise RuntimeError(f"Клиент завершился с кодом {code}; проверьте установку и дисплей")
        except (OSError, RuntimeError, SystemExit, KeyError) as exc:
            error = f"Не удалось открыть {kind}: {exc}. См. cobot logs --window {kind}"
            print(error, file=log)
            if path.parent.is_dir():
                _save(state, kind, error=error, log=str(log_path))
            ui.error(error)
            return False


def _window_containers(state):
    """Возвращает имена клиентских контейнеров экземпляра по меткам."""
    if state.get("backend") != "docker" or not state.get("instance_id"):
        return []
    result = subprocess.run(
        [
            "docker", "ps", "-aq",
            "--filter", f"label=cobot.instance={state['instance_id']}",
        ],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
    )
    if result.returncode != 0:
        return []
    names = []
    for container_id in result.stdout.split():
        info = subprocess.run(
            [
                "docker", "inspect", "--format",
                '{{.Name}} {{index .Config.Labels "cobot.window"}}',
                container_id,
            ],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
        )
        parts = info.stdout.strip().split()
        if len(parts) == 2 and parts[1] in KINDS:
            name = parts[0].lstrip("/")
            if name:
                names.append(name)
    return names


def close_all(state):
    """Блокирует новые подключения до очистки и завершает только свои окна."""
    if not state.get("instance_id"):
        return
    instance_id = state["instance_id"]
    directory = _path(state, "gazebo").parent
    if directory.is_dir():
        try:
            (directory / "stopping").touch()
        except OSError:
            pass
        for kind in KINDS:
            try:
                lock_handle = _path(state, kind).with_suffix(".lock").open("a")
            except OSError:
                continue
            with lock_handle as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                record = _read(state, kind)
                name = record.get("container")
                try:
                    if name and name == f"lwc-{instance_id}-{kind}":
                        container_runtime.stop_container(
                            name, instance_id=instance_id, grace=4
                        )
                    if _owned(state, record):
                        process.terminate_owned_process(record, grace=3)
                except Exception:
                    pass
    for name in _window_containers(state):
        try:
            container_runtime.stop_container(name, instance_id=instance_id, grace=4)
        except Exception:
            pass
