"""Контракты выбора окон и удаления браузерной сцены."""
import os
import subprocess
import sys
import time
from argparse import ArgumentParser
from pathlib import Path

import pytest
import yaml

from cobot.commands import run

ROOT = Path(__file__).resolve().parents[2]


def test_native_only():
    assert not (ROOT / "src/iiwa_visualization").exists()
    cfg = yaml.safe_load((ROOT / "cobot-setting.yaml").read_text(encoding="utf-8"))
    assert cfg["runtime"]["viewer"] == "headless"
    assert "visualization" not in cfg
    assert cfg["web"]["enabled"] and cfg["foxglove"]["enabled"]
    assert (ROOT / "src/iiwa_web/iiwa_web/routers/ws.py").exists()
    assert not list((ROOT / "src").glob("iiwa_visualization*"))
    for manifest in (ROOT / "src").glob("*/package.xml"):
        assert "iiwa_visualization" not in manifest.read_text(encoding="utf-8")
    dockerfile = (ROOT / "docker/jazzy/lwc-gazebo/Dockerfile").read_text(encoding="utf-8")
    assert "iiwa_visualization" not in dockerfile
    assert "gz-launch-vendor" not in dockerfile


def _collect_route_paths(routes, prefix: str = "", seen=None) -> set[str]:
    """Рекурсивно собирает пути маршрутов, включая вложенные роутеры FastAPI."""
    if seen is None:
        seen = set()
    paths: set[str] = set()
    for route in routes or ():
        if id(route) in seen:
            continue
        seen.add(id(route))
        raw_path = getattr(route, "path", "")
        path = str(raw_path) if raw_path else ""
        if path:
            if prefix and not (
                path == prefix or path.startswith(prefix.rstrip("/") + "/")
            ):
                full_path = f"{prefix.rstrip('/')}/{path.lstrip('/')}"
            else:
                full_path = path
            paths.add(full_path)
        else:
            full_path = prefix
        for attribute in ("routes", "original_router", "router", "app"):
            nested = getattr(route, attribute, None)
            if nested is None:
                continue
            child_routes = (
                nested
                if isinstance(nested, (list, tuple))
                else getattr(nested, "routes", None)
            )
            if isinstance(child_routes, (list, tuple)):
                paths |= _collect_route_paths(child_routes, full_path, seen)
    return paths


def test_api_contracts_preserved_without_scene():
    """Удаление сцены не меняет маршруты REST и WebSocket /api/v1."""
    from iiwa_web.main import create_app

    app = create_app()
    paths = set(app.openapi()["paths"])
    expected = {
        "/api/v1/system/health",
        "/api/v1/robot/joints",
        "/api/v1/motion/status",
        "/api/v1/motion/stop",
        "/api/v1/simulation/status",
        "/api/v1/scene/objects",
        "/api/v1/scene/collision",
        "/api/v1/cameras",
        "/api/v1/cameras/{camera_id}/rgb",
        "/api/v1/cameras/{camera_id}/depth",
        "/api/v1/cameras/{camera_id}/points",
        "/api/v1/cameras/{camera_id}/info",
        "/api/v1/trajectories",
        "/api/v1/positions",
        "/api/v1/planners",
        "/api/v1/tasks/{task_id}",
        "/api/v1/servo/status",
    }
    missing = expected - paths
    assert not missing, f"Пропали маршруты API: {sorted(missing)}"
    assert not any("visualization" in path or "gzweb" in path for path in paths)
    route_paths = _collect_route_paths(app.routes)
    assert {
        "/api/v1/ws/telemetry",
        "/api/v1/ws/cameras/{camera_id}/{stream}",
        "/api/v1/ws/servo",
    } <= route_paths


def test_independent_lifetime():
    launch = ROOT / "src/iiwa_bringup/launch"
    assert "Shutdown" not in (launch / "supported/rviz_nodes.py").read_text()
    assert (launch / "rviz.launch.py").is_file()
    assert "gz" in (launch / "iiwa.launch.py").read_text()


def test_rviz_node_receives_moveit_kinematics_and_joint_limits():
    """RViz должен получать деревья параметров MoveIt, а не обёрнутые YAML-файлы."""
    import sys
    from types import SimpleNamespace

    sys.path.insert(0, str(ROOT / "src/iiwa_bringup/launch"))
    try:
        from supported.rviz_nodes import make_rviz_nodes
    finally:
        sys.path.pop(0)

    settings = SimpleNamespace(
        digital_twin=SimpleNamespace(rviz=SimpleNamespace(config="/tmp/rviz_moveit.rviz"))
    )
    kinematics = {
        "robot_description_kinematics": {
            "iiwa_arm": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_timeout": 0.005,
            }
        }
    }
    joint_limits = {
        "robot_description_planning": {
            "joint_limits": {
                "joint1": {"has_position_limits": True, "min_position": -2.97, "max_position": 2.97}
            }
        }
    }
    moveit_configs = SimpleNamespace(
        robot_description={"robot_description": "<robot/>"},
        robot_description_semantic={"robot_description_semantic": "<robot/>"},
        planning_pipelines={"planning_pipelines": ["ompl"]},
        robot_description_kinematics=kinematics,
        joint_limits=joint_limits,
    )

    nodes = make_rviz_nodes(settings, moveit_configs, use_sim_time=True)
    assert len(nodes) == 1
    node = nodes[0]
    assert node.node_package == "rviz2"
    assert node.node_executable == "rviz2"
    resolved = {}
    for item in node._Node__parameters:
        assert not isinstance(item, str), f"RViz получил путь к YAML вместо параметров: {item}"
        if not isinstance(item, dict):
            continue
        for key, value in item.items():
            if isinstance(key, tuple):
                name = "".join(getattr(part, "text", str(part)) for part in key)
            else:
                name = str(key)
            resolved[name] = value
    from launch import LaunchContext
    from launch.utilities import perform_substitutions

    context = LaunchContext()
    assert node.additional_env is not None, "RViz не получил окружение для C-локали"
    env = {
        perform_substitutions(context, key): perform_substitutions(context, value)
        for key, value in node.additional_env
    }
    assert env.get("LC_NUMERIC") == "C", (
        f"RViz должен разбирать дробные параметры в C-локали, получено окружение: {env}"
    )
    assert "robot_description_kinematics.iiwa_arm.kinematics_solver_timeout" in resolved
    assert resolved["robot_description_kinematics.iiwa_arm.kinematics_solver_timeout"] == 0.005
    assert "robot_description_planning.joint_limits.joint1.min_position" in resolved
    assert resolved["robot_description_planning.joint_limits.joint1.min_position"] == -2.97
    assert resolved["use_sim_time"] is True


@pytest.mark.parametrize("flags", [["--web"], ["--headless", "--rviz"], ["--real", "--gui"]])
def test_rejected(flags):
    parser = ArgumentParser()
    run.add_run_arguments(parser)
    with pytest.raises(SystemExit):
        run._validate_flags(parser.parse_args(flags))


def test_legacy_and_explicit_choice(tmp_path, monkeypatch):
    parser = ArgumentParser()
    run.add_run_arguments(parser)
    cfg = yaml.safe_load((ROOT / "cobot-setting.yaml").read_text())
    cfg["runtime"].update(viewer="web", rviz=True)
    cfg["visualization"] = {"server": {"port": 9999}}
    path = tmp_path / "legacy.yaml"
    path.write_text(yaml.safe_dump(cfg))
    with pytest.warns(UserWarning, match="устар"):
        base = run._load_base_settings(path)
    assert base.runtime.viewer == "headless" and not base.runtime.rviz
    assert base.web.port == 8007 and "visualization" not in base.to_dict()
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    args = parser.parse_args([])
    args._restore = {"viewer": "web", "rviz": True, "api_enabled": False}
    with pytest.warns(UserWarning, match="устар"):
        result = run._resolve_effective_settings(path, args, base)
    assert result["viewer"] == "headless" and not result["rviz"] and not result["api_enabled"]
    cfg.pop("visualization")
    cfg["runtime"]["viewer"] = "gui"
    path.write_text(yaml.safe_dump(cfg))
    base = run._load_base_settings(path)
    for flags, gui, rviz in [([], True, True), (["--headless"], False, False),
                             (["--gui"], True, False), (["--rviz"], False, True),
                             (["--real", "--rviz"], False, True)]:
        result = run._resolve_effective_settings(path, parser.parse_args(flags), base)
        assert (result["viewer"] == "gui", result["rviz"]) == (gui, rviz)
    args = parser.parse_args([])
    args._restore = {"backend": "local", "mode": "simulation", "viewer": "gui",
                     "rviz": True, "api_enabled": False, "foxglove_enabled": False,
                     "cameras": []}
    restored = run._resolve_effective_settings(path, args, base)
    assert restored["viewer"] == "gui" and restored["rviz"] is True
    assert restored["api_enabled"] is False and restored["cameras"] == []


def _wait_dead(pid, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        state_path = Path(f"/proc/{pid}/stat")
        if state_path.exists():
            state = state_path.read_text(encoding="utf-8").rsplit(")", 1)[1].split()[0]
            if state == "Z":
                return True
        time.sleep(0.05)
    return False


def test_window_owner_status_and_cleanup(tmp_path, monkeypatch):
    """status различает живые окна, устаревший PID не трогается, close_all убивает только свои."""
    monkeypatch.setenv("COBOT_STATE_DIR", str(tmp_path / "state"))
    from cobot import process
    from cobot.commands import windows

    env = dict(os.environ)
    env["COBOT_INSTANCE_ID"] = "inst12"
    server = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(60)"], env=env
    )
    own = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(60)"],
        env={**env, "COBOT_WINDOW": "gazebo"},
        start_new_session=True,
    )
    foreign = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    try:
        state = {
            "instance_id": "inst12",
            "pid": server.pid,
            "starttime": process.proc_start_time(server.pid),
            "backend": "local",
            "project_dir": str(ROOT),
            "mode": "simulation",
            "effective_settings": str(tmp_path / "effective.yaml"),
            "domain": "0",
            "partition": "cobot-inst12",
            "world": "workspace",
        }
        process.instance_dir("inst12")
        windows._save(
            state, "gazebo", pid=own.pid, starttime=process.proc_start_time(own.pid),
            pgid=own.pid, container=None, log=str(tmp_path / "gazebo.log"),
        )
        status = windows.status(state)
        assert status["gazebo"]["open"] is True
        assert status["rviz"]["open"] is False and not status["rviz"].get("error")

        windows.close_all(state)
        assert _wait_dead(own.pid), "Собственное окно не завершено"
        assert server.poll() is None, "close_all затронул сервер"
        assert foreign.poll() is None, "close_all затронул чужой процесс"

        # Устаревшая запись с чужим PID не считается открытой и не убивается.
        windows._save(
            state, "rviz", pid=foreign.pid, starttime=1, pgid=foreign.pid,
            container=None, log=str(tmp_path / "rviz.log"),
        )
        stale = windows.status(state)
        assert stale["rviz"]["open"] is False
        assert "завершено" in stale["rviz"]["error"]
        assert foreign.poll() is None, "Чужой PID принят за окно экземпляра"
    finally:
        for proc in (own, foreign, server):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
