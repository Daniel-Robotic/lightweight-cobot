"""Общие функции автоматической проверки системы этапа 16.

Модуль хранит раздельные профили локальных проверок этапов 01–15, реестр
зарегистрированных алгоритмов MoveIt и обязательных сценариев торможения,
а также сборку и проверку полноты отчёта запуска.
"""

from __future__ import annotations

import json
import os
import re
import socket
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional

import yaml


# Профили запускаются раздельно и переиспользуют локальные контрактные тесты.
PROFILES: Dict[str, Dict[str, Any]] = {
    "contract": {
        "title": "Все контрактные проверки",
        "description": "Локальные проверки этапов 01–15 в tests/contracts.",
        "targets": ["tests/contracts"],
        "strict": False,
    },
    "settings": {
        "title": "Настройки",
        "description": "Изолированные проверки приоритета, валидации и эффективных значений настроек.",
        "targets": ["tests/contracts/test_runtime_settings.py"],
        "strict": False,
    },
    "state": {
        "title": "Автомат состояний",
        "description": "Изолированные контракты профиля торможения и отсутствия обходов состояния.",
        "targets": [
            "tests/contracts/test_controlled_stop.py::test_profile_and_single_stop_path_contract",
            "tests/contracts/test_motion_ownership.py::test_web_trajectory_adapter_has_no_direct_controller_publish",
        ],
        "strict": False,
    },
    "cli": {
        "title": "Терминальное управление",
        "description": "Проверки cobot CLI этапа 14 на изолированных запусках и адаптере.",
        "targets": ["tests/contracts/test_cobot_cli.py"],
        "strict": False,
    },
    "ros": {
        "title": "ROS launch-проверки",
        "description": "Проверки Gazebo, TF, MoveIt, камер, Motion Manager, REST и сцены этапов 03–12.",
        "targets": [
            "tests/contracts/test_gazebo_runtime.py",
            "tests/contracts/test_robot_workspace.py",
            "tests/contracts/test_moveit_planning.py",
            "tests/contracts/test_rgbd_cameras.py",
            "tests/contracts/test_controlled_stop.py",
            "tests/contracts/test_motion_ownership.py",
            "tests/contracts/test_trajectory_store.py",
            "tests/contracts/test_planning_benchmarks.py",
            "tests/contracts/test_robot_api.py",
            "tests/contracts/test_simulation_scene.py",
        ],
        "strict": False,
    },
    "browser": {
        "title": "Браузер и сцена",
        "description": "Проверки интерактивной сцены Gzweb в настоящем headless Chrome.",
        "targets": ["tests/contracts/test_browser_viewer.py"],
        "strict": False,
    },
    "container": {
        "title": "Контейнеры",
        "description": "Проверки Docker-образов, рендеринга без GPU и версий этапа 15.",
        "targets": ["tests/contracts/test_container_runtime.py"],
        "strict": False,
    },
    "robustness": {
        "title": "Отказы и гонки",
        "description": "Отказ моста, сброс часов и мира, потеря обратной связи и гонка запросов.",
        "targets": [
            "tests/contracts/test_simulation_scene.py::test_consistency_bridge_loss_and_world_reset",
            "tests/contracts/test_gazebo_runtime.py::test_time_isolation_pause_stops_clock_but_not_monotonic_diagnostics",
            "tests/contracts/test_controlled_stop.py::test_fault_stale_joint_timeout_profile_and_safety",
            "tests/contracts/test_controlled_stop.py::test_unified_stop_sources_sequence_trigger_and_action_cancel",
            "tests/contracts/test_robot_api.py::test_09_priority_locked_telemetry_reconnect_and_api_restart",
        ],
        "strict": False,
    },
    "emergency": {
        "title": "Аварийный сценарий",
        "description": "Потеря /joint_states во время останова: FAULT, отсутствие новых целей, без зависания.",
        "targets": ["tests/system/test_emergency_feedback_loss.py"],
        "strict": False,
    },
    "integration": {
        "title": "Сквозная интеграция",
        "description": (
            "Модель, семь осей, контроллеры, TF, MoveIt, две RGB-D камеры, REST, "
            "реальный браузер, CLI и аварийный сценарий с полным отчётом."
        ),
        "targets": [
            "tests/system/test_integration_profile.py",
            "tests/system/test_emergency_feedback_loss.py",
        ],
        "strict": True,
    },
    "all": {
        "title": "Полная проверка",
        "description": "Все контрактные проверки этапов 01–15 и системные сценарии этапа 16.",
        "targets": [
            "tests/contracts/test_package_boundaries.py",
            "tests/contracts/test_runtime_settings.py",
            "tests/contracts/test_gazebo_runtime.py",
            "tests/contracts/test_robot_workspace.py",
            "tests/contracts/test_simulation_scene.py",
            "tests/contracts/test_rgbd_cameras.py",
            "tests/contracts/test_moveit_planning.py",
            "tests/contracts/test_motion_ownership.py",
            "tests/contracts/test_controlled_stop.py",
            "tests/contracts/test_trajectory_store.py",
            "tests/contracts/test_planning_benchmarks.py",
            "tests/contracts/test_robot_api.py",
            "tests/contracts/test_browser_viewer.py",
            "tests/contracts/test_cobot_cli.py",
            "tests/contracts/test_container_runtime.py",
            "tests/system",
        ],
        "strict": True,
    },
}


# Обязательные проверки торможения и останова, сверяемые с отчётом.
MANDATORY_STOP_SCENARIOS: Dict[str, str] = {
    "plan_only_no_drive": "plan_only строит план без команд приводу",
    "execute_moves_seven_axes": "execute реально двигает семь осей",
    "stop_to_idle": "контролируемый stop подтверждает IDLE",
    "braking_trace": "трасса торможения Ruckig записана и завершена",
    "stop_and_lock_to_locked": "stop-and-lock переводит в LOCKED",
    "reset_after_lock": "reset снимает LOCKED после свежего покоя",
    "feedback_loss_fault": "потеря /joint_states во время останова даёт FAULT без новых целей",
}


class CompletenessError(RuntimeError):
    """Ошибка неполноты отчёта автоматической проверки."""

    def __init__(self, issues: List[str]) -> None:
        self.issues = list(issues)
        super().__init__("; ".join(self.issues))


def algorithm_registry(project_dir: Path) -> List[str]:
    """Возвращает реестр зарегистрированных алгоритмов планирования из профилей."""
    project_dir = Path(project_dir)
    candidates = [
        project_dir / "src" / "iiwa_config" / "config" / "moveit" / "ompl_planning.yaml",
        project_dir
        / "install"
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "moveit"
        / "ompl_planning.yaml",
    ]
    ompl_path = next((path for path in candidates if path.is_file()), None)
    if ompl_path is None:
        raise FileNotFoundError(
            "Не найден профиль ompl_planning.yaml для реестра алгоритмов MoveIt"
        )
    data = yaml.safe_load(ompl_path.read_text(encoding="utf-8")) or {}
    configured = data.get("planner_configs")
    if not isinstance(configured, dict) or not configured:
        raise ValueError("В ompl_planning.yaml отсутствует planner_configs")
    ids = [f"ompl/{name}" for name in sorted(str(key) for key in configured.keys())]
    for name in ("PTP", "LIN", "CIRC", "SEQUENCE"):
        ids.append(f"pilz_industrial_motion_planner/{name}")
    ids.extend(["chomp/CHOMP", "stomp/STOMP"])
    return sorted(set(ids))


def stop_scenario_registry() -> List[str]:
    """Возвращает список обязательных сценариев торможения и останова."""
    return sorted(MANDATORY_STOP_SCENARIOS)


def _result_success(item: Any) -> bool:
    """Считает результат успешным только при явном подтверждении."""
    if not isinstance(item, dict):
        return False
    if item.get("success") is not True:
        return False
    status = str(item.get("status", "passed")).lower()
    return status in ("passed", "ok", "success", "succeeded")


def audit_completeness(report: Dict[str, Any], project_dir: Path) -> Dict[str, Any]:
    """Сверяет отчёт с реестром алгоритмов и обязательными сценариями останова."""
    algorithms = algorithm_registry(project_dir)
    required_stop = stop_scenario_registry()
    algorithm_node = report.get("algorithms")
    if not isinstance(algorithm_node, dict):
        algorithm_node = {}
    stop_node = report.get("stop_scenarios")
    if not isinstance(stop_node, dict):
        stop_node = {}
    algorithm_results = {
        str(item.get("id")): item
        for item in (algorithm_node.get("results") or [])
        if isinstance(item, dict) and item.get("id") is not None
    }
    stop_results = {
        str(item.get("id")): item
        for item in (stop_node.get("results") or [])
        if isinstance(item, dict) and item.get("id") is not None
    }
    missing_algorithms = [name for name in algorithms if name not in algorithm_results]
    failed_algorithms = [
        name
        for name in algorithms
        if name in algorithm_results and not _result_success(algorithm_results[name])
    ]
    missing_stop = [name for name in required_stop if name not in stop_results]
    failed_stop = [
        name
        for name in required_stop
        if name in stop_results and not _result_success(stop_results[name])
    ]
    issues: List[str] = []
    for name in missing_algorithms:
        issues.append(f"Отсутствует результат зарегистрированного алгоритма: {name}")
    for name in failed_algorithms:
        issues.append(f"Зарегистрированный алгоритм не подтверждён: {name}")
    for name in missing_stop:
        issues.append(
            f"Отсутствует результат обязательной проверки торможения/останова: {name}"
        )
    for name in failed_stop:
        issues.append(
            f"Обязательная проверка торможения/останова не подтверждена: {name}"
        )
    return {
        "registry": algorithms,
        "required_stop": required_stop,
        "missing_algorithms": missing_algorithms,
        "failed_algorithms": failed_algorithms,
        "missing_stop": missing_stop,
        "failed_stop": failed_stop,
        "ok": not issues,
        "issues": issues,
    }


def apply_drop_results(report: Dict[str, Any], drop_ids: Iterable[str]) -> List[str]:
    """Удаляет указанные результаты из отчёта для проверки полноты."""
    dropped = [str(item) for item in drop_ids if str(item)]
    if not dropped:
        return []
    drop_set = set(dropped)
    for section in ("algorithms", "stop_scenarios"):
        node = report.get(section)
        if not isinstance(node, dict):
            continue
        results = node.get("results")
        if isinstance(results, list):
            node["results"] = [
                item
                for item in results
                if not (isinstance(item, dict) and str(item.get("id")) in drop_set)
            ]
    report["intentional_dropped"] = sorted(drop_set)
    return dropped


def merge_contributions(run_dir: Path) -> Dict[str, Any]:
    """Объединяет вклады тестовых сценариев из каталога results/."""
    results_dir = Path(run_dir) / "results"
    merged: Dict[str, Any] = {
        "algorithms": {},
        "stop_scenarios": {},
        "sources": [],
        "other": {},
    }
    if not results_dir.is_dir():
        return merged
    for path in sorted(results_dir.glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            continue
        if not isinstance(data, dict):
            continue
        merged["sources"].append(path.name)
        for item in data.get("algorithms") or []:
            if isinstance(item, dict) and item.get("id") is not None:
                merged["algorithms"][str(item["id"])] = item
        for item in data.get("stop_scenarios") or []:
            if isinstance(item, dict) and item.get("id") is not None:
                merged["stop_scenarios"][str(item["id"])] = item
        for key, value in data.items():
            if key in ("algorithms", "stop_scenarios", "source"):
                continue
            merged["other"][key] = value
    return merged


def parse_junit(path: Path) -> Dict[str, Any]:
    """Разбирает JUnit XML и возвращает сводку и список случаев."""
    result: Dict[str, Any] = {
        "exists": False,
        "path": str(path),
        "tests": [],
        "counts": {"total": 0, "passed": 0, "failure": 0, "error": 0, "skipped": 0},
    }
    if not Path(path).is_file():
        return result
    try:
        tree = ET.parse(path)
    except Exception as exc:
        result["parse_error"] = str(exc)
        return result
    root = tree.getroot()
    result["exists"] = True
    cases: List[Dict[str, Any]] = []
    for case in root.iter("testcase"):
        status = "passed"
        message = ""
        for tag in ("failure", "error", "skipped"):
            node = case.find(tag)
            if node is not None:
                status = tag
                message = str(node.get("message", "") or (node.text or ""))
                break
        name = str(case.get("name", ""))
        classname = str(case.get("classname", ""))
        time_value = 0.0
        try:
            time_value = float(str(case.get("time", "0") or "0"))
        except ValueError:
            time_value = 0.0
        cases.append(
            {
                "name": name,
                "classname": classname,
                "status": status,
                "time": time_value,
                "message": message[:2000],
            }
        )
        result["counts"]["total"] += 1
        result["counts"][status] = result["counts"].get(status, 0) + 1
    result["tests"] = cases
    return result


def _project_version(project_dir: Path) -> str:
    """Читает версию проекта из setup.py или метаданных пакета."""
    setup_path = Path(project_dir) / "setup.py"
    if setup_path.is_file():
        match = re.search(
            r'version\s*=\s*["\']([^"\']+)["\']',
            setup_path.read_text(encoding="utf-8"),
        )
        if match:
            return match.group(1)
    try:
        from importlib import metadata

        return metadata.version("lightweight-cobot")
    except Exception:
        return "unknown"


def _git_revision(project_dir: Path) -> str:
    """Возвращает ревизию HEAD рабочей копии."""
    try:
        result = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(project_dir),
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=20.0,
        )
        if result.returncode == 0:
            return result.stdout.strip()
    except Exception:
        pass
    return "unknown"


def version_info(project_dir: Path) -> Dict[str, Any]:
    """Собирает версию проекта, ревизию и окружение запуска."""
    project_dir = Path(project_dir)
    return {
        "project": "lightweight-cobot",
        "version": _project_version(project_dir),
        "revision": _git_revision(project_dir),
        "branch": _git_branch(project_dir),
        "python": sys.version.split()[0],
        "platform": sys.platform,
        "ros_distro": os.environ.get("ROS_DISTRO", ""),
        "hostname": socket.gethostname(),
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }


def _git_branch(project_dir: Path) -> str:
    """Возвращает имя текущей ветки git, если доступно."""
    try:
        result = subprocess.run(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"],
            cwd=str(project_dir),
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=20.0,
        )
        if result.returncode == 0:
            return result.stdout.strip()
    except Exception:
        pass
    return ""


def make_run_id() -> str:
    """Формирует уникальный идентификатор отдельного запуска."""
    return f"{time.strftime('%Y%m%d-%H%M%S')}-{uuid.uuid4().hex[:8]}"


def write_json(path: Path, payload: Any) -> None:
    """Записывает JSON в UTF-8 с атомарной заменой файла."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    os.replace(tmp, path)


def find_marked_processes(marker: str, value: str) -> List[Dict[str, Any]]:
    """Находит живые процессы с указанной парой окружения marker=value."""
    needle = f"{marker}={value}".encode("utf-8")
    found: List[Dict[str, Any]] = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            raw = (entry / "environ").read_bytes()
            stat = (entry / "stat").read_text(encoding="utf-8", errors="ignore")
        except (OSError, PermissionError):
            continue
        try:
            state = stat.rsplit(")", 1)[1].split()[0]
        except (IndexError, AttributeError):
            state = ""
        if state == "Z":
            continue
        if needle not in raw.split(b"\x00"):
            continue
        try:
            cmdline = (
                (entry / "cmdline")
                .read_bytes()
                .replace(b"\x00", b" ")
                .decode("utf-8", errors="replace")
                .strip()
            )
        except OSError:
            cmdline = ""
        found.append({"pid": pid, "cmdline": cmdline[:500]})
    return sorted(found, key=lambda item: item["pid"])


def wait_marked_processes_absent(
    marker: str,
    value: str,
    *,
    timeout: float = 2.0,
    terminate: bool = False,
) -> List[Dict[str, Any]]:
    """Ждёт исчезновения процессов с меткой; при необходимости завершает их."""
    deadline = time.monotonic() + max(0.0, float(timeout))
    processes = find_marked_processes(marker, value)
    while processes and time.monotonic() < deadline:
        time.sleep(0.1)
        processes = find_marked_processes(marker, value)
    if not processes or not terminate:
        return processes
    for item in processes:
        try:
            os.kill(int(item["pid"]), 15)
        except OSError:
            pass
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        remaining = find_marked_processes(marker, value)
        if not remaining:
            return []
        time.sleep(0.1)
    for item in processes:
        try:
            os.kill(int(item["pid"]), 9)
        except OSError:
            pass
    time.sleep(0.2)
    return find_marked_processes(marker, value)


def copy_tree_files(source: Path, target: Path) -> List[str]:
    """Копирует файлы дерева в целевой каталог и возвращает относительные пути."""
    copied: List[str] = []
    source = Path(source)
    target = Path(target)
    target.mkdir(parents=True, exist_ok=True)
    if not source.is_dir():
        return copied
    for path in sorted(source.rglob("*")):
        if not path.is_file():
            continue
        relative = path.relative_to(source)
        destination = target / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        if destination.resolve() != path.resolve():
            destination.write_bytes(path.read_bytes())
        copied.append(str(Path(target.name) / relative).replace(os.sep, "/"))
    return copied


def relative_files(root: Path) -> List[str]:
    """Возвращает относительные пути всех файлов каталога."""
    root = Path(root)
    if not root.is_dir():
        return []
    return [
        str(path.relative_to(root)).replace(os.sep, "/")
        for path in sorted(root.rglob("*"))
        if path.is_file()
    ]
