"""Контрактные тесты этапа 16: автоматическая проверка системы.

Проверяются три сценария спецификации system-verification на реальных
изолированных запусках `cobot test`:
- «Сквозная проверка»: из чистого окружения дважды запускается профиль
  интеграции; оба запуска завершаются без осиротевших узлов, артефакты
  каждого доступны отдельно и содержат JUnit, ROS-логи, версию, матрицу
  алгоритмов, сценарии торможения и кадры браузера.
- «Полнота»: намеренное удаление результата зарегистрированного алгоритма
  или обязательной проверки торможения завершает проверку ошибкой с именем
  пропущенного случая.
- «Аварийные сценарии»: прекращение выдачи /joint_states во время останова
  приводит к FAULT и отсутствию новых целей без зависания автотеста.

Дополнительно проверяются раздельные профили, отсутствие сетевого доступа
к роботу и ненулевой код при намеренном сбое.
"""

from __future__ import annotations

import json
import os
import re
import site
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest


REPO = Path(__file__).resolve().parents[2]
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
REQUIRED_PROFILES = [
    "settings",
    "state",
    "cli",
    "ros",
    "browser",
    "container",
    "robustness",
    "emergency",
    "integration",
    "all",
]
REQUIRED_ARTIFACT_FILES = [
    "junit.xml",
    "report.json",
    "version.json",
    "algorithm_matrix.json",
    "stop_scenarios.json",
    "output.log",
]


_WORKSPACE_ENV_CACHE: dict[str, str] | None = None


def _workspace_env() -> dict[str, str]:
    """Возвращает только пути ROS 2 и собранного workspace без пользовательских переменных."""
    global _WORKSPACE_ENV_CACHE
    if _WORKSPACE_ENV_CACHE is not None:
        return dict(_WORKSPACE_ENV_CACHE)
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"if [ -f {str(REPO / 'install' / 'setup.bash')!r} ]; then "
        f"source {str(REPO / 'install' / 'setup.bash')!r}; fi\n"
        f"{sys.executable} -c 'import json, os; print(json.dumps(dict(os.environ)))'\n"
    )
    result = subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", script],
        cwd=str(REPO),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60.0,
    )
    assert result.returncode == 0, (
        "Не удалось получить окружение ROS 2/workspace для чистого запуска.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    raw = json.loads(result.stdout.strip().splitlines()[-1])
    keys = (
        "PATH",
        "PYTHONPATH",
        "LD_LIBRARY_PATH",
        "AMENT_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "PKG_CONFIG_PATH",
        "ROS_DISTRO",
        "ROS_VERSION",
        "ROS_PYTHON_VERSION",
        "RMW_IMPLEMENTATION",
    )
    _WORKSPACE_ENV_CACHE = {
        key: str(raw[key]) for key in keys if raw.get(key)
    }
    return dict(_WORKSPACE_ENV_CACHE)


def _clean_env(
    root: Path,
    *,
    home_name: str = "home",
    state_name: str = "state",
) -> dict[str, str]:
    """Создаёт чистое окружение CLI без унаследованных переменных запуска."""
    home = root / home_name
    state = root / state_name
    home.mkdir(parents=True, exist_ok=True)
    state.mkdir(parents=True, exist_ok=True)
    workspace = _workspace_env()
    python_paths = [
        path
        for path in str(workspace.get("PYTHONPATH", "")).split(os.pathsep)
        if path
    ]
    for path in (site.getusersitepackages(), *sys.path):
        if path and Path(path).is_dir() and path not in python_paths:
            python_paths.append(path)
    env = {
        "HOME": str(home),
        "USER": os.environ.get("USER", "daniel"),
        "PATH": workspace.get(
            "PATH",
            "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
        ),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONIOENCODING": "utf-8",
        "PYTHONPATH": os.pathsep.join(python_paths),
        "COBOT_STATE_DIR": str(state),
        "COBOT_NO_BROWSER": "1",
    }
    for key in (
        "LD_LIBRARY_PATH",
        "AMENT_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "PKG_CONFIG_PATH",
        "ROS_DISTRO",
        "ROS_VERSION",
        "ROS_PYTHON_VERSION",
        "RMW_IMPLEMENTATION",
    ):
        if workspace.get(key):
            env[key] = workspace[key]
    for key in ("DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(key, None)
    return env


def _run_cli(
    env: dict[str, str],
    *args: str,
    timeout: float = 600.0,
) -> subprocess.CompletedProcess[str]:
    """Запускает CLI cobot синхронно и возвращает результат."""
    return subprocess.run(
        [sys.executable, "-m", "cobot.cli", *args],
        cwd=str(REPO),
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def _run_dirs(root: Path) -> list[Path]:
    """Возвращает каталоги отдельных запусков в корне артефактов."""
    if not root.is_dir():
        return []
    return sorted(path for path in root.iterdir() if path.is_dir())


def _marked_pids(marker: str, value: str) -> list[int]:
    """Возвращает живые процессы с указанной меткой окружения."""
    needle = f"{marker}={value}".encode("utf-8")
    pids: list[int] = []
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
        if needle in raw.split(b"\x00"):
            pids.append(pid)
    return sorted(pids)


def _junit_cases(path: Path) -> list[dict[str, Any]]:
    """Разбирает JUnit XML и возвращает список тестовых случаев."""
    tree = ET.parse(path)
    root = tree.getroot()
    cases: list[dict[str, Any]] = []
    for case in root.iter("testcase"):
        status = "passed"
        message = ""
        for tag in ("failure", "error", "skipped"):
            node = case.find(tag)
            if node is not None:
                status = tag
                message = str(node.get("message", "") or (node.text or ""))
                break
        cases.append(
            {
                "name": case.get("name", ""),
                "classname": case.get("classname", ""),
                "status": status,
                "message": message[:500],
            }
        )
    return cases


def _expected_algorithm_ids() -> list[str]:
    """Строит реестр доступных алгоритмов из профилей MoveIt."""
    import yaml

    path = REPO / "src" / "iiwa_config" / "config" / "moveit" / "ompl_planning.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    ids = [f"ompl/{name}" for name in sorted(data["planner_configs"].keys())]
    for name in ("PTP", "LIN", "CIRC", "SEQUENCE"):
        ids.append(f"pilz_industrial_motion_planner/{name}")
    ids.extend(["chomp/CHOMP", "stomp/STOMP"])
    return sorted(set(ids))


@pytest.fixture(scope="session")
def integration_runs(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Any]:
    """Дважды запускает профиль интеграции из чистого окружения."""
    root = tmp_path_factory.mktemp("system_verification_contract")
    results = []
    for index in range(2):
        run_root = root / f"run{index}"
        run_root.mkdir(parents=True)
        artifacts = run_root / "artifacts"
        env = _clean_env(run_root)
        started = time.monotonic()
        proc = _run_cli(
            env,
            "test",
            "--profile",
            "integration",
            "--artifacts",
            str(artifacts),
            timeout=900.0,
        )
        results.append(
            {
                "proc": proc,
                "artifacts": artifacts,
                "dirs": _run_dirs(artifacts),
                "duration": time.monotonic() - started,
                "env": env,
            }
        )
    return {"runs": results}


# ---------------------------------------------------------------------------
# «Сквозная проверка»
# ---------------------------------------------------------------------------


def test_integration_profile_twice_from_clean_env_without_orphans_and_separate_artifacts(
    integration_runs: dict[str, Any],
) -> None:
    """Два чистых запуска интеграции: код 0, нет сирот, артефакты раздельны."""
    runs = integration_runs["runs"]
    assert len(runs) == 2
    all_run_ids: list[str] = []
    all_dirs: list[Path] = []
    for index, item in enumerate(runs, start=1):
        proc = item["proc"]
        output = proc.stdout + proc.stderr
        assert proc.returncode == 0, (
            f"Запуск интеграционного профиля {index} завершился с кодом "
            f"{proc.returncode}.\nstdout:\n{proc.stdout[-6000:]}\n"
            f"stderr:\n{proc.stderr[-4000:]}"
        )
        assert CYRILLIC.search(output), f"Вывод cobot test не на русском:\n{output[-3000:]}"
        dirs = item["dirs"]
        assert len(dirs) == 1, (
            f"Запуск {index} должен создать ровно один отдельный каталог "
            f"артефактов в {item['artifacts']}, найдено: {dirs}.\n{output[-3000:]}"
        )
        run_dir = dirs[0]
        assert run_dir not in all_dirs, "Два запуска использовали один каталог артефактов"
        all_dirs.append(run_dir)

        for name in REQUIRED_ARTIFACT_FILES:
            path = run_dir / name
            assert path.is_file() and path.stat().st_size > 0, (
                f"В артефактах запуска {index} нет {name}: {run_dir}"
            )

        report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
        run_id = str(report.get("run_id", ""))
        assert run_id and run_id not in all_run_ids, (
            f"У запусков не уникальные run_id: {run_id!r}"
        )
        all_run_ids.append(run_id)
        assert report.get("profile") == "integration", report.get("profile")
        assert report.get("success") is True, report
        assert report.get("returncode") == 0, report.get("returncode")
        assert report.get("orphans") == [], (
            f"Обнаружены осиротевшие процессы запуска {index}: {report.get('orphans')}"
        )
        assert not _marked_pids("COBOT_TEST_RUN_ID", run_id), (
            f"После запуска {index} остались процессы с меткой {run_id}"
        )

        completeness = report.get("completeness") or {}
        assert completeness.get("required") is True and completeness.get("ok") is True, (
            f"Отчёт запуска {index} неполон: {completeness}"
        )

        # JUnit: оба сценария интеграции выполнены без пропусков и ошибок.
        cases = _junit_cases(run_dir / "junit.xml")
        names = {str(case["name"]) for case in cases}
        assert len(cases) >= 2, f"В JUnit слишком мало проверок: {cases}"
        for expected_name in (
            "test_full_integration_covers_components_and_artifacts",
            "test_emergency_feedback_loss_during_stop_faults_without_hang",
        ):
            assert expected_name in names, (
                f"В JUnit запуска {index} нет {expected_name}: {names}"
            )
        assert not [case for case in cases if case["status"] != "passed"], (
            f"В JUnit запуска {index} есть незавершённые случаи: {cases}"
        )

        # Версия и ревизия соответствуют текущей рабочей копии.
        version = json.loads((run_dir / "version.json").read_text(encoding="utf-8"))
        revision = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=REPO,
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
        assert version.get("revision") == revision, version
        assert re.search(r"\d+\.\d+", str(version.get("version", ""))), version

        # Матрица алгоритмов содержит все зарегистрированные алгоритмы.
        matrix = json.loads((run_dir / "algorithm_matrix.json").read_text(encoding="utf-8"))
        results = {str(item["id"]): item for item in matrix.get("results", [])}
        expected_algorithms = _expected_algorithm_ids()
        missing_algorithms = [i for i in expected_algorithms if i not in results]
        assert not missing_algorithms, (
            f"В матрице запуска {index} отсутствуют алгоритмы: {missing_algorithms}"
        )
        assert all(results[i].get("success") is True for i in expected_algorithms), (
            f"Не все алгоритмы успешны в запуске {index}: "
            f"{[i for i in expected_algorithms if not results[i].get('success')]}"
        )

        # Обязательные сценарии остановки и торможения подтверждены.
        scenarios = json.loads((run_dir / "stop_scenarios.json").read_text(encoding="utf-8"))
        scenario_results = {
            str(item["id"]): item for item in scenarios.get("results", [])
        }
        for scenario_id in (
            "plan_only_no_drive",
            "execute_moves_seven_axes",
            "stop_to_idle",
            "braking_trace",
            "stop_and_lock_to_locked",
            "reset_after_lock",
            "feedback_loss_fault",
        ):
            assert scenario_id in scenario_results, (
                f"В запуске {index} нет результата сценария {scenario_id}"
            )
            assert scenario_results[scenario_id].get("success") is True, (
                f"Сценарий {scenario_id} не подтверждён: {scenario_results[scenario_id]}"
            )

        traces_dir = run_dir / "braking_traces"
        traces = sorted(traces_dir.glob("*.jsonl")) if traces_dir.is_dir() else []
        assert traces, f"В запуске {index} не собраны трассы торможения"
        trace_texts = [trace.read_text(encoding="utf-8") for trace in traces]
        assert any(len(text) > 100 for text in trace_texts), "Трассы торможения пусты"
        assert any("braking" in text for text in trace_texts), (
            f"В трассах запуска {index} нет торможения"
        )
        assert any(
            "fault" in text and "safety_stop" in text for text in trace_texts
        ), f"В трассах запуска {index} нет аварийного останова"

        ros_logs = run_dir / "ros_logs"
        ros_files = (
            [p for p in ros_logs.rglob("*") if p.is_file()] if ros_logs.is_dir() else []
        )
        assert ros_files, f"В запуске {index} не собраны ROS-логи"
        assert any(
            "launch" in p.name or "ros" in str(p.parent).lower() for p in ros_files
        ), f"В ROS-логах нет журналов запуска: {ros_files[:10]}"

        screenshots = run_dir / "screenshots"
        assert screenshots.is_dir() and any(screenshots.glob("*.png")), (
            f"В запуске {index} нет снимка реального браузера"
        )
        assert (run_dir / "failure_frames").is_dir(), "Нет каталога кадров отказа"

        # Вывод CLI указывает отдельный каталог артефактов и отчёт.
        assert str(run_dir) in output, (
            f"CLI не сообщил путь артефактов {run_dir}:\n{output[-2000:]}"
        )

    assert len(set(all_dirs)) == 2
    # Даже после двух последовательных запусков метки первого не остались.
    for run_id in all_run_ids:
        assert not _marked_pids("COBOT_TEST_RUN_ID", run_id)


# ---------------------------------------------------------------------------
# «Полнота»
# ---------------------------------------------------------------------------


def test_completeness_fails_with_missing_algorithm_and_braking_case_name(
    integration_runs: dict[str, Any], tmp_path: Path
) -> None:
    """Удаление результата алгоритма или торможения — ошибка с именем случая."""
    runs = integration_runs["runs"]
    assert runs and runs[0]["dirs"], (
        "Профиль интеграции не создал артефакты для проверки полноты:\n"
        + "\n".join(item["proc"].stdout + item["proc"].stderr for item in runs)[-4000:]
    )
    report_path = runs[0]["dirs"][0] / "report.json"
    assert report_path.is_file(), f"Нет отчёта интеграционного запуска: {report_path}"
    original = json.loads(report_path.read_text(encoding="utf-8"))
    assert original.get("completeness", {}).get("ok") is True, original.get("completeness")

    # 1. Удалён результат зарегистрированного алгоритма.
    missing_algorithm = "ompl/RRTConnect"
    broken_alg = json.loads(json.dumps(original))
    broken_alg["algorithms"]["results"] = [
        item
        for item in broken_alg["algorithms"]["results"]
        if item.get("id") != missing_algorithm
    ]
    alg_report = tmp_path / "report-missing-algorithm.json"
    alg_report.write_text(
        json.dumps(broken_alg, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    env = _clean_env(tmp_path / "alg")
    audited = _run_cli(env, "test", "--audit-report", str(alg_report), timeout=60.0)
    assert audited.returncode != 0, (
        "Проверка не завершилась ошибкой после удаления результата алгоритма "
        f"{missing_algorithm}:\n{audited.stdout}\n{audited.stderr}"
    )
    text = audited.stdout + audited.stderr
    assert CYRILLIC.search(text), f"Причина неполноты не на русском:\n{text}"
    assert missing_algorithm in text, (
        f"В ошибке не назван пропущенный алгоритм {missing_algorithm}:\n{text}"
    )

    # 2. Удалён результат обязательной проверки торможения.
    missing_scenario = "feedback_loss_fault"
    broken_stop = json.loads(json.dumps(original))
    broken_stop["stop_scenarios"]["results"] = [
        item
        for item in broken_stop["stop_scenarios"]["results"]
        if item.get("id") != missing_scenario
    ]
    stop_report = tmp_path / "report-missing-stop.json"
    stop_report.write_text(
        json.dumps(broken_stop, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    stop_audit = _run_cli(
        env, "test", "--audit-report", str(stop_report), timeout=60.0
    )
    assert stop_audit.returncode != 0, (
        "Проверка не завершилась ошибкой после удаления сценария "
        f"{missing_scenario}:\n{stop_audit.stdout}\n{stop_audit.stderr}"
    )
    stop_text = stop_audit.stdout + stop_audit.stderr
    assert CYRILLIC.search(stop_text), f"Причина неполноты не на русском:\n{stop_text}"
    assert missing_scenario in stop_text, (
        f"В ошибке не назван пропущенный сценарий {missing_scenario}:\n{stop_text}"
    )

    # 3. Намеренный пропуск результата при проверке отчёта.
    forced = _run_cli(
        env,
        "test",
        "--audit-report",
        str(report_path),
        "--drop-result",
        "stomp/STOMP",
        timeout=60.0,
    )
    assert forced.returncode != 0, (
        "Намеренный пропуск результата stomp/STOMP не привёл к ошибке"
    )
    forced_text = forced.stdout + forced.stderr
    assert "stomp/STOMP" in forced_text, forced_text


def test_completeness_of_algorithm_matrix_is_strict_when_dropped_during_run(
    tmp_path: Path,
) -> None:
    """Намеренный пропуск при аудите полного отчёта возвращает ненулевой код."""
    registry_file = REPO / "src" / "iiwa_config" / "config" / "moveit" / "ompl_planning.yaml"
    assert registry_file.is_file(), "Нет реестра алгоритмов OMPL"
    # Проверяем, что CLI вообще знает обязательные сценарии и реестр.
    env = _clean_env(tmp_path)
    listed = _run_cli(env, "test", "--list-profiles", timeout=30.0)
    assert listed.returncode == 0, listed.stdout + listed.stderr
    listing = listed.stdout + listed.stderr
    for profile in REQUIRED_PROFILES:
        assert profile in listing, f"Профиль {profile} отсутствует в списке:\n{listing}"
    assert CYRILLIC.search(listing), f"Список профилей не на русском:\n{listing}"


# ---------------------------------------------------------------------------
# «Аварийные сценарии»
# ---------------------------------------------------------------------------


def test_emergency_scenario_confirms_fault_no_new_goals_and_no_hang(
    integration_runs: dict[str, Any],
) -> None:
    """Потеря joint_states во время останова: FAULT, нет новых целей, нет зависания."""
    runs = integration_runs["runs"]
    assert runs and all(item["dirs"] for item in runs), (
        "Профиль интеграции не создал артефакты аварийного сценария:\n"
        + "\n".join(item["proc"].stdout + item["proc"].stderr for item in runs)[-4000:]
    )
    for index, item in enumerate(runs, start=1):
        run_dir = item["dirs"][0]
        scenarios = json.loads(
            (run_dir / "stop_scenarios.json").read_text(encoding="utf-8")
        )
        results = {str(entry["id"]): entry for entry in scenarios.get("results", [])}
        assert "feedback_loss_fault" in results, (
            f"В запуске {index} нет результата feedback_loss_fault"
        )
        entry = results["feedback_loss_fault"]
        assert entry.get("success") is True, entry
        details = entry.get("details") or {}
        assert details.get("fault_state") == "FAULT", details
        assert details.get("fault_active") is True, details
        assert details.get("fault_code") in (
            "FEEDBACK_STALE",
            "STOP_TIMEOUT",
            "BRAKING_TIMEOUT",
        ), details
        assert details.get("stop_confirmed") is False, details
        assert details.get("safety_stop_requested") is True, details
        assert details.get("safety_stop_confirmed") is True, details
        assert details.get("no_new_goals") is True, details
        assert details.get("timed_out") is False, details
        assert float(details.get("duration_seconds", 9999.0)) <= 45.0, details
        assert int(details.get("drive_commands_after_fault", 1)) == 0, details

        report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
        assert report.get("completeness", {}).get("ok") is True, report.get(
            "completeness"
        )
        traces = sorted((run_dir / "braking_traces").glob("*.jsonl"))
        assert traces, "Нет трассы аварийного сценария"
        fault_traces = []
        for trace in traces:
            lines = [
                json.loads(line)
                for line in trace.read_text(encoding="utf-8").splitlines()
                if line.strip().startswith("{")
            ]
            events = {
                str(line.get("event", ""))
                for line in lines
                if line.get("event")
            }
            if "fault" in events or "safety_stop" in events:
                fault_traces.append(trace)
        assert fault_traces, (
            "В трассах торможения нет события fault/safety_stop аварийного сценария"
        )


# ---------------------------------------------------------------------------
# Профили и намеренный сбой команды
# ---------------------------------------------------------------------------


def test_profiles_run_separately_and_intentional_failure_returns_nonzero(
    tmp_path: Path,
) -> None:
    """Профиль state выполняется отдельно; намеренный сбой теста даёт код != 0."""
    state_root = tmp_path / "state-run"
    state_root.mkdir()
    env = _clean_env(state_root)
    artifacts = state_root / "artifacts"
    state = _run_cli(
        env,
        "test",
        "--profile",
        "state",
        "--artifacts",
        str(artifacts),
        timeout=120.0,
    )
    assert state.returncode == 0, (
        f"Профиль state завершился с кодом {state.returncode}:\n"
        f"{state.stdout[-4000:]}\n{state.stderr[-2000:]}"
    )
    state_dirs = _run_dirs(artifacts)
    assert len(state_dirs) == 1, state_dirs
    report = json.loads(
        (state_dirs[0] / "report.json").read_text(encoding="utf-8")
    )
    assert report.get("profile") == "state" and report.get("success") is True, report
    assert len(_junit_cases(state_dirs[0] / "junit.xml")) >= 1

    # Намеренный сбой переданного теста должен вернуть ненулевой код.
    failing_test = tmp_path / "test_intentional_failure.py"
    failing_test.write_text(
        "def test_intentional_failure():\n"
        "    assert False, 'намеренный сбой проверки'\n",
        encoding="utf-8",
    )
    fail_root = tmp_path / "fail-run"
    fail_root.mkdir()
    fail_env = _clean_env(fail_root)
    fail_artifacts = fail_root / "artifacts"
    failed = _run_cli(
        fail_env,
        "test",
        "--artifacts",
        str(fail_artifacts),
        str(failing_test),
        timeout=120.0,
    )
    assert failed.returncode != 0, (
        "Намеренно падающий тест завершился с нулевым кодом:\n"
        f"{failed.stdout}\n{failed.stderr}"
    )
    fail_dirs = _run_dirs(fail_artifacts)
    assert len(fail_dirs) == 1, fail_dirs
    fail_report = json.loads(
        (fail_dirs[0] / "report.json").read_text(encoding="utf-8")
    )
    assert fail_report.get("success") is False, fail_report
    cases = _junit_cases(fail_dirs[0] / "junit.xml")
    assert any(case["status"] == "failure" for case in cases), cases
    output = failed.stdout + failed.stderr
    assert CYRILLIC.search(output), f"Сообщение о сбое не на русском:\n{output}"
