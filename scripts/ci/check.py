#!/usr/bin/env python3
"""Запуск набора проверок этапа «Сборка и доставка» через общий сценарий.

Наборы соответствуют расширенной матрице адаптеров: headless/MoveIt, камеры,
REST API, CLI, планировщики OMPL/Pilz/Chomp-Stomp и браузер. Сценарий
загружает ROS 2 Jazzy и собранный workspace, если они доступны, и передаёт
результат pytest в каталог артефактов.
"""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Dict, List


PROJECT_ROOT = Path(__file__).resolve().parents[2]

SUITES: Dict[str, List[str]] = {
    "headless-moveit": [
        "tests/contracts/test_container_runtime.py::test_variants_base_and_sim_images_composition",
        "tests/contracts/test_moveit_planning.py::test_planner_registry_and_installed_profiles",
    ],
    "cameras": ["tests/contracts/test_rgbd_cameras.py"],
    "api": ["tests/contracts/test_robot_api.py", "tests/contracts/test_scene_objects.py"],
    "cli": ["tests/contracts/test_cobot_cli.py"],
    "planner-ompl": [
        "tests/contracts/test_moveit_planning.py::test_planner_registry_and_installed_profiles",
        "tests/contracts/test_moveit_planning.py::test_every_registered_algorithm_success_and_negative",
    ],
    "planner-pilz": [
        "tests/contracts/test_moveit_planning.py::test_industrial_paths_circle_blending_and_cartesian",
        "tests/contracts/test_moveit_planning.py::test_ruckig_smoothing_and_rejection",
    ],
    "planner-other": [
        "tests/contracts/test_moveit_planning.py::test_kinematics_fk_ik_jacobian_singularity_collisions",
        "tests/contracts/test_moveit_planning.py::test_parallel_candidates_timeout_and_isolation",
        "tests/contracts/test_planning_benchmarks.py",
    ],
    "native": ["tests/contracts/test_native_viewers.py", "tests/contracts/test_camera_demand.py"],
    "release-pipeline": ["tests/contracts/test_release_pipeline.py"],
}


def _command(suite: str, junit_path: Path) -> List[str]:
    pytest_cmd = [
        sys.executable,
        "-m",
        "pytest",
        "-q",
        "--junitxml",
        str(junit_path),
        "-p",
        "no:cacheprovider",
        *SUITES[suite],
    ]
    lines = ["set -e"]
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    install_setup = PROJECT_ROOT / "install" / "setup.bash"
    if ros_setup.is_file():
        lines.append(f"source {shlex.quote(str(ros_setup))}")
    if install_setup.is_file():
        lines.append(f"source {shlex.quote(str(install_setup))}")
    lines.append("exec " + shlex.join(pytest_cmd))
    return ["/bin/bash", "--noprofile", "--norc", "-c", "\n".join(lines)]


def main() -> int:
    parser = argparse.ArgumentParser(description="Общий запуск проверок сборки и доставки")
    parser.add_argument("--suite", required=True, choices=sorted(SUITES))
    parser.add_argument(
        "--artifacts",
        default="dist/checks",
        help="каталог артефактов и JUnit для этого набора",
    )
    args = parser.parse_args()
    artifacts = Path(args.artifacts).resolve() / args.suite
    artifacts.mkdir(parents=True, exist_ok=True)
    junit_path = artifacts / "junit.xml"
    env = dict(os.environ)
    env["COBOT_TEST_RESULTS_DIR"] = str(artifacts)
    env["PYTHONUNBUFFERED"] = "1"
    print(
        f"Запуск набора проверок {args.suite}: {', '.join(SUITES[args.suite])}",
        flush=True,
    )
    result = subprocess.run(
        _command(args.suite, junit_path),
        cwd=str(PROJECT_ROOT),
        env=env,
    )
    if result.returncode != 0:
        print(
            f"Набор проверок {args.suite} завершился с кодом {result.returncode}.",
            file=sys.stderr,
        )
        return int(result.returncode)
    print(f"Набор проверок {args.suite} выполнен успешно. JUnit: {junit_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
