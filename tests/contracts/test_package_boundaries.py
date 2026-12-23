"""Контрактные тесты границ пакетов и изоляции оборудования (этап 01).

Проверяются три сценария спецификации package-boundaries:
- «Размещение»: чистая установка выбранных пакетов во временный префикс,
  разрешение ресурсов из share без исходного дерева и отсутствие дублей launch.
- «Изоляция»: симуляционный профиль не создаёт соединений FRI и не требует
  пакета контроллера, физический профиль не загружает симулятор Webots.
- «Локализация»: ошибки настроек имеют русскую причину и устойчивый машинный
  код, комментарии/docstring нового кода и описания интерфейсов — на русском.
"""

from __future__ import annotations

import ast
import io
import json
import os
import re
import subprocess
import tokenize
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import pytest


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"

# Карта владельцев ресурсов: пакет и характерные пути, которые он устанавливает.
RESOURCE_OWNERS = {
    "launch": {
        "package": "iiwa_bringup",
        "paths": [
            "launch/iiwa.launch.py",
            "launch/rviz.launch.py",
            "launch/supported/controllers.launch.py",
            "launch/supported/description.py",
            "launch/supported/simulation_nodes.py",
        ],
    },
    "config": {
        "package": "iiwa_config",
        "paths": [
            "config/moveit/iiwa7.srdf",
        ],
    },
    "description": {
        "package": "iiwa_description",
        "paths": [
            "urdf/iiwa7.urdf.xacro",
            "gazebo/worlds/workspace.sdf",
            "gazebo/worlds/empty.sdf",
        ],
    },
    "interfaces": {
        "package": "iiwa_msgs",
        "paths": [
            "action/MoveToJoints.action",
            "action/MoveToPose.action",
            "srv/MoveToNamedPose.srv",
        ],
    },
    "utils": {
        "package": "iiwa_utils",
        "paths": [
            "iiwa_utils/setting_loader.py",
            "iiwa_utils/converter.py",
            "iiwa_utils/camera_profile.py",
        ],
    },
}


@dataclass(frozen=True)
class InstalledWorkspace:
    """Чистый временный префикс установки выбранных пакетов."""

    root: Path
    install: Path
    build: Path
    log: Path
    workdir: Path


def _clean_env() -> dict[str, str]:
    """Минимальное окружение без унаследованных путей исходного дерева."""
    return {
        "HOME": os.environ.get("HOME", "/home/daniel"),
        "PATH": os.environ.get("PATH", "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONIOENCODING": "utf-8",
    }


def _run_installed_python(ws: InstalledWorkspace, code: str, timeout: int = 180) -> str:
    """Выполняет Python только в окружении установленного временного префикса."""
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{ws.install}/setup.bash'\n"
        "python3 - <<'PY'\n"
        f"{code}\n"
        "PY\n"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", script],
        cwd=ws.workdir,
        env=_clean_env(),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Изолированный запуск Python завершился ошибкой.\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    return result.stdout


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в чистый временный префикс."""
    root = tmp_path_factory.mktemp("package_boundaries_ws")
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    workdir.mkdir()

    env = os.environ.copy()
    # Убираем возможные следы прежнего overlay, чтобы проверка шла на чистом префиксе.
    for key in list(env):
        if key.startswith(("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH")):
            env.pop(key, None)
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")

    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        "--packages-select iiwa_msgs iiwa_config iiwa_description iiwa_utils "
        "iiwa_planning iiwa_web iiwa_simulation iiwa_scene iiwa_bringup "
        f"--build-base '{build}' --install-base '{install}' "
        "--mixin release --event-handlers console_direct-"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=420,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Сборка выбранных пакетов во временный префикс не удалась.\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    assert (install / "setup.bash").is_file(), "colcon не создал setup.bash во временном префиксе"
    return InstalledWorkspace(root=root, install=install, build=build, log=log, workdir=workdir)


def _package_xml(package: str) -> ET.Element:
    path = SRC / package / "package.xml"
    assert path.is_file(), f"Нет package.xml пакета {package}"
    return ET.parse(path).getroot()


def _deps(root: ET.Element, tag: str) -> set[str]:
    return {node.text.strip() for node in root.findall(tag) if node.text}


# ---------------------------------------------------------------------------
# «Размещение»
# ---------------------------------------------------------------------------


def test_resource_owner_map_and_manifest_boundaries() -> None:
    """Карта владельцев ресурсов фиксируется по package.xml и исходным путям."""
    # Все ROS launch-файлы исходного дерева принадлежат только iiwa_bringup.
    launch_files = sorted(
        path for path in SRC.rglob("*.launch.py") if "__pycache__" not in path.parts
    )
    assert launch_files, "В исходном дереве не найдено ни одного launch-файла"
    owners = {path.relative_to(SRC).parts[0] for path in launch_files}
    assert owners == {"iiwa_bringup"}, (
        f"Launch-файлы должны находиться только в iiwa_bringup, найдено: {sorted(owners)}"
    )
    basenames = [path.name for path in launch_files]
    assert len(basenames) == len(set(basenames)), (
        f"Обнаружены дублирующие launch-файлы по имени: {basenames}"
    )

    # Характерные ресурсы каждого владельца существуют в его исходном пакете.
    for category, info in RESOURCE_OWNERS.items():
        package = info["package"]
        package_root = SRC / package
        assert package_root.is_dir(), f"Нет пакета-владельца {package} ({category})"
        for relative in info["paths"]:
            assert (package_root / relative).is_file(), (
                f"Ресурс {category} отсутствует у владельца {package}: {relative}"
            )

    # package.xml фиксирует реальные зависимости связки bringup.
    bringup = _package_xml("iiwa_bringup")
    bringup_exec = _deps(bringup, "exec_depend")
    expected_exec = {
        "iiwa_utils",
        "iiwa_config",
        "iiwa_description",
        "iiwa_msgs",
        "iiwa_planning",
        "iiwa_web",
    }
    missing = expected_exec - bringup_exec
    assert not missing, f"В iiwa_bringup/package.xml не хватает exec_depend: {sorted(missing)}"
    bringup_build = _deps(bringup, "build_depend")
    bringup_all = bringup_exec | bringup_build | _deps(bringup, "depend")
    assert not ({"webots_ros2_driver", "webots_ros2_control", "webots_ros2_importer"} & bringup_all), (
        "Симуляционные зависимости Webots не должны оставаться в активном iiwa_bringup"
    )
    for dep in ("ros_gz_sim", "ros_gz_bridge", "ros_gz_image", "gz_ros2_control"):
        assert dep not in bringup_all, (
            f"Физический iiwa_bringup не должен требовать Gazebo даже транзитивно: {dep}"
        )
    assert {"iiwa_simulation", "iiwa_visualization"} & bringup_exec == set(), (
        "Физический iiwa_bringup не должен зависеть от пакетов симуляции"
    )
    simulation_exec = _deps(_package_xml("iiwa_simulation"), "exec_depend")
    for dep in ("ros_gz_sim", "ros_gz_bridge", "ros_gz_image", "gz_ros2_control"):
        assert dep in simulation_exec, (
            f"Симуляционный iiwa_simulation должен объявлять исполнительную зависимость Gazebo: {dep}"
        )
    assert "iiwa_sunrise" not in bringup_exec, "iiwa_bringup не должен зависеть от iiwa_sunrise"

    # Описание робота не должно возвращать Webots-зависимости.
    description = _package_xml("iiwa_description")
    description_all = {
        node.text.strip()
        for tag in ("depend", "build_depend", "exec_depend")
        for node in description.findall(tag)
        if node.text
    }
    assert not any("webots" in dep for dep in description_all), (
        f"iiwa_description не должен зависеть от Webots: {sorted(description_all)}"
    )

    # Конфигурация ссылается на типы iiwa_msgs и не зависит от bringup/утилит.
    config_exec = _deps(_package_xml("iiwa_config"), "exec_depend")
    assert "iiwa_msgs" in config_exec, "iiwa_config должен объявлять exec_depend iiwa_msgs"
    assert not ({"iiwa_bringup", "iiwa_controller"} & config_exec), (
        "iiwa_config не должен зависеть от запуска или контроллера оборудования"
    )

    # Интерфейсы — отдельная граница, без зависимостей на реализацию.
    msgs = _package_xml("iiwa_msgs")
    assert "rosidl_interface_packages" in {
        node.text.strip() for node in msgs.findall("member_of_group") if node.text
    }, "iiwa_msgs должен входить в группу rosidl_interface_packages"
    msgs_deps = {
        node.text.strip()
        for tag in ("depend", "build_depend", "exec_depend")
        for node in msgs.findall(tag)
        if node.text
    }
    assert not ({"iiwa_bringup", "iiwa_web", "iiwa_planning", "iiwa_config", "iiwa_utils"} & msgs_deps), (
        f"iiwa_msgs не должен зависеть от реализаций: {sorted(msgs_deps)}"
    )

    # Утилиты объявляют только исполнительные зависимости и не тянут bringup/API.
    utils = _package_xml("iiwa_utils")
    utils_exec = _deps(utils, "exec_depend")
    assert "webots_ros2_msgs" not in utils_exec, (
        "Зависимость webots_ros2_msgs не должна требоваться физическим профилем iiwa_utils"
    )
    assert not _deps(utils, "depend"), (
        "В iiwa_utils зависимости библиотеки должны быть объявлены как exec_depend"
    )
    utils_all_deps = utils_exec | _deps(utils, "build_depend")
    assert not ({"iiwa_bringup", "iiwa_web", "iiwa_planning", "iiwa_controller"} & utils_all_deps), (
        f"iiwa_utils не должен зависеть от bringup, API и исполняемых пакетов: {sorted(utils_all_deps)}"
    )


def test_packages_install_to_clean_prefix_without_source_tree(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Ресурсы разрешаются из share временного префикса, launch-файлы не дублируются."""
    ws = installed_workspace
    code = r"""
import json
import pathlib
from ament_index_python.packages import get_package_share_directory
import iiwa_utils
from iiwa_utils import setting_loader
from iiwa_msgs.action import MoveToJoints, MoveToPose
from iiwa_msgs.srv import MoveToNamedPose, MoveToPose as MoveToPoseSrv

packages = [
    "iiwa_bringup",
    "iiwa_config",
    "iiwa_description",
    "iiwa_msgs",
    "iiwa_utils",
]
shares = {name: get_package_share_directory(name) for name in packages}
setting_path = pathlib.Path(shares["iiwa_config"]) / "config" / "setting.yaml"
settings = setting_loader.build_settings(str(setting_path), check_files=True)
resolved = {
    "settings": str(setting_path),
    "description": settings.robot.description,
    "world": settings.digital_twin.gazebo.world,
    "rviz": settings.digital_twin.rviz.config,
    "controller_path": settings.controller.controller_path,
    "srdf": settings.controller.moveit.srdf,
    "joint_limits": settings.web.joint_limits,
    "utils_file": iiwa_utils.__file__,
    "camera": settings.digital_twin.gazebo.cameras[0],
}
print(json.dumps({
    "shares": shares,
    "resolved": resolved,
    "interfaces": [
        MoveToJoints.__name__,
        MoveToPose.__name__,
        MoveToNamedPose.__name__,
        MoveToPoseSrv.__name__,
    ],
}, ensure_ascii=False))
"""
    output = _run_installed_python(ws, code)
    data = json.loads(output.strip().splitlines()[-1])
    shares = {name: Path(path).resolve() for name, path in data["shares"].items()}
    install_root = ws.install.resolve()
    source_root = (SRC).resolve()

    for package, share_path in shares.items():
        assert share_path.is_dir(), f"Нет share-каталога пакета {package}: {share_path}"
        assert share_path.is_relative_to(install_root), (
            f"Пакет {package} разрешён не из временного префикса: {share_path}"
        )
        assert not share_path.is_relative_to(source_root), (
            f"Пакет {package} разрешён из исходного дерева: {share_path}"
        )

    installed = shares["iiwa_config"] / "config" / "setting.yaml"
    assert not installed.is_symlink()
    assert installed.read_bytes() == (REPO / "cobot-setting.yaml").read_bytes()

    # Проверяем, что каждый характерный ресурс реально установлен в share.
    for category, info in RESOURCE_OWNERS.items():
        share = shares[info["package"]]
        for relative in info["paths"]:
            if info["package"] == "iiwa_utils":
                # Исходные модули iiwa_utils ставятся в lib/python..., а не в share.
                continue
            assert (share / relative).is_file(), (
                f"Ресурс {category} не установлен в share {info['package']}: {relative}"
            )

    # Исполняемый узел-сторож установлен в lib пакета и доступен из префикса.
    watchdog = (
        shares["iiwa_bringup"].parents[1]
        / "lib"
        / "iiwa_bringup"
        / "simulation_watchdog"
    )
    assert watchdog.is_file() and os.access(watchdog, os.X_OK), (
        f"Узел-сторож симуляции не установлен как исполняемый файл: {watchdog}"
    )

    utils_file = Path(data["resolved"]["utils_file"]).resolve()
    assert utils_file.is_relative_to(install_root), (
        f"Модуль iiwa_utils импортирован не из временного префикса: {utils_file}"
    )
    assert not utils_file.is_relative_to(source_root), (
        f"Модуль iiwa_utils импортирован из исходного дерева: {utils_file}"
    )
    assert data["interfaces"] == [
        "MoveToJoints",
        "MoveToPose",
        "MoveToNamedPose",
        "MoveToPose",
    ], f"Типы iiwa_msgs импортированы некорректно: {data['interfaces']}"

    # Все пути pkg:// из установленной настройки разрешаются в share префикса.
    for key, value in data["resolved"].items():
        if key in ("utils_file",):
            continue
        path = Path(value).resolve()
        assert path.is_relative_to(install_root), (
            f"Настройка '{key}' разрешилась вне временного префикса: {path}"
        )
        assert not path.is_relative_to(source_root), (
            f"Настройка '{key}' разрешилась в исходном дереве: {path}"
        )
        assert path.exists(), f"Настройка '{key}' указывает на отсутствующий ресурс: {path}"

    # В установленном share только iiwa_bringup содержит launch-файлы, дублей нет.
    installed_launches: list[Path] = []
    for share in shares.values():
        installed_launches.extend(share.rglob("*.launch.py"))
    assert installed_launches, "Во временном префиксе не установлено ни одного launch-файла"
    for launch_file in installed_launches:
        assert launch_file.is_relative_to(shares["iiwa_bringup"]), (
            f"ROS launch-файл установлен вне iiwa_bringup: {launch_file}"
        )
        assert "__pycache__" not in launch_file.parts, (
            f"В установленный share попал кэш Python: {launch_file}"
        )
    installed_names = [path.name for path in installed_launches]
    assert len(installed_names) == len(set(installed_names)), (
        f"Дублирующиеся установленные launch-файлы: {sorted(installed_names)}"
    )
    assert {path.name for path in installed_launches} == {
        "iiwa.launch.py",
        "rviz.launch.py",
        "controllers.launch.py",
    }, f"Неожиданный набор установленных launch-файлов: {sorted(installed_names)}"
    assert not any(
        "webots" in name.lower() or "protospawner" in name.lower()
        for name in installed_names
    ), f"В установленный share вернулись launch-файлы Webots: {sorted(installed_names)}"

    # pycache не должен устанавливаться вместе с launch-файлами.
    for pycache in shares["iiwa_bringup"].rglob("__pycache__"):
        pytest.fail(f"В установленном share найден __pycache__: {pycache}")


# ---------------------------------------------------------------------------
# «Изоляция»
# ---------------------------------------------------------------------------


def test_iiwa_utils_library_modules_do_not_import_executable_nodes() -> None:
    """Библиотечные модули iiwa_utils не импортируют ROS-узлы и Webots/FRI."""
    utils_dir = SRC / "iiwa_utils" / "iiwa_utils"
    pure_modules = [
        "__init__.py",
        "setting_loader.py",
        "converter.py",
        "tool_manager.py",
        "camera_profile.py",
    ]
    forbidden_prefixes = (
        "rclpy",
        "webots_ros2",
        "iiwa_controller",
        "iiwa_web",
        "iiwa_planning",
        "iiwa_bringup",
        "iiwa_utils.camera_spawner",
        "iiwa_utils.object_spawner",
    )
    for name in pure_modules:
        path = utils_dir / name
        assert path.is_file(), f"Нет библиотечного модуля iiwa_utils: {name}"
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        imported: list[str] = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.extend(alias.name for alias in node.names)
            elif isinstance(node, ast.ImportFrom):
                if node.module:
                    imported.append(node.module)
        bad = [
            module
            for module in imported
            if any(module == prefix or module.startswith(prefix + ".") for prefix in forbidden_prefixes)
        ]
        assert not bad, f"Библиотечный модуль {name} импортирует исполняемые узлы: {bad}"


def test_simulation_profile_has_no_fri_and_physical_profile_has_no_webots(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Реальное поведение launch: симуляция без FRI, физика без импорта Webots."""
    ws = installed_workspace

    # Физический профиль: запрещаем импорт любых модулей Webots и проверяем,
    # что создаются только действия физического контура без симулятора.
    physical_code = r"""
import importlib.util
import json
import pathlib
import sys
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchContext

# В чистом префиксе нет пакета iiwa_controller/FRI.
try:
    get_package_prefix("iiwa_controller")
    raise AssertionError("Пакет iiwa_controller неожиданно найден в чистом префиксе")
except PackageNotFoundError:
    pass

class _BlockWebots:
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "webots_ros2" or fullname.startswith("webots_ros2_"):
            raise AssertionError(f"Физический профиль импортировал модуль Webots: {fullname}")
        return None

class _BlockGazebo:
    def find_spec(self, fullname, path=None, target=None):
        if fullname in ("ros_gz_sim", "ros_gz_bridge", "gz_ros2_control") or fullname.startswith("gz_ros2_control."):
            raise AssertionError(f"Физический профиль импортировал модуль Gazebo: {fullname}")
        return None

sys.meta_path.insert(0, _BlockWebots())
sys.meta_path.insert(0, _BlockGazebo())

bringup_share = pathlib.Path(get_package_share_directory("iiwa_bringup"))
config_share = pathlib.Path(get_package_share_directory("iiwa_config"))
description_share = pathlib.Path(get_package_share_directory("iiwa_description"))

def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

# Импорт основного launch и модуля контроллеров не должен требовать Webots.
iiwa_launch = load_module("iiwa_launch_test", bringup_share / "launch" / "iiwa.launch.py")
controllers_launch = load_module(
    "controllers_launch_test", bringup_share / "launch" / "supported" / "controllers.launch.py"
)
assert not [name for name in sys.modules if name.startswith("webots")], "Webots импортирован в физическом профиле"
assert not [name for name in sys.modules if name.startswith(("ros_gz", "gz_ros2_control"))], (
    "Gazebo импортирован в физическом профиле"
)
assert "simulation_nodes" not in " ".join(sys.modules), (
    "Физический профиль импортировал модуль симуляционных узлов"
)

ctx = LaunchContext()
ctx.launch_configurations.update({
    "robot_name": "iiwa7",
    "description": str(description_share / "urdf" / "iiwa7.urdf.xacro"),
    "initial_positions_file": str(config_share / "config" / "moveit" / "initial_positions.yaml"),
    "controller_path": str(config_share / "config" / "moveit" / "iiwa_controller.yaml"),
    "simulate": "false",
    "fri_cycle_ms": "10",
    "joint_position_tau": "0.04",
    "controller": "jtc",
})
actions = controllers_launch._setup_controllers(ctx)
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

def resolve_params(context, params):
    def resolve_value(value):
        if isinstance(value, list):
            return [resolve_value(item) for item in value]
        if isinstance(value, tuple):
            try:
                return perform_substitutions(context, list(value))
            except Exception:
                return [resolve_value(item) for item in value]
        if hasattr(value, "perform"):
            try:
                return perform_substitutions(context, [value])
            except Exception:
                return str(value)
        return value

    resolved = []
    for param in params:
        if not isinstance(param, dict):
            continue
        item = {}
        for key, value in param.items():
            single_key = key[0] if isinstance(key, tuple) and len(key) == 1 else key
            name = (
                perform_substitutions(context, [single_key])
                if hasattr(single_key, "perform")
                else str(single_key)
            )
            item[name] = resolve_value(value)
        resolved.append(item)
    return resolved

nodes = [
    (
        getattr(a, "_Node__package", None),
        getattr(a, "_Node__node_executable", None),
        resolve_params(ctx, getattr(a, "_Node__parameters", [])),
    )
    for a in actions
    if isinstance(a, Node)
]
assert any(exe == "ros2_control_node" for _, exe, _ in nodes), (
    f"Физический профиль не создал ros2_control_node: {nodes}"
)
assert not any(pkg and "webots" in pkg for pkg, _, _ in nodes), (
    f"Физический профиль создал узел Webots: {nodes}"
)
urdf_found = False
for pkg, exe, params in nodes:
    for param in params:
        if "robot_description" in param:
            urdf_found = True
            desc = str(param["robot_description"])
            assert "iiwa_controller/IIWAHardwareInterface" in desc, "В физическом URDF нет FRI-плагина"
            assert "webots_ros2_control" not in desc, "В физическом URDF есть плагин Webots"
            assert "gz_ros2_control" not in desc, "В физическом URDF есть плагин Gazebo"
            assert "GazeboSimSystem" not in desc, "В физическом URDF есть GazeboSimSystem"
assert urdf_found, "В действиях физического профиля не найден robot_description"

# Основной launch физического профиля также не должен включать симулятор.
launch_ctx = LaunchContext()
launch_ctx.launch_configurations.update({
    "simulate": "false",
    "setting": str(config_share / "config" / "setting.yaml"),
    "rviz": "false",
})
setup_actions = iiwa_launch._runtime_setup(launch_ctx)
assert not [name for name in sys.modules if name.startswith("webots")], (
    "Физический профиль загрузил модули Webots"
)
from launch.actions import IncludeLaunchDescription
def include_location(context, action):
    source = action.launch_description_source
    location = getattr(source, "_LaunchDescriptionSource__location", source.location)
    if not isinstance(location, list):
        location = [location]
    return perform_substitutions(context, location)

includes = [
    include_location(launch_ctx, action)
    for action in setup_actions
    if isinstance(action, IncludeLaunchDescription)
]
assert not any("webots_spawn.launch.py" in path for path in includes), (
    f"Физический профиль включает запуск Webots: {includes}"
)
assert not any("gazebo" in path for path in includes), (
    f"Физический профиль включает запуск Gazebo: {includes}"
)
assert any(path.endswith("controllers.launch.py") for path in includes), (
    f"Физический профиль не включает контроллеры: {includes}"
)
for action in setup_actions:
    if isinstance(action, Node):
        pkg = getattr(action, "_Node__package", "") or ""
        assert "webots" not in pkg, f"Физический профиль создал узел Webots: {pkg}"
        assert "ros_gz" not in pkg and "gz_ros2" not in pkg, (
            f"Физический профиль создал узел Gazebo: {pkg}"
        )
print("physical-ok")
"""
    physical_out = _run_installed_python(ws, physical_code)
    assert "physical-ok" in physical_out

    # Симуляционный профиль: в чистом префиксе нет FRI-пакета, импорт контроллера
    # не нужен, а действия не содержат ros2_control_node и FRI-плагина.
    simulation_code = r"""
import importlib.util
import json
import math
import pathlib
import socket
import sys
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

def resolve_params(context, params):
    def resolve_value(value):
        if isinstance(value, list):
            return [resolve_value(item) for item in value]
        if isinstance(value, tuple):
            try:
                return perform_substitutions(context, list(value))
            except Exception:
                return [resolve_value(item) for item in value]
        if hasattr(value, "perform"):
            try:
                return perform_substitutions(context, [value])
            except Exception:
                return str(value)
        return value

    resolved = []
    for param in params:
        if not isinstance(param, dict):
            continue
        item = {}
        for key, value in param.items():
            single_key = key[0] if isinstance(key, tuple) and len(key) == 1 else key
            name = (
                perform_substitutions(context, [single_key])
                if hasattr(single_key, "perform")
                else str(single_key)
            )
            item[name] = resolve_value(value)
        resolved.append(item)
    return resolved

try:
    get_package_prefix("iiwa_controller")
    raise AssertionError("Пакет iiwa_controller неожиданно найден в чистом префиксе")
except PackageNotFoundError:
    pass

# Запрещаем любые сетевые соединения: симуляционный профиль не должен открывать FRI/UDP.
def _deny_connect(self, *args, **kwargs):
    raise AssertionError("Симуляционный профиль пытался открыть сетевое соединение")
socket.socket.connect = _deny_connect
socket.socket.connect_ex = _deny_connect

bringup_share = pathlib.Path(get_package_share_directory("iiwa_bringup"))
config_share = pathlib.Path(get_package_share_directory("iiwa_config"))
description_share = pathlib.Path(get_package_share_directory("iiwa_description"))

def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

controllers_launch = load_module(
    "controllers_launch_sim_test", bringup_share / "launch" / "supported" / "controllers.launch.py"
)
iiwa_launch = load_module("iiwa_launch_sim_test", bringup_share / "launch" / "iiwa.launch.py")
from iiwa_utils import converter

# Симуляционный URDF использует официальный gz_ros2_control и не содержит Webots/FRI.
sim_description = converter.load_robot_description(
    str(description_share / "urdf" / "iiwa7.urdf.xacro"),
    "iiwa7",
    {
        "simulate": "true",
        "initial_positions_file": str(config_share / "config" / "moveit" / "initial_positions.yaml"),
    },
)
assert "iiwa_controller/IIWAHardwareInterface" not in sim_description, (
    "Симуляционный URDF содержит FRI-плагин"
)
assert "fri_port" not in sim_description, "Симуляционный URDF содержит параметр FRI"
assert "gz_ros2_control/GazeboSimSystem" in sim_description, (
    "Симуляционный URDF не содержит gz_ros2_control/GazeboSimSystem"
)
assert "gz_ros2_control::GazeboSimROS2ControlPlugin" in sim_description, (
    "Симуляционный URDF не содержит системный плагин GazeboSimROS2ControlPlugin"
)
assert "webots" not in sim_description.lower(), (
    "Симуляционный URDF содержит разметку Webots"
)
assert not [name for name in sys.modules if name.startswith("webots")], (
    "Симуляционный профиль импортировал модули Webots"
)

# Ветка контроллеров симуляции не создаёт собственный controller_manager и не
# повторно вычисляет robot_description: контроллеры живут в gz_ros2_control.
captured = {}
orig_loader = controllers_launch.converter.load_robot_description
def _spy_loader(*args, **kwargs):
    captured.update(kwargs.get("xacro_args", {}))
    return orig_loader(*args, **kwargs)
controllers_launch.converter.load_robot_description = _spy_loader

ctx = LaunchContext()
ctx.launch_configurations.update({
    "robot_name": "iiwa7",
    "description": str(description_share / "urdf" / "iiwa7.urdf.xacro"),
    "initial_positions_file": str(config_share / "config" / "moveit" / "initial_positions.yaml"),
    "transform": "0.25 0 0.79",
    "rotation": "0 0 1 3.141592653589793",
    "controller_timer": "50",
    "simulation_timeout": "5",
    "simulate": "true",
})
actions = controllers_launch._setup_controllers(ctx)
assert captured == {}, (
    f"Симуляционная ветка контроллеров повторно вычисляет robot_description: {captured}"
)
nodes = [
    (
        getattr(a, "_Node__package", None),
        getattr(a, "_Node__node_executable", None),
        getattr(a, "_Node__arguments", []),
    )
    for a in actions
    if isinstance(a, Node)
]
assert nodes, "Симуляционный профиль не создал узлы запуска контроллеров"
assert any(pkg == "controller_manager" and exe == "spawner" for pkg, exe, _ in nodes), (
    f"Симуляционный профиль не создал spawner controller_manager: {nodes}"
)
assert all(exe != "ros2_control_node" for _, exe, _ in nodes), (
    f"Симуляционный профиль создал физический ros2_control_node: {nodes}"
)
assert all(pkg != "iiwa_controller" for pkg, _, _ in nodes), (
    f"Симуляционный профиль создал узел FRI: {nodes}"
)
assert not any(type(a).__name__ == "URDFSpawner" for a in actions), (
    "Симуляционный профиль использует URDFSpawner Webots"
)
for action in actions:
    if isinstance(action, Node):
        params = resolve_params(ctx, getattr(action, "_Node__parameters", []))
        text = json.dumps(params, default=str, ensure_ascii=False)
        assert "IIWAHardwareInterface" not in text, "Симуляционные действия содержат FRI-плагин"
        assert "gz_ros2_control" not in text, "Симуляционные действия содержат плагин Gazebo в параметрах"
        if getattr(action, "_Node__node_executable", "") == "spawner":
            args_text = json.dumps(
                getattr(action, "_Node__arguments", []), default=str, ensure_ascii=False
            )
            assert "joint_state_broadcaster" in args_text and "iiwa_arm_controller" in args_text, (
                f"Спавнер симуляции не задаёт контроллеры: {args_text}"
            )
            assert any(param.get("use_sim_time") is True for param in params), (
                f"Спавнер симуляции не использует use_sim_time=true: {params}"
            )

def _spawner_timeouts(node):
    args = [str(item) for item in getattr(node, "_Node__arguments", [])]
    result = {}
    for flag in (
        "--controller-manager-timeout",
        "--switch-timeout",
        "--service-call-timeout",
    ):
        assert flag in args, f"Спавнер симуляции не задаёт {flag}: {args}"
        index = args.index(flag)
        assert index + 1 < len(args), f"У флага {flag} нет значения: {args}"
        value = float(args[index + 1])
        assert math.isfinite(value) and value > 0, (
            f"Таймаут {flag} должен быть положительным и конечным: {value}"
        )
        result[flag] = value
    return result

for timeout_text in ("5", "30"):
    timeout_ctx = LaunchContext()
    timeout_ctx.launch_configurations.update({
        "robot_name": "iiwa7",
        "description": str(description_share / "urdf" / "iiwa7.urdf.xacro"),
        "initial_positions_file": str(config_share / "config" / "moveit" / "initial_positions.yaml"),
        "simulate": "true",
        "simulation_timeout": timeout_text,
    })
    timeout_actions = controllers_launch._setup_controllers(timeout_ctx)
    timeout_spawners = [
        action
        for action in timeout_actions
        if isinstance(action, Node)
        and getattr(action, "_Node__node_executable", "") == "spawner"
    ]
    assert len(timeout_spawners) == 1, (
        f"Ожидался один spawner симуляции при simulation_timeout={timeout_text}: "
        f"{timeout_spawners}"
    )
    timeouts = _spawner_timeouts(timeout_spawners[0])
    simulation_timeout = float(timeout_text)
    assert timeouts["--service-call-timeout"] >= simulation_timeout, (
        f"--service-call-timeout={timeouts['--service-call-timeout']} меньше "
        f"simulation_timeout={simulation_timeout}"
    )
    assert timeouts["--service-call-timeout"] >= timeouts["--switch-timeout"], (
        "--service-call-timeout должен покрывать --switch-timeout: "
        f"{timeouts}"
    )

# Основной launch симуляции поднимает ros_gz_sim/ros_gz_bridge и watchdog, без FRI.
launch_ctx = LaunchContext()
launch_ctx.launch_configurations.update({
    "simulate": "true",
    "setting": str(config_share / "config" / "setting.yaml"),
    "rviz": "false",
    "simulation_timeout": "5",
})
setup_actions = iiwa_launch._runtime_setup(launch_ctx)
from launch.actions import IncludeLaunchDescription
def include_location(context, action):
    source = action.launch_description_source
    location = getattr(source, "_LaunchDescriptionSource__location", source.location)
    if not isinstance(location, list):
        location = [location]
    return perform_substitutions(context, location)

includes = [
    include_location(launch_ctx, action)
    for action in setup_actions
    if isinstance(action, IncludeLaunchDescription)
]
assert not any("webots" in path for path in includes), (
    f"Симуляционный профиль включает Webots: {includes}"
)
assert any(path.endswith("controllers.launch.py") for path in includes), (
    f"Симуляционный профиль не включает контроллеры: {includes}"
)
top_nodes = [
    (
        getattr(action, "_Node__package", None),
        getattr(action, "_Node__node_executable", None),
    )
    for action in setup_actions
    if isinstance(action, Node)
]
assert any(pkg == "ros_gz_sim" and exe == "gzserver" for pkg, exe in top_nodes), (
    f"Симуляционный профиль не запускает сервер ros_gz_sim: {top_nodes}"
)
assert any(pkg == "ros_gz_bridge" and exe == "parameter_bridge" for pkg, exe in top_nodes), (
    f"Симуляционный профиль не запускает мост /clock ros_gz_bridge: {top_nodes}"
)
assert any(pkg == "ros_gz_sim" and exe == "create" for pkg, exe in top_nodes), (
    f"Симуляционный профиль не создаёт модель через ros_gz_sim create: {top_nodes}"
)
assert any(pkg == "iiwa_bringup" and exe == "simulation_watchdog" for pkg, exe in top_nodes), (
    f"Симуляционный профиль не запускает сторож готовности: {top_nodes}"
)
for action in setup_actions:
    if isinstance(action, Node):
        assert getattr(action, "_Node__node_executable", None) != "ros2_control_node", (
            "Симуляционный профиль создал ros2_control_node"
        )
        assert getattr(action, "_Node__package", None) != "iiwa_controller", (
            "Симуляционный профиль создал узел FRI"
        )
        params = resolve_params(launch_ctx, getattr(action, "_Node__parameters", []))
        text = json.dumps(params, default=str, ensure_ascii=False)
        assert "IIWAHardwareInterface" not in text, "Симуляционный профиль содержит FRI-плагин"
        assert "fri_port" not in text, "Симуляционный профиль содержит порт FRI"
        if getattr(action, "_Node__node_executable", None) == "gzserver":
            assert "workspace.sdf" in text, f"Сервер Gazebo запущен не с рабочим миром: {text}"
print("simulation-ok")
"""
    simulation_out = _run_installed_python(ws, simulation_code)
    assert "simulation-ok" in simulation_out


# ---------------------------------------------------------------------------
# «Локализация»
# ---------------------------------------------------------------------------


def test_invalid_settings_have_russian_reason_and_stable_code(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Ошибочная настройка даёт русскую причину и стабильный машинный код."""
    ws = installed_workspace
    code = r"""
import pathlib
import re
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader as sl

CYRILLIC = re.compile(r"[А-Яа-яЁё]")

def expect(error_call, expected_code, expected_fragment):
    codes = []
    messages = []
    for _ in range(2):
        try:
            error_call()
        except sl.SettingsError as exc:
            code = getattr(exc, "code", None)
            message = str(exc)
            assert code, "У SettingsError отсутствует машинный код"
            assert code == expected_code, (
                f"Ожидался код {expected_code!r}, получен {code!r} ({message})"
            )
            assert CYRILLIC.search(message), f"Причина ошибки не на русском: {message!r}"
            assert expected_fragment in message, (
                f"В сообщении нет ожидаемого фрагмента {expected_fragment!r}: {message!r}"
            )
            codes.append(code)
            messages.append(message)
        else:
            raise AssertionError(f"Ошибка настроек не возникла, ожидался код {expected_code}")
    assert codes[0] == codes[1], f"Машинный код нестабилен: {codes}"
    return codes[0]

with tempfile.TemporaryDirectory() as td:
    tmp = pathlib.Path(td)
    settings_share = pathlib.Path(get_package_share_directory("iiwa_config"))

    expect(
        lambda: sl.load_yaml(str(tmp / "absent.yaml")),
        "SETTINGS_FILE_NOT_FOUND",
        "не найден",
    )

    broken = tmp / "broken.yaml"
    broken.write_text("robot: [", encoding="utf-8")
    expect(
        lambda: sl.load_yaml(str(broken)),
        "SETTINGS_INVALID_YAML",
        "YAML",
    )

    not_mapping = tmp / "list.yaml"
    not_mapping.write_text("- один\n- два\n", encoding="utf-8")
    expect(
        lambda: sl.load_yaml(str(not_mapping)),
        "SETTINGS_ROOT_NOT_MAPPING",
        "словар",
    )

    expect(
        lambda: sl.resolve_path("   ", str(tmp)),
        "SETTINGS_EMPTY_PATH",
        "Пуст",
    )
    expect(
        lambda: sl.resolve_path("pkg://iiwa_config", str(tmp)),
        "SETTINGS_BAD_PKG_URI",
        "pkg://iiwa_config",
    )
    expect(
        lambda: sl.resolve_path("pkg://zzz_missing_pkg/x", str(tmp)),
        "SETTINGS_PACKAGE_NOT_FOUND",
        "zzz_missing_pkg",
    )
    expect(
        lambda: sl.require({}, "robot"),
        "SETTINGS_MISSING_KEY",
        "robot",
    )
    expect(
        lambda: sl.assert_file(str(tmp / "no_file.yaml"), "robot.description"),
        "SETTINGS_FILE_MISSING",
        "robot.description",
    )
    folder = tmp / "folder"
    folder.mkdir()
    expect(
        lambda: sl.assert_file(str(folder), "controller.path"),
        "SETTINGS_PATH_NOT_FILE",
        "controller.path",
    )

    base_setting = yaml.safe_load(
        (settings_share / "config" / "setting.yaml").read_text(encoding="utf-8")
    )

    bad_port_data = yaml.safe_load(yaml.safe_dump(base_setting, allow_unicode=True))
    bad_port_data["robot"]["port"] = "не-число"
    bad_port = tmp / "bad_port.yaml"
    bad_port.write_text(yaml.safe_dump(bad_port_data, allow_unicode=True), encoding="utf-8")
    expect(
        lambda: sl.build_settings(str(bad_port)),
        "SETTINGS_INVALID_VALUE",
        "robot.port",
    )

    missing_file_data = yaml.safe_load(yaml.safe_dump(base_setting, allow_unicode=True))
    missing_file_data["robot"]["description"] = "pkg://iiwa_config/config/absent.yaml"
    missing_file = tmp / "missing_ref.yaml"
    missing_file.write_text(
        yaml.safe_dump(missing_file_data, allow_unicode=True), encoding="utf-8"
    )
    expect(
        lambda: sl.build_settings(str(missing_file)),
        "SETTINGS_FILE_MISSING",
        "robot.description",
    )

print("localization-runtime-ok")
"""
    output = _run_installed_python(ws, code)
    assert "localization-runtime-ok" in output


def _python_code_units(path: Path) -> tuple[list[tuple[str, str]], list[str]]:
    """Возвращает комментарии и docstring-строки Python-файла."""
    source = path.read_text(encoding="utf-8")
    comments: list[tuple[str, str]] = []
    for tok in tokenize.generate_tokens(io.StringIO(source).readline):
        if tok.type == tokenize.COMMENT:
            comments.append((str(tok.start[0]), tok.string.lstrip("#").strip()))
    tree = ast.parse(source, filename=str(path))
    docstrings: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            doc = ast.get_docstring(node, clean=False)
            if doc is not None:
                docstrings.append(doc)
    return comments, docstrings


def test_new_code_comments_docstrings_and_interface_descriptions_are_russian() -> None:
    """Комментарии, docstring и описания изменённых интерфейсов — на русском."""
    cyrillic = re.compile(r"[А-Яа-яЁё]")
    # Технические директивы линтеров не являются прозой и сохраняют формат.
    directive = re.compile(r"^(noqa\b|type:|pragma:|TODO:)", re.IGNORECASE)

    python_files = [
        SRC / "iiwa_bringup" / "launch" / "iiwa.launch.py",
        SRC / "iiwa_bringup" / "launch" / "rviz.launch.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "controllers.launch.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "description.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "moveit_nodes.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "optional_nodes.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "rviz_nodes.py",
        SRC / "iiwa_bringup" / "launch" / "supported" / "simulation_nodes.py",
        SRC / "iiwa_bringup" / "scripts" / "simulation_watchdog.py",
        SRC / "iiwa_utils" / "iiwa_utils" / "setting_loader.py",
        SRC / "iiwa_utils" / "iiwa_utils" / "converter.py",
        SRC / "iiwa_utils" / "iiwa_utils" / "camera_profile.py",
        SRC / "iiwa_utils" / "iiwa_utils" / "tool_manager.py",
    ]
    for path in python_files:
        assert path.is_file(), f"Нет проверяемого модуля: {path}"
        comments, docstrings = _python_code_units(path)
        for line, comment in comments:
            stripped = comment.strip()
            if not stripped or directive.match(stripped):
                continue
            # Shebang первой строки — техническая директива запуска, не проза.
            if line == "1" and stripped.startswith("!"):
                continue
            if not re.search(r"[A-Za-zА-Яа-яЁё]", stripped):
                continue
            assert cyrillic.search(stripped), (
                f"Комментарий должен быть на русском ({path}:{line}): {stripped!r}"
            )
        for docstring in docstrings:
            stripped = docstring.strip()
            if not stripped:
                continue
            assert cyrillic.search(stripped), (
                f"Docstring должен быть на русском ({path}): {stripped[:120]!r}"
            )

    # Новый библиотечный модуль камер полностью документирован по-русски.
    camera_module = SRC / "iiwa_utils" / "iiwa_utils" / "camera_profile.py"
    tree = ast.parse(camera_module.read_text(encoding="utf-8"))
    assert ast.get_docstring(tree), "У модуля camera_profile нет docstring"
    for node in tree.body:
        if isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            if node.name.startswith("_"):
                continue
            doc = ast.get_docstring(node)
            assert doc and cyrillic.search(doc), (
                f"Публичный элемент camera_profile.{node.name} должен иметь русский docstring"
            )
    # Заменённые Webots-модули iiwa_utils не должны возвращаться в пакет.
    for deleted in ("camera_spawner.py", "object_spawner.py", "camera_config.py"):
        assert not (SRC / "iiwa_utils" / "iiwa_utils" / deleted).exists(), (
            f"В iiwa_utils вернулся заменённый Webots-модуль: {deleted}"
        )

    interface_files = list((SRC / "iiwa_msgs" / "action").glob("*.action")) + list(
        (SRC / "iiwa_msgs" / "srv").glob("*.srv")
    )
    assert interface_files, "Не найдены описания интерфейсов iiwa_msgs"
    for path in interface_files:
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
            stripped = line.strip()
            if not stripped.startswith("#"):
                continue
            text = stripped[1:].strip()
            if not text:
                continue
            assert cyrillic.search(text), (
                f"Описание интерфейса должно быть на русском ({path}:{number}): {text!r}"
            )
