"""Контрактные тесты настроек запуска (этап 02).

Проверяются четыре сценария спецификации runtime-settings:
- «Приоритет»: CLI выше корня и вложенного профиля, исходный файл не меняется.
- «Проверка»: ошибки пути, дубля ключа и неверного pkg:// отклоняются до запуска.
- «Минимальный профиль»: выключенные камеры и Foxglove не требуют своих файлов.
- «Эффективные значения»: CLI и launch/общий резолвер дают одинаковый результат.
"""

from __future__ import annotations

import os
import subprocess
from dataclasses import dataclass
from pathlib import Path

import pytest


REPO = Path(__file__).resolve().parents[2]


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


def _run_installed_python(ws: InstalledWorkspace, code: str, timeout: int = 240) -> str:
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


@pytest.fixture(scope="module")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в чистый временный префикс."""
    root = tmp_path_factory.mktemp("runtime_settings_ws")
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    workdir.mkdir()

    env = os.environ.copy()
    for key in list(env):
        if key.startswith(("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH")):
            env.pop(key, None)
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")

    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        "--packages-select iiwa_msgs iiwa_config iiwa_description iiwa_utils "
        "iiwa_planning iiwa_web iiwa_simulation iiwa_bringup iiwa_visualization "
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
    return InstalledWorkspace(root=root, build=build, install=install, log=log, workdir=workdir)


def test_priority_cli_over_root_and_nested_profile(
    installed_workspace: InstalledWorkspace,
) -> None:
    """«Приоритет»: профиль gui, корень web, CLI headless — побеждает CLI."""
    code = r"""
import copy
import hashlib
import json
import pathlib
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader as sl

share = pathlib.Path(get_package_share_directory("iiwa_config"))
base = yaml.safe_load((share / "config" / "setting.yaml").read_text(encoding="utf-8"))
assert isinstance(base, dict) and "runtime" in base, "Профиль iiwa_config должен содержать runtime"
assert "profile" not in base and "api" not in base["visualization"]
assert base["planning"]["default_planner"] == ""
assert {"controlled_stop", "benchmark"} <= base["controller"]["moveit"].keys()
assert "digital_twin" in base and "gazebo" in base["digital_twin"], (
    "Профиль iiwa_config должен содержать digital_twin.gazebo"
)

with tempfile.TemporaryDirectory() as td:
    tmp = pathlib.Path(td)
    profile = copy.deepcopy(base)
    profile.pop("profile", None)
    profile["runtime"]["viewer"] = "gui"
    profile["digital_twin"]["gazebo"]["cameras"] = [
        "pkg://iiwa_config/config/cameras/d455_top.yaml"
    ]
    profile_path = tmp / "profile.yaml"
    profile_path.write_text(yaml.safe_dump(profile, allow_unicode=True), encoding="utf-8")

    root_data = {
        "profile": "profile.yaml",
        "runtime": {"viewer": "web"},
        "digital_twin": {"gazebo": {"cameras": []}},
    }
    root_path = tmp / "root.yaml"
    root_path.write_text(yaml.safe_dump(root_data, allow_unicode=True), encoding="utf-8")

    before = hashlib.sha256(root_path.read_bytes()).hexdigest()
    profile_before = hashlib.sha256(profile_path.read_bytes()).hexdigest()

    settings_root = sl.build_settings(str(root_path), check_files=True)
    assert settings_root.runtime.viewer == "web", "Корень должен переопределять профиль"
    assert settings_root.digital_twin.gazebo.cameras == [], "Список камер заменяется целиком"

    settings_cli = sl.build_settings(
        str(root_path),
        check_files=True,
        overrides={"runtime.viewer": "headless"},
    )
    assert settings_cli.runtime.viewer == "headless", "CLI должен переопределять корень и профиль"

    after = hashlib.sha256(root_path.read_bytes()).hexdigest()
    profile_after = hashlib.sha256(profile_path.read_bytes()).hexdigest()
    assert before == after, "Временный CLI-флаг изменил исходный файл настроек"
    assert profile_before == profile_after, "Загрузка изменила вложенный профиль"

print(json.dumps({"priority": "ok"}, ensure_ascii=False))
"""
    output = _run_installed_python(installed_workspace, code)
    assert '"priority": "ok"' in output


def test_validation_rejects_missing_package_duplicate_and_bad_uri_before_processes(
    installed_workspace: InstalledWorkspace,
) -> None:
    """«Проверка»: отсутствующий пакет, дубль ключа и неверный pkg:// отклоняются."""
    code = r"""
import copy
import json
import pathlib
import re
import subprocess
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader as sl

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
share = pathlib.Path(get_package_share_directory("iiwa_config"))
base = yaml.safe_load((share / "config" / "setting.yaml").read_text(encoding="utf-8"))
assert isinstance(base, dict) and "digital_twin" in base and "gazebo" in base["digital_twin"], (
    "Профиль iiwa_config должен содержать digital_twin.gazebo"
)

processes = []
orig_popen = subprocess.Popen

def deny_popen(*args, **kwargs):
    processes.append(args)
    raise AssertionError("Процесс не должен запускаться при ошибке настроек")

subprocess.Popen = deny_popen

def expect_error(callable_, expected_code, key_fragment, value_fragment):
    codes = []
    messages = []
    for _ in range(2):
        try:
            callable_()
        except sl.SettingsError as exc:
            code = getattr(exc, "code", None)
            message = str(exc)
            assert code, "У SettingsError отсутствует машинный код"
            assert code == expected_code, (
                f"Ожидался код {expected_code!r}, получен {code!r}: {message}"
            )
            assert CYRILLIC.search(message), f"Сообщение об ошибке не на русском: {message!r}"
            assert key_fragment in message, (
                f"В сообщении нет ключа {key_fragment!r}: {message!r}"
            )
            assert value_fragment in message, (
                f"В сообщении нет пути или значения {value_fragment!r}: {message!r}"
            )
            codes.append(code)
            messages.append(message)
        else:
            raise AssertionError(f"Ошибка настроек не возникла, ожидался код {expected_code}")
    assert codes[0] == codes[1], f"Машинный код нестабилен: {codes}"
    return messages[0]

try:
    with tempfile.TemporaryDirectory() as td:
        tmp = pathlib.Path(td)
        bad_world = copy.deepcopy(base)
        bad_world.pop("profile", None)
        bad_world["digital_twin"]["gazebo"]["world"] = "pkg://zzz_missing_pkg/worlds/absent.world"
        bad_world_path = tmp / "bad_world.yaml"
        bad_world_path.write_text(yaml.safe_dump(bad_world, allow_unicode=True), encoding="utf-8")

        expect_error(
            lambda: sl.build_settings(str(bad_world_path), check_files=True),
            "SETTINGS_PACKAGE_NOT_FOUND",
            "digital_twin.gazebo.world",
            "pkg://zzz_missing_pkg/worlds/absent.world",
        )
        assert not processes, f"При ошибке настроек были запущены процессы: {processes}"

        # Тот же отказ должен возникать через общий резолвер CLI и launch.
        import sys
        sys.path.insert(0, r"__REPO__")
        from cobot import runtime_settings
        expect_error(
            lambda: runtime_settings.resolve_settings(str(bad_world_path), check_files=True),
            "SETTINGS_PACKAGE_NOT_FOUND",
            "digital_twin.gazebo.world",
            "pkg://zzz_missing_pkg/worlds/absent.world",
        )

        import importlib.util
        from launch import LaunchContext
        bringup_share = pathlib.Path(get_package_share_directory("iiwa_bringup"))
        spec = importlib.util.spec_from_file_location(
            "iiwa_launch_runtime_test",
            bringup_share / "launch" / "iiwa.launch.py",
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        ctx = LaunchContext()
        ctx.launch_configurations.update({
            "setting": str(bad_world_path),
            "runtime_mode": "simulation",
            "runtime_backend": "local",
            "runtime_viewer": "headless",
        })
        expect_error(
            lambda: module.resolve_launch_settings(ctx),
            "SETTINGS_PACKAGE_NOT_FOUND",
            "digital_twin.gazebo.world",
            "pkg://zzz_missing_pkg/worlds/absent.world",
        )
        expect_error(
            lambda: module._runtime_setup(ctx),
            "SETTINGS_PACKAGE_NOT_FOUND",
            "digital_twin.gazebo.world",
            "pkg://zzz_missing_pkg/worlds/absent.world",
        )
        assert not processes, f"При ошибке настроек были запущены процессы: {processes}"

        duplicate = tmp / "duplicate.yaml"
        duplicate.write_text(
            "runtime:\n  viewer: web\nruntime:\n  viewer: gui\n",
            encoding="utf-8",
        )
        expect_error(
            lambda: sl.build_settings(str(duplicate), check_files=True),
            "SETTINGS_DUPLICATE_KEY",
            "runtime",
            "duplicate.yaml",
        )

        bad_uri = copy.deepcopy(base)
        bad_uri.pop("profile", None)
        bad_uri["digital_twin"]["gazebo"]["world"] = "pkg://iiwa_config"
        bad_uri_path = tmp / "bad_uri.yaml"
        bad_uri_path.write_text(yaml.safe_dump(bad_uri, allow_unicode=True), encoding="utf-8")
        expect_error(
            lambda: sl.build_settings(str(bad_uri_path), check_files=True),
            "SETTINGS_BAD_PKG_URI",
            "digital_twin.gazebo.world",
            "pkg://iiwa_config",
        )
        assert not processes, f"При ошибке настроек были запущены процессы: {processes}"
finally:
    subprocess.Popen = orig_popen

print(json.dumps({"validation": "ok"}, ensure_ascii=False))
""".replace("__REPO__", str(REPO))
    output = _run_installed_python(installed_workspace, code)
    assert '"validation": "ok"' in output


def test_minimal_profile_skips_disabled_cameras_and_foxglove_files(
    installed_workspace: InstalledWorkspace,
) -> None:
    """«Минимальный профиль»: выключенные камеры и Foxglove не требуют файлов."""
    code = r"""
import copy
import json
import pathlib
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader as sl

share = pathlib.Path(get_package_share_directory("iiwa_config"))
base = yaml.safe_load((share / "config" / "setting.yaml").read_text(encoding="utf-8"))
assert isinstance(base, dict) and "runtime" in base and "digital_twin" in base, (
    "Профиль iiwa_config должен содержать runtime и digital_twin"
)
assert "gazebo" in base["digital_twin"], "Профиль iiwa_config должен содержать digital_twin.gazebo"

def write_variant(tmp, name, data):
    path = tmp / name
    path.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return path

try:
    with tempfile.TemporaryDirectory() as td:
        tmp = pathlib.Path(td)

        disabled = copy.deepcopy(base)
        disabled.pop("profile", None)
        disabled["digital_twin"]["gazebo"]["cameras"] = [
            {"path": "pkg://iiwa_config/config/cameras/absent_top.yaml", "enabled": False},
            {"path": "pkg://iiwa_config/config/cameras/absent_hand.yaml", "enabled": False},
        ]
        disabled["foxglove"]["enabled"] = False
        disabled["foxglove"]["tls"] = True
        disabled["foxglove"]["certfile"] = "pkg://iiwa_config/config/absent_cert.pem"
        disabled["foxglove"]["keyfile"] = "pkg://iiwa_config/config/absent_key.pem"
        disabled_path = write_variant(tmp, "minimal_disabled.yaml", disabled)
        settings = sl.build_settings(str(disabled_path), check_files=True)
        assert settings.digital_twin.gazebo.cameras == [], "Выключенные камеры не активны"
        assert settings.foxglove.enabled is False

        empty = copy.deepcopy(base)
        empty.pop("profile", None)
        empty["digital_twin"]["gazebo"]["cameras"] = []
        empty["foxglove"]["enabled"] = False
        empty_path = write_variant(tmp, "minimal_empty.yaml", empty)
        settings_empty = sl.build_settings(str(empty_path), check_files=True)
        assert settings_empty.digital_twin.gazebo.cameras == []

        # TLS без включённого моста не требует файлов сертификата и ключа.
        tls_off = copy.deepcopy(base)
        tls_off.pop("profile", None)
        tls_off["foxglove"]["enabled"] = True
        tls_off["foxglove"]["tls"] = False
        tls_off["foxglove"]["certfile"] = "pkg://iiwa_config/config/absent_cert.pem"
        tls_off["foxglove"]["keyfile"] = "pkg://iiwa_config/config/absent_key.pem"
        tls_off_path = write_variant(tmp, "foxglove_no_tls.yaml", tls_off)
        sl.build_settings(str(tls_off_path), check_files=True)

        # Включённый мост с TLS обязан проверить certfile и keyfile.
        tls_on = copy.deepcopy(base)
        tls_on.pop("profile", None)
        tls_on["foxglove"]["enabled"] = True
        tls_on["foxglove"]["tls"] = True
        tls_on["foxglove"]["certfile"] = "pkg://iiwa_config/config/absent_cert.pem"
        tls_on["foxglove"]["keyfile"] = "pkg://iiwa_config/config/absent_key.pem"
        tls_on_path = write_variant(tmp, "foxglove_tls.yaml", tls_on)
        try:
            sl.build_settings(str(tls_on_path), check_files=True)
        except sl.SettingsError as exc:
            assert exc.code in ("SETTINGS_FILE_MISSING", "SETTINGS_PATH_NOT_FILE"), (
                f"Неожиданный код ошибки TLS: {exc.code}"
            )
            assert "foxglove.certfile" in str(exc), f"Нет ключа certfile в ошибке: {exc}"
        else:
            raise AssertionError("Foxglove с enabled и tls не проверил файлы сертификата")
except Exception:
    raise

print(json.dumps({"minimal": "ok"}, ensure_ascii=False))
"""
    output = _run_installed_python(installed_workspace, code)
    assert '"minimal": "ok"' in output


def test_effective_values_match_between_cli_and_launch_resolver(
    installed_workspace: InstalledWorkspace,
) -> None:
    """«Эффективные значения»: CLI и launch дают одинаковый результат без записи файла."""
    code = r"""
import copy
import hashlib
import importlib.util
import json
import pathlib
import sys
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from iiwa_utils import setting_loader as sl

sys.path.insert(0, r"__REPO__")
from cobot import runtime_settings

share = pathlib.Path(get_package_share_directory("iiwa_config"))
bringup_share = pathlib.Path(get_package_share_directory("iiwa_bringup"))
base = yaml.safe_load((share / "config" / "setting.yaml").read_text(encoding="utf-8"))
assert isinstance(base, dict) and "runtime" in base and "digital_twin" in base, (
    "Профиль iiwa_config должен содержать runtime и digital_twin"
)

with tempfile.TemporaryDirectory() as td:
    tmp = pathlib.Path(td)
    profile = copy.deepcopy(base)
    profile.pop("profile", None)
    profile["runtime"].update({"mode": "simulation", "backend": "local", "viewer": "gui"})
    profile_path = tmp / "profile.yaml"
    profile_path.write_text(yaml.safe_dump(profile, allow_unicode=True), encoding="utf-8")

    root_data = {"profile": "profile.yaml"}
    root_path = tmp / "root.yaml"
    root_path.write_text(yaml.safe_dump(root_data, allow_unicode=True), encoding="utf-8")

    before = hashlib.sha256(root_path.read_bytes()).hexdigest()
    profile_before = hashlib.sha256(profile_path.read_bytes()).hexdigest()

    cli_settings = runtime_settings.resolve_settings(
        str(root_path),
        mode="real",
        backend="docker",
        viewer="headless",
        check_files=True,
    )

    spec = importlib.util.spec_from_file_location(
        "iiwa_launch_effective_test",
        bringup_share / "launch" / "iiwa.launch.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        "setting": str(root_path),
        "runtime_mode": "real",
        "runtime_backend": "docker",
        "runtime_viewer": "headless",
    })
    launch_settings = module.resolve_launch_settings(ctx)

    assert cli_settings.to_dict() == launch_settings.to_dict(), (
        "CLI и launch дали разные эффективные настройки"
    )
    assert cli_settings.runtime.mode == "real"
    assert cli_settings.runtime.backend == "docker"
    assert cli_settings.runtime.viewer == "headless"

    effective_yaml = yaml.safe_load(cli_settings.to_yaml())
    assert effective_yaml == cli_settings.to_dict(), "to_yaml не сохраняет эффективные значения"

    after = hashlib.sha256(root_path.read_bytes()).hexdigest()
    profile_after = hashlib.sha256(profile_path.read_bytes()).hexdigest()
    assert before == after, "CLI-переопределения изменили исходный файл"
    assert profile_before == profile_after, "Вложенный профиль был изменён"

print(json.dumps({"effective": "ok"}, ensure_ascii=False))
""".replace("__REPO__", str(REPO))
    output = _run_installed_python(installed_workspace, code)
    assert '"effective": "ok"' in output
