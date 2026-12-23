"""Контрактные тесты этапа 04: геометрия рабочего места.

Проверяются три сценария спецификации robot-workspace:
- «Рабочий мир»: закреплённый стол в workspace.sdf воспроизводит исходную
  сцену db2751b, повёрнутую на 180° вокруг вертикали, загружается офлайн в
  изолированной сети, а база робота стоит в (+0.25, 0, 0.79) м с yaw π и не
  смещается после шагов симуляции.
- «Оснастка»: URDF из текущих Xacro и из эталона db2751b даёт одинаковые
  инерции, лимиты, коллизии, FK кадров до TCP и креплений; SRDF и tools.yaml
  совпадают с исходными, верхняя D455 сохранена в сцене.
- «Минимальная сцена»: выбор empty вместо workspace даёт робота на
  плоскости без стола; оба мира загружаются без сети, пол матовый
  тёмно-серый, свет нейтральный, ограничителей и лишнего оборудования нет.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import pytest
import yaml


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
REF_REV = "db2751b"

TOL_POS = 1.0e-3
TOL_ANG = math.radians(0.1)
TOL_DIM = 1.0e-3

NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


@dataclass(frozen=True)
class InstalledWorkspace:
    """Чистый временный префикс установки выбранных пакетов."""

    root: Path
    install: Path
    build: Path
    log: Path
    workdir: Path
    home: Path


def _clean_env(home: Path) -> dict[str, str]:
    """Минимальное окружение без унаследованных путей исходного дерева."""
    return {
        "HOME": str(home),
        "USER": os.environ.get("USER", "daniel"),
        "PATH": os.environ.get(
            "PATH",
            "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
        ),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONIOENCODING": "utf-8",
    }


def _git_show_bytes(rev: str, path: str) -> bytes:
    """Возвращает содержимое файла из указанной ревизии git без рабочего дерева."""
    result = subprocess.run(
        ["git", "show", f"{rev}:{path}"],
        cwd=REPO,
        capture_output=True,
        timeout=30,
    )
    if result.returncode != 0:
        raise AssertionError(
            f"Не удалось извлечь эталон {rev}:{path}: "
            f"{result.stderr.decode('utf-8', errors='replace')}"
        )
    return result.stdout


def _git_show_text(rev: str, path: str) -> str:
    """Возвращает текстовый файл эталона из git."""
    return _git_show_bytes(rev, path).decode("utf-8", errors="replace")


def _git_ls_tree(rev: str, path: str) -> list[str]:
    """Возвращает список файлов под каталогом в указанной ревизии."""
    result = subprocess.run(
        ["git", "ls-tree", "-r", "--name-only", rev, "--", path],
        cwd=REPO,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )
    if result.returncode != 0:
        raise AssertionError(f"Не удалось получить список файлов {rev}:{path}: {result.stderr}")
    return [line.strip() for line in result.stdout.splitlines() if line.strip()]


def _sha256(data: bytes) -> str:
    """Возвращает SHA-256 содержимого файла."""
    return hashlib.sha256(data).hexdigest()


def _run_installed_python(
    ws: InstalledWorkspace,
    code: str,
    timeout: int = 120,
    cwd: Path | None = None,
) -> str:
    """Выполняет Python в окружении установленного временного префикса."""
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
        cwd=cwd or ws.workdir,
        env=_clean_env(ws.home),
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


def _build_workspace(
    root: Path,
    *,
    packages: list[str],
    timeout: int = 420,
) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в чистый временный префикс."""
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir(parents=True, exist_ok=True)
    home.mkdir(parents=True, exist_ok=True)

    env = _clean_env(home)
    # HOME пользователя нужен colcon для mixin-файла release.
    env["HOME"] = os.environ.get("HOME", "/home/daniel")
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")

    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        f"--packages-select {' '.join(packages)} "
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
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Сборка выбранных пакетов во временный префикс не удалась.\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    assert (install / "setup.bash").is_file(), "colcon не создал setup.bash во временном префиксе"
    return InstalledWorkspace(
        root=root,
        install=install,
        build=build,
        log=log,
        workdir=workdir,
        home=home,
    )


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Использует штатно собранный install или собирает пакеты во временный префикс."""
    root = tmp_path_factory.mktemp("robot_workspace_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
        / "gazebo"
        / "worlds"
        / "empty.sdf",
        workspace_install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "setting.yaml",
    ]
    if all(path.exists() for path in required):
        return InstalledWorkspace(
            root=root,
            install=workspace_install,
            build=root / "build",
            log=root / "log",
            workdir=workdir,
            home=home,
        )
    return _build_workspace(
        root,
        packages=[
            "iiwa_msgs",
            "iiwa_config",
            "iiwa_description",
            "iiwa_utils",
            "iiwa_planning",
            "iiwa_web",
            "iiwa_simulation",
            "iiwa_scene",
            "iiwa_bringup",
        ],
    )


@pytest.fixture(scope="session")
def clean_install(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Собирает описание и конфигурацию в отдельный чистый share-префикс."""
    root = tmp_path_factory.mktemp("robot_workspace_clean_install")
    return _build_workspace(
        root, packages=["iiwa_msgs", "iiwa_config", "iiwa_description"], timeout=300
    )


# ---------------------------------------------------------------------------
# Матрицы и позы
# ---------------------------------------------------------------------------


def _vec(text: str | None, count: int, default: tuple[float, ...] | None = None) -> tuple[float, ...]:
    """Разбирает строку с числами; при отсутствии возвращает значения по умолчанию."""
    if text is None or not text.strip():
        if default is not None:
            return default
        raise AssertionError("Ожидался вектор чисел, получена пустая строка")
    values = tuple(float(part) for part in text.replace(",", " ").split())
    if len(values) != count:
        raise AssertionError(f"Ожидалось {count} чисел, получено {values}")
    return values


def _rot_x(angle: float) -> list[list[float]]:
    """Матрица поворота вокруг оси X."""
    c, s = math.cos(angle), math.sin(angle)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _rot_y(angle: float) -> list[list[float]]:
    """Матрица поворота вокруг оси Y."""
    c, s = math.cos(angle), math.sin(angle)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _rot_z(angle: float) -> list[list[float]]:
    """Матрица поворота вокруг оси Z."""
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _matmul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    """Умножение матриц 4x4."""
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _matmul3(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    """Умножение матриц 3x3."""
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _identity() -> list[list[float]]:
    """Единичная матрица 4x4."""
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def _transform_from_xyz_rpy(xyz: tuple[float, ...], rpy: tuple[float, ...]) -> list[list[float]]:
    """Собирает однородную матрицу из сдвига и углов RPY."""
    rot = _matmul3(_matmul3(_rot_z(rpy[2]), _rot_y(rpy[1])), _rot_x(rpy[0]))
    t = _identity()
    for i in range(3):
        for j in range(3):
            t[i][j] = rot[i][j]
        t[i][3] = xyz[i]
    return t


def _rotation_axis_angle(axis: tuple[float, ...], angle: float) -> list[list[float]]:
    """Матрица поворота по оси и углу (axis-angle)."""
    norm = math.sqrt(sum(v * v for v in axis))
    if norm < 1e-12:
        raise AssertionError("Нулевая ось поворота в эталоне")
    x, y, z = (v / norm for v in axis)
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    return [
        [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
        [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
        [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
    ]


def _quat_to_rot(q: tuple[float, float, float, float]) -> list[list[float]]:
    """Матрица поворота из кватерниона (x, y, z, w)."""
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def _rot_to_quat(rot: list[list[float]]) -> tuple[float, float, float, float]:
    """Кватернион (x, y, z, w) из матрицы поворота 3x3."""
    trace = rot[0][0] + rot[1][1] + rot[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2][1] - rot[1][2]) / s
        y = (rot[0][2] - rot[2][0]) / s
        z = (rot[1][0] - rot[0][1]) / s
    elif rot[0][0] > rot[1][1] and rot[0][0] > rot[2][2]:
        s = math.sqrt(max(0.0, 1.0 + rot[0][0] - rot[1][1] - rot[2][2])) * 2.0
        w = (rot[2][1] - rot[1][2]) / s
        x = 0.25 * s
        y = (rot[0][1] + rot[1][0]) / s
        z = (rot[0][2] + rot[2][0]) / s
    elif rot[1][1] > rot[2][2]:
        s = math.sqrt(max(0.0, 1.0 + rot[1][1] - rot[0][0] - rot[2][2])) * 2.0
        w = (rot[0][2] - rot[2][0]) / s
        x = (rot[0][1] + rot[1][0]) / s
        y = 0.25 * s
        z = (rot[1][2] + rot[2][1]) / s
    else:
        s = math.sqrt(max(0.0, 1.0 + rot[2][2] - rot[0][0] - rot[1][1])) * 2.0
        w = (rot[1][0] - rot[0][1]) / s
        x = (rot[0][2] + rot[2][0]) / s
        y = (rot[1][2] + rot[2][1]) / s
        z = 0.25 * s
    return x, y, z, w


def _rot_angle_between(r1: list[list[float]], r2: list[list[float]]) -> float:
    """Угол между двумя матрицами поворота 3x3 в радианах."""
    delta = _matmul3(
        [[r1[j][i] for j in range(3)] for i in range(3)],
        r2,
    )
    trace = delta[0][0] + delta[1][1] + delta[2][2]
    value = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
    return math.acos(value)


def _pose_close(
    actual: list[list[float]],
    expected: list[list[float]],
    *,
    name: str,
    pos_tol: float = TOL_POS,
    ang_tol: float = TOL_ANG,
) -> None:
    """Проверяет совпадение позы в допуске по положению и углу."""
    pos_error = math.sqrt(
        sum((actual[i][3] - expected[i][3]) ** 2 for i in range(3))
    )
    ang_error = _rot_angle_between(actual, expected)
    assert pos_error <= pos_tol, (
        f"Поза {name}: ошибка положения {pos_error * 1000:.3f} мм "
        f"превышает {pos_tol * 1000:.3f} мм"
    )
    assert ang_error <= ang_tol, (
        f"Поза {name}: ошибка ориентации {math.degrees(ang_error):.4f}° "
        f"превышает {math.degrees(ang_tol):.4f}°"
    )


# ---------------------------------------------------------------------------
# Разбор SDF
# ---------------------------------------------------------------------------


def _parse_pose_element(element: ET.Element | None) -> list[list[float]]:
    """Возвращает однородную матрицу позы SDF-элемента."""
    if element is None:
        return _identity()
    text = element.text or ""
    if not text.strip():
        return _identity()
    values = _vec(text, 6)
    return _transform_from_xyz_rpy(values[:3], values[3:])


def _local_pose(element: ET.Element) -> list[list[float]]:
    """Читает непосредственный дочерний pose элемента SDF."""
    return _parse_pose_element(element.find("pose"))


def _is_static(model: ET.Element) -> bool:
    """Проверяет признак static у модели SDF."""
    node = model.find("static")
    if node is None or node.text is None:
        return False
    return node.text.strip().lower() == "true"


def _geometry_info(element: ET.Element) -> dict:
    """Извлекает тип и параметры геометрии visual/collision."""
    geometry = element.find("geometry")
    if geometry is None:
        return {}
    box = geometry.find("box")
    if box is not None:
        return {"type": "box", "size": _vec(box.findtext("size"), 3)}
    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        return {
            "type": "cylinder",
            "radius": float(cylinder.findtext("radius", "0")),
            "length": float(cylinder.findtext("length", "0")),
        }
    mesh = geometry.find("mesh")
    if mesh is not None:
        uri = (mesh.findtext("uri") or "").strip()
        scale_text = mesh.findtext("scale")
        scale = _vec(scale_text, 3, (1.0, 1.0, 1.0)) if scale_text else (1.0, 1.0, 1.0)
        return {"type": "mesh", "uri": uri, "scale": scale}
    plane = geometry.find("plane")
    if plane is not None:
        size_text = plane.findtext("size")
        return {
            "type": "plane",
            "normal": _vec(plane.findtext("normal"), 3),
            "size": _vec(size_text, 2, (1.0, 1.0)) if size_text else (1.0, 1.0),
        }
    return {"type": "unknown"}


def _material_info(visual: ET.Element) -> dict:
    """Извлекает цвета и PBR-параметры материала visual."""
    material = visual.find("material")
    if material is None:
        return {}
    info: dict = {}
    for key in ("ambient", "diffuse", "specular"):
        text = material.findtext(key)
        if text:
            info[key] = _vec(text, 4)
    pbr_metal = material.find("pbr/metal")
    if pbr_metal is not None:
        roughness = pbr_metal.findtext("roughness")
        metalness = pbr_metal.findtext("metalness")
        if roughness is not None:
            info["roughness"] = float(roughness)
        if metalness is not None:
            info["metalness"] = float(metalness)
    return info


def _iter_world_geometry(root: ET.Element) -> list[dict]:
    """Возвращает все visual/collision мира с мировой позой и геометрией."""
    world = root.find("world")
    assert world is not None, "В SDF отсутствует world"
    result: list[dict] = []
    for model in world.findall("model"):
        model_name = model.get("name", "")
        model_pose = _local_pose(model)
        for link in model.findall("link"):
            link_pose = _matmul(model_pose, _local_pose(link))
            for kind in ("visual", "collision"):
                for element in link.findall(kind):
                    world_pose = _matmul(link_pose, _local_pose(element))
                    result.append({
                        "model": model_name,
                        "link": link.get("name", ""),
                        "kind": kind,
                        "name": element.get("name", ""),
                        "element": element,
                        "pose": world_pose,
                        "geometry": _geometry_info(element),
                        "material": _material_info(element) if kind == "visual" else {},
                    })
    return result


def _models(root: ET.Element) -> dict[str, ET.Element]:
    """Словарь моделей мира по имени."""
    world = root.find("world")
    assert world is not None, "В SDF отсутствует world"
    return {model.get("name", ""): model for model in world.findall("model")}


def _local_geometry_elements(root: ET.Element) -> list[dict]:
    """Возвращает visual/collision с локальной позой внутри модели (без мировой)."""
    world = root.find("world")
    assert world is not None
    result: list[dict] = []
    for model in world.findall("model"):
        for link in model.findall("link"):
            for kind in ("visual", "collision"):
                for element in link.findall(kind):
                    result.append({
                        "model": model.get("name", ""),
                        "link": link.get("name", ""),
                        "kind": kind,
                        "name": element.get("name", ""),
                        "pose": _local_pose(element),
                        "geometry": _geometry_info(element),
                    })
    return result


def _assert_no_remote_or_broken_refs(text: str, base_share: Path, description: str) -> None:
    """Проверяет отсутствие сетевых ссылок и разрешимость package:// в файле."""
    lowered = text.lower()
    for marker in ("http://", "https://", "fuel.ignitionrobotics", "fuel.gazebosim", "ftp://"):
        assert marker not in lowered, f"{description}: обнаружена сетевая ссылка {marker!r}"
    for match in re.finditer(r"package://([A-Za-z0-9_]+)/([A-Za-z0-9_./-]+)", text):
        package, relative = match.group(1), match.group(2)
        assert package in ("iiwa_description", "iiwa_config"), (
            f"{description}: неожиданный пакет в ссылке package://{package}/{relative}"
        )
        target = (
            base_share / "iiwa_description" / relative
            if package == "iiwa_description"
            else base_share / "iiwa_config" / relative
        )
        assert target.is_file(), (
            f"{description}: битая ссылка package://{package}/{relative} -> {target}"
        )


# ---------------------------------------------------------------------------
# Эталон db2751b
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ReferenceTable:
    """Исходные меры стола из iiwa.wbt и CollaborativeRobotTable.proto."""

    table_translation: tuple[float, float, float]
    cabinet_solid_t: tuple[float, float, float]
    cabinet_solid_r: tuple[float, float, float, float]
    cabinet_mesh_t: tuple[float, float, float]
    tabletop_t: tuple[float, float, float]
    tabletop_size: tuple[float, float, float]
    plate_t: tuple[float, float, float]
    cabinet_collision_t: tuple[float, float, float]
    cabinet_collision_r: tuple[float, float, float, float]
    cabinet_collision_size: tuple[float, float, float]
    table_collision_t: tuple[float, float, float]
    table_collision_size: tuple[float, float, float]
    mesh_names: list[str]


def _parse_reference_table() -> ReferenceTable:
    """Извлекает меры стола из эталонной ревизии db2751b через git show."""
    wbt = _git_show_text(REF_REV, "src/iiwa_description/worlds/iiwa.wbt")
    block = re.search(r"CollaborativeRobotTable\s*\{(.*?)\}", wbt, re.S)
    assert block, "В эталонном iiwa.wbt не найден CollaborativeRobotTable"
    trans_match = re.search(
        rf"translation\s+({NUM})\s+({NUM})\s+({NUM})", block.group(1)
    )
    assert trans_match, "В эталонном iiwa.wbt не задано смещение стола"
    table_translation = tuple(float(trans_match.group(i)) for i in (1, 2, 3))

    proto = _git_show_text(
        REF_REV,
        "src/iiwa_description/resource/protos/CollaborativeRobotTable.proto",
    )
    poses: list[dict] = []
    for match in re.finditer(
        rf"(?m)^[ \t]*(translation|rotation)\s+({NUM}(?:\s+{NUM})+)", proto
    ):
        kind = match.group(1)
        values = tuple(float(part) for part in match.group(2).split())
        if kind == "translation":
            assert len(values) == 3
            poses.append({"t": values, "r": None})
        else:
            assert len(values) == 4
            assert poses, "rotation без предшествующего translation в эталоне"
            poses[-1]["r"] = values
    assert len(poses) == 6, f"Ожидалось 6 поз в эталоне стола, получено {len(poses)}"

    sizes = [
        tuple(float(m.group(i)) for i in (1, 2, 3))
        for m in re.finditer(
            rf"size\s+({NUM})\s+({NUM})\s+({NUM})", proto
        )
    ]
    assert len(sizes) == 3, f"Ожидалось 3 размера Box в эталоне стола, получено {sizes}"

    mesh_names = [
        m.group(1).rsplit("/", 1)[-1]
        for m in re.finditer(r'url\s*\[\s*"\./meshes/iiwaTable/([^"]+)"', proto)
    ]
    assert mesh_names and len(mesh_names) == 4, (
        f"Ожидались 4 меша стола в эталоне, получено {mesh_names}"
    )

    cab_r = poses[0]["r"]
    cab_col_r = poses[4]["r"]
    assert cab_r is not None and cab_col_r is not None
    return ReferenceTable(
        table_translation=table_translation,
        cabinet_solid_t=poses[0]["t"],
        cabinet_solid_r=tuple(cab_r),
        cabinet_mesh_t=poses[1]["t"],
        tabletop_t=poses[2]["t"],
        tabletop_size=sizes[0],
        plate_t=poses[3]["t"],
        cabinet_collision_t=poses[4]["t"],
        cabinet_collision_r=tuple(cab_col_r),
        cabinet_collision_size=sizes[1],
        table_collision_t=poses[5]["t"],
        table_collision_size=sizes[2],
        mesh_names=mesh_names,
    )


def _reference_table_transforms(ref: ReferenceTable) -> dict[str, list[list[float]]]:
    """Считает ожидаемые мировые позы элементов стола из мер эталона."""
    # Рабочее место повёрнуто на 180° вокруг вертикальной оси через (0, 0).
    table_t = _transform_from_xyz_rpy(ref.table_translation, (0.0, 0.0, math.pi))
    cabinet_rot = _rotation_axis_angle(ref.cabinet_solid_r[:3], ref.cabinet_solid_r[3])
    cabinet_t = _identity()
    cabinet_t[0][3], cabinet_t[1][3], cabinet_t[2][3] = ref.cabinet_solid_t
    for i in range(3):
        for j in range(3):
            cabinet_t[i][j] = cabinet_rot[i][j]
    cabinet_world = _matmul(table_t, cabinet_t)

    def _translation(v: tuple[float, ...]) -> list[list[float]]:
        return _transform_from_xyz_rpy(v, (0.0, 0.0, 0.0))

    cabinet_rot_matrix = _identity()
    for i in range(3):
        for j in range(3):
            cabinet_rot_matrix[i][j] = _rotation_axis_angle(
                ref.cabinet_collision_r[:3], ref.cabinet_collision_r[3]
            )[i][j]
    cabinet_collision_local = _matmul(_translation(ref.cabinet_collision_t), cabinet_rot_matrix)

    return {
        "table_world": table_t,
        "cabinet_world": cabinet_world,
        "electric_cabinet_world": _matmul(cabinet_world, _translation(ref.cabinet_mesh_t)),
        "cabinet_frame_world": cabinet_world,
        "tabletop_world": _matmul(table_t, _translation(ref.tabletop_t)),
        "plate_world": _matmul(table_t, _translation(ref.plate_t)),
        "cabinet_collision_world": _matmul(table_t, cabinet_collision_local),
        "table_collision_world": _matmul(table_t, _translation(ref.table_collision_t)),
    }


def _binary_stl_bounds(data: bytes) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Возвращает габариты бинарного STL-меша."""
    count = struct.unpack("<I", data[80:84])[0]
    expected = 84 + count * 50
    assert len(data) == expected, (
        f"Неожиданный размер бинарного STL: {len(data)} при {count} треугольниках"
    )
    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    offset = 84
    for _ in range(count):
        values = struct.unpack("<12fH", data[offset:offset + 50])
        offset += 50
        for vertex in (values[3:6], values[6:9], values[9:12]):
            for i in range(3):
                mins[i] = min(mins[i], float(vertex[i]))
                maxs[i] = max(maxs[i], float(vertex[i]))
    return tuple(mins), tuple(maxs)


def _obj_bounds(data: bytes) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Возвращает габариты OBJ-меша."""
    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    for line in data.decode("utf-8", errors="ignore").splitlines():
        if line.startswith("v "):
            values = [float(part) for part in line.split()[1:4]]
            for i, value in enumerate(values):
                mins[i] = min(mins[i], value)
                maxs[i] = max(maxs[i], value)
    return tuple(mins), tuple(maxs)


def _transform_aabb(
    pose: list[list[float]],
    mins: tuple[float, float, float],
    maxs: tuple[float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Возвращает мировые габариты AABB после применения позы 4x4."""
    points = []
    for x in (mins[0], maxs[0]):
        for y in (mins[1], maxs[1]):
            for z in (mins[2], maxs[2]):
                points.append([
                    sum(pose[i][j] * value for j, value in enumerate((x, y, z, 1.0)))
                    for i in range(3)
                ])
    world_min = tuple(min(point[i] for point in points) for i in range(3))
    world_max = tuple(max(point[i] for point in points) for i in range(3))
    return world_min, world_max


# ---------------------------------------------------------------------------
# Проверки миров
# ---------------------------------------------------------------------------


def _assert_workspace_geometry(world_path: Path) -> None:
    """Сверяет геометрию workspace.sdf с эталоном db2751b в допуске 1 мм/0.1°."""
    assert world_path.is_file(), f"Не найден мир рабочего места: {world_path}"
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    assert world is not None, "В workspace.sdf отсутствует world"
    models = _models(root)
    assert set(models) == {"ground_plane", "collaborative_robot_table", "d455_top"}, (
        f"Неожиданный набор моделей workspace.sdf: {sorted(models)}"
    )
    assert _is_static(models["collaborative_robot_table"]), (
        "Стол collaborative_robot_table должен быть закреплён (static true)"
    )
    assert _is_static(models["ground_plane"]), "Пол ground_plane должен быть static"
    assert _is_static(models["d455_top"]), "Верхняя D455 должна быть static"

    ref = _parse_reference_table()
    expected = _reference_table_transforms(ref)
    elements = _iter_world_geometry(root)

    def _find(predicate, description: str) -> dict:
        matches = [item for item in elements if predicate(item)]
        assert len(matches) == 1, (
            f"В workspace.sdf должна быть ровно одна {description}, найдено {len(matches)}"
        )
        return matches[0]

    table_frame = _find(
        lambda item: item["model"] == "collaborative_robot_table"
        and item["geometry"].get("type") == "mesh"
        and item["geometry"]["uri"].endswith("TableFrame.obj"),
        "визуальная модель TableFrame.obj",
    )
    plate = _find(
        lambda item: item["model"] == "collaborative_robot_table"
        and item["geometry"].get("type") == "mesh"
        and item["geometry"]["uri"].endswith("PlateUnderRobot.obj"),
        "визуальная модель PlateUnderRobot.obj",
    )
    electric_cabinet = _find(
        lambda item: item["model"] == "collaborative_robot_table"
        and item["geometry"].get("type") == "mesh"
        and item["geometry"]["uri"].endswith("ElectricCabinet.obj"),
        "визуальная модель ElectricCabinet.obj",
    )
    cabinet_frame = _find(
        lambda item: item["model"] == "collaborative_robot_table"
        and item["geometry"].get("type") == "mesh"
        and item["geometry"]["uri"].endswith("CabinetFrame.obj"),
        "визуальная модель CabinetFrame.obj",
    )

    def _box_matches(item: dict, size: tuple[float, ...]) -> bool:
        if item["geometry"].get("type") != "box":
            return False
        actual = item["geometry"]["size"]
        return all(abs(actual[i] - size[i]) <= TOL_DIM for i in range(3))

    tabletop = _find(
        lambda item: item["kind"] == "visual"
        and item["model"] == "collaborative_robot_table"
        and _box_matches(item, ref.tabletop_size),
        "столешница (Box 1.28×1.08×0.02)",
    )
    table_collision = _find(
        lambda item: item["kind"] == "collision"
        and item["model"] == "collaborative_robot_table"
        and _box_matches(item, ref.table_collision_size),
        "коллизия стола (Box 1.28×1.08×0.7926)",
    )
    cabinet_collision = _find(
        lambda item: item["kind"] == "collision"
        and item["model"] == "collaborative_robot_table"
        and _box_matches(item, ref.cabinet_collision_size),
        "коллизия кабинета (Box 0.66×0.96×0.28)",
    )

    _pose_close(table_frame["pose"], expected["table_world"], name="TableFrame")
    _pose_close(plate["pose"], expected["plate_world"], name="PlateUnderRobot")
    _pose_close(
        electric_cabinet["pose"], expected["electric_cabinet_world"], name="ElectricCabinet"
    )
    _pose_close(
        cabinet_frame["pose"], expected["cabinet_frame_world"], name="CabinetFrame"
    )
    _pose_close(tabletop["pose"], expected["tabletop_world"], name="столешница")
    _pose_close(
        table_collision["pose"], expected["table_collision_world"], name="коллизия стола"
    )
    _pose_close(
        cabinet_collision["pose"],
        expected["cabinet_collision_world"],
        name="коллизия кабинета",
    )

    for item, expected_size, name in (
        (tabletop, ref.tabletop_size, "столешница"),
        (table_collision, ref.table_collision_size, "коллизия стола"),
        (cabinet_collision, ref.cabinet_collision_size, "коллизия кабинета"),
    ):
        actual = item["geometry"]["size"]
        error = max(abs(actual[i] - expected_size[i]) for i in range(3))
        assert error <= TOL_DIM, (
            f"Размер {name} отличается от эталона на {error * 1000:.3f} мм: "
            f"{actual} против {expected_size}"
        )

    # Модель стола смещена на (0, 0, −0.007) м и повёрнута на π вокруг Z.
    table_pose = _local_pose(models["collaborative_robot_table"])
    _pose_close(table_pose, expected["table_world"], name="модель стола")


def _assert_scene_materials(root: ET.Element, world_name: str) -> None:
    """Проверяет матовый тёмно-серый пол и равномерный нейтральный свет."""
    world = root.find("world")
    assert world is not None
    assert world.get("name") == world_name, (
        f"Имя мира не совпадает: {world.get('name')!r} вместо {world_name!r}"
    )
    models = _models(root)
    assert "ground_plane" in models, f"В {world_name} отсутствует пол ground_plane"
    plane_items = _iter_world_geometry(root)
    floor = [
        item for item in plane_items
        if item["model"] == "ground_plane"
        and item["kind"] == "visual"
        and item["geometry"].get("type") == "plane"
    ]
    assert floor, f"У пола в {world_name} нет плоскости visual"
    material = floor[0]["material"]
    assert material, f"У пола в {world_name} не задан материал"
    dark = material.get("diffuse") or material.get("ambient")
    assert dark is not None, f"У пола в {world_name} нет diffuse/ambient цвета"
    r, g, b, _a = dark
    assert max(r, g, b) - min(r, g, b) <= 1e-6, (
        f"Пол в {world_name} должен быть нейтрально-серым: {dark}"
    )
    assert 0.05 <= r <= 0.4, f"Пол в {world_name} должен быть тёмно-серым: {dark}"
    spec = material.get("specular", (0.0, 0.0, 0.0, 1.0))
    assert max(spec[:3]) <= 0.05, f"Пол в {world_name} должен быть матовым: {spec}"
    if "roughness" in material:
        assert material["roughness"] >= 0.8, (
            f"Шероховатость пола в {world_name} слишком мала: {material['roughness']}"
        )
    if "metalness" in material:
        assert material["metalness"] <= 0.05, (
            f"Металличность пола в {world_name} должна быть нулевой: {material['metalness']}"
        )

    lights = world.findall("light")
    assert lights, f"В {world_name} отсутствует свет"
    for light in lights:
        diffuse = _vec(light.findtext("diffuse"), 4)
        assert max(diffuse[:3]) - min(diffuse[:3]) <= 1e-6, (
            f"Свет в {world_name} должен быть нейтральным: {diffuse}"
        )
        assert min(diffuse[:3]) >= 0.5, (
            f"Свет в {world_name} demasiado тёмный: {diffuse}"
        )
        specular_text = light.findtext("specular")
        if specular_text:
            specular = _vec(specular_text, 4)
            assert max(specular[:3]) - min(specular[:3]) <= 1e-6, (
                f"Блики света в {world_name} должны быть нейтральными: {specular}"
            )
        direction_text = light.findtext("direction")
        if direction_text:
            direction = _vec(direction_text, 3)
            assert direction[2] < 0.0, (
                f"Свет в {world_name} должен освещать сцену сверху: {direction}"
            )

    scene = world.find("scene")
    if scene is not None:
        for tag in ("ambient", "background"):
            text = scene.findtext(tag)
            if text:
                value = _vec(text, 4)
                assert max(value[:3]) - min(value[:3]) <= 1e-6, (
                    f"{tag} в {world_name} должен быть нейтральным: {value}"
                )


def _assert_workspace_support_geometry(
    installed_share: Path,
    reference_table: ReferenceTable | None = None,
) -> dict:
    """Проверяет геометрическую опору базы на стол и PlateUnderRobot по эталону."""
    ref = reference_table or _parse_reference_table()
    expected = _reference_table_transforms(ref)
    table_top_z = expected["table_collision_world"][2][3] + ref.table_collision_size[2] / 2.0

    base_stl = _git_show_bytes(
        REF_REV, "src/iiwa_description/resource/meshes/iiwa/collision/base_link.STL"
    )
    base_min, base_max = _binary_stl_bounds(base_stl)
    base_pose = _transform_from_xyz_rpy((0.25, 0.0, 0.79), (0.0, 0.0, math.pi))
    base_world_min, base_world_max = _transform_aabb(base_pose, base_min, base_max)
    base_bottom_z = base_world_min[2]
    base_top_z = base_world_max[2]
    assert base_bottom_z <= table_top_z + TOL_POS, (
        f"База висит над столом: низ {base_bottom_z:.4f} м, верх стола {table_top_z:.4f} м"
    )
    assert base_top_z > table_top_z, (
        "База провалилась сквозь стол: верх базы ниже плоскости стола"
    )
    support_overlap = table_top_z - base_bottom_z
    assert 0.0 <= support_overlap <= 0.01, (
        f"Перекрытие базы и стола вне исходного допуска: {support_overlap * 1000:.2f} мм"
    )

    plate_obj = _git_show_bytes(
        REF_REV, "src/iiwa_description/resource/meshes/table/PlateUnderRobot.obj"
    )
    plate_min, plate_max = _obj_bounds(plate_obj)
    plate_world = expected["plate_world"]
    plate_world_min, plate_world_max = _transform_aabb(plate_world, plate_min, plate_max)
    plate_x = (plate_world_min[0], plate_world_max[0])
    plate_y = (plate_world_min[1], plate_world_max[1])
    base_x = (base_world_min[0], base_world_max[0])
    base_y = (base_world_min[1], base_world_max[1])
    assert base_x[0] >= plate_x[0] - TOL_POS and base_x[1] <= plate_x[1] + TOL_POS, (
        f"PlateUnderRobot не перекрывает основание по X: {plate_x} против {base_x}"
    )
    assert base_y[0] >= plate_y[0] - TOL_POS and base_y[1] <= plate_y[1] + TOL_POS, (
        f"PlateUnderRobot не перекрывает основание по Y: {plate_y} против {base_y}"
    )

    # Установленный меш таблицы должен быть на месте и совпадать с эталоном.
    plate_uri = "meshes/environment/PlateUnderRobot.obj"
    installed_plate = installed_share / plate_uri
    assert installed_plate.is_file(), f"PlateUnderRobot не установлен: {installed_plate}"
    original_plate = _git_show_bytes(
        REF_REV, "src/iiwa_description/resource/meshes/table/PlateUnderRobot.obj"
    )
    assert installed_plate.read_bytes() == original_plate, (
        "Установленный PlateUnderRobot.obj отличается от эталона"
    )
    return {
        "table_top_z": table_top_z,
        "base_bottom_z": base_bottom_z,
        "base_top_z": base_top_z,
        "plate_x": plate_x,
        "plate_y": plate_y,
    }


def _assert_asset_dirs_installed(description_share: Path) -> None:
    """Проверяет наличие новых каталогов ресурсов в установленном share."""
    for relative in (
        "meshes/robot",
        "meshes/tools",
        "meshes/environment",
        "gazebo/worlds",
        "gazebo/models",
        "gazebo/materials",
        "gazebo/textures",
    ):
        directory = description_share / relative
        assert directory.is_dir(), f"В установленном share отсутствует каталог {relative}"
        assert any(directory.iterdir()), f"Каталог {relative} в установленном share пуст"


# ---------------------------------------------------------------------------
# Запуск реального Gazebo в изолированной сети
# ---------------------------------------------------------------------------


def _wait_no_marker_pids(partition: str, timeout: float = 6.0) -> list[int]:
    """Ждёт завершения процессов с уникальным GZ_PARTITION и добивает остатки."""
    needle = f"GZ_PARTITION={partition}".encode()

    def _pids() -> list[int]:
        found: list[int] = []
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            if pid == os.getpid():
                continue
            try:
                raw = (entry / "environ").read_bytes()
                stat_text = (entry / "stat").read_text(encoding="utf-8", errors="ignore")
            except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
                continue
            try:
                state = stat_text.rsplit(")", 1)[1].split()[0]
            except (IndexError, AttributeError):
                state = ""
            if state == "Z":
                continue
            if needle in raw.split(b"\x00"):
                found.append(pid)
        return sorted(found)

    deadline = time.monotonic() + timeout
    pids = _pids()
    while pids and time.monotonic() < deadline:
        time.sleep(0.2)
        pids = _pids()
    if pids:
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.5)
        pids = _pids()
    return pids


PROBE_SCRIPT = r"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


def run(cmd, timeout):
    return subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
        env=os.environ,
    )


def pose_entry(item):
    pos = item.get("position") or {}
    ori = item.get("orientation") or {}
    return {
        "name": item.get("name", ""),
        "position": [
            float(pos.get("x", 0.0)),
            float(pos.get("y", 0.0)),
            float(pos.get("z", 0.0)),
        ],
        "orientation": [
            float(ori.get("x", 0.0)),
            float(ori.get("y", 0.0)),
            float(ori.get("z", 0.0)),
            float(ori.get("w", 1.0)),
        ],
    }


def query_pose(world_name, timeout=8):
    result = run(
        [
            "gz", "topic", "-e",
            "-t", f"/world/{world_name}/pose/info",
            "--json-output", "-n", "1",
        ],
        timeout=timeout,
    )
    if result.returncode != 0:
        raise RuntimeError(f"pose/info завершился ошибкой: {result.stderr}")
    lines = [line for line in result.stdout.splitlines() if line.lstrip().startswith("{")]
    if not lines:
        raise RuntimeError(f"pose/info не вернул JSON: {result.stdout}\n{result.stderr}")
    data = json.loads(lines[-1])
    return {
        "stamp": data.get("header", {}).get("stamp", {}),
        "poses": [pose_entry(item) for item in data.get("pose", [])],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", required=True)
    parser.add_argument("--world-name", required=True)
    parser.add_argument("--urdf", default="")
    parser.add_argument("--log", required=True)
    parser.add_argument("--result", required=True)
    parser.add_argument("--isolated-network", default="false")
    args = parser.parse_args()

    log_path = Path(args.log)
    result_path = Path(args.result)
    env = os.environ.copy()
    output = {
        "world": args.world_name,
        "isolated_network": args.isolated_network.lower() == "true",
        "loaded": False,
        "spawned": False,
        "samples": [],
        "models": [],
        "error": "",
    }
    gz_process = None
    log_handle = open(log_path, "w", encoding="utf-8")
    try:
        gz_process = subprocess.Popen(
            [
                "gz", "sim", "-s", "-r", "--headless-rendering",
                "-v", "3", args.world,
            ],
            stdout=log_handle,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )
        deadline = time.monotonic() + 20.0
        service_ready = False
        while time.monotonic() < deadline:
            if gz_process.poll() is not None:
                raise RuntimeError(f"gz sim завершился с кодом {gz_process.returncode}")
            try:
                listed = run(["gz", "service", "-l"], timeout=5)
            except subprocess.TimeoutExpired:
                listed = None
            if listed is not None and listed.returncode == 0 and f"/world/{args.world_name}/" in listed.stdout:
                service_ready = True
                break
            time.sleep(0.25)
        if not service_ready:
            raise RuntimeError("Сервер Gazebo не зарегистрировал сервисы мира за 20 с")
        output["loaded"] = True

        if args.urdf:
            created = run(
                [
                    "ros2", "run", "ros_gz_sim", "create",
                    "-world", args.world_name,
                    "-file", args.urdf,
                    "-name", "iiwa7",
                    "-x", "0.25", "-y", "0", "-z", "0.79",
                    "-R", "0", "-P", "0", "-Y", "3.141592653589793",
                ],
                timeout=25,
            )
            output["spawn_output"] = (created.stdout + created.stderr)[-4000:]
            if created.returncode != 0 or "Entity creation successful" not in (
                created.stdout + created.stderr
            ):
                raise RuntimeError(f"Модель робота не создана: {created.stdout}\n{created.stderr}")
            output["spawned"] = True

        time.sleep(0.7)
        first = query_pose(args.world_name)
        time.sleep(1.0)
        second = query_pose(args.world_name)
        output["samples"] = [first, second]
        output["models"] = sorted({pose["name"] for pose in second["poses"]})
    except Exception as exc:
        output["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        if gz_process is not None:
            try:
                os.killpg(gz_process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                gz_process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(gz_process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    gz_process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    pass
        log_handle.close()
        result_path.write_text(json.dumps(output, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
"""


def _offline_prefix() -> list[str] | None:
    """Возвращает префикс запуска в отдельном сетевом пространстве имён."""
    check = subprocess.run(
        ["unshare", "-Urn", "true"],
        capture_output=True,
        timeout=10,
    )
    if check.returncode == 0:
        return ["unshare", "-Urn", "bash", "--noprofile", "--norc", "-c"]
    return None


def _run_gazebo_probe(
    ws: InstalledWorkspace,
    tmp_path: Path,
    world_path: Path,
    world_name: str,
    urdf_path: Path | None,
) -> dict:
    """Загружает мир и модель в headless Gazebo и возвращает снимки поз."""
    probe_script = tmp_path / "probe_gazebo.py"
    probe_script.write_text(PROBE_SCRIPT, encoding="utf-8")
    log_path = tmp_path / f"{world_name}_gzserver.log"
    result_path = tmp_path / f"{world_name}_result.json"
    partition = f"iiwa7_stage04_{world_name}_{uuid.uuid4().hex[:10]}"
    domain = str(60 + (uuid.uuid4().int % 30))
    isolated = _offline_prefix()

    inner = (
        "ip link set lo up >/dev/null 2>&1 || true\n"
        "set +u\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{ws.install}/setup.bash'\n"
        "set -u\n"
        f"export ROS_DOMAIN_ID={domain}\n"
        "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\n"
        f"export GZ_PARTITION={partition}\n"
        f"export GZ_SIM_RESOURCE_PATH='{ws.install}/iiwa_description/share'\n"
        f"export GZ_SIM_SYSTEM_PLUGIN_PATH='{ws.install}/gz_ros2_control/lib:/opt/ros/jazzy/lib'\n"
        "export HTTP_PROXY='http://127.0.0.1:9'\n"
        "export HTTPS_PROXY='http://127.0.0.1:9'\n"
        "export http_proxy='http://127.0.0.1:9'\n"
        "export https_proxy='http://127.0.0.1:9'\n"
        f"python3 '{probe_script}' "
        f"--world '{world_path}' --world-name '{world_name}' "
        f"--log '{log_path}' --result '{result_path}' "
        f"--isolated-network {'true' if isolated else 'false'}"
    )
    if urdf_path is not None:
        inner += f" --urdf '{urdf_path}'"
    command = [*isolated, inner] if isolated else ["bash", "--noprofile", "--norc", "-c", inner]
    env = _clean_env(ws.home)
    process = subprocess.Popen(
        command,
        cwd=ws.workdir,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        start_new_session=True,
    )
    try:
        stdout, stderr = process.communicate(timeout=60)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.communicate()
        remaining = _wait_no_marker_pids(partition, timeout=2.0)
        raise AssertionError(
            f"Загрузка мира {world_name} не завершилась за 60 с; "
            f"остатки процессов: {remaining}; журнал:\n"
            f"{log_path.read_text(encoding='utf-8', errors='replace') if log_path.exists() else ''}"
        )
    finally:
        remaining = _wait_no_marker_pids(partition)
        if remaining:
            raise AssertionError(
                f"После проверки мира {world_name} остались процессы: {remaining}"
            )
    if process.returncode != 0 or not result_path.is_file():
        raise AssertionError(
            f"Запуск проверки мира {world_name} завершился ошибкой (код {process.returncode}).\n"
            f"stdout:\n{stdout}\nstderr:\n{stderr}\n"
            f"журнал:\n{log_path.read_text(encoding='utf-8', errors='replace') if log_path.exists() else ''}"
        )
    result = json.loads(result_path.read_text(encoding="utf-8"))
    result["log_path"] = str(log_path)
    result["log_text"] = log_path.read_text(encoding="utf-8", errors="replace")
    if result.get("error"):
        raise AssertionError(
            f"Проверка мира {world_name} не прошла: {result['error']}\n"
            f"Журнал:\n{result['log_text']}"
        )
    return result


def _render_probe_urdf(source_urdf: str, target: Path) -> Path:
    """Готовит URDF модели без плагина контроллеров для геометрической проверки Gazebo."""
    root = ET.fromstring(source_urdf)
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "ros2_control":
                parent.remove(child)
            elif child.tag == "gazebo":
                plugin = child.find("plugin")
                if plugin is not None and "gz_ros2_control" in (
                    (plugin.get("filename") or "") + (plugin.get("name") or "")
                ):
                    parent.remove(child)
                    break
    target.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return target


def _prepare_current_urdf(tmp_path: Path) -> str:
    """Собирает URDF из текущих исходных Xacro без установленного share."""
    return _render_xacro_tree(
        tmp_path / "current_xacro",
        SRC / "iiwa_description" / "urdf",
        SRC / "iiwa_config" / "config",
    )


def _render_xacro_tree(
    workdir: Path,
    urdf_root: Path,
    config_root: Path,
    *,
    simulate: bool = True,
) -> str:
    """Копирует дерево Xacro, подменяет find-пути и обрабатывает iiwa7.urdf.xacro."""
    desc_root = workdir / "iiwa_description"
    cfg_root = workdir / "iiwa_config"
    shutil.copytree(urdf_root, desc_root / "urdf")
    (cfg_root / "config").mkdir(parents=True, exist_ok=True)
    for relative in (
        "config/moveit/initial_positions.yaml",
        "config/moveit/iiwa_controller.yaml",
    ):
        source = config_root / relative.removeprefix("config/")
        target = cfg_root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
    for path in (desc_root / "urdf").rglob("*.xacro"):
        text = path.read_text(encoding="utf-8")
        text = text.replace("$(find iiwa_description)", str(desc_root))
        text = text.replace("$(find iiwa_config)", str(cfg_root))
        path.write_text(text, encoding="utf-8")
    import xacro

    document = xacro.process_file(
        str(desc_root / "urdf" / "iiwa7.urdf.xacro"),
        mappings={
            "simulate": "true" if simulate else "false",
            "initial_positions_file": str(
                cfg_root / "config" / "moveit" / "initial_positions.yaml"
            ),
            "controller_config": str(
                cfg_root / "config" / "moveit" / "iiwa_controller.yaml"
            ),
        },
    )
    return document.toxml()


def _prepare_reference_urdf(tmp_path: Path) -> str:
    """Собирает URDF из независимых файлов ревизии db2751b."""
    ref_root = tmp_path / "reference_src"
    desc_root = ref_root / "iiwa_description"
    cfg_root = ref_root / "iiwa_config"
    files = [
        "urdf/iiwa7.urdf.xacro",
        "urdf/params.xacro",
        "urdf/macros.xacro",
        "urdf/links.xacro",
        "urdf/joints.xacro",
        "urdf/meshes.xacro",
        "urdf/tools/tool_active.xacro",
        "urdf/tools/patron.xacro",
    ]
    for relative in files:
        text = _git_show_text(REF_REV, f"src/iiwa_description/{relative}")
        text = text.replace("$(find iiwa_description)", str(desc_root))
        text = text.replace("$(find iiwa_config)", str(cfg_root))
        target = desc_root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    initial = _git_show_bytes(
        REF_REV, "src/iiwa_config/config/moveit/initial_positions.yaml"
    )
    initial_target = cfg_root / "config" / "moveit" / "initial_positions.yaml"
    initial_target.parent.mkdir(parents=True, exist_ok=True)
    initial_target.write_bytes(initial)
    controller = _git_show_bytes(
        REF_REV, "src/iiwa_config/config/moveit/iiwa_controller.yaml"
    )
    controller_target = cfg_root / "config" / "moveit" / "iiwa_controller.yaml"
    controller_target.write_bytes(controller)

    import xacro

    document = xacro.process_file(
        str(desc_root / "urdf" / "iiwa7.urdf.xacro"),
        mappings={
            "simulate": "true",
            "initial_positions_file": str(initial_target),
            "controller_config": str(controller_target),
        },
    )
    return document.toxml()


def _parse_vector_attr(text: str | None) -> tuple[float, ...]:
    """Разбирает числовой атрибут URDF."""
    if text is None or not text.strip():
        return ()
    return tuple(float(part) for part in text.replace(",", " ").split())


def _assert_tuple_close(
    actual: tuple[float, ...],
    expected: tuple[float, ...],
    *,
    name: str,
    tol: float = 1e-6,
) -> None:
    """Сравнивает два числовых кортежа одинаковой длины."""
    assert len(actual) == len(expected), f"{name}: разная длина {actual} и {expected}"
    for index, (a, e) in enumerate(zip(actual, expected)):
        assert abs(a - e) <= tol, (
            f"{name}[{index}]: {a} не совпадает с эталоном {e} (допуск {tol})"
        )


def _urdf_links(root: ET.Element) -> dict[str, ET.Element]:
    """Словарь ссылок URDF по имени."""
    return {link.get("name", ""): link for link in root.findall("link")}


def _urdf_joints(root: ET.Element) -> dict[str, ET.Element]:
    """Словарь сочленений URDF по имени."""
    return {joint.get("name", ""): joint for joint in root.findall("joint")}


def _compare_urdf_geometry(actual: ET.Element, expected: ET.Element, name: str) -> None:
    """Сравнивает геометрию visual/collision без требования одинакового пути мешей."""
    actual_geometry = actual.find("geometry")
    expected_geometry = expected.find("geometry")
    assert actual_geometry is not None and expected_geometry is not None, (
        f"{name}: отсутствует geometry"
    )
    actual_children = list(actual_geometry)
    expected_children = list(expected_geometry)
    assert len(actual_children) == 1 and len(expected_children) == 1, (
        f"{name}: неожиданная структура geometry"
    )
    actual_shape, expected_shape = actual_children[0], expected_children[0]
    assert actual_shape.tag == expected_shape.tag, (
        f"{name}: тип геометрии {actual_shape.tag} отличается от {expected_shape.tag}"
    )
    if actual_shape.tag == "mesh":
        actual_file = actual_shape.get("filename", "")
        expected_file = expected_shape.get("filename", "")
        assert actual_file.rsplit("/", 1)[-1] == expected_file.rsplit("/", 1)[-1], (
            f"{name}: имя меша {actual_file} не совпадает с эталоном {expected_file}"
        )
        assert actual_shape.get("scale") == expected_shape.get("scale"), (
            f"{name}: масштаб меша отличается от эталона"
        )
    elif actual_shape.tag == "box":
        _assert_tuple_close(
            _parse_vector_attr(actual_shape.get("size")),
            _parse_vector_attr(expected_shape.get("size")),
            name=f"{name}.size",
        )
    elif actual_shape.tag == "cylinder":
        for attr in ("radius", "length"):
            assert abs(
                float(actual_shape.get(attr, "0")) - float(expected_shape.get(attr, "0"))
            ) <= 1e-9, f"{name}: {attr} цилиндра отличается от эталона"
    else:
        assert ET.tostring(actual_shape) == ET.tostring(expected_shape), (
            f"{name}: геометрия {actual_shape.tag} отличается от эталона"
        )


def _compare_urdf_models(current_xml: str, reference_xml: str) -> None:
    """Сверяет ссылки, инерции, лимиты, коллизии и суставы с эталоном."""
    current_root = ET.fromstring(current_xml)
    ref_root = ET.fromstring(reference_xml)
    current_links = _urdf_links(current_root)
    ref_links = _urdf_links(ref_root)
    assert set(current_links) == set(ref_links), (
        f"Наборы link отличаются: {sorted(set(current_links) ^ set(ref_links))}"
    )
    for name, current in current_links.items():
        reference = ref_links[name]
        cur_inertial = current.find("inertial")
        ref_inertial = reference.find("inertial")
        assert (cur_inertial is None) == (ref_inertial is None), (
            f"link {name}: наличие inertial отличается от эталона"
        )
        if cur_inertial is not None and ref_inertial is not None:
            cur_origin = cur_inertial.find("origin")
            ref_origin = ref_inertial.find("origin")
            for attr in ("xyz", "rpy"):
                _assert_tuple_close(
                    _parse_vector_attr(cur_origin.get(attr) if cur_origin is not None else None),
                    _parse_vector_attr(ref_origin.get(attr) if ref_origin is not None else None),
                    name=f"{name}.inertial.origin.{attr}",
                )
            mass = cur_inertial.find("mass")
            ref_mass = ref_inertial.find("mass")
            assert mass is not None and ref_mass is not None
            assert abs(float(mass.get("value", "0")) - float(ref_mass.get("value", "0"))) <= 1e-9, (
                f"link {name}: масса отличается от эталона"
            )
            inertia = cur_inertial.find("inertia")
            ref_inertia = ref_inertial.find("inertia")
            assert inertia is not None and ref_inertia is not None
            for attr in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                assert abs(
                    float(inertia.get(attr, "0")) - float(ref_inertia.get(attr, "0"))
                ) <= 1e-9, f"link {name}: инерция {attr} отличается от эталона"
        current_visuals = current.findall("visual")
        reference_visuals = reference.findall("visual")
        assert len(current_visuals) == len(reference_visuals), (
            f"link {name}: число visual отличается от эталона"
        )
        for index, (cur_vis, ref_vis) in enumerate(zip(current_visuals, reference_visuals)):
            cur_origin = cur_vis.find("origin")
            ref_origin = ref_vis.find("origin")
            for attr in ("xyz", "rpy"):
                _assert_tuple_close(
                    _parse_vector_attr(cur_origin.get(attr) if cur_origin is not None else None),
                    _parse_vector_attr(ref_origin.get(attr) if ref_origin is not None else None),
                    name=f"{name}.visual[{index}].origin.{attr}",
                )
            _compare_urdf_geometry(cur_vis, ref_vis, f"{name}.visual[{index}]")
        current_collisions = current.findall("collision")
        reference_collisions = reference.findall("collision")
        assert len(current_collisions) == len(reference_collisions), (
            f"link {name}: число collision отличается от эталона"
        )
        for index, (cur_col, ref_col) in enumerate(zip(current_collisions, reference_collisions)):
            cur_origin = cur_col.find("origin")
            ref_origin = ref_col.find("origin")
            for attr in ("xyz", "rpy"):
                _assert_tuple_close(
                    _parse_vector_attr(cur_origin.get(attr) if cur_origin is not None else None),
                    _parse_vector_attr(ref_origin.get(attr) if ref_origin is not None else None),
                    name=f"{name}.collision[{index}].origin.{attr}",
                )
            _compare_urdf_geometry(cur_col, ref_col, f"{name}.collision[{index}]")

    current_joints = _urdf_joints(current_root)
    ref_joints = _urdf_joints(ref_root)
    assert set(current_joints) == set(ref_joints), (
        f"Наборы joint отличаются: {sorted(set(current_joints) ^ set(ref_joints))}"
    )
    for name, current in current_joints.items():
        reference = ref_joints[name]
        assert current.get("type") == reference.get("type"), f"joint {name}: тип отличается"
        cur_parent = current.find("parent")
        ref_parent = reference.find("parent")
        cur_child = current.find("child")
        ref_child = reference.find("child")
        assert cur_parent is not None and ref_parent is not None
        assert cur_child is not None and ref_child is not None
        assert cur_parent.get("link") == ref_parent.get("link"), f"joint {name}: parent отличается"
        assert cur_child.get("link") == ref_child.get("link"), f"joint {name}: child отличается"
        cur_origin = current.find("origin")
        ref_origin = reference.find("origin")
        for attr in ("xyz", "rpy"):
            _assert_tuple_close(
                _parse_vector_attr(cur_origin.get(attr) if cur_origin is not None else None),
                _parse_vector_attr(ref_origin.get(attr) if ref_origin is not None else None),
                name=f"joint {name}.origin.{attr}",
            )
        cur_axis = current.find("axis")
        ref_axis = reference.find("axis")
        if ref_axis is not None:
            assert cur_axis is not None, f"joint {name}: отсутствует axis"
            _assert_tuple_close(
                _parse_vector_attr(cur_axis.get("xyz")),
                _parse_vector_attr(ref_axis.get("xyz")),
                name=f"joint {name}.axis",
            )
        cur_limit = current.find("limit")
        ref_limit = reference.find("limit")
        if ref_limit is not None:
            assert cur_limit is not None, f"joint {name}: отсутствует limit"
            for attr in ("lower", "upper", "effort", "velocity"):
                assert abs(
                    float(cur_limit.get(attr, "0")) - float(ref_limit.get(attr, "0"))
                ) <= 1e-9, f"joint {name}: limit {attr} отличается от эталона"
        cur_dynamics = current.find("dynamics")
        ref_dynamics = reference.find("dynamics")
        if ref_dynamics is not None:
            assert cur_dynamics is not None, f"joint {name}: отсутствует dynamics"
            for attr in ("damping", "friction"):
                assert abs(
                    float(cur_dynamics.get(attr, "0")) - float(ref_dynamics.get(attr, "0"))
                ) <= 1e-9, f"joint {name}: dynamics {attr} отличается от эталона"
        cur_safety = current.find("safety_controller")
        ref_safety = reference.find("safety_controller")
        if ref_safety is not None:
            assert cur_safety is not None, f"joint {name}: отсутствует safety_controller"
            for attr in ("soft_lower_limit", "soft_upper_limit", "k_velocity"):
                assert abs(
                    float(cur_safety.get(attr, "0")) - float(ref_safety.get(attr, "0"))
                ) <= 1e-9, f"joint {name}: safety_controller {attr} отличается"


def _forward_kinematics(
    root: ET.Element, joint_positions: dict[str, float]
) -> dict[str, list[list[float]]]:
    """Вычисляет позы всех кадров URDF от world при заданных суставах."""
    joints = _urdf_joints(root)
    by_parent: dict[str, list[tuple[str, ET.Element]]] = {}
    child_links: set[str] = set()
    for name, joint in joints.items():
        parent = joint.find("parent")
        child = joint.find("child")
        assert parent is not None and child is not None
        by_parent.setdefault(parent.get("link", ""), []).append((name, joint))
        child_links.add(child.get("link", ""))
    root_links = [name for name in _urdf_links(root) if name not in child_links]
    assert root_links, "В URDF не найден корневой link"
    poses: dict[str, list[list[float]]] = {}

    def visit(link_name: str, world: list[list[float]]) -> None:
        poses[link_name] = world
        for joint_name, joint in by_parent.get(link_name, []):
            child = joint.find("child")
            assert child is not None
            origin = joint.find("origin")
            xyz = _parse_vector_attr(origin.get("xyz") if origin is not None else None) or (0.0, 0.0, 0.0)
            rpy = _parse_vector_attr(origin.get("rpy") if origin is not None else None) or (0.0, 0.0, 0.0)
            transform = _transform_from_xyz_rpy(xyz, rpy)
            if joint.get("type") == "revolute":
                axis_node = joint.find("axis")
                axis = _parse_vector_attr(axis_node.get("xyz") if axis_node is not None else None) or (1.0, 0.0, 0.0)
                angle = joint_positions[joint_name]
                rot = _rotation_axis_angle(axis, angle)
                rot_t = _identity()
                for i in range(3):
                    for j in range(3):
                        rot_t[i][j] = rot[i][j]
                transform = _matmul(transform, rot_t)
            visit(child.get("link", ""), _matmul(world, transform))

    for root_name in root_links:
        visit(root_name, _identity())
    return poses


def _canonical_srdf(root: ET.Element) -> dict:
    """Канонизирует содержимое SRDF для сравнения с эталоном."""
    groups = sorted(
        (group.get("name", ""), tuple(
            (chain.get("base_link", ""), chain.get("tip_link", ""))
            for chain in group.findall("chain")
        ))
        for group in root.findall("group")
    )
    states = sorted(
        (
            state.get("name", ""),
            state.get("group", ""),
            tuple(sorted(
                (joint.get("name", ""), joint.get("value", ""))
                for joint in state.findall("joint")
            )),
        )
        for state in root.findall("group_state")
    )
    end_effectors = sorted(
        (item.get("name", ""), item.get("parent_link", ""), item.get("group", ""))
        for item in root.findall("end_effector")
    )
    collisions = sorted(
        (item.get("link1", ""), item.get("link2", ""), item.get("reason", ""))
        for item in root.findall("disable_collisions")
    )
    return {
        "groups": groups,
        "states": states,
        "end_effectors": end_effectors,
        "collisions": collisions,
    }


def _reference_meshes_by_name() -> dict[str, list[tuple[str, bytes]]]:
    """Индекс исходных мешей db2751b по имени файла."""
    result: dict[str, list[tuple[str, bytes]]] = {}
    for path in _git_ls_tree(REF_REV, "src/iiwa_description/resource/meshes"):
        data = _git_show_bytes(REF_REV, path)
        result.setdefault(path.rsplit("/", 1)[-1], []).append((path, data))
    return result


def _assert_current_meshes_match_reference(current_xml: str) -> None:
    """Проверяет, что все меши нового URDF лежат в новых каталогах и не изменены."""
    root = ET.fromstring(current_xml)
    references = _reference_meshes_by_name()
    checked: set[str] = set()
    for element in root.iter("mesh"):
        filename = element.get("filename", "")
        assert filename.startswith("package://iiwa_description/meshes/"), (
            f"Меш не перенесён в meshes/{{robot,tools,environment}}: {filename}"
        )
        relative = filename.removeprefix("package://iiwa_description/")
        parts = relative.split("/")
        assert len(parts) >= 3 and parts[0] == "meshes" and parts[1] in (
            "robot",
            "tools",
            "environment",
        ), f"Меш находится вне meshes/{{robot,tools,environment}}: {filename}"
        target = SRC / "iiwa_description" / relative
        assert target.is_file(), f"Битая ссылка на меш: {filename} -> {target}"
        data = target.read_bytes()
        basename = target.name
        assert basename in references, f"В эталоне db2751b не найден меш {basename}"
        assert any(data == original for _path, original in references[basename]), (
            f"Содержимое меша {filename} отличается от исходного {basename}"
        )
        checked.add(relative)
    assert checked, "В URDF не найдено ни одного меша"
    assert not (SRC / "iiwa_description" / "resource" / "meshes").exists(), (
        "Старый каталог resource/meshes должен быть перенесён в meshes/"
    )


def _assert_tools_and_srdf_match_reference() -> None:
    """Сверяет tools.yaml и SRDF с исходной ревизией db2751b."""
    current_tools = yaml.safe_load(
        (SRC / "iiwa_config" / "config" / "tools.yaml").read_text(encoding="utf-8")
    )
    ref_tools = yaml.safe_load(
        _git_show_text(REF_REV, "src/iiwa_config/config/tools.yaml")
    )
    assert current_tools == ref_tools, "tools.yaml отличается от эталона db2751b"
    tools = current_tools["tools"]
    assert set(tools) == {"patron", "none"}, (
        f"В tools.yaml должны быть только patron и none, найдено: {sorted(tools)}"
    )
    assert tools["none"]["xacro"] is None, "none должен означать голый фланец"
    assert tools["none"]["tip_link"] == "link_ee"
    assert tools["none"]["tcp_link"] == "link_ee"
    assert tools["patron"]["tip_link"] == "patron"
    assert tools["patron"]["tcp_link"] == "tcp"
    assert "patron.xacro" in tools["patron"]["xacro"]

    current_srdf = ET.parse(
        SRC / "iiwa_config" / "config" / "moveit" / "iiwa7.srdf"
    ).getroot()
    ref_srdf_text = _git_show_text(
        REF_REV, "src/iiwa_config/config/moveit/iiwa7.srdf"
    )
    ref_srdf = ET.fromstring(ref_srdf_text)
    assert _canonical_srdf(current_srdf) == _canonical_srdf(ref_srdf), (
        "SRDF отличается от эталона db2751b"
    )
    chain = current_srdf.find("group[@name='iiwa_arm']/chain")
    assert chain is not None
    assert chain.get("base_link") == "base_link"
    assert chain.get("tip_link") == "patron"


def _assert_top_d455(workspace_path: Path, installed_share: Path) -> None:
    """Проверяет наличие и корректную ориентацию оптической оси верхней D455."""
    assert workspace_path.is_file(), f"Не найден мир workspace.sdf: {workspace_path}"
    root = ET.parse(workspace_path).getroot()
    models = _models(root)
    assert "d455_top" in models, "В workspace.sdf отсутствует модель верхней D455"
    model = models["d455_top"]
    model_pose = _local_pose(model)
    link = model.find("link")
    assert link is not None, "У модели d455_top отсутствует link"
    optical = _matmul(model_pose, _local_pose(link))
    expected = _transform_from_xyz_rpy(
        (-0.25, 0.0, 2.49),
        (math.pi, 0.0, -math.pi / 2.0),
    )
    pos_error = math.sqrt(sum((optical[i][3] - expected[i][3]) ** 2 for i in range(3)))
    assert pos_error <= TOL_POS, (
        f"Верхняя D455 смещена от (-0.25, 0, 2.49) м на {pos_error * 1000:.3f} мм"
    )
    _pose_close(optical, expected, name="оптический кадр верхней D455 (Rz(-90°)·Rx(180°))")
    # Оптическая ось ROS — +Z кадра; она должна смотреть строго вниз (world −Z).
    x_axis = (optical[0][0], optical[1][0], optical[2][0])
    y_axis = (optical[0][1], optical[1][1], optical[2][1])
    z_axis = (optical[0][2], optical[1][2], optical[2][2])
    for label, actual_axis, expected_axis in (
        ("+X кадра", x_axis, (0.0, -1.0, 0.0)),
        ("+Y кадра", y_axis, (-1.0, 0.0, 0.0)),
        ("+Z кадра", z_axis, (0.0, 0.0, -1.0)),
    ):
        axis_error = max(abs(a - b) for a, b in zip(actual_axis, expected_axis))
        assert axis_error <= 1e-3, (
            f"Ось {label} верхней D455 направлена неверно: {actual_axis}, "
            f"ожидалось {expected_axis}"
        )
    dot = max(-1.0, min(1.0, -z_axis[2]))
    angle = math.acos(dot)
    assert angle <= TOL_ANG, (
        f"Оптическая ось верхней D455 не направлена вниз: угол {math.degrees(angle):.3f}°"
    )
    norm = math.sqrt(sum(v * v for v in z_axis))
    assert abs(norm - 1.0) <= 1e-6, "Матрица ориентации D455 не ортонормирована"
    assert _is_static(model), "Верхняя D455 должна быть закреплена (static true)"

    elements = _iter_world_geometry(root)
    d455_visuals = [
        item for item in elements
        if item["model"] == "d455_top" and item["kind"] == "visual"
    ]
    assert d455_visuals, "У модели d455_top нет visual-геометрии"
    mesh_uris = [
        item["geometry"].get("uri", "")
        for item in d455_visuals
        if item["geometry"].get("type") == "mesh"
    ]
    assert any(
        uri.endswith("cameraD455.dae") or uri.endswith("IntelRealsenseD455.dae")
        for uri in mesh_uris
    ), f"Визуальная модель верхней D455 не ссылается на меш D455: {mesh_uris}"
    for uri in mesh_uris:
        _assert_no_remote_or_broken_refs(uri, installed_share.parent, "d455_top")
    d455_collisions = [
        item for item in elements
        if item["model"] == "d455_top" and item["kind"] == "collision"
    ]
    assert d455_collisions, "У модели d455_top нет collision-геометрии"


# ---------------------------------------------------------------------------
# Фикстуры реальных сцен
# ---------------------------------------------------------------------------


@pytest.fixture(scope="session")
def workspace_probe(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
) -> dict:
    """Загружает workspace.sdf и модель робота в headless Gazebo офлайн."""
    tmp = tmp_path_factory.mktemp("stage04_workspace_probe")
    description_share = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
    )
    world = description_share / "gazebo" / "worlds" / "workspace.sdf"
    assert world.is_file(), f"Не установлен мир workspace.sdf: {world}"
    urdf = _render_probe_urdf(_prepare_current_urdf(tmp), tmp / "robot_geometry.urdf")
    return _run_gazebo_probe(installed_workspace, tmp, world, "workspace", urdf)


@pytest.fixture(scope="session")
def empty_probe(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
) -> dict:
    """Загружает empty.sdf и модель робота в headless Gazebo офлайн."""
    tmp = tmp_path_factory.mktemp("stage04_empty_probe")
    description_share = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
    )
    world = description_share / "gazebo" / "worlds" / "empty.sdf"
    assert world.is_file(), f"Не установлен мир empty.sdf: {world}"
    urdf = _render_probe_urdf(_prepare_current_urdf(tmp), tmp / "robot_geometry.urdf")
    return _run_gazebo_probe(installed_workspace, tmp, world, "empty", urdf)


def _world_base_pose_from_sample(sample: dict) -> tuple[list[float], tuple[float, float, float, float]]:
    """Извлекает мировую позу base_link из снимка pose/info."""
    poses = {item["name"]: item for item in sample["poses"]}
    assert "iiwa7" in poses, f"В pose/info нет модели iiwa7: {sorted(poses)}"
    model = poses["iiwa7"]
    model_pos = model["position"]
    model_rot = _quat_to_rot(tuple(model["orientation"]))
    link = poses.get("base_link")
    if link is None:
        return model_pos, model["orientation"]
    base_rot = _matmul3(model_rot, _quat_to_rot(tuple(link["orientation"])))
    local = link["position"]
    world_pos = [
        model_pos[i] + sum(model_rot[i][j] * local[j] for j in range(3))
        for i in range(3)
    ]
    return world_pos, _rot_to_quat(base_rot)


def _pose_matrix_from_pos_quat(
    position: list[float], quaternion: tuple[float, float, float, float]
) -> list[list[float]]:
    """Собирает однородную матрицу из положения и кватерниона."""
    rot = _quat_to_rot(quaternion)
    result = _identity()
    for i in range(3):
        for j in range(3):
            result[i][j] = rot[i][j]
        result[i][3] = position[i]
    return result


def _quat_angle(q1: tuple[float, float, float, float], q2: tuple[float, float, float, float]) -> float:
    """Угол между двумя кватернионами."""
    return _rot_angle_between(_quat_to_rot(q1), _quat_to_rot(q2))


def _assert_loaded_log_clean(probe: dict, description: str) -> None:
    """Проверяет, что журнал Gazebo не содержит ошибок ресурсов и сети."""
    log = probe["log_text"]
    for marker in (
        "Unable to find file",
        "Failed to load mesh",
        "Could not find file",
        "Failed to find resource",
        "Could not load mesh",
    ):
        assert marker not in log, f"{description}: Gazebo не нашёл ресурс ({marker}):\n{log}"
    assert "http://" not in log and "https://" not in log, (
        f"{description}: в журнале Gazebo обнаружены сетевые обращения:\n{log}"
    )


# ---------------------------------------------------------------------------
# Сценарии спецификации
# ---------------------------------------------------------------------------


def test_workspace_world_contract(
    installed_workspace: InstalledWorkspace,
    workspace_probe: dict,
) -> None:
    """«Рабочий мир»: стол по эталону, база стабильна и опирается на стол."""
    description_share = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
    )
    world = description_share / "gazebo" / "worlds" / "workspace.sdf"
    _assert_asset_dirs_installed(description_share)
    _assert_workspace_geometry(world)
    _assert_no_remote_or_broken_refs(
        world.read_text(encoding="utf-8"), description_share.parent, "workspace.sdf"
    )
    _assert_scene_materials(ET.parse(world).getroot(), "workspace")
    support = _assert_workspace_support_geometry(description_share)
    assert support["table_top_z"] > support["base_bottom_z"], (
        "Стол не находится под основанием робота"
    )

    assert workspace_probe["loaded"], "workspace.sdf не загрузился в Gazebo"
    assert workspace_probe["spawned"], "Модель робота не создана в workspace.sdf"
    assert workspace_probe["isolated_network"], (
        "Проверка мира должна выполняться в изолированном сетевом пространстве имён"
    )
    _assert_loaded_log_clean(workspace_probe, "workspace.sdf")
    models = set(workspace_probe["models"])
    for required in ("ground_plane", "collaborative_robot_table", "d455_top", "iiwa7"):
        assert required in models, (
            f"В загруженном workspace.sdf нет модели {required}; есть: {sorted(models)}"
        )
    assert not any(
        "WorkspaceLimiter" in name or "limiter" in name.lower() for name in models
    ), f"В рабочем мире обнаружены старые ограничители: {sorted(models)}"

    samples = workspace_probe["samples"]
    assert len(samples) == 2, "Не получено два снимка поз для проверки стабильности"
    poses = [_world_base_pose_from_sample(sample) for sample in samples]
    initial_matrix = _pose_matrix_from_pos_quat(*poses[0])
    later_matrix = _pose_matrix_from_pos_quat(*poses[1])
    expected_base = _transform_from_xyz_rpy((0.25, 0.0, 0.79), (0.0, 0.0, math.pi))
    _pose_close(initial_matrix, expected_base, name="base_link (первый снимок)")
    _pose_close(later_matrix, expected_base, name="base_link (после шагов)")
    _pose_close(later_matrix, initial_matrix, name="base_link (стабильность)")
    pos_drift = math.sqrt(
        sum((poses[1][0][i] - poses[0][0][i]) ** 2 for i in range(3))
    )
    assert pos_drift <= TOL_POS, (
        f"Основание сместилось после шагов симуляции на {pos_drift * 1000:.3f} мм"
    )
    angle_drift = _quat_angle(poses[0][1], poses[1][1])
    assert angle_drift <= TOL_ANG, (
        f"Основание повернулось после шагов симуляции на {math.degrees(angle_drift):.3f}°"
    )
    table_entry = next(
        (item for item in samples[1]["poses"] if item["name"] == "collaborative_robot_table"),
        None,
    )
    assert table_entry is not None, "В pose/info нет collaborative_robot_table"
    expected_table = _transform_from_xyz_rpy((0.0, 0.0, -0.007), (0.0, 0.0, math.pi))
    _pose_close(
        _pose_matrix_from_pos_quat(
            table_entry["position"], tuple(table_entry["orientation"])
        ),
        expected_table,
        name="collaborative_robot_table (yaw π)",
    )
    # База не провалилась ниже стола и не улетела вверх.
    table_top = support["table_top_z"]
    assert poses[1][0][2] >= table_top - 0.05, (
        f"Основание провалилось относительно стола: z={poses[1][0][2]:.4f}, стол={table_top:.4f}"
    )
    assert poses[1][0][2] <= table_top + 0.05, (
        f"Основание висит над столом: z={poses[1][0][2]:.4f}, стол={table_top:.4f}"
    )


def _assert_robot_visuals_keep_collada_materials(current_xml: str) -> None:
    """Проверяет, что URDF не перекрывает встроенные материалы COLLADA звеньев."""
    root = ET.fromstring(current_xml)
    robot_visuals = 0
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            uri = mesh.get("filename", "")
            if "/meshes/robot/visual/" not in uri:
                continue
            robot_visuals += 1
            assert visual.find("material") is None, (
                f"URDF visual {link.get('name')} перекрывает встроенный материал "
                f"COLLADA-меша {uri}: {ET.tostring(visual.find('material'), encoding='unicode')}"
            )
    assert robot_visuals == 8, (
        f"Ожидалось 8 visual-мешей звеньев робота, найдено {robot_visuals}"
    )

    embedded_colors: set[tuple[float, float, float]] = set()
    for path in sorted((SRC / "iiwa_description" / "meshes" / "robot" / "visual").glob("*.DAE")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for match in re.finditer(r"<color>([^<]+)</color>", text):
            values = [float(part) for part in match.group(1).split()]
            if len(values) >= 3:
                embedded_colors.add(tuple(round(value, 4) for value in values[:3]))
    for expected in ((0.6, 0.6, 0.6), (0.8, 0.8, 0.8), (0.2, 0.2, 0.2), (1.0, 0.498, 0.0)):
        assert any(
            all(abs(actual[i] - expected[i]) <= 5e-4 for i in range(3))
            for actual in embedded_colors
        ), f"Во встроенных материалах COLLADA звеньев нет цвета {expected}"


def test_fixture_contract_matches_reference(tmp_path: Path) -> None:
    """«Оснастка»: кинематика, инерции, лимиты, коллизии, SRDF и tools.yaml."""
    current_xml = _prepare_current_urdf(tmp_path)
    reference_xml = _prepare_reference_urdf(tmp_path)
    _assert_current_meshes_match_reference(current_xml)
    _assert_robot_visuals_keep_collada_materials(current_xml)
    _compare_urdf_models(current_xml, reference_xml)
    _assert_tools_and_srdf_match_reference()

    current_root = ET.fromstring(current_xml)
    reference_root = ET.fromstring(reference_xml)
    configs = [
        {f"joint{i}": 0.0 for i in range(1, 8)},
        {f"joint{i}": value for i, value in enumerate(
            (0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0), start=1
        )},
        {f"joint{i}": value for i, value in enumerate(
            (0.40, -0.30, 0.50, -0.80, 0.70, 1.00, -0.50), start=1
        )},
    ]
    targets = (
        "base_link",
        "link7",
        "link_ee",
        "patron",
        "tcp",
        "camera_holder",
        "camera_corner",
        "camera_hand",
        "camera_optical_frame",
    )
    for index, joints in enumerate(configs):
        current_poses = _forward_kinematics(current_root, joints)
        reference_poses = _forward_kinematics(reference_root, joints)
        for target in targets:
            assert target in current_poses, f"В текущем URDF отсутствует кадр {target}"
            assert target in reference_poses, f"В эталоне отсутствует кадр {target}"
            _pose_close(
                current_poses[target],
                reference_poses[target],
                name=f"конфигурация {index}, {target}",
            )


def test_fixture_top_d455_saved(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Верхняя D455 сохранена в сцене и смотрит оптической осью вниз."""
    description_share = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
    )
    _assert_top_d455(
        description_share / "gazebo" / "worlds" / "workspace.sdf",
        description_share,
    )


def test_minimal_scene_empty_and_materials_offline(
    installed_workspace: InstalledWorkspace,
    empty_probe: dict,
    workspace_probe: dict,
    tmp_path: Path,
) -> None:
    """«Минимальная сцена»: empty без стола, профили и материалы обоих миров."""
    config_share = (
        installed_workspace.install / "iiwa_config" / "share" / "iiwa_config"
    )
    description_share = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
    )
    installed_setting = config_share / "config" / "setting.yaml"
    profile = yaml.safe_load(installed_setting.read_text(encoding="utf-8"))
    assert profile["digital_twin"]["gazebo"]["world"] == (
        "pkg://iiwa_description/gazebo/worlds/workspace.sdf"
    ), "Профиль iiwa_config должен указывать на workspace.sdf"
    root_profile = yaml.safe_load(
        (REPO / "cobot-setting.yaml").read_text(encoding="utf-8")
    )
    assert root_profile["digital_twin"]["gazebo"]["world"] == (
        "pkg://iiwa_description/gazebo/worlds/workspace.sdf"
    ), "cobot-setting.yaml должен указывать на workspace.sdf"

    variant = yaml.safe_load(installed_setting.read_text(encoding="utf-8"))
    variant.pop("profile", None)
    variant["digital_twin"]["gazebo"]["world"] = (
        "pkg://iiwa_description/gazebo/worlds/empty.sdf"
    )
    variant_path = tmp_path / "empty_setting.yaml"
    variant_path.write_text(yaml.safe_dump(variant, allow_unicode=True), encoding="utf-8")
    code = f"""
import json
from iiwa_utils import setting_loader
settings = setting_loader.build_settings({str(variant_path)!r}, check_files=True)
print(json.dumps({{
    "world": settings.digital_twin.gazebo.world,
    "pose": settings.digital_twin.gazebo.pose.position,
    "orientation": settings.digital_twin.gazebo.pose.orientation,
}}, ensure_ascii=False))
"""
    output = _run_installed_python(installed_workspace, code, timeout=60)
    selected = json.loads(output.strip().splitlines()[-1])
    expected_empty = (
        description_share / "gazebo" / "worlds" / "empty.sdf"
    ).resolve()
    assert Path(selected["world"]).resolve() == expected_empty, (
        f"Выбор empty не применился: {selected}"
    )
    assert selected["pose"] == "0.25 0 0.79", (
        f"Поза базы при выборе empty должна сохраняться: {selected}"
    )
    assert selected["orientation"] == "0 0 1 3.141592653589793", (
        f"Ориентация базы при выборе empty должна сохраняться: {selected}"
    )

    for world_name in ("workspace", "empty"):
        world_path = description_share / "gazebo" / "worlds" / f"{world_name}.sdf"
        assert world_path.is_file(), f"Не установлен мир {world_name}.sdf"
        root = ET.parse(world_path).getroot()
        _assert_no_remote_or_broken_refs(
            world_path.read_text(encoding="utf-8"),
            description_share.parent,
            f"{world_name}.sdf",
        )
        _assert_scene_materials(root, world_name)
        text = world_path.read_text(encoding="utf-8").lower()
        assert "workspacelimiter" not in text and "fence.obj" not in text, (
            f"В мире {world_name}.sdf остались старые ограничители"
        )

    workspace_root = ET.parse(
        description_share / "gazebo" / "worlds" / "workspace.sdf"
    ).getroot()
    assert set(_models(workspace_root)) == {
        "ground_plane",
        "collaborative_robot_table",
        "d455_top",
    }, "В workspace.sdf должно быть только оборудование рабочего места"
    empty_root = ET.parse(
        description_share / "gazebo" / "worlds" / "empty.sdf"
    ).getroot()
    assert set(_models(empty_root)) == {"ground_plane"}, (
        f"В empty.sdf не должно быть стола и лишнего оборудования: {sorted(_models(empty_root))}"
    )
    assert _is_static(_models(empty_root)["ground_plane"]), "Пол empty.sdf должен быть static"

    ref = _parse_reference_table()
    base_stl = _git_show_bytes(
        REF_REV, "src/iiwa_description/resource/meshes/iiwa/collision/base_link.STL"
    )
    base_min, _base_max = _binary_stl_bounds(base_stl)
    expected_plane_z = 0.79 + base_min[2]
    empty_floor = [
        item for item in _iter_world_geometry(empty_root)
        if item["model"] == "ground_plane"
        and item["kind"] == "visual"
        and item["geometry"].get("type") == "plane"
    ]
    assert empty_floor, "В empty.sdf отсутствует плоскость пола"
    plane_z = empty_floor[0]["pose"][2][3]
    assert abs(plane_z - expected_plane_z) <= TOL_POS, (
        f"Плоскость empty.sdf на z={plane_z:.4f} не совпадает с опорой базы "
        f"z={expected_plane_z:.4f} (исходные {ref.table_translation})"
    )

    for probe, world_name in ((workspace_probe, "workspace"), (empty_probe, "empty")):
        assert probe["loaded"], f"{world_name}.sdf не загрузился в Gazebo"
        assert probe["spawned"], f"Модель робота не создана в {world_name}.sdf"
        assert probe["isolated_network"], (
            f"Мир {world_name}.sdf должен проверяться без сети"
        )
        _assert_loaded_log_clean(probe, f"{world_name}.sdf")
        poses = [_world_base_pose_from_sample(sample) for sample in probe["samples"]]
        expected_base = _transform_from_xyz_rpy((0.25, 0.0, 0.79), (0.0, 0.0, math.pi))
        for index, (position, quaternion) in enumerate(poses):
            _pose_close(
                _pose_matrix_from_pos_quat(position, quaternion),
                expected_base,
                name=f"{world_name} base_link, снимок {index}",
            )
        drift = math.sqrt(
            sum((poses[1][0][i] - poses[0][0][i]) ** 2 for i in range(3))
        )
        assert drift <= TOL_POS, (
            f"{world_name}: основание сместилось на {drift * 1000:.3f} мм"
        )
        angle = _quat_angle(poses[0][1], poses[1][1])
        assert angle <= TOL_ANG, (
            f"{world_name}: основание повернулось на {math.degrees(angle):.3f}°"
        )

    empty_models = set(empty_probe["models"])
    assert "ground_plane" in empty_models and "iiwa7" in empty_models, (
        f"В empty.sdf не загружены пол и робот: {sorted(empty_models)}"
    )
    assert "collaborative_robot_table" not in empty_models, (
        f"В empty.sdf не должно быть стола: {sorted(empty_models)}"
    )
    assert "d455_top" not in empty_models, (
        f"В минимальной сцене не должно быть лишнего оборудования: {sorted(empty_models)}"
    )
    workspace_models = set(workspace_probe["models"])
    assert "collaborative_robot_table" in workspace_models, (
        f"В workspace.sdf не загружен стол: {sorted(workspace_models)}"
    )


def test_clean_install_share_resources_and_package_uris(
    clean_install: InstalledWorkspace,
) -> None:
    """Меши и миры доступны из чистого share-префикса, package:// не битые."""
    ws = clean_install
    settings = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert settings.read_bytes() == (REPO / "cobot-setting.yaml").read_bytes()
    code = r"""
import json
import pathlib
import re
import subprocess
import sys
from ament_index_python.packages import get_package_share_directory

shares = {
    "iiwa_description": pathlib.Path(get_package_share_directory("iiwa_description")),
    "iiwa_config": pathlib.Path(get_package_share_directory("iiwa_config")),
}
required = [
    "gazebo/worlds/workspace.sdf",
    "gazebo/worlds/empty.sdf",
    "gazebo/models",
    "gazebo/materials",
    "gazebo/textures",
    "meshes/robot/visual/base_link.DAE",
    "meshes/robot/collision/base_link.STL",
    "meshes/tools/patron.dae",
    "meshes/tools/cameraD455.dae",
    "meshes/environment/TableFrame.obj",
    "meshes/environment/PlateUnderRobot.obj",
]
missing = [
    rel for rel in required
    if not (shares["iiwa_description"] / rel).exists()
]
for rel in ("gazebo/models", "gazebo/materials", "gazebo/textures"):
    path = shares["iiwa_description"] / rel
    if path.is_dir() and not any(path.iterdir()):
        missing.append(rel + " (пусто)")

uri_errors = []
checked_uris = 0
install_root = shares["iiwa_description"].parents[2]
text_suffixes = {".xacro", ".urdf", ".sdf", ".yaml", ".yml", ".proto", ".wbt", ".material", ".config", ".xml", ".txt", ".md"}
for package, share in shares.items():
    for path in share.rglob("*"):
        if not path.is_file() or path.suffix.lower() not in text_suffixes:
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        if "resource/meshes" in text:
            uri_errors.append(f"старая ссылка resource/meshes в {path}")
        for match in re.finditer(r"package://([A-Za-z0-9_]+)/([A-Za-z0-9_./-]+)", text):
            checked_uris += 1
            pkg, rel = match.group(1), match.group(2)
            if pkg not in shares:
                # Пакет может быть установлен в /opt/ros (например, iiwa_msgs).
                try:
                    base = pathlib.Path(get_package_share_directory(pkg))
                except Exception as exc:
                    uri_errors.append(f"неизвестный пакет {pkg} в {path}: {exc}")
                    continue
            else:
                base = shares[pkg]
            target = base / rel
            if not target.exists():
                uri_errors.append(f"битая ссылка package://{pkg}/{rel} в {path}")
            if pkg in shares and not str(target.resolve()).startswith(str(install_root.resolve())):
                uri_errors.append(f"ссылка вышла за префикс: {target}")

for share in shares.values():
    if not str(share.resolve()).startswith(str(install_root.resolve())):
        uri_errors.append(f"share вне временного префикса: {share}")
    if "/src/" in str(share.resolve()):
        uri_errors.append(f"share указывает на исходное дерево: {share}")

# Проверяем рендер Xacro из установленного share без исходного дерева.
xacro_result = subprocess.run(
    [
        "xacro",
        str(shares["iiwa_description"] / "urdf" / "iiwa7.urdf.xacro"),
        "simulate:=true",
        "initial_positions_file:=" + str(
            shares["iiwa_config"] / "config" / "moveit" / "initial_positions.yaml"
        ),
        "controller_config:=" + str(
            shares["iiwa_config"] / "config" / "moveit" / "iiwa_controller.yaml"
        ),
    ],
    capture_output=True,
    text=True,
    encoding="utf-8",
    timeout=60,
)
if xacro_result.returncode != 0:
    uri_errors.append("xacro из установленного share завершился ошибкой: " + xacro_result.stderr)
else:
    urdf = xacro_result.stdout
    for match in re.finditer(r'filename="package://([^"]+)"', urdf):
        checked_uris += 1
        pkg, rel = match.group(1).split("/", 1)
        if pkg not in shares or not (shares[pkg] / rel).is_file():
            uri_errors.append(f"URDF из share ссылается на отсутствующий меш: {match.group(1)}")

print(json.dumps({
    "shares": {k: str(v) for k, v in shares.items()},
    "install_root": str(install_root),
    "missing": missing,
    "uri_errors": uri_errors,
    "checked_uris": checked_uris,
}, ensure_ascii=False))
"""
    output = _run_installed_python(ws, code, timeout=120)
    data = json.loads(output.strip().splitlines()[-1])
    install_root = Path(data["install_root"]).resolve()
    assert not data["missing"], f"В чистом share отсутствуют ресурсы: {data['missing']}"
    assert not data["uri_errors"], (
        "В чистом share обнаружены проблемы package://:\n" + "\n".join(data["uri_errors"])
    )
    assert data["checked_uris"] >= 10, (
        f"Проверено слишком мало ссылок package://: {data['checked_uris']}"
    )
    for package, share_text in data["shares"].items():
        share = Path(share_text).resolve()
        assert share.is_relative_to(install_root), (
            f"Пакет {package} разрешён не из временного префикса: {share}"
        )
        assert not share.is_relative_to(SRC.resolve()), (
            f"Пакет {package} разрешён из исходного дерева: {share}"
        )

    installed_description = install_root / "iiwa_description" / "share" / "iiwa_description"
    assert not (installed_description / "resource" / "meshes").exists(), (
        "В установленном share остался старый resource/meshes"
    )
    # Все исходные общие меши перенесены и сохранены без изменений.
    ref_mesh_hashes = {}
    for path in _git_ls_tree(REF_REV, "src/iiwa_description/resource/meshes"):
        ref_mesh_hashes.setdefault(_sha256(_git_show_bytes(REF_REV, path)), []).append(path)
    installed_meshes = installed_description / "meshes"
    assert installed_meshes.is_dir(), "В установленном share нет каталога meshes"
    installed_hashes = {
        _sha256(path.read_bytes()): path
        for path in installed_meshes.rglob("*")
        if path.is_file()
    }
    missing_meshes = [
        paths for digest, paths in ref_mesh_hashes.items() if digest not in installed_hashes
    ]
    assert not missing_meshes, (
        f"В установленном share потеряны исходные меши: {missing_meshes}"
    )
    for path in installed_meshes.rglob("*"):
        if path.is_file():
            assert path.resolve().is_relative_to(install_root), (
                f"Меш установлен вне временного префикса: {path}"
            )
