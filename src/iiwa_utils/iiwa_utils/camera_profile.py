"""Профили RGB-D камер Gazebo Harmonic и подготовка сенсоров для запуска.

Модуль не зависит от rclpy и Gazebo во время импорта: он разбирает и
проверяет YAML-профили камер, формирует SDF-описание сенсора rgbd_camera,
готовит временный мир с сенсорами верхних камер и добавляет сенсоры
ручных камер в описание робота. Все ошибки конфигурации — на русском.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml


class CameraProfileError(ValueError):
    """Ошибка профиля камеры с русским описанием причины."""


@dataclass(frozen=True)
class CameraMount:
    """Крепление камеры: статическая модель мира или звено робота."""

    kind: str  # тип крепления: "world" | "link"
    model: str
    link: str
    parent_link: str
    position: Tuple[float, float, float]
    orientation: Tuple[float, float, float, float]  # кватернион qx qy qz qw


@dataclass(frozen=True)
class CameraProfile:
    """Разобранный профиль камеры D455."""

    id: str
    name: str
    description: str
    optical_frame: str
    enabled: bool
    points_enabled: bool
    width: int
    height: int
    horizontal_fov: float
    rgb_rate: float
    depth_rate: float
    clip_near: float
    clip_far: float
    depth_min: float
    depth_max: float
    rgb_noise_stddev: float
    depth_noise_stddev: float
    mount: CameraMount
    path: str = ""


@dataclass(frozen=True)
class ResolvedCamera:
    """Активная камера с учётом переопределения потока точек."""

    profile: CameraProfile
    path: str
    points_enabled: bool

    @property
    def sensor_name(self) -> str:
        """Однозначное имя сенсора Gazebo для камеры."""
        return f"{self.profile.id}_rgbd"


def _require_mapping(value: Any, key: str) -> Dict[str, Any]:
    """Требует словарь в указанном разделе профиля."""
    if not isinstance(value, dict):
        raise CameraProfileError(f"Раздел '{key}' профиля камеры должен быть словарём")
    return value


def _as_bool(value: Any, key: str) -> bool:
    """Проверяет логическое значение профиля камеры."""
    if isinstance(value, bool):
        return value
    raise CameraProfileError(
        f"Настройка '{key}' должна быть логическим значением true/false: {value!r}"
    )


def _as_int(value: Any, key: str, *, minimum: int = 0) -> int:
    """Проверяет целое число профиля камеры."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise CameraProfileError(f"Настройка '{key}' должна быть целым числом: {value!r}")
    if value <= minimum:
        raise CameraProfileError(
            f"Настройка '{key}' должна быть больше {minimum}: {value!r}"
        )
    return int(value)


def _as_float(value: Any, key: str, *, minimum: Optional[float] = None) -> float:
    """Проверяет конечное вещественное число профиля камеры."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CameraProfileError(f"Настройка '{key}' должна быть числом: {value!r}")
    number = float(value)
    if not math.isfinite(number):
        raise CameraProfileError(f"Настройка '{key}' должна быть конечным числом: {value!r}")
    if minimum is not None and number < minimum:
        raise CameraProfileError(
            f"Настройка '{key}' должна быть не меньше {minimum}: {value!r}"
        )
    return number


def _as_vector(value: Any, key: str, length: int) -> Tuple[float, ...]:
    """Проверяет числовой вектор заданной длины."""
    if not isinstance(value, list) or len(value) != length:
        raise CameraProfileError(
            f"Настройка '{key}' должна быть списком из {length} чисел: {value!r}"
        )
    return tuple(
        _as_float(item, f"{key}[{index}]") for index, item in enumerate(value)
    )


def _normalize_quat(q: Sequence[float], key: str) -> Tuple[float, float, float, float]:
    """Нормирует кватернион профиля."""
    norm = math.sqrt(sum(float(v) * float(v) for v in q))
    if norm < 1e-9:
        raise CameraProfileError(f"Кватернион '{key}' имеет нулевую норму: {list(q)!r}")
    return tuple(float(v) / norm for v in q)  # type: ignore[return-value]


def _parse_mount(raw: Any, profile_id: str) -> CameraMount:
    """Разбирает раздел mount профиля камеры."""
    section = _require_mapping(raw, "mount")
    kind = section.get("type")
    if kind not in ("world", "link"):
        raise CameraProfileError(
            f"Настройка 'mount.type' камеры '{profile_id}' должна быть 'world' или 'link': {kind!r}"
        )
    link = section.get("link")
    if not isinstance(link, str) or not link.strip():
        raise CameraProfileError(
            f"Настройка 'mount.link' камеры '{profile_id}' должна быть непустой строкой"
        )
    model_raw = section.get("model", profile_id if kind == "world" else "")
    model = str(model_raw).strip()
    if kind == "world" and not model:
        raise CameraProfileError(
            f"Настройка 'mount.model' камеры '{profile_id}' должна быть задана для крепления в мире"
        )
    parent_link = str(section.get("parent_link", "")).strip()
    position = _as_vector(section.get("position", [0.0, 0.0, 0.0]), "mount.position", 3)
    raw_orientation = section.get("orientation", [0.0, 0.0, 0.0, 1.0])
    orientation = _normalize_quat(
        _as_vector(raw_orientation, "mount.orientation", 4),
        "mount.orientation",
    )
    return CameraMount(
        kind=str(kind),
        model=model,
        link=link.strip(),
        parent_link=parent_link,
        position=position,  # type: ignore[arg-type]
        orientation=orientation,
    )


def load_camera_profile(path: str) -> CameraProfile:
    """Загружает и проверяет YAML-профиль камеры Gazebo/ROS."""
    canonical = os.path.abspath(path)
    if not os.path.isfile(canonical):
        raise CameraProfileError(f"Файл профиля камеры не найден: {canonical}")
    try:
        with open(canonical, "r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle)
    except yaml.YAMLError as exc:
        raise CameraProfileError(f"Некорректный YAML профиля камеры {canonical}: {exc}") from exc
    if not isinstance(raw, dict):
        raise CameraProfileError(f"Корень профиля камеры должен быть словарём: {canonical}")

    name_raw = raw.get("name")
    id_raw = raw.get("id", name_raw)
    name = str(name_raw).strip() if name_raw is not None else ""
    cam_id = str(id_raw).strip() if id_raw is not None else ""
    if not cam_id:
        raise CameraProfileError(f"В профиле камеры отсутствует ключ 'id': {canonical}")
    if not name:
        name = cam_id
    description = str(raw.get("description", "")).strip()

    optical_frame = raw.get("optical_frame")
    if not isinstance(optical_frame, str) or not optical_frame.strip():
        raise CameraProfileError(
            f"В профиле камеры '{cam_id}' должен быть задан непустой 'optical_frame'"
        )

    enabled = _as_bool(raw.get("enabled", True), "enabled")
    if "points_enabled" in raw:
        points_enabled = _as_bool(raw.get("points_enabled"), "points_enabled")
    elif "publish_points" in raw:
        points_enabled = _as_bool(raw.get("publish_points"), "publish_points")
    elif isinstance(raw.get("points"), dict):
        points_enabled = _as_bool(raw["points"].get("enabled", True), "points.enabled")
    else:
        points_enabled = True

    camera = _require_mapping(raw.get("camera"), "camera")
    width = _as_int(camera.get("width"), "camera.width", minimum=0)
    height = _as_int(camera.get("height"), "camera.height", minimum=0)
    horizontal_fov = _as_float(camera.get("horizontal_fov"), "camera.horizontal_fov")
    if not 0.0 < horizontal_fov < math.pi:
        raise CameraProfileError(
            f"Настройка 'camera.horizontal_fov' должна быть в (0, π): {horizontal_fov!r}"
        )
    rgb_rate = _as_float(camera.get("rgb_rate"), "camera.rgb_rate")
    depth_rate = _as_float(camera.get("depth_rate"), "camera.depth_rate")
    if rgb_rate <= 0.0 or depth_rate <= 0.0:
        raise CameraProfileError(
            f"Частоты камеры '{cam_id}' должны быть положительными: "
            f"rgb_rate={rgb_rate!r}, depth_rate={depth_rate!r}"
        )
    clip_near = _as_float(camera.get("clip_near"), "camera.clip_near")
    clip_far = _as_float(camera.get("clip_far"), "camera.clip_far")
    if clip_near <= 0.0 or clip_far <= clip_near:
        raise CameraProfileError(
            f"Границы отсечения камеры '{cam_id}' некорректны: near={clip_near!r}, far={clip_far!r}"
        )
    depth_min = _as_float(camera.get("depth_min"), "camera.depth_min")
    depth_max = _as_float(camera.get("depth_max"), "camera.depth_max")
    if depth_min < 0.0 or depth_max <= depth_min:
        raise CameraProfileError(
            f"Диапазон глубины камеры '{cam_id}' некорректен: "
            f"min={depth_min!r}, max={depth_max!r}"
        )
    if depth_min < clip_near - 1e-9 or depth_max > clip_far + 1e-9:
        raise CameraProfileError(
            f"Диапазон глубины камеры '{cam_id}' должен лежать в clip "
            f"[{clip_near!r}, {clip_far!r}], получено [{depth_min!r}, {depth_max!r}]"
        )
    rgb_noise = _as_float(camera.get("rgb_noise_stddev", 0.0), "camera.rgb_noise_stddev", minimum=0.0)
    depth_noise = _as_float(
        camera.get("depth_noise_stddev", 0.0), "camera.depth_noise_stddev", minimum=0.0
    )
    mount = _parse_mount(raw.get("mount"), cam_id)

    return CameraProfile(
        id=cam_id,
        name=name,
        description=description,
        optical_frame=optical_frame.strip(),
        enabled=enabled,
        points_enabled=points_enabled,
        width=width,
        height=height,
        horizontal_fov=horizontal_fov,
        rgb_rate=rgb_rate,
        depth_rate=depth_rate,
        clip_near=clip_near,
        clip_far=clip_far,
        depth_min=depth_min,
        depth_max=depth_max,
        rgb_noise_stddev=rgb_noise,
        depth_noise_stddev=depth_noise,
        mount=mount,
        path=canonical,
    )


def resolve_camera_configs(
    paths: Sequence[str],
    points_overrides: Optional[Sequence[Optional[bool]]] = None,
) -> List[ResolvedCamera]:
    """Загружает активные профили и применяет переопределения points_enabled."""
    if points_overrides is not None and len(points_overrides) != len(paths):
        raise CameraProfileError(
            "Число переопределений камер не совпадает с числом профилей камер"
        )
    resolved: List[ResolvedCamera] = []
    seen_ids: set[str] = set()
    seen_frames: set[str] = set()
    for index, path in enumerate(paths):
        profile = load_camera_profile(path)
        if not profile.enabled:
            continue
        override = points_overrides[index] if points_overrides is not None else None
        points_enabled = bool(profile.points_enabled if override is None else override)
        if profile.id in seen_ids:
            raise CameraProfileError(f"Повторяющийся идентификатор камеры: '{profile.id}'")
        if profile.optical_frame in seen_frames:
            raise CameraProfileError(
                f"Повторяющийся optical_frame камеры: '{profile.optical_frame}'"
            )
        seen_ids.add(profile.id)
        seen_frames.add(profile.optical_frame)
        resolved.append(ResolvedCamera(profile=profile, path=path, points_enabled=points_enabled))
    return resolved


def _quat_to_rpy(q: Sequence[float]) -> Tuple[float, float, float]:
    """Преобразует кватернион qx qy qz qw в углы Эйлера roll pitch yaw."""
    x, y, z, w = (float(v) for v in q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def sensor_pose_in_optical_frame() -> Tuple[float, float, float]:
    """Возвращает rpy сенсора Gazebo относительно ROS-оптического кадра.

    Камера Gazebo смотрит вдоль локальной оси +X (ось +Y влево, +Z вверх),
    а ROS-оптический кадр задаёт +X вправо, +Y вниз, +Z вперёд. Поэтому
    сенсор повёрнут так, чтобы его +X совпал с +Z оптического кадра.
    """
    return (math.pi / 2.0, -math.pi / 2.0, 0.0)


def build_sensor_element(profile: CameraProfile, sensor_name: str) -> ET.Element:
    """Создаёт SDF-элемент сенсора rgbd_camera по профилю камеры."""
    roll, pitch, yaw = sensor_pose_in_optical_frame()
    sensor = ET.Element("sensor", {"name": sensor_name, "type": "rgbd_camera"})
    ET.SubElement(sensor, "pose").text = (
        f"0 0 0 {roll:.12g} {pitch:.12g} {yaw:.12g}"
    )
    ET.SubElement(sensor, "update_rate").text = (
        f"{max(profile.rgb_rate, profile.depth_rate):.12g}"
    )
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = f"{profile.horizontal_fov:.12g}"
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = str(profile.width)
    ET.SubElement(image, "height").text = str(profile.height)
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = f"{profile.clip_near:.12g}"
    ET.SubElement(clip, "far").text = f"{profile.clip_far:.12g}"
    noise = max(profile.rgb_noise_stddev, profile.depth_noise_stddev)
    if noise > 0.0:
        noise_el = ET.SubElement(camera, "noise")
        ET.SubElement(noise_el, "type").text = "gaussian"
        ET.SubElement(noise_el, "mean").text = "0"
        ET.SubElement(noise_el, "stddev").text = f"{noise:.12g}"
    return sensor


def sensor_xml(profile: CameraProfile, sensor_name: str) -> str:
    """Возвращает XML-строку сенсора rgbd_camera без внешнего тега robot."""
    return ET.tostring(build_sensor_element(profile, sensor_name), encoding="unicode")


def inject_link_cameras_into_urdf(
    urdf_xml: str,
    cameras: Sequence[ResolvedCamera],
) -> str:
    """Добавляет сенсоры ручных камер в URDF через теги gazebo reference."""
    link_cameras = [camera for camera in cameras if camera.profile.mount.kind == "link"]
    if not link_cameras:
        return urdf_xml
    blocks: List[str] = []
    for camera in link_cameras:
        profile = camera.profile
        link_name = profile.mount.link
        sensor = ET.tostring(
            build_sensor_element(profile, camera.sensor_name), encoding="unicode"
        )
        blocks.append(f'<gazebo reference="{link_name}">{sensor}</gazebo>')
    marker = "</robot>"
    index = urdf_xml.rfind(marker)
    if index < 0:
        raise CameraProfileError("В URDF не найден закрывающий тег </robot> для сенсоров камер")
    return urdf_xml[:index] + "\n" + "\n".join(blocks) + "\n" + urdf_xml[index:]


def _ensure_world_sensor_plugin(world: ET.Element) -> None:
    """Добавляет системный плагин сенсоров Gazebo в мир, если его ещё нет."""
    for plugin in world.findall("plugin"):
        filename = (plugin.get("filename") or "").strip()
        name = (plugin.get("name") or "").strip()
        if "sensors-system" in filename or name.endswith("systems::Sensors"):
            return
    plugin = ET.Element(
        "plugin",
        {"filename": "gz-sim-sensors-system", "name": "gz::sim::systems::Sensors"},
    )
    ET.SubElement(plugin, "render_engine").text = "ogre2"
    # Плагин ставим после остальных системных плагинов, но до моделей и света.
    insert_index = 0
    for index, child in enumerate(list(world)):
        if child.tag == "plugin":
            insert_index = index + 1
    world.insert(insert_index, plugin)


def _set_pose(element: ET.Element, position: Sequence[float], orientation: Sequence[float]) -> None:
    """Записывает позу SDF из позиции и кватерниона."""
    roll, pitch, yaw = _quat_to_rpy(orientation)
    pose = element.find("pose")
    if pose is None:
        pose = ET.Element("pose")
        element.insert(0, pose)
    pose.text = (
        f"{float(position[0]):.12g} {float(position[1]):.12g} {float(position[2]):.12g} "
        f"{roll:.12g} {pitch:.12g} {yaw:.12g}"
    )


def prepare_runtime_world(
    source_world: str,
    output_world: str,
    cameras: Sequence[ResolvedCamera],
) -> str:
    """Готовит временный SDF мира с сенсорами включённых камер.

    Исходный мир этапа 04 не изменяется: сенсоры и плагин сенсоров
    добавляются только в копию, которую получает gzserver.
    """
    tree = ET.parse(source_world)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise CameraProfileError(f"В файле мира нет элемента <world>: {source_world}")
    if not cameras:
        tree.write(output_world, encoding="utf-8", xml_declaration=True)
        return output_world
    _ensure_world_sensor_plugin(world)
    for camera in cameras:
        profile = camera.profile
        if profile.mount.kind != "world":
            continue
        model_name = profile.mount.model or profile.id
        model = None
        for candidate in world.findall("model"):
            if candidate.get("name") == model_name:
                model = candidate
                break
        if model is None:
            model = ET.SubElement(world, "model", {"name": model_name})
            ET.SubElement(model, "static").text = "true"
            link = ET.SubElement(model, "link", {"name": profile.mount.link})
            ET.SubElement(link, "pose").text = "0 0 0 0 0 0"
        else:
            static_el = model.find("static")
            if static_el is None:
                static_el = ET.Element("static")
                model.insert(0, static_el)
            static_el.text = "true"
            link = None
            for candidate in model.findall("link"):
                if candidate.get("name") == profile.mount.link:
                    link = candidate
                    break
            if link is None:
                link = ET.SubElement(model, "link", {"name": profile.mount.link})
            link_pose = link.find("pose")
            if link_pose is None:
                link_pose = ET.Element("pose")
                link.insert(0, link_pose)
            link_pose.text = "0 0 0 0 0 0"
        _set_pose(model, profile.mount.position, profile.mount.orientation)
        for existing in list(link.findall("sensor")):
            if existing.get("name") == camera.sensor_name:
                link.remove(existing)
        link.append(build_sensor_element(profile, camera.sensor_name))
    os.makedirs(os.path.dirname(os.path.abspath(output_world)), exist_ok=True)
    tree.write(output_world, encoding="utf-8", xml_declaration=True)
    return output_world



def resolve_gazebo_link_map(
    urdf_xml: str,
    cameras: Sequence[ResolvedCamera],
) -> Dict[str, str]:
    """Определяет итоговые звенья Gazebo после объединения fixed-суставов.

    Gazebo переносит сенсор fixed-ссылки в ближайшее подвижное звено
    (верхушку цепочки fixed-суставов), поэтому путь gz-топика содержит имя
    этого звена, а не исходного optical_frame.
    """
    result: Dict[str, str] = {}
    link_cameras = [camera for camera in cameras if camera.profile.mount.kind == "link"]
    if not link_cameras:
        return result
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as exc:
        raise CameraProfileError(f"Некорректный XML URDF для привязки камер: {exc}") from exc
    parent_by_child: Dict[str, Tuple[str, str]] = {}
    for joint in root.findall("joint"):
        joint_type = (joint.get("type") or "").strip().lower()
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        parent_link = (parent.get("link") or "").strip()
        child_link = (child.get("link") or "").strip()
        if parent_link and child_link:
            parent_by_child[child_link] = (parent_link, joint_type)
    for camera in link_cameras:
        link = camera.profile.mount.link
        visited: set[str] = set()
        while link in parent_by_child and link not in visited:
            visited.add(link)
            parent_link, joint_type = parent_by_child[link]
            if joint_type != "fixed":
                break
            link = parent_link
        result[camera.profile.id] = link
    return result


def sensor_topic_base(
    world_name: str,
    profile: CameraProfile,
    sensor_name: str,
    robot_name: str,
) -> str:
    """Возвращает базовый gz-transport топик сенсора камеры в мире."""
    mount = profile.mount
    if mount.kind == "world":
        model_name = mount.model or profile.id
    else:
        model_name = robot_name
    return (
        f"/world/{world_name}/model/{model_name}/link/{mount.link}"
        f"/sensor/{sensor_name}"
    )


def build_camera_node_payload(
    cameras: Sequence[ResolvedCamera],
    world_name: str,
    robot_name: str,
    gazebo_link_map: Optional[Dict[str, str]] = None,
) -> List[Dict[str, Any]]:
    """Формирует JSON-совместимое описание камер для узла iiwa_cameras."""
    payload: List[Dict[str, Any]] = []
    for camera in cameras:
        profile = camera.profile
        topic_profile = profile
        if (
            gazebo_link_map
            and profile.mount.kind == "link"
            and profile.id in gazebo_link_map
            and gazebo_link_map[profile.id] != profile.mount.link
        ):
            topic_profile = CameraProfile(
                **{
                    field_name: getattr(profile, field_name)
                    for field_name in (
                        "id", "name", "description", "optical_frame", "enabled",
                        "points_enabled", "width", "height", "horizontal_fov",
                        "rgb_rate", "depth_rate", "clip_near", "clip_far",
                        "depth_min", "depth_max", "rgb_noise_stddev",
                        "depth_noise_stddev", "path",
                    )
                },
                mount=CameraMount(
                    kind=profile.mount.kind,
                    model=profile.mount.model,
                    link=gazebo_link_map[profile.id],
                    parent_link=profile.mount.parent_link,
                    position=profile.mount.position,
                    orientation=profile.mount.orientation,
                ),
            )
        payload.append({
            "id": profile.id,
            "name": profile.name,
            "description": profile.description,
            "optical_frame": profile.optical_frame,
            "points_enabled": camera.points_enabled,
            "sensor_name": camera.sensor_name,
            "topic_base": sensor_topic_base(
                world_name, topic_profile, camera.sensor_name, robot_name
            ),
            "mount": {
                "kind": profile.mount.kind,
                "model": profile.mount.model,
                "link": profile.mount.link,
                "parent_link": profile.mount.parent_link,
                "position": list(profile.mount.position),
                "orientation": list(profile.mount.orientation),
            },
            "camera": {
                "width": profile.width,
                "height": profile.height,
                "horizontal_fov": profile.horizontal_fov,
                "rgb_rate": profile.rgb_rate,
                "depth_rate": profile.depth_rate,
                "clip_near": profile.clip_near,
                "clip_far": profile.clip_far,
                "depth_min": profile.depth_min,
                "depth_max": profile.depth_max,
            },
        })
    return payload
