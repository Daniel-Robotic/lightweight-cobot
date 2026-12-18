"""Преобразование описания робота и параметров YAML для ROS 2."""

import tempfile
from pathlib import Path
from typing import Dict, Optional, Union

import xacro
import yaml


def load_robot_description(
    model_path: Union[str, Path],
    robot_name: str,
    xacro_args: Optional[Dict[str, str]] = None,
) -> str:
    """Загружает URDF/XACRO и возвращает итоговое XML-описание робота."""
    model_path = Path(model_path)
    suffix = model_path.suffix.lower()

    if suffix == ".xacro":
        mappings = {"name": str(robot_name)}
        if xacro_args:
            mappings.update({k: str(v) for k, v in xacro_args.items()})

        return xacro.process_file(str(model_path), mappings=mappings).toxml()

    if suffix == ".urdf":
        return model_path.read_text(encoding="utf-8")

    raise FileNotFoundError(
        f"Поддерживаются только форматы .xacro/.urdf, получено: {model_path}"
    )


def wrap_for_ros2_params(yaml_path: str, namespace: str) -> str:
    """Оборачивает YAML-параметры в формат ros__parameters и возвращает путь к файлу."""
    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    wrapped = {namespace: {"ros__parameters": data}}
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False)
    yaml.dump(wrapped, tmp, default_flow_style=False)
    tmp.close()
    return tmp.name
