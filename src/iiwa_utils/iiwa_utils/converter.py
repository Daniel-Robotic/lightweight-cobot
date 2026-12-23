"""Преобразование описания робота и параметров YAML для ROS 2."""

from pathlib import Path
from typing import Dict, Optional, Union

import xacro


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

