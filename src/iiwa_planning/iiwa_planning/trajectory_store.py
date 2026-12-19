"""Разбор, проверка и экспорт траекторий для хранилища Motion Manager.

Модуль отделяет импорт и проверку входных данных от исполнения:
- CSV содержит колонку time_from_start в секундах и именованные столбцы
  семи положений joint1…joint7;
- JSON дополнительно допускает согласованные скорости и ускорения;
- ошибки возвращаются с номером строки (или точки) и русской причиной;
- экспорт использует точное обратимое представление чисел.
"""

from __future__ import annotations

import csv
import io
import json
import math
from dataclasses import dataclass, field
from typing import Optional

from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]
JOINT_ORDER = list(JOINT_NAMES)
JOINT_LIMIT_ORDER = list(JOINT_NAMES)

UNITS = {
    "position": "рад",
    "velocity": "рад/с",
    "acceleration": "рад/с^2",
    "time": "с",
}

_UNIT_ALIASES = {
    "position": {"рад", "rad"},
    "velocity": {"рад/с", "rad/s"},
    "acceleration": {"рад/с^2", "рад/с²", "rad/s^2", "rad/s²"},
    "time": {"с", "s", "сек", "sec"},
}


class TrajectoryValidationError(ValueError):
    """Ошибка входных данных траектории с номером строки и русской причиной."""

    def __init__(self, code: str, reason: str, line: int = 0):
        self.code = str(code)
        self.reason = str(reason)
        self.line = int(line)
        self.message = self._format()
        super().__init__(self.message)

    def _format(self) -> str:
        """Формирует русское сообщение с указанием строки или точки."""
        if self.line > 0:
            if self.code == "INVALID_JSON" and self.reason.startswith("JSON"):
                return f"Строка {self.line}: {self.reason}"
            if self.code == "INVALID_JSON":
                return f"Точка {self.line}: {self.reason}"
            return f"Строка {self.line}: {self.reason}"
        return self.reason


@dataclass
class TrajectoryData:
    """Проверенные точки траектории в каноническом порядке суставов."""

    times: list[float]
    positions: list[list[float]]
    velocities: list[list[float]] = field(default_factory=list)
    accelerations: list[list[float]] = field(default_factory=list)
    has_velocities: bool = False
    has_accelerations: bool = False
    source_lines: list[int] = field(default_factory=list)

    def ensure_shapes(self) -> None:
        """Дополняет отсутствующие скорости и ускорения нулями для сообщений."""
        count = len(self.times)
        if not self.velocities:
            self.velocities = [[0.0] * 7 for _ in range(count)]
        if not self.accelerations:
            self.accelerations = [[0.0] * 7 for _ in range(count)]
        if not self.source_lines:
            self.source_lines = [0] * count


def load_joint_limits(path: str) -> dict:
    """Загружает полные пределы положений, скоростей и ускорений из YAML."""
    import yaml
    from pathlib import Path

    result = {
        "min_position": [-math.pi] * 7,
        "max_position": [math.pi] * 7,
        "max_velocity": [1.71, 1.71, 1.75, 2.27, 2.44, 3.14, 3.14],
        "max_acceleration": [8.5521, 8.5521, 8.7266, 11.3446, 12.2173, 15.708, 15.708],
        "max_jerk": [85.0, 85.0, 87.0, 113.0, 122.0, 157.0, 157.0],
    }
    if not path:
        return result
    candidate = Path(str(path))
    if not candidate.is_file():
        return result
    try:
        data = yaml.safe_load(candidate.read_text(encoding="utf-8")) or {}
    except Exception:
        return result
    entries = data.get("joint_limits", {}) if isinstance(data, dict) else {}
    if not isinstance(entries, dict):
        return result
    for index, name in enumerate(JOINT_NAMES):
        entry = entries.get(name)
        if not isinstance(entry, dict):
            continue
        pairs = (
            ("min_position", "min_position", False),
            ("max_position", "max_position", False),
            ("max_velocity", "max_velocity", True),
            ("max_acceleration", "max_acceleration", True),
            ("max_jerk", "max_jerk", True),
        )
        for key, entry_key, positive in pairs:
            if entry_key not in entry:
                continue
            try:
                value = float(entry[entry_key])
            except (TypeError, ValueError):
                continue
            if not math.isfinite(value):
                continue
            if positive and value <= 0.0:
                continue
            result[key][index] = value
    return result


def _normalize_header(name: str) -> str:
    """Нормализует имя столбца CSV для поиска сустава или времени."""
    return str(name or "").strip().lstrip("\ufeff").lower().replace("_", "").replace(" ", "")


def _parse_float_cell(raw: str, line: int, column_name: str) -> float:
    """Разбирает число CSV и отклоняет NaN, Inf и пустые значения."""
    text = str(raw or "").strip()
    if not text:
        raise TrajectoryValidationError(
            "INVALID_CSV", f"пустое значение в столбце {column_name}", line
        )
    lowered = text.lower()
    if lowered in ("nan", "+nan", "-nan", "inf", "+inf", "-inf", "infinity", "+infinity", "-infinity"):
        raise TrajectoryValidationError(
            "INVALID_CSV",
            f"нечисловое значение '{text}' в столбце {column_name} (NaN/Inf запрещены)",
            line,
        )
    try:
        value = float(text)
    except ValueError as exc:
        raise TrajectoryValidationError(
            "INVALID_CSV", f"не удалось разобрать число '{text}' в столбце {column_name}", line
        ) from exc
    if not math.isfinite(value):
        raise TrajectoryValidationError(
            "INVALID_CSV",
            f"нечисловое значение '{text}' в столбце {column_name} (NaN/Inf запрещены)",
            line,
        )
    return float(value)


def parse_csv(content: str) -> TrajectoryData:
    """Разбирает CSV с time_from_start [с] и столбцами joint1…joint7."""
    text = str(content or "")
    if text.startswith("\ufeff"):
        text = text[1:]
    if not text.strip():
        raise TrajectoryValidationError("INVALID_CSV", "CSV пуст: нет заголовка", 1)
    reader = csv.reader(io.StringIO(text))
    try:
        raw_headers = next(reader)
    except StopIteration as exc:
        raise TrajectoryValidationError("INVALID_CSV", "CSV пуст: нет заголовка", 1) from exc
    headers = [str(h).strip() for h in raw_headers]
    if not any(headers):
        raise TrajectoryValidationError("INVALID_CSV", "Пустая строка заголовка CSV", 1)

    time_aliases = {"timefromstart", "t", "time"}
    joint_map = {_normalize_header(name): index for index, name in enumerate(JOINT_NAMES)}
    time_column: Optional[int] = None
    joint_columns: dict[int, int] = {}
    duplicate_joints: list[str] = []
    for column, header in enumerate(headers):
        normalized = _normalize_header(header)
        if normalized in time_aliases:
            if time_column is not None:
                raise TrajectoryValidationError(
                    "INVALID_CSV", "В заголовке CSV задано несколько столбцов времени", 1
                )
            time_column = column
        elif normalized in joint_map:
            joint_index = joint_map[normalized]
            if joint_index in joint_columns.values():
                duplicate_joints.append(JOINT_NAMES[joint_index])
            else:
                joint_columns[column] = joint_index
    if time_column is None:
        raise TrajectoryValidationError(
            "INVALID_CSV",
            "В заголовке CSV отсутствует столбец time_from_start (время в секундах)",
            1,
        )
    if duplicate_joints:
        raise TrajectoryValidationError(
            "INVALID_CSV",
            "В заголовке CSV повторяются столбцы суставов: " + ", ".join(sorted(set(duplicate_joints))),
            1,
        )
    missing = sorted(set(range(7)) - set(joint_columns.values()))
    if missing:
        raise TrajectoryValidationError(
            "INVALID_CSV",
            "В заголовке CSV отсутствуют столбцы суставов: "
            + ", ".join(JOINT_NAMES[index] for index in missing),
            1,
        )
    joint_to_column = {joint_index: column for column, joint_index in joint_columns.items()}
    time_column_header = headers[time_column]

    times: list[float] = []
    positions: list[list[float]] = []
    source_lines: list[int] = []
    previous_time: Optional[float] = None
    for row in reader:
        line_no = int(reader.line_num)
        cells = [str(cell).strip() for cell in row]
        if not any(cells):
            continue
        if len(cells) != len(headers):
            raise TrajectoryValidationError(
                "INVALID_CSV",
                f"ожидалось {len(headers)} столбцов, получено {len(cells)}",
                line_no,
            )
        time_value = _parse_float_cell(
            cells[time_column], line_no, f"time_from_start ({time_column_header})"
        )
        if time_value < 0.0:
            raise TrajectoryValidationError(
                "INVALID_CSV", f"отрицательное время {time_value!r} в столбце time_from_start", line_no
            )
        if previous_time is not None:
            if time_value == previous_time:
                raise TrajectoryValidationError(
                    "INVALID_CSV",
                    "дублирование времени: две точки имеют одинаковое time_from_start "
                    f"{time_value!r} с",
                    line_no,
                )
            if time_value < previous_time:
                raise TrajectoryValidationError(
                    "INVALID_CSV",
                    f"время {time_value!r} с меньше предыдущего {previous_time!r} с",
                    line_no,
                )
        previous_time = time_value
        row_positions = [
            _parse_float_cell(
                cells[joint_to_column[joint_index]],
                line_no,
                JOINT_NAMES[joint_index],
            )
            for joint_index in range(7)
        ]
        times.append(time_value)
        positions.append(row_positions)
        source_lines.append(line_no)
    if not times:
        raise TrajectoryValidationError("INVALID_CSV", "CSV не содержит точек траектории", 1)
    data = TrajectoryData(
        times=times,
        positions=positions,
        has_velocities=False,
        has_accelerations=False,
        source_lines=source_lines,
    )
    data.ensure_shapes()
    return data


def _json_number(value, line: int, field_name: str) -> float:
    """Проверяет, что значение JSON является конечным числом."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TrajectoryValidationError(
            "INVALID_JSON", f"поле {field_name} должно быть числом", line
        )
    result = float(value)
    if not math.isfinite(result):
        raise TrajectoryValidationError(
            "INVALID_JSON", f"поле {field_name} содержит нечисловое значение (NaN/Inf запрещены)", line
        )
    return result


def _json_vector(value, line: int, field_name: str) -> list[float]:
    """Проверяет, что значение JSON является вектором из семи чисел."""
    if not isinstance(value, list) or len(value) != 7:
        raise TrajectoryValidationError(
            "INVALID_JSON",
            f"поле {field_name} должно содержать ровно 7 чисел",
            line,
        )
    return [_json_number(item, line, f"{field_name}[{index}]") for index, item in enumerate(value)]


def parse_json(content: str) -> TrajectoryData:
    """Разбирает JSON с точками, допускающими согласованные скорости и ускорения."""
    text = str(content or "")
    if not text.strip():
        raise TrajectoryValidationError("INVALID_JSON", "JSON пуст", 1)
    try:
        payload = json.loads(text)
    except json.JSONDecodeError as exc:
        line = int(exc.lineno or 1)
        raise TrajectoryValidationError(
            "INVALID_JSON",
            f"JSON: некорректный формат в строке {line}, столбце {exc.colno} ({exc.msg})",
            line,
        ) from exc
    if not isinstance(payload, dict):
        raise TrajectoryValidationError(
            "INVALID_JSON", "корневой элемент JSON должен быть объектом", 1
        )
    schema = payload.get("schema")
    if schema not in (None, "", "iiwa-trajectory-v1", "trajectory-v1"):
        raise TrajectoryValidationError(
            "INVALID_JSON", f"неизвестная схема траектории: {schema!r}", 1
        )
    joint_order = payload.get("joint_order")
    if joint_order is not None:
        if not isinstance(joint_order, list) or len(joint_order) != 7:
            raise TrajectoryValidationError(
                "INVALID_JSON", "поле joint_order должно содержать семь имён суставов", 1
            )
        if [str(item) for item in joint_order] != JOINT_ORDER:
            raise TrajectoryValidationError(
                "INVALID_JSON",
                "порядок суставов joint_order должен быть joint1…joint7: "
                + ", ".join(str(item) for item in joint_order),
                1,
            )
    units = payload.get("units")
    if units is not None:
        if not isinstance(units, dict):
            raise TrajectoryValidationError(
                "INVALID_JSON", "поле units должно быть объектом единиц измерения", 1
            )
        for key, allowed in _UNIT_ALIASES.items():
            if key not in units:
                raise TrajectoryValidationError(
                    "INVALID_JSON", f"в units отсутствует единица {key}", 1
                )
            value = str(units.get(key) or "").strip()
            if value not in allowed:
                raise TrajectoryValidationError(
                    "INVALID_JSON",
                    f"недопустимая единица units.{key}: {value!r} (ожидается {UNITS[key]})",
                    1,
                )
    points = payload.get("points")
    if not isinstance(points, list):
        raise TrajectoryValidationError(
            "INVALID_JSON", "поле points должно быть списком точек траектории", 1
        )
    if not points:
        raise TrajectoryValidationError(
            "INVALID_JSON", "список points не содержит точек траектории", 1
        )
    times: list[float] = []
    positions: list[list[float]] = []
    velocity_rows: list[Optional[list[float]]] = []
    acceleration_rows: list[Optional[list[float]]] = []
    for index, point in enumerate(points):
        line = index + 1
        if not isinstance(point, dict):
            raise TrajectoryValidationError(
                "INVALID_JSON", "точка траектории должна быть объектом", line
            )
        if "time_from_start" not in point:
            raise TrajectoryValidationError(
                "INVALID_JSON", "в точке отсутствует время time_from_start", line
            )
        time_value = _json_number(point.get("time_from_start"), line, "time_from_start")
        if time_value < 0.0:
            raise TrajectoryValidationError(
                "INVALID_JSON", f"отрицательное время time_from_start {time_value!r} с", line
            )
        if "positions" not in point:
            raise TrajectoryValidationError(
                "INVALID_JSON", "в точке отсутствует список positions", line
            )
        position_values = _json_vector(point.get("positions"), line, "positions")
        velocity_values = (
            _json_vector(point.get("velocities"), line, "velocities")
            if "velocities" in point
            else None
        )
        acceleration_values = (
            _json_vector(point.get("accelerations"), line, "accelerations")
            if "accelerations" in point
            else None
        )
        times.append(time_value)
        positions.append(position_values)
        velocity_rows.append(velocity_values)
        acceleration_rows.append(acceleration_values)

    velocity_present = [row is not None for row in velocity_rows]
    if any(velocity_present) and not all(velocity_present):
        missing_index = velocity_present.index(False) + 1
        raise TrajectoryValidationError(
            "INVALID_JSON",
            "скорости velocities должны быть заданы во всех точках либо отсутствовать",
            missing_index,
        )
    acceleration_present = [row is not None for row in acceleration_rows]
    if any(acceleration_present) and not all(acceleration_present):
        missing_index = acceleration_present.index(False) + 1
        raise TrajectoryValidationError(
            "INVALID_JSON",
            "ускорения accelerations должны быть заданы во всех точках либо отсутствовать",
            missing_index,
        )
    has_velocities = bool(all(velocity_present))
    has_accelerations = bool(all(acceleration_present))
    if has_accelerations and not has_velocities:
        raise TrajectoryValidationError(
            "INVALID_JSON",
            "ускорения accelerations требуют согласованных скоростей velocities",
            1,
        )
    data = TrajectoryData(
        times=times,
        positions=positions,
        velocities=[list(row) for row in velocity_rows if row is not None],
        accelerations=[list(row) for row in acceleration_rows if row is not None],
        has_velocities=has_velocities,
        has_accelerations=has_accelerations,
        source_lines=[index + 1 for index in range(len(times))],
    )
    data.ensure_shapes()
    return data


def validate_trajectory_data(data: TrajectoryData, limits: dict) -> None:
    """Проверяет структуру сегментов, лимиты и согласованность производных."""
    count = len(data.times)
    if count < 2:
        line = data.source_lines[0] if data.source_lines else 1
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE",
            "траектория должна содержать минимум две точки",
            line,
        )
    if len(data.positions) != count:
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE", "число точек положений не совпадает с числом времён", 1
        )
    if data.has_velocities and len(data.velocities) != count:
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE", "число точек скоростей не совпадает с числом времён", 1
        )
    if data.has_accelerations and len(data.accelerations) != count:
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE", "число точек ускорений не совпадает с числом времён", 1
        )
    data.ensure_shapes()

    min_position = list(limits["min_position"])
    max_position = list(limits["max_position"])
    max_velocity = list(limits["max_velocity"])
    max_acceleration = list(limits["max_acceleration"])
    max_jerk = list(limits["max_jerk"])
    tolerance = 1e-6

    previous_time: Optional[float] = None
    for index in range(count):
        line = data.source_lines[index] if index < len(data.source_lines) else index + 1
        time_value = float(data.times[index])
        if not math.isfinite(time_value):
            raise TrajectoryValidationError(
                "INVALID_STRUCTURE", "время точки содержит нечисловое значение", line
            )
        if time_value < 0.0:
            raise TrajectoryValidationError(
                "INVALID_STRUCTURE", f"отрицательное время точки {time_value!r} с", line
            )
        if previous_time is not None:
            if time_value == previous_time:
                raise TrajectoryValidationError(
                    "INVALID_STRUCTURE",
                    f"дублирование времени: две точки имеют одинаковое время {time_value!r} с",
                    line,
                )
            if time_value < previous_time:
                raise TrajectoryValidationError(
                    "INVALID_STRUCTURE",
                    f"время точки {time_value!r} с меньше предыдущего {previous_time!r} с",
                    line,
                )
        previous_time = time_value
        positions = list(data.positions[index])
        if len(positions) != 7:
            raise TrajectoryValidationError(
                "INVALID_STRUCTURE",
                f"точка содержит {len(positions)} положений вместо семи",
                line,
            )
        if not all(math.isfinite(float(value)) for value in positions):
            raise TrajectoryValidationError(
                "INVALID_STRUCTURE", "положения точки содержат нечисловое значение", line
            )
        for joint_index, name in enumerate(JOINT_NAMES):
            value = float(positions[joint_index])
            if value < min_position[joint_index] - tolerance or value > max_position[joint_index] + tolerance:
                raise TrajectoryValidationError(
                    "LIMIT_VIOLATION",
                    f"положение {name}={value:.6f} рад вне допустимого диапазона "
                    f"[{min_position[joint_index]:.6f}; {max_position[joint_index]:.6f}]",
                    line,
                )
        if data.has_velocities:
            velocities = list(data.velocities[index])
            if len(velocities) != 7 or not all(math.isfinite(float(v)) for v in velocities):
                raise TrajectoryValidationError(
                    "INVALID_STRUCTURE", "скорости точки содержат нечисловое значение", line
                )
            for joint_index, name in enumerate(JOINT_NAMES):
                value = abs(float(velocities[joint_index]))
                if value > max_velocity[joint_index] + tolerance:
                    raise TrajectoryValidationError(
                        "LIMIT_VIOLATION",
                        f"скорость {name}={value:.6f} рад/с превышает предел "
                        f"{max_velocity[joint_index]:.6f} рад/с",
                        line,
                    )
        if data.has_accelerations:
            accelerations = list(data.accelerations[index])
            if len(accelerations) != 7 or not all(math.isfinite(float(a)) for a in accelerations):
                raise TrajectoryValidationError(
                    "INVALID_STRUCTURE", "ускорения точки содержат нечисловое значение", line
                )
            for joint_index, name in enumerate(JOINT_NAMES):
                value = abs(float(accelerations[joint_index]))
                if value > max_acceleration[joint_index] + 1e-4:
                    raise TrajectoryValidationError(
                        "LIMIT_VIOLATION",
                        f"ускорение {name}={value:.6f} рад/с^2 превышает предел "
                        f"{max_acceleration[joint_index]:.6f} рад/с^2",
                        line,
                    )

    if data.has_velocities:
        for index in range(count - 1):
            line = data.source_lines[index + 1] if index + 1 < len(data.source_lines) else index + 2
            dt = float(data.times[index + 1] - data.times[index])
            if dt <= 0.0:
                continue
            for joint_index, name in enumerate(JOINT_NAMES):
                delta = float(data.positions[index + 1][joint_index] - data.positions[index][joint_index])
                average_position_velocity = delta / dt
                v0 = float(data.velocities[index][joint_index])
                v1 = float(data.velocities[index + 1][joint_index])
                average_velocity = 0.5 * (v0 + v1)
                scale = max(abs(average_position_velocity), abs(v0), abs(v1), 0.05)
                if abs(average_position_velocity - average_velocity) > max(0.02, 0.35 * scale):
                    raise TrajectoryValidationError(
                        "INCONSISTENT_DYNAMICS",
                        f"скорости {name} не согласованы с положениями на участке: "
                        f"средняя скорость по положениям {average_position_velocity:.6f} рад/с, "
                        f"по трапеции скоростей {average_velocity:.6f} рад/с",
                        line,
                    )
                if data.has_accelerations:
                    a0 = float(data.accelerations[index][joint_index])
                    a1 = float(data.accelerations[index + 1][joint_index])
                    average_acceleration = (v1 - v0) / dt
                    trapezoid_acceleration = 0.5 * (a0 + a1)
                    acceleration_scale = max(
                        abs(average_acceleration), abs(a0), abs(a1), 0.2
                    )
                    if abs(average_acceleration - trapezoid_acceleration) > max(
                        0.05, 0.4 * acceleration_scale
                    ):
                        raise TrajectoryValidationError(
                            "INCONSISTENT_DYNAMICS",
                            f"ускорения {name} не согласованы со скоростями на участке: "
                            f"по скоростям {average_acceleration:.6f} рад/с^2, "
                            f"по трапеции ускорений {trapezoid_acceleration:.6f} рад/с^2",
                            line,
                        )
    if data.has_velocities and data.has_accelerations:
        for joint_index, name in enumerate(JOINT_NAMES):
            if max_jerk[joint_index] <= 0.0:
                continue
            for index in range(len(data.times) - 1):
                dt = float(data.times[index + 1] - data.times[index])
                if dt <= 1e-6:
                    continue
                jerk = abs(
                    float(data.accelerations[index + 1][joint_index] - data.accelerations[index][joint_index])
                ) / dt
                if jerk > max_jerk[joint_index] * 1.5 + 1.0:
                    line = data.source_lines[index + 1] if index + 1 < len(data.source_lines) else index + 2
                    raise TrajectoryValidationError(
                        "LIMIT_VIOLATION",
                        f"рывок {name} по соседним точкам {jerk:.3f} рад/с^3 превышает "
                        f"допустимый предел {max_jerk[joint_index]:.3f} рад/с^3",
                        line,
                    )
    if len(data.times) < 2:
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE", "траектория должна содержать минимум две точки", 1
        )


def duration_from_seconds(seconds: float) -> Duration:
    """Преобразует секунды в builtin_interfaces/Duration без потери знака."""
    value = max(0.0, float(seconds))
    sec = int(math.floor(value))
    nanosec = int(round((value - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    return Duration(sec=sec, nanosec=nanosec)


def point_time_seconds(point: JointTrajectoryPoint) -> float:
    """Возвращает время точки trajectory_msgs/JointTrajectoryPoint в секундах."""
    return float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9


def to_robot_trajectory(data: TrajectoryData) -> RobotTrajectory:
    """Строит moveit_msgs/RobotTrajectory в каноническом порядке joint1…joint7."""
    data.ensure_shapes()
    trajectory = RobotTrajectory()
    joint_trajectory = trajectory.joint_trajectory
    joint_trajectory.joint_names = list(JOINT_NAMES)
    for index, time_value in enumerate(data.times):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in data.positions[index]]
        point.velocities = [float(v) for v in data.velocities[index]]
        point.accelerations = [float(v) for v in data.accelerations[index]]
        point.time_from_start = duration_from_seconds(float(time_value))
        joint_trajectory.points.append(point)
    return trajectory


def from_robot_trajectory(trajectory: RobotTrajectory) -> TrajectoryData:
    """Извлекает точки из RobotTrajectory с переупорядочиванием по joint1…joint7."""
    joint_trajectory: JointTrajectory = trajectory.joint_trajectory
    names = [str(name) for name in joint_trajectory.joint_names]
    if not names:
        names = list(JOINT_NAMES)
    if len(names) != 7 or set(names) != set(JOINT_NAMES):
        raise TrajectoryValidationError(
            "INVALID_STRUCTURE",
            f"траектория содержит неполный или неизвестный список суставов: {names}",
            1,
        )
    index = {name: position for position, name in enumerate(names)}
    times: list[float] = []
    positions: list[list[float]] = []
    velocities: list[list[float]] = []
    accelerations: list[list[float]] = []
    for point_index, point in enumerate(joint_trajectory.points):
        line = point_index + 1
        raw_positions = list(point.positions)
        if len(raw_positions) != 7:
            raise TrajectoryValidationError(
                "INVALID_STRUCTURE",
                f"точка содержит {len(raw_positions)} положений вместо семи",
                line,
            )
        ordered_positions = [float(raw_positions[index[name]]) for name in JOINT_NAMES]
        raw_velocities = list(point.velocities)
        ordered_velocities = (
            [float(raw_velocities[index[name]]) for name in JOINT_NAMES]
            if len(raw_velocities) == 7
            else [0.0] * 7
        )
        raw_accelerations = list(point.accelerations)
        ordered_accelerations = (
            [float(raw_accelerations[index[name]]) for name in JOINT_NAMES]
            if len(raw_accelerations) == 7
            else [0.0] * 7
        )
        times.append(point_time_seconds(point))
        positions.append(ordered_positions)
        velocities.append(ordered_velocities)
        accelerations.append(ordered_accelerations)
    data = TrajectoryData(
        times=times,
        positions=positions,
        velocities=velocities,
        accelerations=accelerations,
        has_velocities=True,
        has_accelerations=True,
        source_lines=[index + 1 for index in range(len(times))],
    )
    data.ensure_shapes()
    return data


def record_to_data(record) -> TrajectoryData:
    """Восстанавливает точные точки из сообщения TrajectoryRecord."""
    waypoints = list(getattr(record, "waypoints", []))
    times: list[float] = []
    positions: list[list[float]] = []
    velocities: list[list[float]] = []
    accelerations: list[list[float]] = []
    if waypoints:
        for waypoint in waypoints:
            times.append(float(waypoint.time_from_start))
            positions.append([float(v) for v in waypoint.positions])
            velocities.append([float(v) for v in waypoint.velocities])
            accelerations.append([float(v) for v in waypoint.accelerations])
    else:
        data = from_robot_trajectory(record.trajectory)
        return data
    data = TrajectoryData(
        times=times,
        positions=positions,
        velocities=velocities,
        accelerations=accelerations,
        has_velocities=bool(getattr(record, "has_velocities", False)),
        has_accelerations=bool(getattr(record, "has_accelerations", False)),
        source_lines=[index + 1 for index in range(len(times))],
    )
    data.ensure_shapes()
    return data


def export_csv(data: TrajectoryData) -> str:
    """Экспортирует время и положения в CSV с точным обратимым форматом чисел."""
    data.ensure_shapes()
    lines = ["time_from_start," + ",".join(JOINT_NAMES)]
    for index, time_value in enumerate(data.times):
        cells = [repr(float(time_value))]
        cells.extend(repr(float(value)) for value in data.positions[index])
        lines.append(",".join(cells))
    return "\n".join(lines) + "\n"


def export_json(data: TrajectoryData, trajectory_id: str = "") -> str:
    """Экспортирует траекторию в JSON с точными временами, положениями и производными."""
    data.ensure_shapes()
    points = []
    for index, time_value in enumerate(data.times):
        point = {
            "time_from_start": float(time_value),
            "positions": [float(v) for v in data.positions[index]],
        }
        if data.has_velocities:
            point["velocities"] = [float(v) for v in data.velocities[index]]
        if data.has_accelerations:
            point["accelerations"] = [float(v) for v in data.accelerations[index]]
        points.append(point)
    payload = {
        "schema": "iiwa-trajectory-v1",
        "id": str(trajectory_id),
        "joint_order": list(JOINT_ORDER),
        "units": dict(UNITS),
        "points": points,
    }
    return json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
