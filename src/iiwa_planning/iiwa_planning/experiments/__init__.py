"""Воспроизводимые эксперименты планирования и кинематический анализ.

Пакет объединяет контракты, подготовку вариантов, локальное хранилище,
анализ и статистику. Модули не публикуют команды приводу и не изменяют
живую сцену: движение в экспериментах не исполняется.
"""

from .contracts import (
    SCHEMA_VERSION,
    Case,
    ExperimentError,
    ExperimentRequest,
    Outcome,
    PreparedPlan,
    RunRecord,
    StageStatus,
    Variant,
    canonical_json,
    sha256_value,
)

__all__ = [
    "SCHEMA_VERSION",
    "Case",
    "ExperimentError",
    "ExperimentRequest",
    "Outcome",
    "PreparedPlan",
    "RunRecord",
    "StageStatus",
    "Variant",
    "canonical_json",
    "sha256_value",
]
