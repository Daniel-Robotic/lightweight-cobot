"""Контрактные тесты суставных показателей и их сопоставления со старыми метриками."""

from __future__ import annotations

import math

import pytest

from iiwa_planning import planning_benchmarks as benchmarks
from iiwa_planning.experiments.metrics import JOINT_NAMES, joint_metrics


def _point(t, positions, velocities=None, accelerations=None):
    sec = int(math.floor(t))
    nanosec = int(round((t - sec) * 1e9))
    return {
        "time_from_start": {"sec": sec, "nanosec": nanosec},
        "positions": list(positions),
        "velocities": list(velocities) if velocities is not None else None,
        "accelerations": list(accelerations) if accelerations is not None else None,
    }


def test_joint_metrics_analytic_trajectory_all_seven_axes():
    points = []
    for t, position in ((0.0, 0.0), (0.3, 0.15), (2.0, 1.0)):
        q = [0.0] * 7
        v = [0.0] * 7
        a = [0.0] * 7
        q[0] = position
        v[0] = 0.5
        points.append(_point(t, q, v, a))
    metrics = joint_metrics(
        points,
        {
            "physical": {"max_velocity": [1.0] * 7, "max_acceleration": [2.0] * 7},
            "configured": {"max_velocity": [0.8] * 7, "max_acceleration": [1.0] * 7},
        },
    )
    assert metrics["length_rad"] == pytest.approx(1.0)
    assert metrics["direct_distance_rad"] == pytest.approx(1.0)
    assert metrics["direct_to_length"] == pytest.approx(1.0)
    assert metrics["integrals"]["I_v"] == pytest.approx(0.5)
    assert metrics["integrals"]["I_a"] == pytest.approx(0.0)
    assert metrics["integrals"]["I_j"] == pytest.approx(0.0)
    assert metrics["duration_s"] == pytest.approx(2.0)
    velocity = metrics["velocities"]
    assert velocity["available"] is True
    assert len(velocity["per_joint"]) == 7
    assert [item["joint"] for item in velocity["per_joint"]] == list(JOINT_NAMES)
    joint1 = velocity["per_joint"][0]
    assert joint1["rms"] == pytest.approx(0.5)
    assert joint1["peak_abs"] == pytest.approx(0.5)
    assert joint1["integral_abs"] == pytest.approx(1.0)
    assert joint1["integral_square"] == pytest.approx(0.5)
    assert joint1["usage_physical"]["peak"] == pytest.approx(0.5)
    assert joint1["usage_configured"]["peak"] == pytest.approx(0.5 / 0.8)
    assert velocity["global"]["rms_all_joints"] == pytest.approx(math.sqrt(0.5 / (7 * 2.0)))
    assert metrics["accelerations"]["global"]["peak_abs"] == pytest.approx(0.0)
    assert metrics["jerks"]["global"]["peak_abs"] == pytest.approx(0.0)
    assert metrics["integrals"]["I_v_per_s"] == pytest.approx(0.25)
    assert metrics["integrals"]["I_v_per_rad"] == pytest.approx(0.5)
    # Неподвижный путь: отношение D/L отсутствует с причиной.
    still = []
    for t in (0.0, 1.0):
        q = [0.2] * 7
        still.append(_point(t, q, [0.0] * 7, [0.0] * 7))
    still_metrics = joint_metrics(still)
    assert still_metrics["length_rad"] == pytest.approx(0.0)
    assert still_metrics["direct_to_length"] is None
    assert "нулевой путь" in still_metrics["geometry"]["direct_to_length_reason"]


def test_metrics_uneven_grid_jerk_weights_sign_changes_and_limits():
    times = (0.0, 1.0, 3.0)
    points = []
    accelerations = (0.0, 2.0, 0.0)
    velocities = (0.1, -0.1, 0.0001)
    for index, t in enumerate(times):
        q = [0.0] * 7
        v = [0.0] * 7
        a = [0.0] * 7
        q[0] = float(index) * 0.5
        v[0] = velocities[index]
        a[0] = accelerations[index]
        points.append(_point(t, q, v, a))
    metrics = joint_metrics(
        points,
        {"physical": {"max_jerk": [10.0] * 7}, "configured": {"max_jerk": [1.5] * 7}},
        {"sign_change_deadzone": 0.01},
    )
    jerk = metrics["jerks"]
    assert jerk["available"] is True
    assert jerk["kind"] == "interval"
    joint1 = jerk["per_joint"][0]
    # j1=(2-0)/1=2 duration 1; j2=(0-2)/2=-1 duration 2; sign change 1.
    assert joint1["peak_abs"] == pytest.approx(2.0)
    assert joint1["mean_abs"] == pytest.approx((2.0 * 1.0 + 1.0 * 2.0) / 3.0)
    assert joint1["rms"] == pytest.approx(math.sqrt((4.0 * 1.0 + 1.0 * 2.0) / 3.0))
    assert joint1["integral_abs"] == pytest.approx(4.0)
    assert joint1["integral_square"] == pytest.approx(6.0)
    assert joint1["sign_changes"] == 1
    assert metrics["integrals"]["I_j"] == pytest.approx(6.0)
    assert joint1["usage_physical"]["peak"] == pytest.approx(0.2)
    assert joint1["usage_configured"]["peak"] == pytest.approx(2.0 / 1.5)
    assert metrics["jerks"]["global"]["near_zero_time_fraction"] <= 1.0
    # Смена знака с зоной нечувствительности: 0.1, -0.1, 0.0001, -0.1, 0.1.
    sign_points = []
    signs = (0.1, -0.1, 0.0001, -0.1, 0.1)
    for index, value in enumerate(signs):
        q = [0.0] * 7
        v = [0.0] * 7
        v[0] = value
        sign_points.append(_point(float(index), q, v, [0.0] * 7))
    sign_metrics = joint_metrics(sign_points, settings={"sign_change_deadzone": 0.01})
    assert sign_metrics["velocities"]["per_joint"][0]["sign_changes"] == 2


def test_metrics_equal_time_labels_keep_geometry_and_hide_time_estimates():
    points = [
        _point(0.0, [0.0, 0, 0, 0, 0, 0, 0], [1.0, 0, 0, 0, 0, 0, 0], [0.0] * 7),
        _point(0.0, [0.5, 0, 0, 0, 0, 0, 0], [1.0, 0, 0, 0, 0, 0, 0], [0.0] * 7),
    ]
    metrics = joint_metrics(points)
    assert metrics["has_time"] is False
    assert metrics["duration_s"] is None
    assert metrics["length_rad"] == pytest.approx(0.5)
    assert metrics["integrals"]["I_v"] is None
    assert metrics["integrals"]["I_a"] is None
    assert "одинаков" in metrics["time_reason"]
    # Отсутствие производных не подменяется нулями.
    sparse = [_point(0.0, [0.0] * 7), _point(1.0, [0.5] + [0.0] * 6)]
    sparse_metrics = joint_metrics(sparse)
    assert sparse_metrics["velocities"]["available"] is False
    assert sparse_metrics["velocities"]["reason"]
    assert sparse_metrics["old_metrics"]["peak_velocity_rad_s"] is None


def test_seven_old_metrics_match_planning_benchmarks():
    from builtin_interfaces.msg import Duration
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    trajectory = RobotTrajectory()
    trajectory.joint_trajectory = JointTrajectory()
    trajectory.joint_trajectory.joint_names = [f"joint{i}" for i in range(1, 8)]
    times = (0.0, 0.5, 1.0, 1.25)
    for index, t in enumerate(times):
        point = JointTrajectoryPoint()
        positions = [0.1 * index] * 7
        velocities = [0.2 * index] * 7
        accelerations = [0.3 * index] * 7
        point.positions = positions
        point.velocities = velocities
        point.accelerations = accelerations
        point.time_from_start = Duration(
            sec=int(t), nanosec=int(round((t % 1) * 1e9))
        )
        trajectory.joint_trajectory.points.append(point)
    old = benchmarks.compute_trajectory_metrics(
        trajectory, planning_time_s=1.25, clearance_m=0.04
    )
    points = [
        _point(t, [0.1 * i] * 7, [0.2 * i] * 7, [0.3 * i] * 7)
        for i, t in enumerate(times)
    ]
    new = joint_metrics(
        points,
        settings={"planning_time_s": 1.25, "min_clearance_m": 0.04},
    )
    for key in (
        "planning_time_s",
        "length_rad",
        "duration_s",
        "peak_velocity_rad_s",
        "peak_acceleration_rad_s2",
        "peak_jerk_rad_s3",
        "min_clearance_m",
    ):
        assert new["old_metrics"][key] == pytest.approx(old[key], abs=1e-12)
