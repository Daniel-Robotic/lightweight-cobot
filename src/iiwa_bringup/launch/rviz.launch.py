"""Подключение RViz к публичному графу без запуска серверных узлов."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from iiwa_utils import setting_loader

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from supported.description import build_description
from supported.moveit_nodes import build_moveit_config
from supported.rviz_nodes import make_rviz_nodes


def _setup(context):
    settings = setting_loader.build_settings(settings_path=LaunchConfiguration("setting").perform(context))
    simulate = settings.runtime.mode == "simulation"
    urdf, limits, kinematics, _, _ = build_description(settings)
    config, _ = build_moveit_config(settings, urdf, simulate)
    return make_rviz_nodes(settings, config, limits, kinematics, simulate)


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("setting"), OpaqueFunction(function=_setup)])
