"""Місія: planner_node + mission_node з параметрами config/params.yaml.

Аргументи перекривають params.yaml, порожні — не змінюють його:
    ros2 launch uav_mission mission.launch.py tolerance:=0.1 run_name:=T5_tol010
Після посадки mission_node завершується, і launch зупиняє planner_node.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PLANNER_ARGS = {"algorithm": str, "safety_margin": float, "smoothing_iterations": int}
MISSION_ARGS = {"tolerance": float, "max_speed": float, "run_name": str, "scenario": str}


def collect(context, types):
    values = {}
    for name, cast in types.items():
        value = LaunchConfiguration(name).perform(context)
        if value != "":
            values[name] = cast(value)
    return values


def launch_setup(context):
    params = os.path.join(get_package_share_directory("uav_mission"), "config", "params.yaml")
    planner = Node(package="uav_mission", executable="planner_node", output="screen",
                   parameters=[params, collect(context, PLANNER_ARGS)])
    mission = Node(package="uav_mission", executable="mission_node", output="screen",
                   parameters=[params, collect(context, MISSION_ARGS)])
    return [planner, mission,
            RegisterEventHandler(OnProcessExit(target_action=mission,
                                               on_exit=[EmitEvent(event=Shutdown())]))]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value="")
         for name in {**PLANNER_ARGS, **MISSION_ARGS}]
        + [OpaqueFunction(function=launch_setup)])
