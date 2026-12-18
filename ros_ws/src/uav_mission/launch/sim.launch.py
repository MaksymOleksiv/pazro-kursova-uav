"""Симуляція курсового проєкту: Gazebo (світ course_maze) + Iris з LiDAR + ArduPilot SITL + SLAM.

Повторює ardupilot_gz_bringup/iris_maze.launch.py, але бере власний світ, у якому
вміщуються маршрути методички (див. README, розділ «Світ симуляції»).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_mission = get_package_share_directory("uav_mission")
    world = os.path.join(pkg_mission, "worlds", "course_maze.sdf")

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, "launch", "robots", "iris_lidar.launch.py")),
    )
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-v4 -s -r {world}"}.items(),
    )
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-v4 -g"}.items(),
        condition=IfCondition(LaunchConfiguration("gui")),
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_mission, "launch", "slam.launch.py")),
        condition=IfCondition(LaunchConfiguration("slam")),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(pkg_mission, "config", "mission.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Вікно Gazebo"),
        DeclareLaunchArgument("slam", default_value="true", description="Запустити slam_toolbox"),
        DeclareLaunchArgument("rviz", default_value="false", description="Відкрити RViz"),
        gz_server,
        gz_gui,
        robot,
        slam,
        rviz,
    ])
