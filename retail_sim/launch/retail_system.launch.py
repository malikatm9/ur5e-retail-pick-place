"""Whole system in one command: Gazebo + MoveIt + camera, planning scene,
perception and the order manager.

    ros2 launch retail_sim retail_system.launch.py
    ros2 topic pub --once /order retail_interfaces/msg/Order \
        "{order_id: 'demo', items: ['cereal_box', 'pill_vial']}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("retail_sim")
    software_gl = LaunchConfiguration("software_gl")
    perception_python = LaunchConfiguration("perception_python")
    start_delay = LaunchConfiguration("start_delay")

    args = [
        DeclareLaunchArgument(
            "software_gl", default_value="true",
            description="Force llvmpipe OpenGL (WSL2: the d3d12 driver crashes the Gazebo GUI)"),
        DeclareLaunchArgument(
            "perception_python",
            default_value=os.path.expanduser("~/venvs/perception/bin/python"),
            description="Python interpreter that has torch + cv2 for item_locator"),
        DeclareLaunchArgument(
            "start_delay", default_value="15.0",
            description="Seconds to wait for Gazebo/MoveIt before starting the task nodes"),
        DeclareLaunchArgument("attempts", default_value="6"),
        DeclareLaunchArgument("gazebo_gui", default_value="true"),
        DeclareLaunchArgument("use_perception", default_value="true"),
    ]

    gl_env = [
        SetEnvironmentVariable("GALLIUM_DRIVER", "llvmpipe", condition=IfCondition(software_gl)),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1", condition=IfCondition(software_gl)),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "retail_bringup.launch.py")),
        launch_arguments={"gazebo_gui": LaunchConfiguration("gazebo_gui")}.items(),
    )

    # Adds shelf + items to the MoveIt planning scene (waits for move_group, then exits).
    scene_setup = Node(
        package="retail_planning", executable="scene_setup",
        parameters=[{"use_sim_time": True}], output="screen")

    # Runs in the perception venv (torch), so started as a plain process.
    item_locator = ExecuteProcess(
        cmd=[perception_python, "-m", "retail_perception.item_locator"],
        name="item_locator", output="screen")

    order_manager = Node(
        package="retail_orchestrator", executable="order_manager",
        parameters=[{
            "attempts": LaunchConfiguration("attempts"),
            "use_perception": LaunchConfiguration("use_perception"),
        }],
        output="screen")

    task_nodes = TimerAction(period=start_delay,
                             actions=[scene_setup, item_locator, order_manager])

    return LaunchDescription(args + gl_env + [bringup, task_nodes])
