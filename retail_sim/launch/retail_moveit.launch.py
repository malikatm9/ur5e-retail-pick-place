"""move_group + RViz for the UR5e with our gripper.

Same as ur_moveit_config/launch/ur_moveit.launch.py, but the SRDF comes from
retail_sim/config/ur5e_gripper.srdf.xacro (gripper group + collision pairs).
The URDF is taken from the /robot_description topic, as in the original.
Adapted from Universal Robots ur_moveit_config (BSD-3-Clause, Copyright (c) Universal Robots A/S).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    launch_rviz = LaunchConfiguration("launch_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")

    srdf = Path(get_package_share_directory("retail_sim")) / "config" / "ur5e_gripper.srdf.xacro"
    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        .robot_description_semantic(srdf, {"name": "ur"})
        .to_moveit_configs()
    )
    warehouse = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
    }

    wait_robot_description = Node(
        package="ur_robot_driver", executable="wait_for_robot_description", output="screen")

    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=[
            moveit_config.to_dict(),
            warehouse,
            {"use_sim_time": use_sim_time, "publish_robot_description_semantic": True},
        ],
    )

    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2_moveit", output="log",
        condition=IfCondition(launch_rviz),
        arguments=["-d", os.path.join(get_package_share_directory("ur_moveit_config"),
                                      "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            warehouse,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        wait_robot_description,
        RegisterEventHandler(OnProcessExit(target_action=wait_robot_description,
                                           on_exit=[move_group, rviz])),
    ])
