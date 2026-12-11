import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    retail_share = get_package_share_directory("retail_sim")
    ur_sim_share = get_package_share_directory("ur_simulation_gz")

    world_file = os.path.join(retail_share, "worlds", "retail_shelf.sdf")
    description_file = os.path.join(retail_share, "urdf", "ur5e_gripper.urdf.xacro")
    controllers_file = os.path.join(retail_share, "config", "ur5e_gripper_controllers.yaml")

    # Gazebo + UR5e with our gripper + ros2_control, in our shelf world (no RViz here)
    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ur_sim_share, "launch", "ur_sim_control.launch.py")
        ),
        launch_arguments={
            "ur_type": "ur5e",
            "world_file": world_file,
            "description_file": description_file,
            "controllers_file": controllers_file,
            "launch_rviz": "false",
            "gazebo_gui": LaunchConfiguration("gazebo_gui"),
        }.items(),
    )


    # MoveIt planning with the gripper-aware SRDF, simulation clock, RViz
    ur_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(retail_share, "launch", "retail_moveit.launch.py")
        ),
        launch_arguments={"use_sim_time": "true", "launch_rviz": "true"}.items(),
    )

    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        arguments=[
            "/shelf_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/shelf_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/shelf_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            # Gripper command (ROS -> Gazebo JointPositionController on both fingers)
            "/gripper/command@std_msgs/msg/Float64]gz.msgs.Double",
        ],
        output="screen",
    )

    gui_arg = DeclareLaunchArgument(
        "gazebo_gui", default_value="true",
        description="Gazebo GUI; false runs the server only (much faster under software GL)")

    return LaunchDescription([gui_arg, ur_control, ur_moveit, camera_bridge])
