import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("mpcc_ros2")
    default_params = os.path.join(pkg_dir, "config", "mpcc_params.yaml")

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Path to MPCC parameter YAML file",
    )

    mpcc_node = Node(
        package="mpcc_ros2",
        executable="mpcc_node",
        name="mpcc_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
        remappings=[
            ("/odom",           "/odom"),
            ("/reference_path", "/reference_path"),
            ("/cmd_vel",        "/cmd_vel"),
        ],
    )

    return LaunchDescription([params_arg, mpcc_node])
