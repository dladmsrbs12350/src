"""
MPCC + ERP-42 통합 런치 파일.

토픽 흐름:
  [ERP-42 시뮬/하드웨어]
    /erp42_racing/feedback  →  MpccNode (v, delta, 안전 플래그)
    /odom                   →  MpccNode (X, Y, phi)
    /reference_path         →  MpccNode (경로)
    MpccNode                →  /erp42_racing/control_command

사용 예:
  # 시뮬레이션
  ros2 launch mpcc_ros2 mpcc_erp42.launch.py use_sim:=true

  # 실차
  ros2 launch mpcc_ros2 mpcc_erp42.launch.py use_sim:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_mpcc    = get_package_share_directory("mpcc_ros2")
    params_file = os.path.join(pkg_mpcc, "config", "mpcc_params.yaml")

    use_sim_arg = DeclareLaunchArgument(
        "use_sim", default_value="true",
        description="true = Gazebo simulation, false = real ERP-42 hardware")

    params_arg = DeclareLaunchArgument(
        "params_file", default_value=params_file,
        description="Path to MPCC parameter YAML")

    # ── MPCC node ───────────────────────────────────────────────────────────
    mpcc_node = Node(
        package="mpcc_ros2",
        executable="mpcc_node",
        name="mpcc_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
        remappings=[
            ("/odom",            "/odom"),
            ("/reference_path",  "/reference_path"),
            # ERP-42 native topics — no remapping needed
            ("/erp42_racing/feedback",         "/erp42_racing/feedback"),
            ("/erp42_racing/control_command",  "/erp42_racing/control_command"),
        ],
    )

    # ── ERP-42 Gazebo simulation (optional) ────────────────────────────────
    gazebo_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("use_sim")),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("erp42_racing_gazebo_sim"),
                        "launch", "gazebo_sim.launch.py"
                    ])
                )
            )
        ]
    )

    return LaunchDescription([
        use_sim_arg,
        params_arg,
        gazebo_launch,
        mpcc_node,
    ])
