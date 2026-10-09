import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOTS = {
    "rrbot": ("rrbot", "urdf/rrbot.urdf.xacro", "tool_link", "config/rrbot.rviz"),
    "panda": ("franka_gazebo", "urdf/panda_arm.urdf.xacro", "panda_link7", "config/panda.rviz"),
}

def _launch_setup(context):
    robot = LaunchConfiguration("robot").perform(context)
    package, xacro_path, default_ee_frame, rviz_path = ROBOTS[robot]
    share = get_package_share_directory(package)

    urdf_file = LaunchConfiguration("urdf_file").perform(context) or f"/tmp/{robot}.urdf"
    ee_frame = LaunchConfiguration("ee_frame").perform(context) or default_ee_frame
    robot_description = xacro.process_file(os.path.join(share, xacro_path)).toxml()
    with open(urdf_file, "w") as f:
        f.write(robot_description)

    rviz_config = os.path.join(share, rviz_path)
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            remappings=[("joint_states", "ik_joint_states")],
        ),
        Node(
            package="lab02",
            executable="test_ik",
            output="screen",
            parameters=[{
                "urdf_file": urdf_file,
                "ee_frame": ee_frame,
                "lambda": float(LaunchConfiguration("lambda").perform(context)),
                "use_damping": LaunchConfiguration("use_damping").perform(context) == "true",
                "damping": float(LaunchConfiguration("damping").perform(context)),
                "csv_file": LaunchConfiguration("csv_file").perform(context),
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config] if os.path.exists(rviz_config) else [],
        ),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="rrbot", choices=list(ROBOTS)),
        DeclareLaunchArgument("urdf_file", default_value=""),
        DeclareLaunchArgument("ee_frame", default_value=""),
        DeclareLaunchArgument("lambda", default_value="0.1"),
        DeclareLaunchArgument("use_damping", default_value="true"),
        DeclareLaunchArgument("damping", default_value="0.01"),
        DeclareLaunchArgument("csv_file", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
