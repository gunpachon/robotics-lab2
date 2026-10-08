import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    urdf_file = LaunchConfiguration("urdf_file").perform(context)
    xacro_file = os.path.join(get_package_share_directory("rrbot"), "urdf", "rrbot.urdf.xacro")
    with open(urdf_file, "w") as f:
        f.write(xacro.process_file(xacro_file).toxml())

    return [
        Node(
            package="lab02",
            executable="test_jacobians",
            output="screen",
            parameters=[{
                "urdf_file": urdf_file,
                "ee_frame": LaunchConfiguration("ee_frame").perform(context),
            }],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("urdf_file", default_value="/tmp/rrbot.urdf"),
        DeclareLaunchArgument("ee_frame", default_value="tool_link"),
        OpaqueFunction(function=_launch_setup),
    ])
