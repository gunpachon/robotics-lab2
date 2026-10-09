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

    # Generate URDF XML from Xacro
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()

    # Write URDF XML to file
    with open(urdf_file, "w") as f:
        f.write(robot_desc)

    return [
        # 1. Robot State Publisher (publishes TFs based on /joint_states and robot_description)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc}],
        ),
        # 2. Test IK Node (computes IK and publishes /joint_states & /target_marker)
        Node(
            package="lab02",
            executable="test_ik",
            output="screen",
            parameters=[{
                "urdf_file": urdf_file,
                "ee_frame": LaunchConfiguration("ee_frame").perform(context),
            }],
        ),
        # 3. RViz2 (GUI Visualization)
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("urdf_file", default_value="/tmp/rrbot.urdf"),
        DeclareLaunchArgument("ee_frame", default_value="tool_link"),
        OpaqueFunction(function=_launch_setup),
    ])
