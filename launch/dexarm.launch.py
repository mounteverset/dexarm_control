from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def bringup(context):
    share = Path(get_package_share_directory("dexarm_control"))
    options = {
        key: LaunchConfiguration(key).perform(context)
        for key in ("port", "allow_motion", "motion_center")
    }
    description = xacro.process_file(
        str(share / "urdf/dexarm.urdf.xacro"), mappings=options
    ).toxml()
    controllers = ["joint_state_broadcaster"]
    if options["allow_motion"] == "true":
        controllers.append("joint_position_controller")
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            remappings=[("joint_states", "~/unused_joint_states")],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[str(share / "config/controllers.yaml")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[*controllers, "--controller-manager-timeout", "6"],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("allow_motion", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("motion_center", default_value="unset"),
        OpaqueFunction(function=bringup),
    ])
