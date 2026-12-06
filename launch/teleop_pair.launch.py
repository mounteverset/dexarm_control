from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    node = Node(
        package="dexarm_control",
        executable="teleop_pair",
        namespace=LaunchConfiguration("namespace"),
        parameters=[{
            "leader_port": ParameterValue(LaunchConfiguration("leader_port"), value_type=str),
            "follower_port": ParameterValue(LaunchConfiguration("follower_port"), value_type=str),
            "enable_motion": ParameterValue(LaunchConfiguration("enable_motion"), value_type=bool),
            "release_leader": ParameterValue(
                LaunchConfiguration("release_leader"), value_type=bool
            ),
        }],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("leader_port", description="Leader serial device"),
        DeclareLaunchArgument("follower_port", description="Follower serial device"),
        DeclareLaunchArgument("namespace", default_value="dexarm_pair"),
        DeclareLaunchArgument("enable_motion", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("release_leader", default_value="false", choices=["false", "true"]),
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason="DexArm pair node exited"))],
        )),
        node,
    ])
