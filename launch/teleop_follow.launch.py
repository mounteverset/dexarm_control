"""Launch two namespaced DexArm ros2_control drivers with live iterative joint-space teleop."""

import os
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_positions(raw: str, name: str):
    parts = raw.split()
    if len(parts) != 3:
        raise RuntimeError(f"{name} must contain exactly 3 space-separated floats, got '{raw}'")
    return [str(float(v)) for v in parts]


def _arm_nodes(
    *,
    share: Path,
    arm_namespace: str,
    frame_prefix: str,
    use_fake_hardware: bool,
    port: str,
    allow_motion: bool,
    motion_mode: str,
    release_steppers: bool,
    initial_positions: list[str],
    spawn_position_controller: bool,
):
    mappings = {
        "use_fake_hardware": "true" if use_fake_hardware else "false",
        "port": port,
        "allow_motion": "true" if allow_motion else "false",
        "motion_mode": motion_mode,
        "release_steppers": "true" if release_steppers else "false",
        "initial_bases": initial_positions[0],
        "initial_b_rot_in_1": initial_positions[1],
        "initial_join_in_2": initial_positions[2],
    }
    description = xacro.process_file(
        str(share / "urdf/dexarm_calibrated.urdf.xacro"), mappings=mappings
    ).toxml()

    controllers = ["joint_state_broadcaster"]
    if spawn_position_controller:
        controllers.append("joint_position_controller")

    cm_name = f"{arm_namespace}/controller_manager"
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=arm_namespace,
            parameters=[{
                "robot_description": description,
                "frame_prefix": frame_prefix,
            }],
            # Keep TF isolated per arm (no shared /tf or /tf_static).
            remappings=[
                ("joint_states", "~/unused_joint_states"),
                ("/tf", "tf"),
                ("/tf_static", "tf_static"),
            ],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace=arm_namespace,
            parameters=[str(share / "config/teleop_controllers.yaml")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=arm_namespace,
            arguments=[
                *controllers,
                "--controller-manager", cm_name,
                "--controller-manager-timeout", "10",
            ],
            output="screen",
        ),
    ]


def bringup(context):
    share = Path(get_package_share_directory("dexarm_control"))
    hardware = LaunchConfiguration("hardware").perform(context)
    use_fake = hardware == "mock"
    leader_port = LaunchConfiguration("leader_port").perform(context)
    follower_port = LaunchConfiguration("follower_port").perform(context)
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    ns_prefix = f"/{namespace}" if namespace else ""
    motion_mode = LaunchConfiguration("motion_mode").perform(context)
    release_leader = LaunchConfiguration("release_leader").perform(context) == "true"
    enable_motion = LaunchConfiguration("enable_motion").perform(context) == "true"

    if not use_fake:
        if not leader_port or not follower_port:
            raise RuntimeError(
                "Specify both leader_port and follower_port when hardware:=real"
            )
        if os.path.realpath(leader_port) == os.path.realpath(follower_port):
            raise RuntimeError(
                "leader_port and follower_port must resolve to distinct serial devices"
            )

    leader_init = _parse_positions(
        LaunchConfiguration("leader_initial_positions").perform(context),
        "leader_initial_positions",
    )
    follower_init = _parse_positions(
        LaunchConfiguration("follower_initial_positions").perform(context),
        "follower_initial_positions",
    )

    leader_ns = f"{ns_prefix}/leader"
    follower_ns = f"{ns_prefix}/follower"

    nodes = []
    # Leader is always read-only on real hardware; mock mode exposes position command for tests.
    nodes.extend(_arm_nodes(
        share=share,
        arm_namespace=leader_ns,
        frame_prefix="leader/",
        use_fake_hardware=use_fake,
        port=leader_port if not use_fake else "/dev/null",
        allow_motion=False,
        motion_mode="m894",
        release_steppers=(not use_fake) and release_leader,
        initial_positions=leader_init,
        spawn_position_controller=use_fake,
    ))
    # Follower never releases steppers; streams targets via DexArmSystem (g1 or m894).
    nodes.extend(_arm_nodes(
        share=share,
        arm_namespace=follower_ns,
        frame_prefix="follower/",
        use_fake_hardware=use_fake,
        port=follower_port if not use_fake else "/dev/null",
        allow_motion=enable_motion,
        motion_mode=motion_mode,
        release_steppers=False,
        initial_positions=follower_init,
        spawn_position_controller=enable_motion or use_fake,
    ))

    teleop = Node(
        package="dexarm_control",
        executable="teleop_follow",
        namespace=ns_prefix,
        parameters=[{
            "enable_motion": enable_motion,
            "align_max_velocity": float(
                LaunchConfiguration("align_max_velocity").perform(context)
            ),
            "track_max_velocity": float(
                LaunchConfiguration("track_max_velocity").perform(context)
            ),
            "max_acceleration": float(
                LaunchConfiguration("max_acceleration").perform(context)
            ),
            "max_lead": float(LaunchConfiguration("max_lead").perform(context)),
            "leader_timeout_sec": float(
                LaunchConfiguration("leader_timeout_sec").perform(context)
            ),
        }],
        output="screen",
    )
    nodes.append(RegisterEventHandler(OnProcessExit(
        target_action=teleop,
        on_exit=[EmitEvent(event=Shutdown(reason="teleop_follow node exited"))],
    )))
    nodes.append(teleop)
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("leader_port", default_value="", description="Leader serial device"),
        DeclareLaunchArgument(
            "follower_port", default_value="", description="Follower serial device"
        ),
        DeclareLaunchArgument("namespace", default_value="dexarm_pair"),
        DeclareLaunchArgument("hardware", default_value="real", choices=["real", "mock"]),
        DeclareLaunchArgument("motion_mode", default_value="g1", choices=["g1", "m894"]),
        DeclareLaunchArgument("release_leader", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_motion", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("align_max_velocity", default_value="0.6"),
        DeclareLaunchArgument("track_max_velocity", default_value="1.2"),
        DeclareLaunchArgument("max_acceleration", default_value="2.5"),
        DeclareLaunchArgument("max_lead", default_value="0.35"),
        DeclareLaunchArgument("leader_timeout_sec", default_value="0.5"),
        DeclareLaunchArgument("leader_initial_positions", default_value="0.0 0.58 0.51"),
        DeclareLaunchArgument("follower_initial_positions", default_value="0.0 0.58 0.51"),
        OpaqueFunction(function=bringup),
    ])
