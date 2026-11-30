from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from agx_arm_ctrl.robot_profile import load_profile
from uma_bringup.bridge_launch import bridge_wrapper_name, recording_control_node


def resolve_driver_settings(profile_path: str, side: str):
    """Resolve profile values passed to the example arm driver."""
    profile = load_profile(str(Path(profile_path)), validate_robot=False)
    return (
        profile.installation_pos_for(side),
        profile.effector_type_for(side) or "none",
        profile.firmware_version,
    )


def generate_launch_description() -> LaunchDescription:
    arm_type = LaunchConfiguration("arm_type")
    arm_port = LaunchConfiguration("arm_port")
    port_name = LaunchConfiguration("port_name")
    gripper_width_min = LaunchConfiguration("gripper_width_min")
    gripper_width_max = LaunchConfiguration("gripper_width_max")
    pub_rate = LaunchConfiguration("pub_rate")
    log_level = LaunchConfiguration("log_level")
    profile_path = LaunchConfiguration("profile_path")
    side = LaunchConfiguration("side")
    backend = LaunchConfiguration("backend")
    start_arm = LaunchConfiguration("start_arm")
    start_teleop = LaunchConfiguration("start_teleop")
    start_rviz = LaunchConfiguration("start_rviz")
    rvizconfig = LaunchConfiguration("rvizconfig")

    def build(context):
        side_val = side.perform(context)
        backend_val = backend.perform(context)
        installation_pos, effector_type, firmware_version = resolve_driver_settings(
            profile_path.perform(context), side_val
        )
        wrapper = bridge_wrapper_name("piper", side_val, backend_val)
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("agx_arm_ctrl"),
                            "launch",
                            "start_single_agx_arm.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "can_port": arm_port,
                    "arm_type": arm_type,
                    "effector_type": effector_type,
                    "installation_pos": installation_pos,
                    "firmware_version": firmware_version,
                    "topics_end": f"_{side_val}",
                    "node_name": f"agx_arm_ctrl_{side_val}_node",
                    "log_level": log_level,
                }.items(),
                condition=IfCondition(start_arm),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("agx_arm_ctrl"),
                            "launch",
                            f"teleop_{side_val}_arm.launch.py",
                        ]
                    )
                ),
                launch_arguments={"profile_path": profile_path}.items(),
                condition=IfCondition(start_teleop),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("uma_bringup"), "launch", wrapper]
                    )
                ),
                launch_arguments={
                    "port_name": port_name,
                    "profile_path": profile_path,
                    "gripper_width_min": gripper_width_min,
                    "gripper_width_max": gripper_width_max,
                    "pub_rate": pub_rate,
                    "log_level": log_level,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("uma_description"), "launch", "display.launch.py"]
                    )
                ),
                launch_arguments={
                    "arm_type": arm_type,
                    # Show the arm-only URDF used by the bundled IK profiles.
                    # Piper X has no bundled end-effector Xacro wrapper.
                    "effector_type": "none",
                    "follow": "true",
                    "feedback_topic": f"/feedback/joint_states_{side_val}",
                    "control": "false",
                    "gui": "false",
                    "rvizconfig": rvizconfig,
                }.items(),
                condition=IfCondition(start_rviz),
            ),
            Node(
                package="agx_arm_ctrl",
                executable="safety_visualization",
                name=f"piper_safety_visualization_{side_val}",
                prefix="python3",
                parameters=[{
                    "profile_path": profile_path,
                    "side": side_val,
                    "feedback_topic": f"/feedback/joint_states_{side_val}",
                }],
                condition=IfCondition(start_rviz),
                output="screen",
            ),
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_type",
                default_value="piper",
                choices=["piper", "piper_x", "piper_l", "piper_h"],
                description="Single-arm model; selects the driver and default profile.",
            ),
            DeclareLaunchArgument(
                "arm_port",
                default_value="right_arm",
                description="SocketCAN interface of the Piper arm.",
            ),
            DeclareLaunchArgument(
                "port_name",
                default_value="right_uma",
                description="SocketCAN interface of the handle.",
            ),
            DeclareLaunchArgument(
                "side",
                default_value="right",
                choices=["left", "right"],
                description="Arm/handle side.",
            ),
            DeclareLaunchArgument(
                "backend",
                default_value="cpp",
                choices=["cpp", "python"],
                description="Handle bridge backend.",
            ),
            DeclareLaunchArgument("gripper_width_min", default_value="0.00"),
            DeclareLaunchArgument("gripper_width_max", default_value="0.10"),
            DeclareLaunchArgument("pub_rate", default_value="200.0"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument(
                "profile_path",
                default_value=[
                    FindPackageShare("uma_bringup"),
                    "/config/",
                    arm_type,
                    "_profile.yaml",
                ],
            ),
            DeclareLaunchArgument("start_arm", default_value="true"),
            DeclareLaunchArgument("start_teleop", default_value="true"),
            DeclareLaunchArgument(
                "start_rviz",
                default_value="true",
                choices=["true", "false"],
                description="Show the selected Piper model following live arm feedback.",
            ),
            DeclareLaunchArgument(
                "rvizconfig",
                default_value="",
                description="RViz config path; empty uses the uma_description default.",
            ),
            DeclareLaunchArgument(
                "start_recording_control", default_value="true", choices=["true", "false"]
            ),
            recording_control_node(),
            OpaqueFunction(function=build),
        ]
    )
