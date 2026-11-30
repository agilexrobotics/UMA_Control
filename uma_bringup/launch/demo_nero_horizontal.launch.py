"""Bring up upright Nero arms, IK teleoperation and UMA handle bridges.

The default profile keeps the user's existing ``nero_herizontal.yaml`` filename.
Only the right arm starts by default; use ``side:=left`` or ``side:=both`` to
select other routes. Installation orientation always comes from the profile.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from agx_arm_ctrl.robot_profile import format_arm_home_state, load_profile
from uma_bringup.bridge_launch import bridge_wrapper_name, recording_control_node


def generate_launch_description() -> LaunchDescription:
    profile_path = LaunchConfiguration("profile_path")

    def build(context):
        selected_side = LaunchConfiguration("side").perform(context)
        sides = ("left", "right") if selected_side == "both" else (selected_side,)
        backend = LaunchConfiguration("backend").perform(context)
        # ros2 launch may use system Python without Pinocchio. Parse hardware
        # settings here; the IK node validates the URDF and PSI frames in its
        # runtime Python environment (same boundary as demo_piper.launch.py).
        profile = load_profile(profile_path.perform(context), validate_robot=False)
        for side in sides:
            if profile.installation_pos_for(side) != "horizontal":
                raise ValueError(
                    f"Nero 正装入口要求 robot.installation_pos.{side} 为 horizontal"
                )
            home = format_arm_home_state(profile, side).split(",")
            effector = profile.effector_type_for(side) or "none"
            expected_channels = {"none": 7, "agx_gripper": 10}.get(effector)
            if expected_channels is not None and len(home) != expected_channels:
                raise ValueError(
                    f"robot.arm_home_state.{side} 需要 {expected_channels} 个通道，"
                    f"当前为 {len(home)}（末端类型 {effector}）"
                )

        actions = []
        for side in sides:
            actions.append(
                GroupAction(
                    scoped=True,
                    actions=[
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
                                "arm_type": "nero",
                                "can_port": LaunchConfiguration(f"{side}_arm_port"),
                                "installation_pos": profile.installation_pos_for(side),
                                "effector_type": profile.effector_type_for(side) or "none",
                                "firmware_version": profile.firmware_version,
                                "auto_enable": LaunchConfiguration("auto_enable"),
                                "speed_percent": LaunchConfiguration("speed_percent"),
                                "enable_timeout": LaunchConfiguration("enable_timeout"),
                                "pub_rate": LaunchConfiguration("pub_rate"),
                                "node_name": f"agx_arm_ctrl_{side}_node",
                                "topics_end": f"_{side}",
                                "log_level": LaunchConfiguration("log_level"),
                            }.items(),
                            condition=IfCondition(LaunchConfiguration("start_arm")),
                        ),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                PathJoinSubstitution(
                                    [
                                        FindPackageShare("agx_arm_ctrl"),
                                        "launch",
                                        "teleop_single_arm.launch.py",
                                    ]
                                )
                            ),
                            launch_arguments={
                                "side": side,
                                "node_name": f"teleop_{side}_arm_node",
                                "profile_path": profile_path,
                                "feedback_timeout_sec": LaunchConfiguration(
                                    "feedback_timeout_sec"
                                ),
                            }.items(),
                            condition=IfCondition(LaunchConfiguration("start_teleop")),
                        ),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                PathJoinSubstitution(
                                    [
                                        FindPackageShare("uma_bringup"),
                                        "launch",
                                        bridge_wrapper_name("nero", side, backend),
                                    ]
                                )
                            ),
                            launch_arguments={
                                "profile_path": profile_path,
                                "port_name": LaunchConfiguration(f"{side}_port_name"),
                                "gripper_width_min": LaunchConfiguration("gripper_width_min"),
                                "gripper_width_max": LaunchConfiguration("gripper_width_max"),
                                "pub_rate": LaunchConfiguration("pub_rate"),
                                "log_level": LaunchConfiguration("log_level"),
                            }.items(),
                        ),
                    ],
                )
            )
        return actions

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "side", default_value="right", choices=["left", "right", "both"],
                description="Arm/handle routes to start; unrelated to mounting.",
            ),
            DeclareLaunchArgument(
                "profile_path",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("uma_bringup"), "config", "nero_herizontal.yaml"]
                ),
                description="Upright Nero profile used by both IK and handle bridges.",
            ),
            DeclareLaunchArgument(
                "backend", default_value="cpp", choices=["cpp", "python"]
            ),
            DeclareLaunchArgument("left_arm_port", default_value="left_arm"),
            DeclareLaunchArgument("right_arm_port", default_value="right_arm"),
            DeclareLaunchArgument("left_port_name", default_value="left_uma"),
            DeclareLaunchArgument("right_port_name", default_value="right_uma"),
            DeclareLaunchArgument("gripper_width_min", default_value="0.00"),
            DeclareLaunchArgument("gripper_width_max", default_value="0.10"),
            DeclareLaunchArgument("pub_rate", default_value="200.0"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument(
                "speed_percent", default_value="30",
                description="Driver speed percentage; overrides the YAML speed example.",
            ),
            DeclareLaunchArgument(
                "auto_enable", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument("enable_timeout", default_value="5.0"),
            DeclareLaunchArgument("feedback_timeout_sec", default_value="1.0"),
            DeclareLaunchArgument(
                "start_arm", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "start_teleop", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "start_recording_control", default_value="true", choices=["true", "false"]
            ),
            # Shared by both handles when side=both; never start one per side.
            OpaqueFunction(function=build),
            recording_control_node(),
        ]
    )
