"""Launch lightweight VR -> OpenArmXCartesianController (250 Hz RT) pose mapper."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_selection", default_value="both"),
        DeclareLaunchArgument("base_frame", default_value="openarmx_body_link0"),
        DeclareLaunchArgument("control_rate", default_value="250.0"),
        DeclareLaunchArgument("input_timeout_s", default_value="0.20"),
        DeclareLaunchArgument("grip_threshold", default_value="0.5"),
        DeclareLaunchArgument("soft_start_s", default_value="0.30"),
        DeclareLaunchArgument("vr_jump_guard_enable", default_value="true"),
        DeclareLaunchArgument("max_vr_jump_pos_m", default_value="0.12"),
        DeclareLaunchArgument("max_vr_jump_rot_rad", default_value="0.60"),
        DeclareLaunchArgument("gripper_enable", default_value="true"),
        DeclareLaunchArgument("gripper_topic_suffix", default_value="gripper_controller/commands"),
        Node(
            package="openarmx_cartesian_vr_adapter",
            executable="vr_cartesian_rt_mapper",
            name="vr_cartesian_rt_mapper",
            output="screen",
            parameters=[{
                "arm_selection": LaunchConfiguration("arm_selection"),
                "base_frame": LaunchConfiguration("base_frame"),
                "control_rate": ParameterValue(LaunchConfiguration("control_rate"), value_type=float),
                "input_timeout_s": ParameterValue(LaunchConfiguration("input_timeout_s"), value_type=float),
                "grip_threshold": ParameterValue(LaunchConfiguration("grip_threshold"), value_type=float),
                "soft_start_s": ParameterValue(LaunchConfiguration("soft_start_s"), value_type=float),
                "vr_jump_guard_enable": ParameterValue(LaunchConfiguration("vr_jump_guard_enable"), value_type=bool),
                "max_vr_jump_pos_m": ParameterValue(LaunchConfiguration("max_vr_jump_pos_m"), value_type=float),
                "max_vr_jump_rot_rad": ParameterValue(LaunchConfiguration("max_vr_jump_rot_rad"), value_type=float),
                "gripper_enable": ParameterValue(LaunchConfiguration("gripper_enable"), value_type=bool),
                "gripper_topic_suffix": LaunchConfiguration("gripper_topic_suffix"),
            }],
        ),
    ])
