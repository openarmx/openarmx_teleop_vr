from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm_selection', default_value='both'),
        DeclareLaunchArgument('base_frame', default_value='openarmx_body_link0'),
        DeclareLaunchArgument('control_rate', default_value='250.0'),
        DeclareLaunchArgument('input_timeout_s', default_value='0.10'),
        DeclareLaunchArgument('grip_threshold', default_value='0.50'),
        Node(
            package='openarmx_cartesian_vr_adapter',
            executable='cartesian_vr_adapter',
            name='openarmx_cartesian_vr_adapter',
            parameters=[{
                'arm_selection': LaunchConfiguration('arm_selection'),
                'base_frame': LaunchConfiguration('base_frame'),
                'control_rate': ParameterValue(LaunchConfiguration('control_rate'), value_type=float),
                'input_timeout_s': ParameterValue(LaunchConfiguration('input_timeout_s'), value_type=float),
                'grip_threshold': ParameterValue(LaunchConfiguration('grip_threshold'), value_type=float),
            }],
            output='screen',
        ),
    ])
