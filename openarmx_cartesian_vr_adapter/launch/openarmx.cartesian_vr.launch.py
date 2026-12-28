"""Launch OpenArmX Cartesian CSP control and the VR Cartesian adapter."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_selection", default_value="both"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("openarmx_bringup"), "launch",
                "openarmx.cartesian.launch.py"
            ])),
            launch_arguments={
                "arm_selection": LaunchConfiguration("arm_selection"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("openarmx_cartesian_vr_adapter"), "launch",
                "cartesian_vr_adapter.launch.py"
            ])),
            launch_arguments={
                "arm_selection": LaunchConfiguration("arm_selection"),
            }.items(),
        ),
    ])
