import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory("multi_lidar_calibrator")
    default_config = os.path.join(
        package_share, "config", "params_bag_calibration.yaml"
    )
    config_file = LaunchConfiguration("config_file")

    orchestrator = ExecuteProcess(
        cmd=[
            "ros2", "run", "multi_lidar_calibrator", "multi_scene_calibrator",
            "--config", config_file,
        ],
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="统一bag标定配置文件（自动支持单场景和多场景）",
            ),
            orchestrator,
        ]
    )
