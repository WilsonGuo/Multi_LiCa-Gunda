import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("multi_lidar_calibrator")
    default_common_params = os.path.join(package_share, "config", "params_comm.yaml")
    default_init_params = os.path.join(package_share, "config", "params_init.yaml")

    common_params_arg = DeclareLaunchArgument(
        "common_params_file",
        default_value=default_common_params,
        description="公共标定参数文件",
    )
    init_params_arg = DeclareLaunchArgument(
        "init_params_file",
        default_value=default_init_params,
        description="粗标定参数文件（后加载，覆盖同名公共参数）",
    )

    calibrator = Node(
        package="multi_lidar_calibrator",
        executable="multi_lidar_calibrator",
        name="multi_lidar_initial_calibration_node",
        parameters=[
            LaunchConfiguration("common_params_file"),
            LaunchConfiguration("init_params_file"),
        ],
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription([common_params_arg, init_params_arg, calibrator])

