import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    verify_params_file = LaunchConfiguration("verify_params_file").perform(context)
    rviz_config_file = LaunchConfiguration("rviz_config_file").perform(context)

    with open(verify_params_file, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    if not isinstance(config, dict) or "verification" not in config:
        raise RuntimeError(
            f"验证配置缺少 verification 节点: {verify_params_file}"
        )

    verification = config["verification"]
    parent_frame = verification["parent_frame_id"]
    child_frame = verification["child_frame_id"]
    transform = verification["transform"]
    if not isinstance(transform, list) or len(transform) != 6:
        raise RuntimeError(
            "verification.transform 必须为 [x, y, z, roll, pitch, yaw] 六个数值"
        )

    x, y, z, roll_deg, pitch_deg, yaw_deg = [float(value) for value in transform]
    roll_rad, pitch_rad, yaw_rad = map(
        math.radians, (roll_deg, pitch_deg, yaw_deg)
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="multi_lidar_calibration_static_tf",
        arguments=[
            "--x", str(x),
            "--y", str(y),
            "--z", str(z),
            "--roll", str(roll_rad),
            "--pitch", str(pitch_rad),
            "--yaw", str(yaw_rad),
            "--frame-id", parent_frame,
            "--child-frame-id", child_frame,
        ],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="multi_lidar_calibration_rviz",
        arguments=["-d", rviz_config_file],
        output="screen",
    )

    return [static_tf, rviz]


def generate_launch_description():
    package_share = get_package_share_directory("multi_lidar_calibrator")
    default_verify_params = os.path.join(
        package_share, "config", "params_verify.yaml"
    )
    default_rviz_config = os.path.join(
        package_share, "config", "multi_lidar_calibration.rviz"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "verify_params_file",
                default_value=default_verify_params,
                description="最终外参验证配置文件",
            ),
            DeclareLaunchArgument(
                "rviz_config_file",
                default_value=default_rviz_config,
                description="RViz2 配置文件",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )

