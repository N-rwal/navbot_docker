import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    filter_params = os.path.join(
        get_package_share_directory('imu_ros2_device'),
        'config', 'imu_filter_param.yaml')

    driver = Node(
        package='imu_ros2_device',
        executable='ybimu_driver',
        name='ybimu_driver',
        output='screen',
    )

    madgwick = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        parameters=[filter_params],
    )

    return LaunchDescription([driver, madgwick])
