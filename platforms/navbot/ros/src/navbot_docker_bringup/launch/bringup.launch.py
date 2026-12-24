import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('navbot_docker_bringup')
    ldlidar_launch = os.path.join(
        get_package_share_directory('ldlidar'), 'launch', 'ldlidar.launch.py')
    imu_filter_params = os.path.join(
        bringup_dir, 'config', 'imu_filter_param.yaml')
    motor_params = os.path.join(
        bringup_dir, 'config', 'motor_params.yaml')

    lidar_port = LaunchConfiguration('lidar_port')

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ldlidar_launch),
        launch_arguments={
            'serial_port': lidar_port,
            'lidar_frame': 'laser',
        }.items(),
    )

    base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0.05', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )

    # IMU is treated as coincident with base_link; needed by the EKF in the
    # localization service to resolve /imu/data's imu_link frame.
    base_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'],
    )

    imu = Node(
        package='imu_ros2_device',
        executable='ybimu_driver',
        name='ybimu_driver',
        output='screen',
    )

    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        parameters=[imu_filter_params],
    )

    motor = Node(
        package='stm32_omni_driver',
        executable='driver_node',
        name='stm32_omni_driver',
        parameters=[motor_params],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/mylidar',
            description='LD06 serial device'),
        base_to_laser,
        base_to_imu,
        lidar,
        imu,
        imu_filter,
        motor,
    ])
