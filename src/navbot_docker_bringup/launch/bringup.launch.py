import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ldlidar_launch = os.path.join(
        get_package_share_directory('ldlidar'), 'launch', 'ldlidar.launch.py')
    mavros_launch = os.path.join(
        get_package_share_directory('mavros'), 'launch', 'apm.launch')

    lidar_port = LaunchConfiguration('lidar_port')
    fcu_url = LaunchConfiguration('fcu_url')
    gcs_url = LaunchConfiguration('gcs_url')

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ldlidar_launch),
        launch_arguments={
            'serial_port': lidar_port,
            'lidar_frame': 'laser',
        }.items(),
    )

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(mavros_launch),
        launch_arguments={
            'fcu_url': fcu_url,
            'gcs_url': gcs_url,
        }.items(),
    )

    base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0.05', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )

    mavros_bridge = Node(
        package='drone_bridge',
        executable='mavros_bridge',
        name='mavros_bridge',
        output='screen',
        parameters=[{
            'cmd_vel_topic': '/cmd_vel',
            'setpoint_topic': '/mavros/setpoint_raw/local',
            'state_topic': '/mavros/state',
            'rate': 20.0,
            'cmd_timeout': 0.5,
            'max_vx': 0.5,
            'max_vy': 0.5,
            'max_yaw_rate': 0.8,
            'require_guided': True,
        }],
    )

    stream_rates = Node(
        package='drone_bridge',
        executable='stream_rates',
        name='stream_rates',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/mylidar',
            description='LD06 serial device'),
        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyS5:57600',
            description='MAVROS FCU URL'),
        DeclareLaunchArgument(
            'gcs_url', default_value='',
            description='Optional MAVROS GCS URL'),
        base_to_laser,
        lidar,
        mavros,
        mavros_bridge,
        stream_rates,
    ])
