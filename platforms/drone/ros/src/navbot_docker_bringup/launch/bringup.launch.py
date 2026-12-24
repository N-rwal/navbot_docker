import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sllidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch', 'sllidar_s3_launch.py')

    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baudrate = LaunchConfiguration('lidar_baudrate')
    lidar_frame = LaunchConfiguration('lidar_frame')

    # RPLIDAR S3 -> /scan.
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sllidar_launch),
        launch_arguments={
            'serial_port': lidar_port,
            'serial_baudrate': lidar_baudrate,
            'frame_id': lidar_frame,
        }.items(),
    )

    base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0.05', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )

    dds_bridge = Node(
        package='drone_bridge',
        executable='dds_bridge',
        name='dds_bridge',
        output='screen',
        parameters=[{
            'cmd_vel_topic': '/cmd_vel',
            'status_topic': '/ap/status',
            'setpoint_topic': '/ap/cmd_vel',
            'rate': 20.0,
            'cmd_timeout': 0.5,
            'max_vx': 0.5,
            'max_vy': 0.5,
            'max_yaw_rate': 0.8,
            'require_guided': True,
            'guided_mode': 4,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/mylidar',
            description='RPLIDAR S3 serial device'),
        DeclareLaunchArgument(
            'lidar_baudrate', default_value='1000000',
            description='RPLIDAR S3 baudrate'),
        DeclareLaunchArgument(
            'lidar_frame', default_value='laser',
            description='Lidar TF frame'),
        base_to_laser,
        lidar,
        dds_bridge,
    ])
