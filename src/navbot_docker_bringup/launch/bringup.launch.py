import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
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

    # UDP link to the Lite3 motion host.
    motion_ip = LaunchConfiguration('motion_ip')
    motion_port = LaunchConfiguration('motion_port')
    local_port = LaunchConfiguration('local_port')
    app_port = LaunchConfiguration('app_port')
    sensor_debug = LaunchConfiguration('sensor_debug')

    # Optional autonomous bring-up (nav mode + stand up).
    enable_nav_mode = LaunchConfiguration('enable_nav_mode')
    nav_mode_delay = LaunchConfiguration('nav_mode_delay')

    # RPLIDAR S3 -> /scan.
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sllidar_launch),
        launch_arguments={
            'serial_port': lidar_port,
            'serial_baudrate': lidar_baudrate,
            'frame_id': lidar_frame,
        }.items(),
    )

    # Lidar is mounted on top of the body; frames are coincident with body
    # heading in the Lite3. Values match the original lite3_ws launch.
    base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0.1', '0.0', '0.1', '0', '0', '0',
                   'base_link', 'laser'],
    )

    # UDP <-> ROS bridge (replaces the old stm32/IMU drivers):
    #  * jetson2motion: /cmd_vel -> motion host; robot state -> /leg_odom,
    #    /leg_odom2, /imu/data, /joint_states
    #  * jetson2app: handle App packets
    #  * sensor_checker: sensor health
    jetson2motion = Node(
        package='transfer',
        executable='jetson2motion',
        name='jetson2motion',
        output='screen',
        parameters=[{
            'target_ip': motion_ip,
            'target_port': motion_port,
            'local_port': local_port,
        }],
    )

    jetson2app = Node(
        package='transfer',
        executable='jetson2app',
        name='jetson2app',
        output='screen',
        parameters=[{
            'local_port': app_port,
        }],
    )

    sensor_checker = Node(
        package='transfer',
        executable='sensor_checker',
        name='sensor_checker',
        output='screen',
        parameters=[{
            'is_debug': sensor_debug,
        }],
    )

    heartbeat = Node(
        package='lite3_nodes',
        executable='heartbeat',
        name='heartbeat',
        output='screen',
    )

    nav_mode = Node(
        package='lite3_nodes',
        executable='nav_mode',
        name='nav_mode',
        output='screen',
        parameters=[{
            'delay': nav_mode_delay,
        }],
        condition=IfCondition(enable_nav_mode),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/ttyUSB0',
            description='RPLIDAR S3 serial device'),
        DeclareLaunchArgument(
            'lidar_baudrate', default_value='1000000',
            description='RPLIDAR S3 baudrate'),
        DeclareLaunchArgument(
            'lidar_frame', default_value='laser',
            description='Lidar TF frame'),
        DeclareLaunchArgument(
            'motion_ip', default_value='192.168.1.120',
            description='Lite3 motion-host IP for the UDP link'),
        DeclareLaunchArgument(
            'motion_port', default_value='43893',
            description='Motion-host UDP port'),
        DeclareLaunchArgument(
            'local_port', default_value='43897',
            description='Local UDP port bound for motion traffic'),
        DeclareLaunchArgument(
            'app_port', default_value='43899',
            description='Local UDP port bound for App traffic'),
        DeclareLaunchArgument(
            'sensor_debug', default_value='false',
            description='Verbose sensor_checker output'),
        DeclareLaunchArgument(
            'enable_nav_mode', default_value='true',
            description='Publish nav-mode + stand-up on startup'),
        DeclareLaunchArgument(
            'nav_mode_delay', default_value='6.0',
            description='Seconds to wait before nav-mode bring-up'),
        base_to_laser,
        lidar,
        jetson2motion,
        jetson2app,
        sensor_checker,
        heartbeat,
        nav_mode,
    ])
