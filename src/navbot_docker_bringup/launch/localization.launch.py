import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    database_path = LaunchConfiguration('database_path')

    # Lidar-only odometry via ICP over consecutive scans (no wheel encoders).
    icp_odometry = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[{
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'subscribe_scan': True,
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan_cloud': False,
            'approx_sync': True,
            'Reg/Force3DoF': 'true',
            'scan_range_min': 0.15,
            'scan_range_max': 10.0,
            'use_sim_time': use_sim_time,
        }],
        remappings=[('scan', '/scan')],
    )

    # 2D SLAM: scan-to-map ICP registration -> map->odom and /map.
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'subscribe_scan': True,
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan_cloud': False,
            'approx_sync': True,
            'Reg/Strategy': '1',
            'Reg/Force3DoF': 'true',
            'RGBD/NeighborLinkRefining': 'True',
            'Grid/RangeMin': '0.20',
            'Optimizer/GravitySigma': '0',
            'database_path': database_path,
            'use_sim_time': use_sim_time,
        }],
        remappings=[('scan', '/scan')],
        arguments=['-d'],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock if true'),
        DeclareLaunchArgument(
            'database_path', default_value='/root/.ros/navbot_rtabmap.db',
            description='RTAB-Map database path'),
        icp_odometry,
        rtabmap,
    ])
