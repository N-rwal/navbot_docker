import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('navbot_docker_bringup')
    ekf_params = os.path.join(bringup_dir, 'config', 'ekf.yaml')
    nav2_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    database_path = LaunchConfiguration('database_path')
    map_yaml = LaunchConfiguration('map_yaml')
    # Nav2 nodes publish transforms in the global namespace.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # slam:=true  -> ICP + RTAB-Map (map->odom, /map)
    # slam:=false -> odometry only (static map + AMCL mode)
    slam = LaunchConfiguration('slam')
    # use_ekf:=true  -> ICP feeds robot_localization EKF (odom->base_link)
    # use_ekf:=false -> lidar ICP owns odom->base_link directly (no IMU fusion)
    use_ekf = LaunchConfiguration('use_ekf')

    # Lidar-only odometry via ICP over consecutive scans (no wheel encoders).
    icp_params = {
        'frame_id': 'base_link',
        'odom_frame_id': 'odom',
        'subscribe_scan': True,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_scan_cloud': False,
        'approx_sync': True,
        'Reg/Force3DoF': 'true',
        'scan_range_min': 0.15,
        'scan_range_max': 7.0,
        'use_sim_time': use_sim_time,
    }

    # Lidar-only test mode: ICP publishes /odom and odom->base_link itself.
    icp_direct = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[dict(icp_params, publish_tf=True)],
        remappings=[('scan', '/scan')],
        condition=UnlessCondition(use_ekf),
    )

    # EKF mode: ICP publishes /odom_icp only; the EKF owns the TF.
    icp_for_ekf = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[dict(icp_params, publish_tf=False)],
        remappings=[('scan', '/scan'), ('odom', '/odom_icp')],
        condition=IfCondition(use_ekf),
    )

    # Convert the ArduPilot DDS IMU (FRD) to ROS FLU for the EKF.
    imu_bridge = Node(
        package='drone_bridge',
        executable='imu_bridge',
        name='imu_bridge',
        output='screen',
        parameters=[{
            'imu_topic': '/ap/imu/experimental/data',
            'output_topic': '/imu/data',
        }],
    )

    # EKF fuses /odom_icp + the FC IMU yaw rate -> odom->base_link and /odom.
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params],
        remappings=[('odometry/filtered', '/odom')],
        condition=IfCondition(use_ekf),
    )

    # Feed the local EKF pose to ArduPilot as external navigation (/ap/tf).
    vision_bridge = Node(
        package='drone_bridge',
        executable='vision_bridge',
        name='vision_bridge',
        output='screen',
        parameters=[{
            'odom_topic': '/odom',
            'fc_pose_topic': '/ap/pose/filtered',
            'tf_topic': '/ap/tf',
            'parent_frame': 'odom',
            'child_frame': 'base_link',
            'z_position': 0.0,
        }],
    )

    # 2D SLAM: scan-to-map ICP registration -> map->odom and /map.
    # Without -d the saved database (database_path) is reused and extended.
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
        condition=IfCondition(slam),
    )

    # Static-map location backend (map_server + AMCL) lives HERE, not in the
    # navigation container, so nav2 can run continuously in static_map:=false
    # mode and switching static <-> exploration only restarts this light
    # container (no ~40s nav2/bt_navigator bounce).
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': use_sim_time,
                                  'yaml_filename': map_yaml}],
        remappings=tf_remaps,
        condition=UnlessCondition(slam),
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': use_sim_time}],
        remappings=tf_remaps,
        condition=UnlessCondition(slam),
    )

    lifecycle_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'autostart': True,
                     'node_names': ['map_server', 'amcl']}],
        condition=UnlessCondition(slam),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock if true'),
        DeclareLaunchArgument(
            'database_path', default_value='/root/.ros/navbot_rtabmap.db',
            description='RTAB-Map database path'),
        DeclareLaunchArgument(
            'map_yaml', default_value='/root/.ros/active_map.yaml',
            description='Static map yaml for map_server (slam:=false)'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Run RTAB-Map (true) or map_server+AMCL static '
                        'location backend (false)'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='Fuse ICP odom + IMU with robot_localization (false = '
                        'lidar ICP only)'),
        icp_direct,
        icp_for_ekf,
        imu_bridge,
        ekf,
        vision_bridge,
        rtabmap,
        map_server,
        amcl,
        lifecycle_localization,
    ])
