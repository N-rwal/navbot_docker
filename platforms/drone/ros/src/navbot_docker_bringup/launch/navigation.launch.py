import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('navbot_docker_bringup')
    params_file = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    # static_map:=true  -> map_server loads the saved pgm + AMCL localizes
    # static_map:=false -> nav2 rides on RTAB-Map's /map and map->odom
    static_map = LaunchConfiguration('static_map')
    map_yaml = LaunchConfiguration('map_yaml')

    common_params = [params_file, {'use_sim_time': use_sim_time}]
    # Nav2 nodes publish their transforms in the global namespace.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=common_params + [{'yaml_filename': map_yaml}],
        remappings=tf_remaps,
        condition=IfCondition(static_map),
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
        condition=IfCondition(static_map),
    )

    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
    )

    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
    )

    behavior = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps + [
            ('cmd_vel', 'cmd_vel_nav'),
            ('cmd_vel_smoothed', 'cmd_vel'),
        ],
    )

    # Accept the standard /goal_pose topic from other distros/CLIs and call the
    # local (Jazzy) NavigateToPose action.
    goal_bridge = Node(
        package='navbot_goal_bridge',
        executable='goal_bridge',
        name='goal_pose_bridge',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )

    nav_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    # One manager for the whole stack; it activates in list order, so the map
    # and AMCL come up before the costmaps/navigators in static mode.
    lifecycle_static = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'autostart': autostart,
            'node_names': ['map_server', 'amcl'] + nav_nodes,
        }],
        condition=IfCondition(static_map),
    )

    lifecycle_slam = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'autostart': autostart,
            'node_names': nav_nodes,
        }],
        condition=UnlessCondition(static_map),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock if true'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically activate nav2 lifecycle nodes'),
        DeclareLaunchArgument(
            'static_map', default_value='true',
            description='Use map_server + AMCL (true) or RTAB-Map /map (false)'),
        DeclareLaunchArgument(
            'map_yaml', default_value='/root/.ros/navbot_map.yaml',
            description='Static map yaml (when static_map:=true)'),
        map_server,
        amcl,
        controller,
        planner,
        behavior,
        bt_navigator,
        velocity_smoother,
        goal_bridge,
        lifecycle_static,
        lifecycle_slam,
    ])
