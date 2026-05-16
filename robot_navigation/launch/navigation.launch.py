"""
Nav2 stack — controller, planner, BT navigator, behaviors, velocity smoother.

Expects the following to already be running:
  - Gazebo simulation  (robot_simulation gazebo.launch.py or a wrapper)
  - SLAM toolbox       (robot_slam slam.launch.py)
  - robot_state_publisher + /tf tree

cmd_vel flow (remapped to pass through velocity_smoother):
  controller_server / behavior_server
        ↓  (topic: cmd_vel_nav)
  velocity_smoother
        ↓  (topic: cmd_vel)
  ros_gz_bridge → Gazebo diff-drive plugin
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_nav = FindPackageShare('robot_navigation')

    # ── Launch arguments ──────────────────────────────────────────────────────
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([pkg_nav, 'config', 'nav2_params.yaml']),
        description='Full path to the Nav2 parameters file',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock',
    )
    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically configure and activate Nav2 lifecycle nodes',
    )

    params_file   = LaunchConfiguration('params_file')
    use_sim_time  = LaunchConfiguration('use_sim_time')
    autostart     = LaunchConfiguration('autostart')

    # ── Nav2 managed nodes ────────────────────────────────────────────────────

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # Remapped: publishes to cmd_vel_nav instead of cmd_vel so that
    # velocity_smoother can intercept and smooth before the robot receives it.
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # Same cmd_vel remap as controller_server — spin / backup go through smoother.
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # Subscribes to cmd_vel_nav, publishes smoothed commands to cmd_vel.
    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('cmd_vel',          'cmd_vel_nav'),
            ('cmd_vel_smoothed', 'cmd_vel'),
        ],
    )

    # ── Lifecycle manager — controls all Nav2 nodes ───────────────────────────
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'bond_timeout': 4.0,
            'node_names': [
                'bt_navigator',
                'controller_server',
                'smoother_server',
                'planner_server',
                'behavior_server',
                'waypoint_follower',
                'velocity_smoother',
            ],
        }],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        autostart_arg,
        bt_navigator,
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager,
    ])
