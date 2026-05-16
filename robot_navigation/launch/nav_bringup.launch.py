"""
Full navigation bringup — one command to run the complete stack:

  Gazebo (warehouse) → SLAM toolbox → Nav2 → RViz (Nav2 view)

Usage:
  ros2 launch robot_navigation nav_bringup.launch.py
  ros2 launch robot_navigation nav_bringup.launch.py world:=/abs/path/to/my.sdf
  ros2 launch robot_navigation nav_bringup.launch.py x:=2.0 y:=-3.0

Then send a navigation goal from RViz ("Nav2 Goal" button) or via the CLI:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{ pose: { header: { frame_id: map }, pose: { position: { x: 2.0, y: 0.0 } } } }"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_nav        = FindPackageShare('robot_navigation')
    pkg_simulation = FindPackageShare('robot_simulation')
    pkg_slam       = FindPackageShare('robot_slam')

    default_world = PathJoinSubstitution([pkg_simulation, 'worlds', 'warehouse.sdf'])

    # ── Launch arguments ──────────────────────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='SDF world file (absolute path)',
    )
    x_arg   = DeclareLaunchArgument('x',   default_value='0.0',  description='Spawn X (m)')
    y_arg   = DeclareLaunchArgument('y',   default_value='-6.5', description='Spawn Y (m)')
    z_arg   = DeclareLaunchArgument('z',   default_value='0.15', description='Spawn Z (m)')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0',  description='Spawn yaw (rad)')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([pkg_nav, 'config', 'nav2_params.yaml']),
        description='Nav2 parameters file',
    )
    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=PathJoinSubstitution([pkg_slam, 'config', 'slam.yaml']),
        description='slam_toolbox parameters file',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz with Nav2 default view',
    )

    # ── 1. Simulation (Gazebo + bridges + robot, no RViz — we open our own) ──
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_simulation, 'launch', 'gazebo.launch.py'])
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'x':    LaunchConfiguration('x'),
            'y':    LaunchConfiguration('y'),
            'z':    LaunchConfiguration('z'),
            'yaw':  LaunchConfiguration('yaw'),
            'rviz': 'false',
        }.items(),
    )

    # ── 2. SLAM toolbox ───────────────────────────────────────────────────────
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_slam, 'launch', 'slam.launch.py'])
        ),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    # ── 3. Nav2 stack ─────────────────────────────────────────────────────────
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_nav, 'launch', 'navigation.launch.py'])
        ),
        launch_arguments={
            'params_file':  LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'autostart':    'true',
        }.items(),
    )

    # ── 4. RViz with Nav2 default config ─────────────────────────────────────
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        world_arg,
        x_arg, y_arg, z_arg, yaw_arg,
        params_file_arg,
        slam_params_arg,
        rviz_arg,
        simulation,
        slam,
        navigation,
        rviz,
    ])
