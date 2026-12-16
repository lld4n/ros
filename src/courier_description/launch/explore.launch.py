"""Автоматическое исследование: Gazebo + SLAM + Nav2 + explore_lite."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('courier_description')
    params = os.path.join(pkg, 'config', 'navigation.yaml')
    exploration_params = os.path.join(pkg, 'config', 'exploration.yaml')
    servers = {
        'controller_server': 'nav2_controller',
        'planner_server': 'nav2_planner',
        'smoother_server': 'nav2_smoother',
        'behavior_server': 'nav2_behaviors',
        'bt_navigator': 'nav2_bt_navigator',
        'collision_monitor': 'nav2_collision_monitor',
    }
    overrides = {
        'controller_server': {'FollowPath.desired_linear_vel': 0.3},
        'planner_server': {'GridBased.allow_unknown': True},
        'bt_navigator': {'default_nav_to_pose_bt_xml': os.path.join(
            pkg, 'behavior_trees', 'navigate_bounded.xml')},
    }
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x', default_value='-5.0'),
        DeclareLaunchArgument('y', default_value='-3.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('map_output', default_value=os.path.join(
            os.path.expanduser('~'), 'ros2_ws', 'maps', 'explored_warehouse')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'mapping.launch.py')),
            launch_arguments={key: LaunchConfiguration(key)
                              for key in ('rviz', 'start_sim', 'headless', 'x', 'y', 'yaw', 'world')
                              }.items()),
        *[Node(package=package, executable=name, name=name,
               parameters=[params, exploration_params, overrides.get(name, {})],
               remappings=[('odom', '/diff_drive_controller/odom')] +
               ([('cmd_vel', '/exploration/cmd_vel')] if name in ('controller_server', 'behavior_server') else []),
               output='screen') for name, package in servers.items()],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_exploration',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': list(servers)}], output='screen'),
        Node(package='explore_lite', executable='explore', name='explore_node',
             parameters=[exploration_params], output='screen'),
        Node(package='courier_description', executable='save_exploration_map.py',
             parameters=[{'use_sim_time': True,
                          **{k: ParameterValue(LaunchConfiguration(k), value_type=float)
                             for k in ('x', 'y', 'yaw')},
                          'map_output': LaunchConfiguration('map_output')}], output='screen'),
    ])
