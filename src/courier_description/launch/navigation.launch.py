"""Склад с готовой картой, локализацией AMCL и навигацией Nav2."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('courier_description')
    params = os.path.join(pkg, 'config', 'navigation.yaml')
    servers = {
        'controller_server': 'nav2_controller',
        'planner_server': 'nav2_planner',
        'smoother_server': 'nav2_smoother',
        'behavior_server': 'nav2_behaviors',
        'bt_navigator': 'nav2_bt_navigator',
        'waypoint_follower': 'nav2_waypoint_follower',
    }
    overrides = {
        'bt_navigator': {'default_nav_to_pose_bt_xml': os.path.join(
            pkg, 'behavior_trees', 'navigate_bounded.xml')},
        'planner_server': {'GridBased.plugin': LaunchConfiguration('planner')},
    }
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='courier_navigation::AStarPlanner',
                              description='Nav2 global planner plugin'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('start_sim', default_value='true',
                              description='Start Gazebo and the robot from this launch'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('set_initial_pose', default_value='true',
                              description='Initialize AMCL from the initial pose arguments'),
        DeclareLaunchArgument('x', default_value='-5.0'),
        DeclareLaunchArgument('y', default_value='-3.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('initial_x', default_value=LaunchConfiguration('x')),
        DeclareLaunchArgument('initial_y', default_value=LaunchConfiguration('y')),
        DeclareLaunchArgument('initial_yaw', default_value=LaunchConfiguration('yaw')),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'warehouse.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={
                key: LaunchConfiguration(key)
                for key in ('headless', 'x', 'y', 'yaw', 'world')}.items()),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}],
             output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[os.path.join(pkg, 'config', 'localization.yaml'), {
                 'set_initial_pose': ParameterValue(
                     LaunchConfiguration('set_initial_pose'), value_type=bool),
                 'initial_pose.x': ParameterValue(
                     LaunchConfiguration('initial_x'), value_type=float),
                 'initial_pose.y': ParameterValue(
                     LaunchConfiguration('initial_y'), value_type=float),
                 'initial_pose.yaw': ParameterValue(
                     LaunchConfiguration('initial_yaw'), value_type=float),
             }], output='screen'),
        *[Node(package=package, executable=name, name=name,
               parameters=[params, overrides.get(name, {})],
               remappings=[('odom', '/diff_drive_controller/odom')],
               output='screen') for name, package in servers.items()],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl', *servers]}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
