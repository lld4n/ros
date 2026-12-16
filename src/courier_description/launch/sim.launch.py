"""Запуск склада в Gazebo, робота-курьера, контроллеров ros2_control.

ros2 launch courier_description sim.launch.py
ros2 launch courier_description sim.launch.py x:=1.8 y:=-3.0 yaw:=1.57
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('courier_description')

    world = LaunchConfiguration('world')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    headless = LaunchConfiguration('headless')

    args = [
        DeclareLaunchArgument(
            'world', default_value=os.path.join(pkg, 'worlds', 'warehouse.sdf')),
        # По умолчанию робот стоит на базе (жёлтый квадрат)
        DeclareLaunchArgument('x', default_value='-5.0'),
        DeclareLaunchArgument('y', default_value='-3.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        # headless:=true — Gazebo без окна (только сервер), для автоматических прогонов
        DeclareLaunchArgument('headless', default_value='false'),
    ]

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'courier.urdf.xacro')]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': [
                              '-r -v 2 ',
                              PythonExpression(["'-s --headless-rendering ' if '", headless,
                                                "' == 'true' else ''"]),
                              world],
                          'on_exit_shutdown': 'true'}.items())

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'courier',
                   '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen')

    # Контроллер слушает /cmd_vel (geometry_msgs/TwistStamped)
    diff_drive = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller',
                   '--controller-ros-args', '-r /diff_drive_controller/cmd_vel:=/cmd_vel'],
        output='screen')

    return LaunchDescription(args + [
        robot_state_publisher,
        gazebo,
        spawn,
        bridge,
        # Контроллеры запускаем только после того, как робот появился в Gazebo
        RegisterEventHandler(OnProcessExit(
            target_action=spawn, on_exit=[joint_state_broadcaster, diff_drive])),
    ])
