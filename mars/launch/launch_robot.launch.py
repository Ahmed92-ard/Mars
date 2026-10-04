#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    DeclareLaunchArgument
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    package_name = 'mars'
    pkg_share = get_package_share_directory(package_name)

    sim_mode = LaunchConfiguration('sim_mode')

    # ------------------------------------------------
    # Robot description
    # ------------------------------------------------
    robot_description = ParameterValue(
        Command([
            'xacro ',
            os.path.join(pkg_share, 'description', 'robot.urdf.xacro'),
            ' sim_mode:=', sim_mode
        ]),
        value_type=str
    )

    # ------------------------------------------------
    # Robot State Publisher
    # ------------------------------------------------
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': sim_mode
        }]
    )

    # ------------------------------------------------
    # ROS 2 Control
    # ------------------------------------------------
    controller_params_file = os.path.join(
        pkg_share,
        'config',
        'my_controllers.yaml'
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            controller_params_file
        ],
    )

    delayed_controller_manager = TimerAction(
        period=3.0,
        actions=[controller_manager]
    )

    # ------------------------------------------------
    # Controllers
    # ------------------------------------------------
    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont'],
        output='screen'
    )

    joint_broad_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad'],
        output='screen'
    )

    delayed_diff_drive_spawner = TimerAction(
        period=5.0,
        actions=[diff_drive_spawner]
    )

    delayed_joint_broad_spawner = TimerAction(
        period=5.5,
        actions=[joint_broad_spawner]
    )

    # ------------------------------------------------
    # LIDAR
    # ------------------------------------------------
    sllidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('sllidar_ros2'),
                'launch',
                'sllidar_a1_launch.py'
            )
        ),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '115200',
            'frame_id': 'laser_frame',
            'inverted': 'false',
            'angle_compensate': 'true'
        }.items()
    )

    delayed_sllidar = TimerAction(
        period=8.0,
        actions=[sllidar]
    )

    # ------------------------------------------------
    # MAP SERVER
    # ------------------------------------------------
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': os.path.join(pkg_share, 'maps', 'classroom.yaml'),
            'use_sim_time': False
        }]
    )

    map_server_lifecycle = Node(
        package='nav2_util',
        executable='lifecycle_bringup',
        arguments=['map_server'],
        output='screen'
    )

    delayed_map_server = TimerAction(
        period=10.0,
        actions=[map_server]
    )

    delayed_map_server_lifecycle = TimerAction(
        period=11.0,
        actions=[map_server_lifecycle]
    )

    # ------------------------------------------------
    # AMCL
    # ------------------------------------------------
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        output='screen',
        parameters=[{
            'use_sim_time': False
        }]
    )

    amcl_lifecycle = Node(
        package='nav2_util',
        executable='lifecycle_bringup',
        arguments=['amcl'],
        output='screen'
    )

    delayed_amcl = TimerAction(
        period=12.5,
        actions=[amcl]
    )

    delayed_amcl_lifecycle = TimerAction(
        period=13.5,
        actions=[amcl_lifecycle]
    )


    # ------------------------------------------------
    # FINAL
    # ------------------------------------------------
    return LaunchDescription([

        DeclareLaunchArgument(
            'sim_mode',
            default_value='false',
            description='Simulation mode'
        ),

        rsp,

        delayed_controller_manager,
        delayed_diff_drive_spawner,
        delayed_joint_broad_spawner,

        delayed_sllidar,

        delayed_map_server,
        delayed_map_server_lifecycle,

        delayed_amcl,
        delayed_amcl_lifecycle,
    ])
