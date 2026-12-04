"""TDF-Loc Localization on CPU (ROS2 jazzy).

Mirrors the ROS1 tdfloc_cpu.launch:
  - config = YAML config file (default kd0520.yaml in <tdfloc share>/config)
  - optional prior map override (map_path)
  - KISS-Matcher auto-relocalize after auto_relocalize_frames
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    tdfloc_ros2_share = FindPackageShare('tdfloc_ros2')

    # Idle OpenMP worker threads sleep instead of busy-waiting (libgomp reads this at process start).
    omp_wait_policy = SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE')

    config_arg = DeclareLaunchArgument(
        'config', default_value='kd0520.yaml',
        description='YAML config file (all parameters), relative to tdfloc/config or absolute.')
    map_path_arg = DeclareLaunchArgument(
        'map_path', default_value='',
        description='Prior map path (PCD or PLY). Overrides localization/map_path of the config; '
                    'empty = no override.')

    auto_reloc_arg = DeclareLaunchArgument('auto_relocalize', default_value='true')
    auto_reloc_frames_arg = DeclareLaunchArgument('auto_relocalize_frames', default_value='20')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='false')
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([tdfloc_ros2_share, 'rviz', 'tdfloc_cpu.rviz']))

    tdfloc_node = Node(
        package='tdfloc_ros2',
        executable='tdfloc_rosnode',
        name='tdfloc_ros',
        output='screen',
        parameters=[{
            'config': LaunchConfiguration('config'),
            'dump_on_unload': False,
            'dump_path': '',
            'auto_relocalize': LaunchConfiguration('auto_relocalize'),
            'auto_relocalize_frames': LaunchConfiguration('auto_relocalize_frames'),
            'map_path': LaunchConfiguration('map_path'),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        omp_wait_policy, config_arg, map_path_arg, auto_reloc_arg, auto_reloc_frames_arg,
        rviz_arg, rviz_config_arg, tdfloc_node, rviz_node,
    ])
