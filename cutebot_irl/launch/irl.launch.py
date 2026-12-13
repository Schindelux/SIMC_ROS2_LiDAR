#   ros2 launch cutebot_irl irl.launch.py                (roues seulement)
#   ros2 launch cutebot_irl irl.launch.py lidar:=true    (roues + lidar + SLAM)
#   ros2 launch cutebot_irl irl.launch.py lidar:=true explore:=true    (exploration autonome)
#
# Clavier, dans un autre terminal :
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=4.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ici = get_package_share_directory('cutebot_irl')
    rviz_config = os.path.join(ici, 'rviz', 'irl.rviz')
    slam_config = os.path.join(ici, 'config', 'slam.yaml')
    nav2_config = os.path.join(ici, 'config', 'nav2.yaml')
    explore_config = os.path.join(ici, 'config', 'explore.yaml')
    collision_config = os.path.join(ici, 'config', 'collision_monitor.yaml')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'),
                               'launch', 'navigation_launch.py')

    lidar = LaunchConfiguration('lidar')

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='false', choices=['true', 'false'],
                              description='Lancer aussi le lidar et slam_toolbox'),
        DeclareLaunchArgument('explore', default_value='false', choices=['true', 'false'],
                              description='Le robot explore tout seul (avec lidar:=true)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),

        # Les roues : /odom, TF odom -> base_link, et /cmd_vel_safe vers le robot
        Node(package='cutebot_irl', executable='odom', name='cutebot_odom', output='screen',
             parameters=[{'port': LaunchConfiguration('port')}],
             remappings=[('cmd_vel', 'cmd_vel_safe')]),

        # Arret d'urgence : /cmd_vel -> /cmd_vel_safe, bloque les ordres qui menent a un choc
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[collision_config]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_collision', output='screen',
             parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]),

        # TF fixe base_link -> laser : lidar au centre des roues, 6 cm au dessus de l'axe.
        # roll = pi : le scan du LD06 tourne dans l'autre sens (gauche et droite inversees)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0', '--y', '0', '--z', '0.06', '--yaw', '0', '--roll', '3.14159',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser']),

        # Le lidar : /scan
        # range_min 0.12 : ignore les points sur le robot lui-meme (rayon 10 cm)
        Node(package='cutebot_irl', executable='lidar_read', name='lidar_read', output='screen',
             parameters=[{'range_min': 0.12}],
             condition=IfCondition(lidar)),

        # slam_toolbox : /map et TF map -> odom
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[slam_config, {'use_sim_time': False}],
             condition=IfCondition(lidar)),

        # Nav2 : chemins et evitement des murs, publie /cmd_vel
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={'use_sim_time': 'false', 'params_file': nav2_config}.items())],
            condition=IfCondition(LaunchConfiguration('explore'))),

        # explore_lite : choisit les objectifs
        Node(package='explore_lite', executable='explore', name='explore_node',
             parameters=[explore_config], output='screen',
             condition=IfCondition(LaunchConfiguration('explore'))),

        # RViz
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config], output='log',
             additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'}),
    ])
