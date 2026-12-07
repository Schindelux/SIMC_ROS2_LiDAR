#   ros2 launch cutebot_irl irl.launch.py                (roues seulement)
#   ros2 launch cutebot_irl irl.launch.py lidar:=true    (roues + lidar + SLAM)
#
# Clavier, dans un autre terminal :
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=4.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    ici = get_package_share_directory('cutebot_irl')
    rviz_config = os.path.join(ici, 'rviz', 'irl.rviz')
    slam_config = os.path.join(ici, 'config', 'slam.yaml')

    lidar = LaunchConfiguration('lidar')
    # Sans SLAM, le repere map n'existe pas : RViz se place dans odom
    repere_rviz = PythonExpression(["'map' if '", lidar, "' == 'true' else 'odom'"])

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='false', choices=['true', 'false'],
                              description='Lancer aussi le lidar et slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),

        # Les roues : /odom, TF odom -> base_link, et /cmd_vel vers le robot
        Node(package='cutebot_irl', executable='odom', name='cutebot_odom', output='screen'),

        # TF fixe base_link -> laser : lidar au centre des roues, 6 cm au dessus de l'axe
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0', '--y', '0', '--z', '0.06', '--yaw', '0',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser']),

        # Le lidar : /scan
        Node(package='cutebot_irl', executable='lidar_read', name='lidar_read', output='screen',
             condition=IfCondition(lidar)),

        # slam_toolbox : /map et TF map -> odom
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[slam_config, {'use_sim_time': False}],
             condition=IfCondition(lidar)),

        # RViz
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_config, '-f', repere_rviz], output='log',
             additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'},
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
