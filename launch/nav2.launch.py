import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('warehouse_simulation')
    nav2 = get_package_share_directory('nav2_bringup')
    map_yaml = os.path.join(pkg, 'maps', 'warehouse_map.yaml')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    rviz_cfg = os.path.join(pkg, 'config', 'nav2.rviz')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': map_yaml, 'params_file': params,
                          'use_sim_time': 'True', 'autostart': 'True'}.items())

    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                parameters=[{'use_sim_time': True}], arguments=['-d', rviz_cfg])

    return LaunchDescription([bringup, rviz])
