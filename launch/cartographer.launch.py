import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('warehouse_simulation')
    cfg = os.path.join(pkg, 'config')
    rviz_cfg = os.path.join(cfg, 'warehouse.rviz')
    sim = {'use_sim_time': True}

    return LaunchDescription([
        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer_node', output='screen', parameters=[sim],
             arguments=['-configuration_directory', cfg,
                        '-configuration_basename', 'cartographer.lua']),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='occupancy_grid_node', output='screen', parameters=[sim],
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             output='screen', parameters=[sim], arguments=['-d', rviz_cfg]),
    ])
