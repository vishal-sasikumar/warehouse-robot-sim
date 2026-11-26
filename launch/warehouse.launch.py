import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, SetEnvironmentVariable
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    pkg_dir = get_package_share_directory('warehouse_simulation')
    world_file = os.path.join(pkg_dir, 'worlds', 'warehouse.world')

    # TurtleBot3 burger SDF path
    turtlebot3_model = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'),
        'models', 'turtlebot3_burger', 'model.sdf'
    )

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),

        # Launch Gazebo with warehouse world
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen'
        ),

        # Wait 5 seconds for Gazebo to load, then spawn robot
        TimerAction(
            period=5.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'gz', 'service',
                        '-s', '/world/warehouse/create',
                        '--reqtype', 'gz.msgs.EntityFactory',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '5000',
                        '--req',
                        f'sdf_filename: "{turtlebot3_model}", name: "turtlebot3", pose: {{position: {{x: 0, y: 0, z: 0.01}}}}'
                    ],
                    output='screen'
                )
            ]
        ),
    ])