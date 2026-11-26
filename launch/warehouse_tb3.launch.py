import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, TimerAction,
                            SetEnvironmentVariable, AppendEnvironmentVariable)
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('warehouse_simulation')
    tb3_desc = get_package_share_directory('turtlebot3_description')
    tb3_gz = get_package_share_directory('turtlebot3_gazebo')

    world_file = os.path.join(pkg, 'worlds', 'warehouse.world')
    # SDF model WITH Gazebo plugins (lidar, diff drive, IMU, joint states)
    sdf_file = os.path.join(tb3_gz, 'models', 'turtlebot3_burger', 'model.sdf')
    # URDF only for robot_state_publisher (TF tree of the robot body)
    urdf_file = os.path.join(tb3_desc, 'urdf', 'turtlebot3_burger.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read().replace('${namespace}', '')

    env = [
        SetEnvironmentVariable('GZ_PARTITION', 'warehouse_sim'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        # so Gazebo can find the TB3 meshes
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(tb3_gz, 'models')),
    ]

    gz_sim = ExecuteProcess(cmd=['gz', 'sim', '-r', world_file], output='screen')

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    spawn = TimerAction(period=6.0, actions=[Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'turtlebot3_burger', '-file', sdf_file,
                   '-x', '0.0', '-y', '0.0', '-z', '0.01'],
        output='screen',
    )])

    bridge = TimerAction(period=7.0, actions=[Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )])

    imu_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--frame-id', 'imu_link',
                   '--child-frame-id', 'turtlebot3_burger/imu_link/tb3_imu'],
        parameters=[{'use_sim_time': True}],
    )
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'ekf.yaml'), {'use_sim_time': True}],
    )
    return LaunchDescription(env + [gz_sim, rsp, spawn, bridge, imu_tf, ekf])
