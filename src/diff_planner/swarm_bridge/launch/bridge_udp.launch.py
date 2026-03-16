from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    drone_id = LaunchConfiguration('drone_id')
    broadcast_ip = LaunchConfiguration('broadcast_ip')

    return LaunchDescription([
        DeclareLaunchArgument('drone_id', default_value='0'),
        DeclareLaunchArgument('broadcast_ip', default_value='127.0.0.255'),

        Node(
            package='swarm_bridge',
            executable='bridge_node_udp',
            name='swarm_bridge_udp',
            output='screen',
            remappings=[
                ('my_odom', '/vins_estimator/imu_propagate'),
                ('/goal_brig2plner', '/goal_with_id'),
            ],
            parameters=[{
                'broadcast_ip': broadcast_ip,
                'drone_id': drone_id,
                'odom_max_freq': 70.0,
            }],
        ),

        Node(
            package='swarm_bridge',
            executable='traj2odom_node',
            name='traj2odom_node',
            output='screen',
            parameters=[{'odom_hz': 30.0}],
        ),
    ])
