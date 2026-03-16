from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/visual_slam/odom'),
        DeclareLaunchArgument('next_distance', default_value='0.3'),
        DeclareLaunchArgument('fligt_type', default_value='1',
                              description='1-4: PP / PP_TIME / PP_YAW / PP_YAW_TIME'),
        DeclareLaunchArgument('start_plan', default_value='1',
                              description='1: enable multi-point planning'),
        DeclareLaunchArgument('back_plan', default_value='1',
                              description='1: enable return-path planning'),

        Node(
            package='multipoint',
            executable='multipointplan',
            name='multipointplan',
            output='screen',
            parameters=[{
                'yaml_path': PathJoinSubstitution(
                    [FindPackageShare('multipoint'), 'config', 'points.yaml']),
                'next_distance': LaunchConfiguration('next_distance'),
                'fligt_type': LaunchConfiguration('fligt_type'),
                'start_plan': LaunchConfiguration('start_plan'),
                'back_plan': LaunchConfiguration('back_plan'),
            }],
            remappings=[
                ('odom_topic', LaunchConfiguration('odom_topic')),
            ],
        ),
    ])
