from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def _swarm_agent(pm_share, drone_id, init_y, target_y):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pm_share, "launch", "include", "run_in_sim.launch.py")
        ),
        launch_arguments={
            "drone_id": str(drone_id),
            "init_x": "-15.0",
            "init_y": str(init_y),
            "init_z": "0.1",
            "target0_x": "15.0",
            "target0_y": str(target_y),
            "target0_z": "1",
            "map_size_x": LaunchConfiguration("map_size_x"),
            "map_size_y": LaunchConfiguration("map_size_y"),
            "map_size_z": LaunchConfiguration("map_size_z"),
            "odom_topic": LaunchConfiguration("odom_topic"),
        }.items(),
    )


def generate_launch_description():
    declares = [
        DeclareLaunchArgument("map_size_x", default_value="50.0"),
        DeclareLaunchArgument("map_size_y", default_value="50.0"),
        DeclareLaunchArgument("map_size_z", default_value="3.0"),
        DeclareLaunchArgument("odom_topic", default_value="visual_slam/odom"),
    ]

    swarm_share = get_package_share_directory("swarm_bridge")
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(swarm_share, "launch", "bridge_udp.launch.py")
        ),
        launch_arguments={
            "drone_id": "999",
            "broadcast_ip": "127.0.0.255",
        }.items(),
    )

    map_gen = Node(
        package="map_generator",
        executable="random_forest",
        name="random_forest",
        output="screen",
        parameters=[{
            "map/x_size": 26,
            "map/y_size": 20,
            "map/z_size": 3,
            "map/resolution": 0.1,
            "ObstacleShape/seed": 1,
            "map/obs_num": 100,
            "ObstacleShape/lower_rad": 0.5,
            "ObstacleShape/upper_rad": 0.7,
            "ObstacleShape/lower_hei": 0.0,
            "ObstacleShape/upper_hei": 3.0,
            "map/circle_num": 100,
            "ObstacleShape/radius_l": 0.7,
            "ObstacleShape/radius_h": 0.5,
            "ObstacleShape/z_l": 0.7,
            "ObstacleShape/z_h": 0.8,
            "ObstacleShape/theta": 0.5,
            "pub_rate": 1.0,
            "min_distance": 0.8,
        }],
    )

    pm_share = get_package_share_directory("diff_planner")
    agents = [
        _swarm_agent(pm_share, 0, -9.0, 9.0),
        _swarm_agent(pm_share, 1, -7.0, 7.0),
        _swarm_agent(pm_share, 2, -5.0, 5.0),
        _swarm_agent(pm_share, 3, -3.0, 3.0),
        _swarm_agent(pm_share, 4, -1.0, 1.0),
        _swarm_agent(pm_share, 5, 1.0, -1.0),
        _swarm_agent(pm_share, 6, 3.0, -3.0),
        _swarm_agent(pm_share, 7, 5.0, -5.0),
        _swarm_agent(pm_share, 8, 7.0, -7.0),
        _swarm_agent(pm_share, 9, 9.0, -9.0),
    ]

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        arguments=["-d", os.path.join(pm_share, "launch", "include", "sim.rviz")],
        output="screen",
    )

    return LaunchDescription(declares + [bridge, map_gen] + agents + [rviz])
