from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    declares = [
        DeclareLaunchArgument("odom_topic", default_value="/ekf/ekf_odom"),
        DeclareLaunchArgument("drone_id", default_value=EnvironmentVariable("DRONE_ID", default_value="0")),
    ]

    pm_share = get_package_share_directory("diff_planner")
    advanced = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pm_share, "launch", "include", "advanced_param_exp.launch.py")
        ),
        launch_arguments={
            "odom_topic": LaunchConfiguration("odom_topic"),
            "drone_id": LaunchConfiguration("drone_id"),
            "camera_pose_topic": "no_use0",
            "depth_topic": "no_use1",
            "cloud_topic": "/laserMapping/cloud_registered",
            "cx": "319.31427001953125",
            "cy": "239.09725952148438",
            "fx": "386.2706298828125",
            "fy": "386.2706298828125",
            "max_vel": "0.5",
            "max_acc": "3.0",
            "max_jer": "20.0",
            "planning_horizon": "7.5",
            "local_map_size_x": "5.5",
            "local_map_size_y": "5.5",
            "local_map_size_z": "2.0",
            "enable_virtual_wall": "true",
            "virtual_ceil": "2.0",
            "virtual_ground": "0.1",
            "map_resolution": "0.15",
            "inflation_size": "0.3",
            "flight_type": "1",
            "point_num": "2",
            "point0_x": "8", "point0_y": "0", "point0_z": "1",
            "point1_x": "0", "point1_y": "0", "point1_z": "1",
            "point2_x": "0.0", "point2_y": "30.0", "point2_z": "1.0",
            "point3_x": "-30.0", "point3_y": "0.0", "point3_z": "1.0",
            "point4_x": "0.0", "point4_y": "0.0", "point4_z": "1.0",
        }.items(),
    )

    traj_server = Node(
        package="diff_planner",
        executable="traj_server",
        name=["drone_", LaunchConfiguration("drone_id"), "_traj_server"],
        output="screen",
        remappings=[
            ("position_cmd", "/setpoints_cmd"),
            ("~planning/trajectory", ["/drone_", LaunchConfiguration("drone_id"), "_planning/trajectory"]),
            ("~planning/yaw", ["/drone_", LaunchConfiguration("drone_id"), "_planning/yaw"]),
            ("~heartbeat", ["/drone_", LaunchConfiguration("drone_id"), "_traj_server/heartbeat"]),
        ],
        parameters=[{"traj_server/time_forward": 1.0}],
    )

    return LaunchDescription(declares + [advanced, traj_server])
