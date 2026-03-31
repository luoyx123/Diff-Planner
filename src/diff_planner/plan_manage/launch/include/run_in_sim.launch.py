from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    declares = [
        DeclareLaunchArgument("drone_id", default_value="0"),
        DeclareLaunchArgument("map_size_x"),
        DeclareLaunchArgument("map_size_y"),
        DeclareLaunchArgument("map_size_z"),
        DeclareLaunchArgument("init_x"),
        DeclareLaunchArgument("init_y"),
        DeclareLaunchArgument("init_z"),
        DeclareLaunchArgument("flight_type", default_value="2"),
        DeclareLaunchArgument("point_num", default_value="1"),
        DeclareLaunchArgument("target0_x", default_value="0.0"),
        DeclareLaunchArgument("target0_y", default_value="0.0"),
        DeclareLaunchArgument("target0_z", default_value="0.0"),
        DeclareLaunchArgument("target1_x", default_value="0.0"),
        DeclareLaunchArgument("target1_y", default_value="0.0"),
        DeclareLaunchArgument("target1_z", default_value="0.0"),
        DeclareLaunchArgument("target2_x", default_value="0.0"),
        DeclareLaunchArgument("target2_y", default_value="0.0"),
        DeclareLaunchArgument("target2_z", default_value="0.0"),
        DeclareLaunchArgument("target3_x", default_value="0.0"),
        DeclareLaunchArgument("target3_y", default_value="0.0"),
        DeclareLaunchArgument("target3_z", default_value="0.0"),
        DeclareLaunchArgument("target4_x", default_value="0.0"),
        DeclareLaunchArgument("target4_y", default_value="0.0"),
        DeclareLaunchArgument("target4_z", default_value="0.0"),
        DeclareLaunchArgument("odom_topic"),
    ]

    pm_share = get_package_share_directory("diff_planner")

    advanced = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pm_share, "launch", "include", "advanced_param_sim.launch.py")
        ),
        launch_arguments={
            "drone_id": LaunchConfiguration("drone_id"),
            "map_size_x_": LaunchConfiguration("map_size_x"),
            "map_size_y_": LaunchConfiguration("map_size_y"),
            "map_size_z_": LaunchConfiguration("map_size_z"),
            "odometry_topic": LaunchConfiguration("odom_topic"),
            "camera_pose_topic": "pcl_render_node/camera_pose",
            "depth_topic": "pcl_render_node/depth",
            "cloud_topic": "/mbot/velodyne_points_registered",
            "cx": "321.04638671875",
            "cy": "243.44969177246094",
            "fx": "387.229248046875",
            "fy": "387.229248046875",
            "max_vel": "2.5",
            "max_acc": "3.0",
            "max_jer": "20.0",
            "planning_horizon": "7.5",
            "use_multitopology_trajs": "false",
            "flight_type": LaunchConfiguration("flight_type"),
            "point_num": LaunchConfiguration("point_num"),
            "point0_x": LaunchConfiguration("target0_x"),
            "point0_y": LaunchConfiguration("target0_y"),
            "point0_z": LaunchConfiguration("target0_z"),
            "point1_x": LaunchConfiguration("target1_x"),
            "point1_y": LaunchConfiguration("target1_y"),
            "point1_z": LaunchConfiguration("target1_z"),
            "point2_x": LaunchConfiguration("target2_x"),
            "point2_y": LaunchConfiguration("target2_y"),
            "point2_z": LaunchConfiguration("target2_z"),
            "point3_x": LaunchConfiguration("target3_x"),
            "point3_y": LaunchConfiguration("target3_y"),
            "point3_z": LaunchConfiguration("target3_z"),
            "point4_x": LaunchConfiguration("target4_x"),
            "point4_y": LaunchConfiguration("target4_y"),
            "point4_z": LaunchConfiguration("target4_z"),
        }.items(),
    )

    traj_server = Node(
        package="diff_planner",
        executable="traj_server",
        name=["drone_", LaunchConfiguration("drone_id"), "_traj_server"],
        output="screen",
        remappings=[
            ("position_cmd", ["drone_", LaunchConfiguration("drone_id"), "_planning/pos_cmd"]),
            ("planning/trajectory", ["drone_", LaunchConfiguration("drone_id"), "_planning/trajectory"]),
        ],
        parameters=[{"traj_server/time_forward": 1.0}],
    )

    # simulator = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(pm_share, "launch", "include", "simulator.launch.py")
    #     ),
    #     launch_arguments={
    #         "drone_id": LaunchConfiguration("drone_id"),
    #         "map_size_x_": LaunchConfiguration("map_size_x"),
    #         "map_size_y_": LaunchConfiguration("map_size_y"),
    #         "map_size_z_": LaunchConfiguration("map_size_z"),
    #         "init_x_": LaunchConfiguration("init_x"),
    #         "init_y_": LaunchConfiguration("init_y"),
    #         "init_z_": LaunchConfiguration("init_z"),
    #         "odometry_topic": LaunchConfiguration("odom_topic"),
    #     }.items(),
    # )

    return LaunchDescription(declares + [advanced, traj_server])
