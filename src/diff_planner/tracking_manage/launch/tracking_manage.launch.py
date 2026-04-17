from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("platform", default_value="mbot"),
        DeclareLaunchArgument("odom_topic_sim", default_value="/mbot/ground_truth/odom"),
        DeclareLaunchArgument("odom_topic_real", default_value="/odometry_imu"),
        DeclareLaunchArgument("cmd_topic", default_value="/mbot/diff_drive_controller/cmd_vel_unstamped"),
        DeclareLaunchArgument("sentry_cmd_topic", default_value="/sentry_des_speed"),
        DeclareLaunchArgument("task_file", default_value=""),
    ]

    node = Node(
        package="tracking_manage",
        executable="tracking_manage_node",
        name="tracking_manage_node",
        output="screen",
        parameters=[{
            "tracking/platform": LaunchConfiguration("platform"),
            "tracking/odom_topic_sim": LaunchConfiguration("odom_topic_sim"),
            "tracking/odom_topic_real": LaunchConfiguration("odom_topic_real"),
            "tracking/cmd_topic": LaunchConfiguration("cmd_topic"),
            "tracking/sentry_cmd_topic": LaunchConfiguration("sentry_cmd_topic"),
            "tracking/ref_traj_vis_topic": "tracking/ref_traj_vis",
            "tracking/opt_traj_vis_topic": "tracking/opt_traj_vis",
            "tracking/reverse_debug_topic": "/reverse_condition",
            "tracking/viz_frame_id": "world",
            "tracking/publish_reverse_debug": True,
            "tracking/reverse_debug_window_sec": 0.6,
            "taskFile": LaunchConfiguration("task_file"),
        }],
        remappings=[
            ("planning/trajectory", "/drone_0_planning/trajectory"),
        ],
    )

    return LaunchDescription(args + [node])
