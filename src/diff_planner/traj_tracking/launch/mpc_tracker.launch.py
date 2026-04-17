from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    task_file = os.path.join(get_package_share_directory("tracking_manage"), "cfg", "task.info")
    return LaunchDescription([
        Node(
            package="tracking_manage",
            executable="tracking_manage_node",
            name="tracking_manage_node",
            output="screen",
            parameters=[{
                "tracking/platform": "mbot",
                "tracking/odom_topic_sim": "/mbot/ground_truth/odom",
                "tracking/odom_topic_real": "/odometry_imu",
                "tracking/cmd_topic": "/mbot/diff_drive_controller/cmd_vel_unstamped",
                "tracking/sentry_cmd_topic": "/sentry_des_speed",
                "tracking/cmd_angular_sign": 1.0,
                "tracking/ref_traj_vis_topic": "tracking/ref_traj_vis",
                "tracking/opt_traj_vis_topic": "tracking/opt_traj_vis",
                "tracking/reverse_debug_topic": "/reverse_condition",
                "tracking/viz_frame_id": "world",
                "tracking/publish_reverse_debug": True,
                "tracking/reverse_debug_window_sec": 0.6,
                "taskFile": task_file,
                "planning_horizon": 20,
                "dt": 0.1,
            }],
            remappings=[
                ("planning/trajectory", "/drone_0_planning/trajectory"),
            ],
        )
    ])
