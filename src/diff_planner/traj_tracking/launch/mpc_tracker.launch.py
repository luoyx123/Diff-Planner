from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="traj_tracking",
            executable="mpc_tracker_node",
            name="mpc_tracker",
            output="screen",
            parameters=[{
                "mpc/platform": "mbot",
                "mpc/odom_topic_sim": "/mbot/ground_truth/odom",
                "mpc/odom_topic_real": "/odom",

                "mpc/control_dt": 0.1,
                "mpc/horizon": 15,
                "mpc/time_forward": 0.1,
                "mpc/max_preview_time": 2.0,
                "mpc/odom_timeout": 0.5,
                "mpc/traj_timeout": 0.5,
                "mpc/min_ref_speed_for_heading": 0.15,

                "mpc/projection_search_dt": 0.05,
                "mpc/projection_window_back": 0.5,
                "mpc/projection_window_forward": 3.0,
                "mpc/projection_refine_iter": 8,

                "mpc/replan_dist_threshold": 1.0,
                "mpc/replan_cooldown": 0.5,
                "mpc/replan_topic": "tracking/replan",

                "mpc/enable_callback_id": True,
                "mpc/callback_id_topic": "/callback_id",
                "mpc/callback_id_cmd_vel": 13,
                "mpc/callback_id_sentry_loop": 6,
                "mpc/cmd_angular_sign": 1.0,

                "mpc/sentry_optimal_topic": "/sentry_optimal_speed",
                "mpc/sentry_publish_cmd_vel": False,
                "mpc/sentry_use_abs_linear_speed": True,
                "mpc/sentry_yaw_bias": 3.1415926,

                "mpc/yaw_dot_max": 6.28318,
                "mpc/yaw_ddot_max": 15.70796,
                "mpc/yaw_dir_min_norm": 0.1,

                "mpc/v_min": -3.0,
                "mpc/v_max": 3.0,
                "mpc/a_min": -3.0,
                "mpc/a_max": 3.0,
                "mpc/w_min": -2.5,
                "mpc/w_max": 2.5,

                "mpc/q_x": 80.0,
                "mpc/q_y": 80.0,
                "mpc/q_theta": 60.0,
                "mpc/q_v": 5.0,
                "mpc/qn_x": 80.0,
                "mpc/qn_y": 80.0,
                "mpc/qn_theta": 70.0,
                "mpc/qn_v": 5.0,
                "mpc/r_a": 0.1,
                "mpc/r_w": 0.2,

                "mpc/debug_log": False,

                "mpc/viz_frame_id": "world",
                "mpc/marker_scale": 0.06,
                "mpc/ref_color_r": 0.62,
                "mpc/ref_color_g": 0.10,
                "mpc/ref_color_b": 0.85,
                "mpc/ref_color_a": 1.0,
                "mpc/opt_color_r": 0.10,
                "mpc/opt_color_g": 0.95,
                "mpc/opt_color_b": 0.10,
                "mpc/opt_color_a": 1.0,
            }],
            remappings=[
                ("planning/trajectory", "/drone_0_planning/trajectory"),
                ("cmd_vel", "/mbot/diff_drive_controller/cmd_vel_unstamped"),
            ],
        )
    ])
