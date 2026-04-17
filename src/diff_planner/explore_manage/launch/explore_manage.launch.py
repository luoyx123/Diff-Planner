from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("map_topic", default_value="/grid_map/occupancy2d_global"),
        DeclareLaunchArgument("inflate_map_topic", default_value="/grid_map/occupancy2d_global_inflate"),
        DeclareLaunchArgument("slope_topic", default_value="/grid_map/slope2d_global"),
        DeclareLaunchArgument("odom_topic", default_value="/mbot/ground_truth/odom"),
        DeclareLaunchArgument("traj_topic", default_value="/drone_0_planning/trajectory"),
        DeclareLaunchArgument("goal_topic", default_value="/goal_pose"),
        DeclareLaunchArgument("show_status_text", default_value="true"),
        DeclareLaunchArgument("show_invalid_goal_markers", default_value="true"),
        DeclareLaunchArgument("max_goal_x", default_value="30.0"),
        DeclareLaunchArgument("max_goal_y", default_value="16.0"),
    ]

    node = Node(
        package="explore_manage",
        executable="explore_manage_node",
        name="explore_manage_node",
        output="screen",
        parameters=[{
            "explore/map_topic": LaunchConfiguration("map_topic"),
            "explore/inflate_map_topic": LaunchConfiguration("inflate_map_topic"),
            "explore/slope_topic": LaunchConfiguration("slope_topic"),
            "explore/odom_topic": LaunchConfiguration("odom_topic"),
            "explore/traj_topic": LaunchConfiguration("traj_topic"),
            "explore/goal_topic": LaunchConfiguration("goal_topic"),
            "explore/frontier_vis_topic": "explore/frontiers",
            "explore/goal_vis_topic": "explore/goal_marker",
            "explore/status_text_topic": "explore/status_text",
            "explore/invalid_goal_topic": "explore/invalid_goals",
            "explore/known_grid_topic": "explore/known_grid",
            "explore/unknown_grid_topic": "explore/unknown_grid",
            "explore/show_status_text": LaunchConfiguration("show_status_text"),
            "explore/show_invalid_goal_markers": LaunchConfiguration("show_invalid_goal_markers"),
            "explore/show_frontier_debug_cv": False,
            "explore/enable_debug_bool_publish": True,
            "explore/status_text_z_m": 0.9,
            "explore/auto_start": True,
            "explore/timer_period": 0.5,
            "explore/min_frontier_area_px": 5,
            "explore/blacklist_radius_m": 0.5,
            "explore/goal_reach_radius_m": 0.25,
            "explore/planner_response_timeout_s": 2.0,
            "explore/planner_response_start_time_tolerance_s": 0.1,
            "explore/goal_exec_timeout_s": 20.0,
            "explore/min_exec_time_before_goal_check_s": 0.8,
            "explore/min_goal_dist_m": 0.8,
            "explore/max_goal_dist_m": 20.0,
            "explore/min_goal_clearance_m": 0.2,
            "explore/max_goal_slope_deg": 12.0,
            "explore/slope_grid_max_deg": 30.0,
            "explore/approach_search_radius_m": 1.5,
            "explore/stuck_timeout_s": 4.0,
            "explore/progress_eps_m": 0.25,
            "explore/no_frontier_cycles_thresh": 3,
            "explore/frontier_close_kernel_px": 5,
            "explore/frontier_open_kernel_px": 3,
            "explore/w_dist": 1.0,
            "explore/w_cluster": 0.02,
            "explore/w_heading": 0.2,
            "explore/w_clearance": 0.35,
            "explore/w_slope": 0.6,
            "explore/planner_timeout_recovery_thresh": 4,
            "explore/recovery_trigger_clearance_m": 0.30,
            "explore/goal_bound_margin_m": 0.7,
            "explore/reached_goal_cooldown_s": 12.0,
            "explore/reached_goal_cooldown_radius_m": 0.8,
            "explore/max_goal_x": LaunchConfiguration("max_goal_x"),
            "explore/max_goal_y": LaunchConfiguration("max_goal_y"),
        }]
    )

    return LaunchDescription(args + [node])
