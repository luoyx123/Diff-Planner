from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg_names = [
        "local_map_size_x", "local_map_size_y", "local_map_size_z",
        "odom_topic", "camera_pose_topic", "depth_topic", "cloud_topic",
        "cx", "cy", "fx", "fy",
        "max_vel", "max_acc", "max_jer", "planning_horizon",
        "enable_virtual_wall", "virtual_ceil", "virtual_ground", "map_resolution", "inflation_size",
        "point_num",
        "point0_x", "point0_y", "point0_z",
        "point1_x", "point1_y", "point1_z",
        "point2_x", "point2_y", "point2_z",
        "point3_x", "point3_y", "point3_z",
        "point4_x", "point4_y", "point4_z",
        "flight_type", "drone_id",
    ]
    declares = [DeclareLaunchArgument(name) for name in arg_names]

    drone_id = LaunchConfiguration("drone_id")
    node = Node(
        package="diff_planner",
        executable="diff_planner_node",
        name=["drone_", drone_id, "_diff_planner_node"],
        output="screen",
        remappings=[
            ("odom_world", LaunchConfiguration("odom_topic")),
            ("/goal", "/goal_pose"),
            ("mandatory_stop", "/mandatory_stop_to_planner"),
            ("planning/trajectory", ["/drone_", drone_id, "_planning/trajectory"]),
            ("planning/data_display", ["/drone_", drone_id, "_planning/data_display"]),
            ("planning/broadcast_traj_send", "/broadcast_traj_from_planner"),
            ("planning/broadcast_traj_recv", "/bridge/broadcast_traj_from_planner"),
            ("planning/heartbeat", ["/drone_", drone_id, "_traj_server/heartbeat"]),
            ("grid_map/odom", LaunchConfiguration("odom_topic")),
            ("grid_map/cloud", LaunchConfiguration("cloud_topic")),
            ("grid_map/pose", LaunchConfiguration("camera_pose_topic")),
            ("grid_map/depth", LaunchConfiguration("depth_topic")),
        ],
        parameters=[{
            "fsm/flight_type": LaunchConfiguration("flight_type"),
            "fsm/thresh_replan_time": 1.0,
            "fsm/planning_horizon": LaunchConfiguration("planning_horizon"),
            "fsm/emergency_time": 1.0,
            "fsm/realworld_experiment": True,
            "fsm/fail_safe": True,
            "fsm/mondify_final_goal": True,
            "fsm/enable_stuck_detect": True,
            "fsm/enable_astar_debug_viz": False,
            # Global-trajectory frontend mode:
            # "straight_first" tries direct line first and switches to A* only after repeated plan failures.
            # Alternatives: "straight_only", "astar_first", "astar_only".
            "fsm/global_frontend_mode": "straight_first",
            # If replan failures reach this threshold, the next global target initialization switches to A* frontend.
            "fsm/global_frontend_astar_fallback_fail_count": 2,
            # Downsample spacing (m) for A* path before feeding waypoints to global MINCO.
            "fsm/global_frontend_astar_sample_dist": 0.8,
            # Recovery override: after repeated planning failures in/near inflation, briefly command reverse.
            "fsm/enable_reverse_escape": True,
            "fsm/reverse_escape_fail_threshold": 2,
            "fsm/reverse_escape_linear_vel": -0.35,
            "fsm/reverse_escape_duration_s": 0.8,
            "fsm/reverse_escape_near_radius": 0.35,
            # Escape scan: choose a nearby direction that leaves inflation and avoids sharp height change,
            # then command body-frame velocity for a short time to get unstuck before replanning.
            "fsm/escape_scan_radius": 1.0,
            "fsm/escape_max_height_delta": 0.08,
            "fsm/escape_cmd_speed": 1.0,
            "fsm/escape_cmd_kp_yaw": 1.5,
            "fsm/escape_cmd_max_w": 1.2,
            "fsm/enable_external_replan_trigger": True,
            "fsm/external_replan_min_interval": 0.2,
            "fsm/external_replan_topic": "/tracking/replan",
            "fsm/waypoint_num": LaunchConfiguration("point_num"),
            "fsm/waypoint0_x": LaunchConfiguration("point0_x"),
            "fsm/waypoint0_y": LaunchConfiguration("point0_y"),
            "fsm/waypoint0_z": LaunchConfiguration("point0_z"),
            "fsm/waypoint1_x": LaunchConfiguration("point1_x"),
            "fsm/waypoint1_y": LaunchConfiguration("point1_y"),
            "fsm/waypoint1_z": LaunchConfiguration("point1_z"),
            "fsm/waypoint2_x": LaunchConfiguration("point2_x"),
            "fsm/waypoint2_y": LaunchConfiguration("point2_y"),
            "fsm/waypoint2_z": LaunchConfiguration("point2_z"),
            "fsm/waypoint3_x": LaunchConfiguration("point3_x"),
            "fsm/waypoint3_y": LaunchConfiguration("point3_y"),
            "fsm/waypoint3_z": LaunchConfiguration("point3_z"),
            "fsm/waypoint4_x": LaunchConfiguration("point4_x"),
            "fsm/waypoint4_y": LaunchConfiguration("point4_y"),
            "fsm/waypoint4_z": LaunchConfiguration("point4_z"),
            "grid_map/resolution": LaunchConfiguration("map_resolution"),
            "grid_map/local_update_range_x": LaunchConfiguration("local_map_size_x"),
            "grid_map/local_update_range_y": LaunchConfiguration("local_map_size_y"),
            "grid_map/local_update_range_z": LaunchConfiguration("local_map_size_z"),
            "grid_map/obstacles_inflation": LaunchConfiguration("inflation_size"),
            "grid_map/enable_virtual_wall": LaunchConfiguration("enable_virtual_wall"),
            "grid_map/virtual_ceil": 3.0,
            "grid_map/virtual_ground": -0.1,
            "grid_map/ground_height": -0.01,
            "grid_map/cx": LaunchConfiguration("cx"),
            "grid_map/cy": LaunchConfiguration("cy"),
            "grid_map/fx": LaunchConfiguration("fx"),
            "grid_map/fy": LaunchConfiguration("fy"),
            "grid_map/use_depth_filter": True,
            "grid_map/depth_filter_tolerance": 0.15,
            "grid_map/depth_filter_maxdist": 5.0,
            "grid_map/depth_filter_mindist": 0.2,
            "grid_map/depth_filter_margin": 2,
            "grid_map/k_depth_scaling_factor": 1000.0,
            "grid_map/skip_pixel": 2,
            "grid_map/p_hit": 0.85, # 0.65
            "grid_map/p_miss": 0.40, # 0.35
            "grid_map/p_min": 0.12,
            "grid_map/p_max": 0.90,
            "grid_map/p_occ": 0.80,
            "grid_map/fading_time": -1.0, # 1000.0
            "grid_map/min_ray_length": 0.1,
            "grid_map/max_ray_length": 4.5,
            "grid_map/visualization_truncate_height": 1.9,
            "grid_map/show_occ_time": False,
            "grid_map/publish_occupancy_grid_2d": True,
            "grid_map/enable_cv_windows": False,
            "grid_map/use_global_elevation_for_query": True,
            "grid_map/pose_type": 2,
            "grid_map/frame_id": "world",
            "manager/max_vel": LaunchConfiguration("max_vel"),
            "manager/max_acc": LaunchConfiguration("max_acc"),
            "manager/max_jer": LaunchConfiguration("max_jer"),
            "manager/polyTraj_piece_length": 1.5,
            "manager/feasibility_tolerance": 0.05,
            "manager/planning_horizon": LaunchConfiguration("planning_horizon"),
            "manager/use_multitopology_trajs": False,
            "manager/drone_id": LaunchConfiguration("drone_id"),
            "manager/max_init_piece_num": 64,
            "manager/max_global_waypoint_num": 64,
            "manager/enable_turn_time_allocation": True,
            "manager/turn_time_k_dist": 1.0,
            "manager/turn_time_k_yaw": 0.5,
            "manager/turn_time_vmax": LaunchConfiguration("max_vel"),
            "manager/turn_time_amax": LaunchConfiguration("max_acc"),
            "manager/turn_time_min_piece_dt": 0.08,
            "manager/use_real_start_state_for_global": True,
            "manager/enable_relaxed_init_minco": True,
            "manager/relaxed_init_time_scale": 1.15,
            "manager/enable_frontend_time_debug": False,
            # Terrain-aware frontend timing:
            # shorten uphill segment duration so the generated trajectory carries more momentum.
            "manager/enable_terrain_speedup": True,
            # Look-ahead distance (m) used when querying terrain grade for a segment.
            "manager/terrain_speedup_lookahead": 0.6,
            # Cap on uphill grade used by the frontend speed-up logic to avoid over-amplifying steep ramps.
            "manager/terrain_speedup_grade_cap": 0.35,
            # Gain from uphill grade to desired speed scale in frontend time allocation.
            "manager/terrain_speedup_gain": 1.2,
            # Maximum frontend uphill speed-up multiplier.
            "manager/terrain_speedup_max_scale": 1.8,
            # Traversable terrain height jump limits (m): allow modest step-up, strongly restrict step-down.
            "manager/max_step_up_height": 0.15,
            "manager/max_step_down_height": 0.02,
            # Extra boost for the first segment when the robot starts nearly from rest and faces an uphill ramp.
            "manager/enable_terrain_launch_boost": True,
            # Minimum uphill grade that can trigger launch boost near start.
            "manager/terrain_launch_boost_min_uphill_grade": 0.08,
            # Maximum additional multiplier used only for the first uphill segment.
            "manager/terrain_launch_boost_max_scale": 2.4,
            # Launch boost is only enabled when planar start speed is below this threshold (m/s).
            "manager/terrain_launch_boost_low_speed_thresh": 0.30,
            "optimization/constraint_points_perPiece": 5,
            "optimization/weight_obstacle": 10000.0,
            "optimization/weight_obstacle_soft": 5000.0,
            "optimization/weight_swarm": 10000.0,
            "optimization/weight_feasibility": 10000.0,
            "optimization/weight_yaw_rate": 500.0,
            "optimization/weight_sqrvariance": 10000.0,
            "optimization/weight_time": 10.0,
            "optimization/obstacle_clearance": 0.1,
            "optimization/obstacle_clearance_soft": 0.5,
            "optimization/swarm_clearance": 0.15000000000000002,
            "optimization/max_vel": LaunchConfiguration("max_vel"),
            "optimization/vel_tolerance": 1.0,
            "optimization/max_acc": LaunchConfiguration("max_acc"),
            "optimization/acc_tolerance": 1.0,
            "optimization/max_jer": LaunchConfiguration("max_jer"),
            "optimization/max_yaw_rate": 0.8,
            "optimization/yaw_rate_eps": 0.05,
            "optimization/enable_astar_recover": True,
            "optimization/astar_recover_max_expand": 8,
            "optimization/astar_recover_los_downsample": True,
            "optimization/max_restart_round": 6,
            "optimization/enable_penalty_clamp": True,
            "optimization/obs_violation_cap": 0.8,
            "optimization/obs_soft_violation_cap": 1.2,
            "optimization/swarm_violation_cap": 1.0,
            "optimization/dynamic_violation_cap": 4.0,
            "optimization/yaw_rate_violation_cap": 4.0,
            # Terrain-aware dynamic feasibility:
            # relax local velocity upper bound on uphill segments so optimization does not cancel frontend speed-up.
            "optimization/enable_terrain_vel_boost": True,
            # Look-ahead distance (m) to estimate local uphill direction during optimization.
            "optimization/terrain_vel_boost_lookahead": 0.6,
            # Cap on uphill grade used by optimizer-side speed boost.
            "optimization/terrain_vel_boost_grade_cap": 0.35,
            # Gain from uphill grade to local velocity-limit scale in trajectory optimization.
            "optimization/terrain_vel_boost_gain": 1.2,
            # Maximum optimizer-side uphill velocity multiplier.
            "optimization/terrain_vel_boost_max_scale": 1.8,
            "optimization/record_opt": True,
        }],
    )

    return LaunchDescription(declares + [node])
