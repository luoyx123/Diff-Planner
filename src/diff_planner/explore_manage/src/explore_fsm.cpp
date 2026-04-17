#include <explore_manage/explore_fsm.h>

#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/point.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

namespace explore_manage {

namespace {

// Convert quaternion to yaw angle in world frame.
double yawFromQuat(double w, double x, double y, double z) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

// Wrap any angle to [-pi, pi] to make heading-difference comparison stable.
double normalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace

void ExploreFSM::init(const rclcpp::Node::SharedPtr& node) {
  node_ = node;

  // ---- ROS interfaces ----
  map_topic_ = node_->declare_parameter("explore/map_topic", map_topic_);
  inflate_map_topic_ = node_->declare_parameter("explore/inflate_map_topic", inflate_map_topic_);
  slope_topic_ = node_->declare_parameter("explore/slope_topic", slope_topic_);
  odom_topic_ = node_->declare_parameter("explore/odom_topic", odom_topic_);
  traj_topic_ = node_->declare_parameter("explore/traj_topic", traj_topic_);
  goal_topic_ = node_->declare_parameter("explore/goal_topic", goal_topic_);
  frontier_vis_topic_ = node_->declare_parameter("explore/frontier_vis_topic", frontier_vis_topic_);
  goal_vis_topic_ = node_->declare_parameter("explore/goal_vis_topic", goal_vis_topic_);
  status_text_topic_ = node_->declare_parameter("explore/status_text_topic", status_text_topic_);
  invalid_goal_topic_ = node_->declare_parameter("explore/invalid_goal_topic", invalid_goal_topic_);
  known_grid_topic_ = node_->declare_parameter("explore/known_grid_topic", known_grid_topic_);
  unknown_grid_topic_ = node_->declare_parameter("explore/unknown_grid_topic", unknown_grid_topic_);
  waiting_planner_topic_ = node_->declare_parameter("explore/waiting_planner_topic", waiting_planner_topic_);
  got_planner_topic_ = node_->declare_parameter("explore/got_planner_topic", got_planner_topic_);
  robot_need_recovery_topic_ =
      node_->declare_parameter("explore/robot_need_recovery_topic", robot_need_recovery_topic_);
  goal_reached_gate_topic_ =
      node_->declare_parameter("explore/goal_reached_gate_topic", goal_reached_gate_topic_);
  debug_values_topic_ = node_->declare_parameter("explore/debug_values_topic", debug_values_topic_);

  // ---- FSM control ----
  auto_start_ = node_->declare_parameter("explore/auto_start", true);
  timer_period_sec_ = node_->declare_parameter("explore/timer_period", 0.5);

  // ---- Frontier extraction / timeout thresholds ----
  min_frontier_area_px_ = node_->declare_parameter("explore/min_frontier_area_px", 5);
  blacklist_radius_m_ = node_->declare_parameter("explore/blacklist_radius_m", 0.5);
  goal_reach_radius_m_ = node_->declare_parameter("explore/goal_reach_radius_m", 0.6);
  planner_response_timeout_s_ = node_->declare_parameter("explore/planner_response_timeout_s", 2.0);
  planner_response_start_time_tolerance_s_ =
      node_->declare_parameter("explore/planner_response_start_time_tolerance_s", 0.1);
  goal_exec_timeout_s_ = node_->declare_parameter("explore/goal_exec_timeout_s", 20.0);
  min_exec_time_before_goal_check_s_ =
      node_->declare_parameter("explore/min_exec_time_before_goal_check_s", 0.8);
  min_goal_dist_m_ = node_->declare_parameter("explore/min_goal_dist_m", 0.8);
  min_goal_clearance_m_ = node_->declare_parameter("explore/min_goal_clearance_m", 0.15);
  max_goal_slope_deg_ = node_->declare_parameter("explore/max_goal_slope_deg", 12.0);
  slope_grid_max_deg_ = node_->declare_parameter("explore/slope_grid_max_deg", 30.0);
  approach_search_radius_m_ = node_->declare_parameter("explore/approach_search_radius_m", 2.0);
  stuck_timeout_s_ = node_->declare_parameter("explore/stuck_timeout_s", 4.0);
  progress_eps_m_ = node_->declare_parameter("explore/progress_eps_m", 0.25);
  max_goal_dist_m_ = node_->declare_parameter("explore/max_goal_dist_m", 5.0);
  no_frontier_cycles_thresh_ = node_->declare_parameter("explore/no_frontier_cycles_thresh", 3);
  frontier_close_kernel_px_ = node_->declare_parameter("explore/frontier_close_kernel_px", 3);
  frontier_open_kernel_px_ = node_->declare_parameter("explore/frontier_open_kernel_px", 1);
  blacklist_ttl_s_ = node_->declare_parameter("explore/blacklist_ttl_s", 25.0);
  planner_timeout_recovery_thresh_ =
      node_->declare_parameter("explore/planner_timeout_recovery_thresh", 4);
  recovery_goal_min_dist_m_ = node_->declare_parameter("explore/recovery_goal_min_dist_m", 0.3);
  recovery_goal_max_dist_m_ = node_->declare_parameter("explore/recovery_goal_max_dist_m", 1.5);
  recovery_goal_min_clearance_m_ =
      node_->declare_parameter("explore/recovery_goal_min_clearance_m", 0.05);
  recovery_trigger_clearance_m_ =
      node_->declare_parameter("explore/recovery_trigger_clearance_m", 0.18);
  finish_retry_cycles_thresh_ = node_->declare_parameter("explore/finish_retry_cycles_thresh", 3);
  goal_bound_margin_m_ = node_->declare_parameter("explore/goal_bound_margin_m", 0.7);
  reached_goal_cooldown_s_ = node_->declare_parameter("explore/reached_goal_cooldown_s", 12.0);
  reached_goal_cooldown_radius_m_ =
      node_->declare_parameter("explore/reached_goal_cooldown_radius_m", 0.8);
  show_status_text_ = node_->declare_parameter("explore/show_status_text", true);
  status_text_z_m_ = node_->declare_parameter("explore/status_text_z_m", 0.9);
  show_invalid_goal_markers_ = node_->declare_parameter("explore/show_invalid_goal_markers", true);
  show_frontier_debug_cv_ = node_->declare_parameter("explore/show_frontier_debug_cv", false);
  enable_debug_bool_publish_ = node_->declare_parameter("explore/enable_debug_bool_publish", true);

  min_goal_dist_m_ = std::max(min_goal_dist_m_, goal_reach_radius_m_ + 0.25);

  // ---- Multi-objective scoring weights ----
  w_dist_ = node_->declare_parameter("explore/w_dist", 1.0);
  w_cluster_ = node_->declare_parameter("explore/w_cluster", 0.02);
  w_heading_ = node_->declare_parameter("explore/w_heading", 0.2);
  w_clearance_ = node_->declare_parameter("explore/w_clearance", 0.35);
  w_slope_ = node_->declare_parameter("explore/w_slope", 0.6);

  // ---- Hard world-frame bounds for selected goals ----
  max_goal_x_ = node_->declare_parameter("explore/max_goal_x", 14.0);
  max_goal_y_ = node_->declare_parameter("explore/max_goal_y", 28.0);

  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, 1, std::bind(&ExploreFSM::mapCallback, this, std::placeholders::_1));
  inflate_map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      inflate_map_topic_, 1, std::bind(&ExploreFSM::inflateMapCallback, this, std::placeholders::_1));
  slope_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      slope_topic_, 1, std::bind(&ExploreFSM::slopeCallback, this, std::placeholders::_1));
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 10, std::bind(&ExploreFSM::odomCallback, this, std::placeholders::_1));
  traj_sub_ = node_->create_subscription<traj_utils::msg::PolyTraj>(
      traj_topic_, 10, std::bind(&ExploreFSM::trajCallback, this, std::placeholders::_1));

  goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, 10);
  frontier_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(frontier_vis_topic_, 10);
  goal_marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(goal_vis_topic_, 10);
  status_text_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(status_text_topic_, 10);
  invalid_goal_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(invalid_goal_topic_, 10);
  known_grid_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(known_grid_topic_, 1);
  unknown_grid_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(unknown_grid_topic_, 1);
  waiting_planner_pub_ = node_->create_publisher<std_msgs::msg::Bool>(waiting_planner_topic_, 10);
  got_planner_pub_ = node_->create_publisher<std_msgs::msg::Bool>(got_planner_topic_, 10);
  robot_need_recovery_pub_ = node_->create_publisher<std_msgs::msg::Bool>(robot_need_recovery_topic_, 10);
  goal_reached_gate_pub_ = node_->create_publisher<std_msgs::msg::Bool>(goal_reached_gate_topic_, 10);
  debug_values_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(debug_values_topic_, 10);

  timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(timer_period_sec_),
      std::bind(&ExploreFSM::timerCallback, this));

  transition(State::INIT, "init");
}

void ExploreFSM::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  latest_map_ = msg;
}

void ExploreFSM::inflateMapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  latest_inflate_map_ = msg;
}

void ExploreFSM::slopeCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  latest_slope_map_ = msg;
}

void ExploreFSM::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_pos_.x() = msg->pose.pose.position.x;
  robot_pos_.y() = msg->pose.pose.position.y;
  robot_yaw_ = yawFromQuat(msg->pose.pose.orientation.w,
                           msg->pose.pose.orientation.x,
                           msg->pose.pose.orientation.y,
                           msg->pose.pose.orientation.z);
  have_odom_ = true;
}

void ExploreFSM::trajCallback(const traj_utils::msg::PolyTraj::SharedPtr msg) {
  if (!current_goal_world_.has_value()) {
    return;
  }
  const rclcpp::Time traj_start_time(msg->start_time);
  last_traj_response_start_time_ = traj_start_time;

  if (!waiting_planner_response_) {
    return;
  }

  const double start_time_slack_s =
      (goal_sent_time_ - traj_start_time).seconds();
  if (start_time_slack_s > planner_response_start_time_tolerance_s_) {
    RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "[EXPLORE] Ignore stale planner trajectory: start_time is %.2fs older than current goal.",
        start_time_slack_s);
    status_text_ = "state=EXEC_TRAJ | ignore_stale_traj dt=" + std::to_string(start_time_slack_s);
    return;
  }

  got_planner_response_ = true;
  waiting_planner_response_ = false;
  status_text_ = "state=EXEC_TRAJ | planner_ok dt=" + std::to_string(start_time_slack_s);
}

void ExploreFSM::timerCallback() {
  // INIT is only used once to enter waiting mode.
  if (state_ == State::INIT) {
    transition(State::WAIT_DATA, "boot");
    return;
  }

  if (!auto_start_) {
    return;
  }

  if (!latest_map_ || !latest_inflate_map_ || !have_odom_) {
    return;
  }

  publishKnownUnknownGrids(*latest_map_);
  cleanupBlacklist();
  cleanupReachedGoalCooldown();
  publishStatusText();
  publishInvalidGoalMarkers();
  publishDebugSignals(*latest_inflate_map_);

  // PLAN cycle: detect frontier -> run BFS distance field -> pick best goal -> publish.
  if (state_ == State::WAIT_DATA || state_ == State::PLAN_GOAL) {
    std::vector<FrontierCandidate> candidates;
    if (!extractFrontiers(*latest_map_, candidates)) {
      last_invalid_summary_ = "frontier=none";
      status_text_ = "state=PLAN_GOAL | no_frontier cycle=" +
                     std::to_string(no_frontier_cycles_ + 1) + "/" +
                     std::to_string(std::max(1, no_frontier_cycles_thresh_));
      publishVisualization(*latest_map_, candidates, nullptr);
      ++no_frontier_cycles_;
      if (no_frontier_cycles_ >= std::max(1, no_frontier_cycles_thresh_)) {
        transition(State::FINISH, "no_frontier");
      } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[EXPLORE] No valid frontier in current cycle (%d/%d).",
                             no_frontier_cycles_, no_frontier_cycles_thresh_);
      }
      return;
    }
    no_frontier_cycles_ = 0;

    const nav_msgs::msg::OccupancyGrid& nav_map = *latest_inflate_map_;

    std::vector<int> dist;
    int start_idx = -1;
    if (!computeDistanceField(nav_map, dist, start_idx)) {
      status_text_ = "state=PLAN_GOAL | bfs_failed robot_has_no_free_seed";
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Explore BFS failed: robot is outside/free-space not found.");
      return;
    }

    FrontierCandidate best;
    if (!selectGoal(nav_map, dist, candidates, best)) {
      status_text_ = "state=PLAN_GOAL | invalid cycle=" +
                     std::to_string(all_invalid_cycles_ + 1) + "/" +
                     std::to_string(std::max(1, finish_retry_cycles_thresh_)) +
                     " | " + last_invalid_summary_;
      publishVisualization(*latest_map_, candidates, nullptr);
      ++all_invalid_cycles_;
      RCLCPP_WARN(node_->get_logger(), "[EXPLORE] Frontier goals invalid detail: %s",
                  last_invalid_summary_.c_str());
      if (robotNeedsRecovery(nav_map) &&
          tryPublishRecoveryGoal(nav_map, "all_frontiers_blacklisted_or_unreachable")) {
        return;
      }
      if (all_invalid_cycles_ >= std::max(1, finish_retry_cycles_thresh_) &&
          !blacklist_reset_used_ && !blacklist_world_.empty()) {
        blacklist_world_.clear();
        blacklist_reset_used_ = true;
        all_invalid_cycles_ = 0;
        status_text_ = "state=PLAN_GOAL | clear_blacklist_once | " + last_invalid_summary_;
        RCLCPP_WARN(node_->get_logger(),
                    "[EXPLORE] All frontier goals invalid. Clear blacklist once and retry before finish.");
        return;
      }
      if (all_invalid_cycles_ >= std::max(1, finish_retry_cycles_thresh_)) {
        transition(State::FINISH, "all_frontiers_blacklisted_or_unreachable");
      } else {
        RCLCPP_WARN(node_->get_logger(),
                    "[EXPLORE] All frontier goals invalid in current cycle (%d/%d), retry instead of finishing.",
                    all_invalid_cycles_, finish_retry_cycles_thresh_);
      }
      return;
    }
    all_invalid_cycles_ = 0;
    blacklist_reset_used_ = false;
    last_invalid_summary_ = "invalid=none";

    Eigen::Vector2d goal_world = cellToWorld(*latest_map_, best.goal_cell);

    // Double safety: selection already filters out out-of-bound points.
    // Keep this guard here to avoid publishing illegal goal due to any future code path changes.
    if (!isWithinGoalBounds(goal_world)) {
      RCLCPP_WARN(node_->get_logger(),
                  "[EXPLORE] Selected goal is out of bounds (%.2f, %.2f), bound=(x<=%.2f,y<=%.2f). Replan.",
                  goal_world.x(), goal_world.y(), max_goal_x_, max_goal_y_);
      transition(State::PLAN_GOAL, "goal_out_of_bound");
      return;
    }

    publishGoal(goal_world);
    publishVisualization(*latest_map_, candidates, &best);

    current_goal_world_ = goal_world;
    goal_sent_time_ = node_->now();
    last_progress_time_ = goal_sent_time_;
    best_goal_dist_m_ = (robot_pos_ - goal_world).norm();
    waiting_planner_response_ = true;
    got_planner_response_ = false;
    status_text_ = "state=EXEC_TRAJ | goal=(" + std::to_string(goal_world.x()) + "," +
                   std::to_string(goal_world.y()) + ")";

    RCLCPP_INFO(node_->get_logger(),
                "[EXPLORE] Send goal (%.2f, %.2f), score=%.3f, dist=%.2f, cluster=%.1f, align=%.2f, clearance=%.2f",
                goal_world.x(), goal_world.y(), best.score, best.dist_m, best.cluster_size,
                best.heading_align, best.clearance_m);

    transition(State::EXEC_TRAJ, "goal_sent");
    return;
  }

  if (state_ == State::EXEC_TRAJ) {
    // EXEC cycle: wait for planner response and monitor goal reach / timeout.
    if (!current_goal_world_.has_value()) {
      status_text_ = "state=EXEC_TRAJ | goal_lost";
      transition(State::PLAN_GOAL, "goal_lost");
      return;
    }

    const double d_goal = (robot_pos_ - *current_goal_world_).norm();
    const double elapsed = (node_->now() - goal_sent_time_).seconds();
    const nav_msgs::msg::OccupancyGrid& nav_map = *latest_inflate_map_;
    if (got_planner_response_ &&
        elapsed > std::max(0.0, min_exec_time_before_goal_check_s_) &&
        d_goal < goal_reach_radius_m_) {
      consecutive_planner_timeouts_ = 0;
      blacklist_reset_used_ = false;
      status_text_ = "state=EXEC_TRAJ | goal_reached";
      addReachedGoalCooldown(*current_goal_world_);
      transition(State::PLAN_GOAL, "goal_reached");
      return;
    }
    if (got_planner_response_ && d_goal + progress_eps_m_ < best_goal_dist_m_) {
      best_goal_dist_m_ = d_goal;
      last_progress_time_ = node_->now();
    }

    if (waiting_planner_response_ && elapsed > planner_response_timeout_s_) {
      RCLCPP_WARN(node_->get_logger(),
                  "[EXPLORE] Planner response timeout for goal (%.2f, %.2f), blacklist it.",
                  current_goal_world_->x(), current_goal_world_->y());
      addBlacklist(*current_goal_world_);
      status_text_ = "state=EXEC_TRAJ | planner_timeout | consecutive=" +
                     std::to_string(consecutive_planner_timeouts_ + 1);
      current_goal_world_.reset();
      waiting_planner_response_ = false;
      got_planner_response_ = false;
      ++consecutive_planner_timeouts_;
      if (consecutive_planner_timeouts_ >= std::max(1, planner_timeout_recovery_thresh_) &&
          robotNeedsRecovery(nav_map) &&
          tryPublishRecoveryGoal(nav_map, "planner_timeout_recovery")) {
        return;
      }
      transition(State::PLAN_GOAL, "planner_timeout");
      return;
    }

    if (got_planner_response_ && elapsed > goal_exec_timeout_s_) {
      RCLCPP_WARN(node_->get_logger(),
                  "[EXPLORE] Goal execution timeout for (%.2f, %.2f), blacklist it.",
                  current_goal_world_->x(), current_goal_world_->y());
      addBlacklist(*current_goal_world_);
      status_text_ = "state=EXEC_TRAJ | exec_timeout";
      current_goal_world_.reset();
      waiting_planner_response_ = false;
      got_planner_response_ = false;
      transition(State::PLAN_GOAL, "exec_timeout");
      return;
    }

    if (got_planner_response_ &&
        (node_->now() - last_progress_time_).seconds() > stuck_timeout_s_) {
      RCLCPP_WARN(node_->get_logger(),
                  "[EXPLORE] Goal progress stalled for %.2fs at goal (%.2f, %.2f), blacklist it.",
                  (node_->now() - last_progress_time_).seconds(),
                  current_goal_world_->x(), current_goal_world_->y());
      addBlacklist(*current_goal_world_);
      status_text_ = "state=EXEC_TRAJ | stuck_timeout";
      current_goal_world_.reset();
      waiting_planner_response_ = false;
      got_planner_response_ = false;
      transition(State::PLAN_GOAL, "stuck_timeout");
      return;
    }

    return;
  }
}

bool ExploreFSM::extractFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                                  std::vector<FrontierCandidate>& candidates) const {
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  if (w <= 0 || h <= 0 || map.data.size() != static_cast<size_t>(w * h)) {
    return false;
  }

  cv::Mat frontier_mask;
  cv::Mat clearance_px;
  if (!computeClearanceField(map, frontier_mask, clearance_px)) {
    return false;
  }

  cv::Mat labels;
  const int num_labels = cv::connectedComponents(frontier_mask, labels, 8, CV_32S);
  if (num_labels <= 1) {
    return false;
  }

  std::vector<std::vector<cv::Point>> components(static_cast<size_t>(num_labels));
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int label = labels.at<int>(y, x);
      if (label > 0) {
        components[static_cast<size_t>(label)].emplace_back(x, y);
      }
    }
  }

  candidates.clear();
  candidates.reserve(static_cast<size_t>(num_labels - 1));

  const int min_clearance_cells =
      std::max(0, static_cast<int>(std::ceil(min_goal_clearance_m_ / std::max(1e-3f, map.info.resolution))));

  for (int label = 1; label < num_labels; ++label) {
    const auto& cells = components[static_cast<size_t>(label)];
    const double area = static_cast<double>(cells.size());
    if (area < static_cast<double>(min_frontier_area_px_)) {
      continue;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    int min_x = w - 1;
    int min_y = h - 1;
    int max_x = 0;
    int max_y = 0;
    for (const auto& p : cells) {
      sum_x += p.x;
      sum_y += p.y;
      min_x = std::min(min_x, p.x);
      min_y = std::min(min_y, p.y);
      max_x = std::max(max_x, p.x);
      max_y = std::max(max_y, p.y);
    }

    const cv::Point centroid(
        std::clamp(static_cast<int>(std::round(sum_x / area)), 0, w - 1),
        std::clamp(static_cast<int>(std::round(sum_y / area)), 0, h - 1));

    cv::Point frontier_cell = cells.front();
    double best_frontier_dist2 = std::numeric_limits<double>::infinity();
    for (const auto& p : cells) {
      const double dx = static_cast<double>(p.x - centroid.x);
      const double dy = static_cast<double>(p.y - centroid.y);
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_frontier_dist2) {
        best_frontier_dist2 = d2;
        frontier_cell = p;
      }
    }

    const int search_radius =
        std::max(2, static_cast<int>(std::ceil(approach_search_radius_m_ / std::max(1e-3f, map.info.resolution))));
    cv::Point best_goal = frontier_cell;
    double best_goal_score = -1e18;

    for (int y = std::max(0, min_y - search_radius); y <= std::min(h - 1, max_y + search_radius); ++y) {
      for (int x = std::max(0, min_x - search_radius); x <= std::min(w - 1, max_x + search_radius); ++x) {
        if (!isFreeCell(map, x, y) || frontier_mask.at<uint8_t>(y, x) > 0) {
          continue;
        }
        if (!isCellClear(map, x, y, min_clearance_cells)) {
          continue;
        }

        const float clearance = clearance_px.at<float>(y, x);
        if (clearance * map.info.resolution + 1e-6 < min_goal_clearance_m_) {
          continue;
        }

        const double dx = static_cast<double>(x - frontier_cell.x);
        const double dy = static_cast<double>(y - frontier_cell.y);
        const double dist2_frontier = dx * dx + dy * dy;
        const double score = 2.0 * static_cast<double>(clearance) - 0.35 * dist2_frontier;
        if (score > best_goal_score) {
          best_goal_score = score;
          best_goal = cv::Point(x, y);
        }
      }
    }

    FrontierCandidate f;
    f.frontier_cell = frontier_cell;
    f.goal_cell = best_goal;
    f.min_x = min_x;
    f.min_y = min_y;
    f.max_x = max_x;
    f.max_y = max_y;
    f.cluster_size = area;
    f.clearance_m = clearance_px.at<float>(best_goal.y, best_goal.x) * map.info.resolution;
    candidates.push_back(f);
  }

  return !candidates.empty();
}

bool ExploreFSM::computeDistanceField(const nav_msgs::msg::OccupancyGrid& map,
                                      std::vector<int>& dist,
                                      int& start_idx) const {
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  if (w <= 0 || h <= 0) {
    return false;
  }

  dist.assign(static_cast<size_t>(w * h), -1);

  // BFS source is robot cell. If robot stands in unknown/occupied cell, search nearest free cell
  // in expanding ring to get a valid source.
  cv::Point start = worldToCell(map, robot_pos_);
  if (!isInside(map, start.x, start.y)) {
    return false;
  }

  if (!isFreeCell(map, start.x, start.y)) {
    bool found = false;
    for (int r = 1; r <= 15 && !found; ++r) {
      for (int dy = -r; dy <= r && !found; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (std::abs(dx) != r && std::abs(dy) != r) {
            continue;
          }
          const int nx = start.x + dx;
          const int ny = start.y + dy;
          if (isInside(map, nx, ny) && isFreeCell(map, nx, ny)) {
            start = cv::Point(nx, ny);
            found = true;
            break;
          }
        }
      }
    }
    if (!found) {
      return false;
    }
  }

  start_idx = cellIndex(map, start.x, start.y);

  // 4-neighborhood BFS to produce shortest path distance (in grid steps)
  // from robot to every reachable free cell.
  std::queue<int> q;
  q.push(start_idx);
  dist[start_idx] = 0;

  constexpr int kDx[4] = {1, -1, 0, 0};
  constexpr int kDy[4] = {0, 0, 1, -1};

  while (!q.empty()) {
    const int id = q.front();
    q.pop();
    const int x = id % w;
    const int y = id / w;

    for (int k = 0; k < 4; ++k) {
      const int nx = x + kDx[k];
      const int ny = y + kDy[k];
      if (!isInside(map, nx, ny) || !isFreeCell(map, nx, ny)) {
        continue;
      }
      const int nid = cellIndex(map, nx, ny);
      if (dist[nid] >= 0) {
        continue;
      }
      dist[nid] = dist[id] + 1;
      q.push(nid);
    }
  }

  return true;
}

bool ExploreFSM::computeClearanceField(const nav_msgs::msg::OccupancyGrid& map,
                                       cv::Mat& frontier_mask,
                                       cv::Mat& clearance_px) const {
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  if (w <= 0 || h <= 0 || map.data.size() != static_cast<size_t>(w * h)) {
    return false;
  }

  cv::Mat free_mask(h, w, CV_8UC1, cv::Scalar(0));
  cv::Mat unknown_mask(h, w, CV_8UC1, cv::Scalar(0));

  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int id = y * w + x;
      const int8_t v = map.data[id];
      if (v < 0) {
        unknown_mask.at<uint8_t>(y, x) = 255;
      } else if (v == 0) {
        free_mask.at<uint8_t>(y, x) = 255;
      }
    }
  }

  cv::Mat raw_free_mask = free_mask.clone();
  if (frontier_close_kernel_px_ > 1) {
    const int ksize = std::max(1, frontier_close_kernel_px_ | 1);
    cv::morphologyEx(
        free_mask, free_mask, cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(ksize, ksize)));
  }
  if (frontier_open_kernel_px_ > 1) {
    const int ksize = std::max(1, frontier_open_kernel_px_ | 1);
    cv::morphologyEx(
        free_mask, free_mask, cv::MORPH_OPEN,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(ksize, ksize)));
  }

  cv::Mat unknown_dilated;
  cv::dilate(unknown_mask, unknown_dilated,
             cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));
  cv::bitwise_and(free_mask, unknown_dilated, frontier_mask);
  cv::distanceTransform(free_mask, clearance_px, cv::DIST_L2, 3);

  if (show_frontier_debug_cv_) {
    static bool window_initialized = false;
    static bool highgui_available = true;
    if (highgui_available) {
      try {
        if (!window_initialized) {
          cv::namedWindow("explore_raw_free_mask", cv::WINDOW_NORMAL);
          cv::namedWindow("explore_processed_free_mask", cv::WINDOW_NORMAL);
          cv::namedWindow("explore_frontier_mask", cv::WINDOW_NORMAL);
          window_initialized = true;
        }
        cv::Mat raw_disp, proc_disp, frontier_disp;
        cv::resize(raw_free_mask, raw_disp, cv::Size(), 4.0, 4.0, cv::INTER_NEAREST);
        cv::resize(free_mask, proc_disp, cv::Size(), 4.0, 4.0, cv::INTER_NEAREST);
        cv::resize(frontier_mask, frontier_disp, cv::Size(), 4.0, 4.0, cv::INTER_NEAREST);
        cv::imshow("explore_raw_free_mask", raw_disp);
        cv::imshow("explore_processed_free_mask", proc_disp);
        cv::imshow("explore_frontier_mask", frontier_disp);
        cv::waitKey(1);
      } catch (const cv::Exception& e) {
        highgui_available = false;
        RCLCPP_WARN(node_->get_logger(), "Disable explore frontier debug OpenCV windows: %s", e.what());
      }
    }
  }
  return true;
}

bool ExploreFSM::selectGoal(const nav_msgs::msg::OccupancyGrid& map,
                            const std::vector<int>& dist,
                            std::vector<FrontierCandidate>& candidates,
                            FrontierCandidate& best) {
  const double res = map.info.resolution;
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  bool found = false;
  double best_score = -1e18;
  int filtered_out_of_bound = 0;
  int filtered_unreachable = 0;
  int filtered_blacklisted = 0;
  int filtered_too_close = 0;
  int filtered_too_far = 0;
  int filtered_too_steep = 0;
  invalid_unreachable_world_.clear();
  invalid_out_of_bound_world_.clear();
  invalid_blacklisted_world_.clear();
  invalid_too_close_world_.clear();
  invalid_too_far_world_.clear();
  invalid_too_steep_world_.clear();

  const int search_radius =
      std::max(2, static_cast<int>(std::ceil(approach_search_radius_m_ / std::max(1e-3, res))));
  const int min_clearance_cells =
      std::max(0, static_cast<int>(std::ceil(min_goal_clearance_m_ / std::max(1e-3, res))));

  const auto refineReachableGoal = [&](FrontierCandidate& c) -> bool {
    const int current_id = cellIndex(map, c.goal_cell.x, c.goal_cell.y);
    if (current_id >= 0 && current_id < static_cast<int>(dist.size()) && dist[current_id] >= 0) {
      return true;
    }

    cv::Point best_reachable = c.goal_cell;
    double best_reachable_score = -1e18;
    bool reachable_found = false;

    for (int y = std::max(0, c.min_y - search_radius); y <= std::min(h - 1, c.max_y + search_radius); ++y) {
      for (int x = std::max(0, c.min_x - search_radius); x <= std::min(w - 1, c.max_x + search_radius); ++x) {
        if (!isFreeCell(map, x, y) || !isCellClear(map, x, y, min_clearance_cells)) {
          continue;
        }

        const int id = cellIndex(map, x, y);
        if (id < 0 || id >= static_cast<int>(dist.size()) || dist[id] < 0) {
          continue;
        }

        const double dx = static_cast<double>(x - c.frontier_cell.x);
        const double dy = static_cast<double>(y - c.frontier_cell.y);
        const double dist2_frontier = dx * dx + dy * dy;
        double slope_deg = -1.0;
        if (querySlopeDeg(cellToWorld(map, cv::Point(x, y)), slope_deg) && slope_deg > max_goal_slope_deg_) {
          continue;
        }

        double local_free_count = 0.0;
        for (int ddy = -2; ddy <= 2; ++ddy) {
          for (int ddx = -2; ddx <= 2; ++ddx) {
            if (!isInside(map, x + ddx, y + ddy)) {
              continue;
            }
            if (isFreeCell(map, x + ddx, y + ddy)) {
              local_free_count += 1.0;
            }
          }
        }

        const double score = 0.8 * local_free_count - 0.35 * dist2_frontier - 0.03 * dist[id];
        if (score > best_reachable_score) {
          best_reachable_score = score;
          best_reachable = cv::Point(x, y);
          reachable_found = true;
        }
      }
    }

    if (!reachable_found) {
      return false;
    }

    c.goal_cell = best_reachable;
    return true;
  };

  for (auto& c : candidates) {
    if (!refineReachableGoal(c)) {
      ++filtered_unreachable;
      invalid_unreachable_world_.push_back(cellToWorld(map, c.goal_cell));
      continue;
    }

    const int id = cellIndex(map, c.goal_cell.x, c.goal_cell.y);
    const Eigen::Vector2d p = cellToWorld(map, c.goal_cell);
    if (id < 0 || id >= static_cast<int>(dist.size()) || dist[id] < 0) {
      ++filtered_unreachable;
      invalid_unreachable_world_.push_back(p);
      continue;
    }

    // Hard world-frame bounds: goal x/y must not exceed configured limits.
    // This implements user-requested safety region directly in candidate filtering.
    if (!isWithinGoalBounds(p)) {
      ++filtered_out_of_bound;
      invalid_out_of_bound_world_.push_back(p);
      continue;
    }

    if (isBlacklisted(p) || isRecentlyReached(p)) {
      ++filtered_blacklisted;
      invalid_blacklisted_world_.push_back(p);
      continue;
    }

    if ((p - robot_pos_).norm() < min_goal_dist_m_) {
      ++filtered_too_close;
      invalid_too_close_world_.push_back(p);
      continue;
    }

    if ((p - robot_pos_).norm() > max_goal_dist_m_) {
      ++filtered_too_far;
      invalid_too_far_world_.push_back(p);
      continue;
    }

    double slope_deg = -1.0;
    if (querySlopeDeg(p, slope_deg)) {
      c.slope_deg = slope_deg;
      if (slope_deg > max_goal_slope_deg_) {
        ++filtered_too_steep;
        invalid_too_steep_world_.push_back(p);
        continue;
      }
    } else {
      c.slope_deg = -1.0;
    }

    // Score terms:
    // 1) prefer shorter BFS distance (1 / dist)
    // 2) prefer larger frontier cluster (likely reveals more unknown)
    // 3) prefer smaller heading change from current robot yaw
    // 4) prefer better clearance from occupied/unknown cells
    c.dist_m = std::max(1e-3, dist[id] * res);

    const Eigen::Vector2d v = p - robot_pos_;
    const double target_yaw = std::atan2(v.y(), v.x());
    const double dyaw = std::abs(normalizeAngle(target_yaw - robot_yaw_));
    c.heading_align = 0.5 * (1.0 + std::cos(dyaw));

    c.score = w_dist_ * (1.0 / c.dist_m) +
              w_cluster_ * c.cluster_size +
              w_heading_ * c.heading_align +
              w_clearance_ * c.clearance_m -
              w_slope_ * std::max(0.0, c.slope_deg) / std::max(1.0, slope_grid_max_deg_);

    if (c.score > best_score) {
      best_score = c.score;
      best = c;
      found = true;
    }
  }

  if (filtered_out_of_bound > 0) {
    RCLCPP_DEBUG(node_->get_logger(),
                 "[EXPLORE] Filtered %d frontier candidates by bounds (x<=%.2f,y<=%.2f).",
                 filtered_out_of_bound, max_goal_x_, max_goal_y_);
  }
  last_invalid_summary_ =
      "cand=" + std::to_string(candidates.size()) +                       
      " unreachable=" + std::to_string(filtered_unreachable) +            // 红色
      " bound=" + std::to_string(filtered_out_of_bound) +                 // 橙色 
      " blacklisted=" + std::to_string(filtered_blacklisted) +            // 紫色
      " too_close=" + std::to_string(filtered_too_close) +                // 青色
      " too_far=" + std::to_string(filtered_too_far) +                    // 蓝色
      " steep=" + std::to_string(filtered_too_steep);                     // 绿色

  return found;
}

bool ExploreFSM::isFreeCell(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const {
  if (!isInside(map, x, y)) {
    return false;
  }
  const int8_t v = map.data[cellIndex(map, x, y)];
  return v == 0;
}

bool ExploreFSM::isInside(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const {
  return x >= 0 && y >= 0 && x < static_cast<int>(map.info.width) && y < static_cast<int>(map.info.height);
}

int ExploreFSM::cellIndex(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const {
  return y * static_cast<int>(map.info.width) + x;
}

bool ExploreFSM::isCellClear(const nav_msgs::msg::OccupancyGrid& map, int x, int y,
                             int clearance_cells) const {
  if (!isFreeCell(map, x, y)) {
    return false;
  }

  for (int dy = -clearance_cells; dy <= clearance_cells; ++dy) {
    for (int dx = -clearance_cells; dx <= clearance_cells; ++dx) {
      if (dx * dx + dy * dy > clearance_cells * clearance_cells) {
        continue;
      }
      const int nx = x + dx;
      const int ny = y + dy;
      if (!isInside(map, nx, ny) || !isFreeCell(map, nx, ny)) {
        return false;
      }
    }
  }
  return true;
}

cv::Point ExploreFSM::worldToCell(const nav_msgs::msg::OccupancyGrid& map, const Eigen::Vector2d& p) const {
  const double res = map.info.resolution;
  const double ox = map.info.origin.position.x;
  const double oy = map.info.origin.position.y;
  const int x = static_cast<int>(std::floor((p.x() - ox) / res));
  const int y = static_cast<int>(std::floor((p.y() - oy) / res));
  return cv::Point(x, y);
}

Eigen::Vector2d ExploreFSM::cellToWorld(const nav_msgs::msg::OccupancyGrid& map, const cv::Point& c) const {
  const double res = map.info.resolution;
  const double ox = map.info.origin.position.x;
  const double oy = map.info.origin.position.y;
  return Eigen::Vector2d(ox + (c.x + 0.5) * res, oy + (c.y + 0.5) * res);
}

bool ExploreFSM::isBlacklisted(const Eigen::Vector2d& p) const {
  for (const auto& b : blacklist_world_) {
    if ((p - b.pos).norm() < blacklist_radius_m_) {
      return true;
    }
  }
  return false;
}

bool ExploreFSM::isRecentlyReached(const Eigen::Vector2d& p) const {
  for (const auto& b : reached_goal_cooldown_world_) {
    if ((p - b.pos).norm() < reached_goal_cooldown_radius_m_) {
      return true;
    }
  }
  return false;
}

bool ExploreFSM::isWithinGoalBounds(const Eigen::Vector2d& p) const {
  return p.x() <= max_goal_x_ - goal_bound_margin_m_ &&
         p.y() <= max_goal_y_ - goal_bound_margin_m_ &&
         p.x() >= goal_bound_margin_m_ &&
         p.y() >= goal_bound_margin_m_;
}

bool ExploreFSM::querySlopeDeg(const Eigen::Vector2d& p, double& slope_deg) const {
  slope_deg = -1.0;
  if (!latest_slope_map_) {
    return false;
  }

  const cv::Point cell = worldToCell(*latest_slope_map_, p);
  if (!isInside(*latest_slope_map_, cell.x, cell.y)) {
    return false;
  }

  const int id = cellIndex(*latest_slope_map_, cell.x, cell.y);
  if (id < 0 || id >= static_cast<int>(latest_slope_map_->data.size())) {
    return false;
  }

  const int8_t value = latest_slope_map_->data[static_cast<size_t>(id)];
  if (value < 0) {
    return false;
  }

  slope_deg = static_cast<double>(value) * slope_grid_max_deg_ / 100.0;
  return true;
}

bool ExploreFSM::robotNeedsRecovery(const nav_msgs::msg::OccupancyGrid& map) const {
  const cv::Point robot_cell = worldToCell(map, robot_pos_);
  if (!isInside(map, robot_cell.x, robot_cell.y)) {
    return false;
  }
  if (!isFreeCell(map, robot_cell.x, robot_cell.y)) {
    return true;
  }

  const int clearance_cells = std::max(
      1, static_cast<int>(std::ceil(recovery_trigger_clearance_m_ /
                                    std::max(1e-3, static_cast<double>(map.info.resolution)))));
  return !isCellClear(map, robot_cell.x, robot_cell.y, clearance_cells);
}

void ExploreFSM::cleanupBlacklist() {
  if (blacklist_ttl_s_ <= 0.0) {
    return;
  }
  const rclcpp::Time now = node_->now();
  blacklist_world_.erase(
      std::remove_if(blacklist_world_.begin(), blacklist_world_.end(),
                     [&](const BlacklistEntry& e) {
                       return (now - e.stamp).seconds() > blacklist_ttl_s_;
                     }),
      blacklist_world_.end());
}

void ExploreFSM::cleanupReachedGoalCooldown() {
  if (reached_goal_cooldown_s_ <= 0.0) {
    reached_goal_cooldown_world_.clear();
    return;
  }
  const rclcpp::Time now = node_->now();
  reached_goal_cooldown_world_.erase(
      std::remove_if(reached_goal_cooldown_world_.begin(), reached_goal_cooldown_world_.end(),
                     [&](const BlacklistEntry& e) {
                       return (now - e.stamp).seconds() > reached_goal_cooldown_s_;
                     }),
      reached_goal_cooldown_world_.end());
}

void ExploreFSM::addBlacklist(const Eigen::Vector2d& p) {
  if (!isBlacklisted(p)) {
    blacklist_world_.push_back(BlacklistEntry{p, node_->now()});
  }
}

void ExploreFSM::addReachedGoalCooldown(const Eigen::Vector2d& p) {
  if (!isRecentlyReached(p)) {
    reached_goal_cooldown_world_.push_back(BlacklistEntry{p, node_->now()});
  }
}

bool ExploreFSM::tryPublishRecoveryGoal(const nav_msgs::msg::OccupancyGrid& map,
                                        const std::string& trigger_reason) {
  std::vector<int> dist;
  int start_idx = -1;
  if (!computeDistanceField(map, dist, start_idx)) {
    return false;
  }

  const double res = map.info.resolution;
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  const cv::Point robot_cell = worldToCell(map, robot_pos_);
  const int max_recovery_cells =
      std::max(1, static_cast<int>(std::ceil(recovery_goal_max_dist_m_ / std::max(1e-3, res))));
  const double min_recovery_dist = std::max(0.0, recovery_goal_min_dist_m_);
  const int min_clearance_cells = std::max(
      0, static_cast<int>(std::ceil(recovery_goal_min_clearance_m_ / std::max(1e-3, res))));

  bool found = false;
  double best_score = -1e18;
  Eigen::Vector2d best_goal = robot_pos_;

  for (int y = std::max(0, robot_cell.y - max_recovery_cells);
       y <= std::min(h - 1, robot_cell.y + max_recovery_cells); ++y) {
    for (int x = std::max(0, robot_cell.x - max_recovery_cells);
         x <= std::min(w - 1, robot_cell.x + max_recovery_cells); ++x) {
      const int id = cellIndex(map, x, y);
      if (id < 0 || id >= static_cast<int>(dist.size()) || dist[id] < 0) {
        continue;
      }
      if (!isFreeCell(map, x, y) || !isCellClear(map, x, y, min_clearance_cells)) {
        continue;
      }

      const Eigen::Vector2d p = cellToWorld(map, cv::Point(x, y));
      const double d = (p - robot_pos_).norm();
      if (d < min_recovery_dist || d > recovery_goal_max_dist_m_ || !isWithinGoalBounds(p)) {
        continue;
      }
      if (isBlacklisted(p) || isRecentlyReached(p)) {
        continue;
      }

      double slope_deg = -1.0;
      if (querySlopeDeg(p, slope_deg) && slope_deg > max_goal_slope_deg_) {
        continue;
      }

      double local_clearance = 0.0;
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          if (!isInside(map, x + dx, y + dy)) {
            continue;
          }
          if (isFreeCell(map, x + dx, y + dy)) {
            local_clearance += 1.0;
          }
        }
      }

      const Eigen::Vector2d v = p - robot_pos_;
      const double target_yaw = std::atan2(v.y(), v.x());
      const double heading = 0.5 * (1.0 + std::cos(normalizeAngle(target_yaw - robot_yaw_)));
      const double slope_penalty =
          (slope_deg > 0.0) ? (w_slope_ * slope_deg / std::max(1.0, slope_grid_max_deg_)) : 0.0;
      const double score = 1.2 * local_clearance - 1.5 * d + 0.2 * heading - slope_penalty;
      if (score > best_score) {
        best_score = score;
        best_goal = p;
        found = true;
      }
    }
  }

  if (!found) {
    return false;
  }

  publishGoal(best_goal);
  current_goal_world_ = best_goal;
  goal_sent_time_ = node_->now();
  last_progress_time_ = goal_sent_time_;
  best_goal_dist_m_ = (robot_pos_ - best_goal).norm();
  waiting_planner_response_ = true;
  got_planner_response_ = false;
  all_invalid_cycles_ = 0;
  consecutive_planner_timeouts_ = 0;

  RCLCPP_WARN(node_->get_logger(),
              "[EXPLORE] Publish short recovery goal (%.2f, %.2f) due to %s.",
              best_goal.x(), best_goal.y(), trigger_reason.c_str());
  status_text_ = "state=RECOVERY | " + trigger_reason +
                 " | goal=(" + std::to_string(best_goal.x()) + "," +
                 std::to_string(best_goal.y()) + ")";
  transition(State::EXEC_TRAJ, trigger_reason);
  return true;
}

void ExploreFSM::publishGoal(const Eigen::Vector2d& p) {
  // This function only publishes validated goals. Keep a defensive check to avoid
  // sending out-of-bound coordinates from any future caller.
  if (!isWithinGoalBounds(p)) {
    RCLCPP_WARN(node_->get_logger(),
                "[EXPLORE] Refuse publishing out-of-bound goal (%.2f, %.2f), bound=(x<=%.2f,y<=%.2f).",
                p.x(), p.y(), max_goal_x_, max_goal_y_);
    return;
  }

  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = node_->now();
  goal.header.frame_id = "world";
  goal.pose.position.x = p.x();
  goal.pose.position.y = p.y();
  goal.pose.position.z = 0.0;

  const double yaw = std::atan2(p.y() - robot_pos_.y(), p.x() - robot_pos_.x());
  goal.pose.orientation.w = std::cos(0.5 * yaw);
  goal.pose.orientation.x = 0.0;
  goal.pose.orientation.y = 0.0;
  goal.pose.orientation.z = std::sin(0.5 * yaw);

  goal_pub_->publish(goal);
}

void ExploreFSM::publishVisualization(const nav_msgs::msg::OccupancyGrid& map,
                                      const std::vector<FrontierCandidate>& candidates,
                                      const FrontierCandidate* best) {
  visualization_msgs::msg::Marker frontier_marker;
  frontier_marker.header.stamp = node_->now();
  frontier_marker.header.frame_id = map.header.frame_id.empty() ? "world" : map.header.frame_id;
  frontier_marker.ns = "explore_frontier";
  frontier_marker.id = 0;
  frontier_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  frontier_marker.action = visualization_msgs::msg::Marker::ADD;
  frontier_marker.pose.orientation.w = 1.0;
  frontier_marker.scale.x = std::max(0.08, static_cast<double>(map.info.resolution) * 1.2);
  frontier_marker.scale.y = frontier_marker.scale.x;
  frontier_marker.scale.z = frontier_marker.scale.x;
  frontier_marker.color.r = 1.0f;
  frontier_marker.color.g = 0.75f;
  frontier_marker.color.b = 0.0f;
  frontier_marker.color.a = 0.95f;

  frontier_marker.points.reserve(candidates.size());
  for (const auto& c : candidates) {
    const auto p = cellToWorld(map, c.frontier_cell);
    geometry_msgs::msg::Point pt;
    pt.x = p.x();
    pt.y = p.y();
    pt.z = 0.08;
    frontier_marker.points.push_back(pt);
  }
  frontier_pub_->publish(frontier_marker);

  visualization_msgs::msg::Marker goal_marker;
  goal_marker.header = frontier_marker.header;
  goal_marker.ns = "explore_goal";
  goal_marker.id = 0;
  goal_marker.pose.orientation.w = 1.0;
  if (best != nullptr) {
    const auto p = cellToWorld(map, best->goal_cell);
    goal_marker.type = visualization_msgs::msg::Marker::SPHERE;
    goal_marker.action = visualization_msgs::msg::Marker::ADD;
    goal_marker.pose.position.x = p.x();
    goal_marker.pose.position.y = p.y();
    goal_marker.pose.position.z = 0.15;
    goal_marker.scale.x = 0.28;
    goal_marker.scale.y = 0.28;
    goal_marker.scale.z = 0.28;
    goal_marker.color.r = 0.1f;
    goal_marker.color.g = 0.55f;
    goal_marker.color.b = 1.0f;
    goal_marker.color.a = 0.98f;
  } else {
    goal_marker.action = visualization_msgs::msg::Marker::DELETE;
  }
  goal_marker_pub_->publish(goal_marker);
}

void ExploreFSM::publishStatusText() {
  if (!show_status_text_ || !status_text_pub_ || !have_odom_) {
    return;
  }

  visualization_msgs::msg::Marker text_marker;
  text_marker.header.stamp = node_->now();
  text_marker.header.frame_id = "world";
  text_marker.ns = "explore_status";
  text_marker.id = 0;
  text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker.action = visualization_msgs::msg::Marker::ADD;
  text_marker.pose.position.x = robot_pos_.x();
  text_marker.pose.position.y = robot_pos_.y();
  text_marker.pose.position.z = status_text_z_m_;
  text_marker.pose.orientation.w = 1.0;
  text_marker.scale.z = 0.28;
  text_marker.color.r = 1.0f;
  text_marker.color.g = 1.0f;
  text_marker.color.b = 1.0f;
  text_marker.color.a = 0.95f;
  text_marker.text = status_text_ + "\n" + last_invalid_summary_;
  status_text_pub_->publish(text_marker);
}

void ExploreFSM::publishInvalidGoalMarkers() {
  if (!show_invalid_goal_markers_ || !invalid_goal_pub_) {
    return;
  }

  const auto publish_list = [&](int id, const std::string& ns,
                                const std::vector<Eigen::Vector2d>& pts,
                                float r, float g, float b) {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = node_->now();
    marker.header.frame_id = "world";
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = pts.empty() ? visualization_msgs::msg::Marker::DELETE
                                : visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.12;
    marker.scale.y = 0.12;
    marker.scale.z = 0.12;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = 0.95f;
    marker.points.reserve(pts.size());
    for (const auto& p : pts) {
      geometry_msgs::msg::Point pt;
      pt.x = p.x();
      pt.y = p.y();
      pt.z = 0.06;
      marker.points.push_back(pt);
    }
    invalid_goal_pub_->publish(marker);
  };

  publish_list(0, "invalid_unreachable", invalid_unreachable_world_, 1.0f, 0.1f, 0.1f);
  publish_list(1, "invalid_bound", invalid_out_of_bound_world_, 1.0f, 0.8f, 0.1f);
  publish_list(2, "invalid_blacklist", invalid_blacklisted_world_, 0.7f, 0.1f, 1.0f);
  publish_list(3, "invalid_too_close", invalid_too_close_world_, 0.1f, 1.0f, 1.0f);
  publish_list(4, "invalid_too_far", invalid_too_far_world_, 0.2f, 0.6f, 1.0f);
  publish_list(5, "invalid_too_steep", invalid_too_steep_world_, 0.3f, 1.0f, 0.3f);
}

void ExploreFSM::publishKnownUnknownGrids(const nav_msgs::msg::OccupancyGrid& map) {
  nav_msgs::msg::OccupancyGrid known = map;
  nav_msgs::msg::OccupancyGrid unknown = map;
  known.header.stamp = node_->now();
  unknown.header.stamp = known.header.stamp;

  for (size_t i = 0; i < map.data.size(); ++i) {
    const int8_t v = map.data[i];
    known.data[i] = (v >= 0) ? 100 : -1;
    unknown.data[i] = (v < 0) ? 100 : -1;
  }

  known_grid_pub_->publish(known);
  unknown_grid_pub_->publish(unknown);
}

void ExploreFSM::publishDebugSignals(const nav_msgs::msg::OccupancyGrid& map) {
  if (!enable_debug_bool_publish_) {
    return;
  }

  const bool need_recovery = robotNeedsRecovery(map);
  const bool goal_gate_open =
      got_planner_response_ &&
      ((node_->now() - goal_sent_time_).seconds() > std::max(0.0, min_exec_time_before_goal_check_s_));

  std_msgs::msg::Bool waiting_msg;
  waiting_msg.data = waiting_planner_response_;
  waiting_planner_pub_->publish(waiting_msg);

  std_msgs::msg::Bool got_msg;
  got_msg.data = got_planner_response_;
  got_planner_pub_->publish(got_msg);

  std_msgs::msg::Bool recovery_msg;
  recovery_msg.data = need_recovery;
  robot_need_recovery_pub_->publish(recovery_msg);

  std_msgs::msg::Bool gate_msg;
  gate_msg.data = goal_gate_open;
  goal_reached_gate_pub_->publish(gate_msg);

  std_msgs::msg::Float64MultiArray dbg;
  dbg.data = {
      static_cast<double>(state_ == State::EXEC_TRAJ),
      current_goal_world_.has_value() ? (robot_pos_ - *current_goal_world_).norm() : -1.0,
      goal_reach_radius_m_,
      min_goal_dist_m_,
      waiting_planner_response_ ? 1.0 : 0.0,
      got_planner_response_ ? 1.0 : 0.0,
      need_recovery ? 1.0 : 0.0,
      goal_gate_open ? 1.0 : 0.0,
  };
  debug_values_pub_->publish(dbg);
}

void ExploreFSM::transition(State next, const std::string& reason) {
  if (state_ == next) {
    return;
  }

  auto toString = [](State s) {
    switch (s) {
      case State::INIT:
        return "INIT";
      case State::WAIT_DATA:
        return "WAIT_DATA";
      case State::PLAN_GOAL:
        return "PLAN_GOAL";
      case State::EXEC_TRAJ:
        return "EXEC_TRAJ";
      case State::FINISH:
        return "FINISH";
      default:
        return "UNKNOWN";
    }
  };

  RCLCPP_INFO(node_->get_logger(), "[EXPLORE_FSM] %s -> %s (%s)",
              toString(state_), toString(next), reason.c_str());
  state_ = next;
  status_text_ = std::string("fsm=") + toString(next) + " | reason=" + reason;
}

}  // namespace explore_manage
