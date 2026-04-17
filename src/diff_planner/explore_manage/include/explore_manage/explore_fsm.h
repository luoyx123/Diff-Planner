#ifndef EXPLORE_MANAGE_EXPLORE_FSM_H_
#define EXPLORE_MANAGE_EXPLORE_FSM_H_

#include <Eigen/Eigen>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <opencv2/core.hpp>

#include <optional>
#include <queue>
#include <string>
#include <limits>
#include <vector>

namespace explore_manage {

class ExploreFSM {
 public:
  void init(const rclcpp::Node::SharedPtr& node);

 private:
  enum class State {
    INIT,
    WAIT_DATA,
    PLAN_GOAL,
    EXEC_TRAJ,
    FINISH,
  };

  struct FrontierCandidate {
    cv::Point frontier_cell;
    cv::Point goal_cell;
    double cluster_size{0.0};
    double dist_m{0.0};
    double heading_align{0.0};
    double clearance_m{0.0};
    double score{0.0};
  };

  struct BlacklistEntry {
    Eigen::Vector2d pos{Eigen::Vector2d::Zero()};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  rclcpp::Node::SharedPtr node_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<traj_utils::msg::PolyTraj>::SharedPtr traj_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr frontier_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr goal_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr status_text_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr invalid_goal_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr known_grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr unknown_grid_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  Eigen::Vector2d robot_pos_{Eigen::Vector2d::Zero()};
  double robot_yaw_{0.0};
  bool have_odom_{false};

  State state_{State::INIT};
  bool auto_start_{true};

  std::vector<BlacklistEntry> blacklist_world_;
  std::optional<Eigen::Vector2d> current_goal_world_;

  rclcpp::Time goal_sent_time_{0, 0, RCL_ROS_TIME};
  bool waiting_planner_response_{false};
  bool got_planner_response_{false};

  double timer_period_sec_{0.5};
  int min_frontier_area_px_{5};
  double blacklist_radius_m_{0.5};
  double goal_reach_radius_m_{0.6};
  double planner_response_timeout_s_{2.0};
  double goal_exec_timeout_s_{20.0};
  double min_goal_dist_m_{0.8};
  double min_goal_clearance_m_{0.2};
  double approach_search_radius_m_{1.5};
  double stuck_timeout_s_{4.0};
  double progress_eps_m_{0.25};
  double max_goal_dist_m_{5.0};
  int no_frontier_cycles_thresh_{3};
  int frontier_close_kernel_px_{5};
  int frontier_open_kernel_px_{3};
  double blacklist_ttl_s_{25.0};
  int planner_timeout_recovery_thresh_{2};
  double recovery_goal_min_dist_m_{0.3};
  double recovery_goal_max_dist_m_{1.5};
  double recovery_goal_min_clearance_m_{0.05};
  double recovery_trigger_clearance_m_{0.18};
  int finish_retry_cycles_thresh_{3};
  double goal_bound_margin_m_{0.7};
  bool show_status_text_{true};
  double status_text_z_m_{0.9};
  bool show_invalid_goal_markers_{true};

  double w_dist_{1.0};
  double w_cluster_{0.02};
  double w_heading_{0.2};
  double w_clearance_{0.35};

  // Hard upper bounds for exploration goal in world frame.
  // A selected goal must satisfy x <= max_goal_x_ and y <= max_goal_y_.
  double max_goal_x_{14.0};
  double max_goal_y_{28.0};
  int no_frontier_cycles_{0};
  int all_invalid_cycles_{0};
  int consecutive_planner_timeouts_{0};
  bool blacklist_reset_used_{false};
  double best_goal_dist_m_{std::numeric_limits<double>::infinity()};
  rclcpp::Time last_progress_time_{0, 0, RCL_ROS_TIME};

  std::string map_topic_{"/grid_map/occupancy2d_global"};
  std::string odom_topic_{"/odom_world"};
  std::string traj_topic_{"/planning/trajectory"};
  std::string goal_topic_{"/goal_pose"};
  std::string frontier_vis_topic_{"explore/frontiers"};
  std::string goal_vis_topic_{"explore/goal_marker"};
  std::string status_text_topic_{"explore/status_text"};
  std::string invalid_goal_topic_{"explore/invalid_goals"};
  std::string known_grid_topic_{"explore/known_grid"};
  std::string unknown_grid_topic_{"explore/unknown_grid"};
  std::string status_text_{"EXPLORE: INIT"};
  std::string last_invalid_summary_{"invalid=none"};
  std::vector<Eigen::Vector2d> invalid_unreachable_world_;
  std::vector<Eigen::Vector2d> invalid_out_of_bound_world_;
  std::vector<Eigen::Vector2d> invalid_blacklisted_world_;
  std::vector<Eigen::Vector2d> invalid_too_close_world_;
  std::vector<Eigen::Vector2d> invalid_too_far_world_;

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void trajCallback(const traj_utils::msg::PolyTraj::SharedPtr msg);
  void timerCallback();

  bool extractFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                        std::vector<FrontierCandidate>& candidates) const;
  bool computeDistanceField(const nav_msgs::msg::OccupancyGrid& map,
                            std::vector<int>& dist,
                            int& start_idx) const;
  bool computeClearanceField(const nav_msgs::msg::OccupancyGrid& map,
                             cv::Mat& frontier_mask,
                             cv::Mat& clearance_px) const;
  bool selectGoal(const nav_msgs::msg::OccupancyGrid& map,
                  const std::vector<int>& dist,
                  std::vector<FrontierCandidate>& candidates,
                  FrontierCandidate& best);

  bool isFreeCell(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const;
  bool isInside(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const;
  int cellIndex(const nav_msgs::msg::OccupancyGrid& map, int x, int y) const;
  bool isCellClear(const nav_msgs::msg::OccupancyGrid& map, int x, int y, int clearance_cells) const;

  cv::Point worldToCell(const nav_msgs::msg::OccupancyGrid& map, const Eigen::Vector2d& p) const;
  Eigen::Vector2d cellToWorld(const nav_msgs::msg::OccupancyGrid& map, const cv::Point& c) const;

  bool isBlacklisted(const Eigen::Vector2d& p) const;
  bool isWithinGoalBounds(const Eigen::Vector2d& p) const;
  bool robotNeedsRecovery(const nav_msgs::msg::OccupancyGrid& map) const;
  void cleanupBlacklist();
  void addBlacklist(const Eigen::Vector2d& p);
  bool tryPublishRecoveryGoal(const nav_msgs::msg::OccupancyGrid& map,
                              const std::string& trigger_reason);
  void publishGoal(const Eigen::Vector2d& p);
  void publishVisualization(const nav_msgs::msg::OccupancyGrid& map,
                            const std::vector<FrontierCandidate>& candidates,
                            const FrontierCandidate* best);
  void publishStatusText();
  void publishInvalidGoalMarkers();
  void publishKnownUnknownGrids(const nav_msgs::msg::OccupancyGrid& map);
  void transition(State next, const std::string& reason);
};

}  // namespace explore_manage

#endif  // EXPLORE_MANAGE_EXPLORE_FSM_H_
