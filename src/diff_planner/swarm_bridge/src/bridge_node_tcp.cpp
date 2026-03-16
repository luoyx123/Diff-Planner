#include <rclcpp/rclcpp.hpp>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <quadrotor_msgs/msg/goal_set.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <traj_utils/msg/minco_traj.hpp>

#include "reliable_bridge.hpp"

using namespace std;

rclcpp::Node::SharedPtr node_;

std::vector<int> id_list_;
std::vector<string> ip_list_;

rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr other_odoms_sub_;
rclcpp::Subscription<traj_utils::msg::MINCOTraj>::SharedPtr one_traj_sub_;
rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joystick_sub_;
rclcpp::Subscription<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_sub_;
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr object_odoms_sub_;
rclcpp::Subscription<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_exploration_sub_;
rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr star_cvx_sub_;
rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr frontier_sub_;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr other_odoms_pub_;
rclcpp::Publisher<traj_utils::msg::MINCOTraj>::SharedPtr one_traj_pub_;
rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joystick_pub_;
rclcpp::Publisher<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_pub_;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr object_odoms_pub_;
rclcpp::Publisher<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_exploration_pub_;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr star_cvx_pub_;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr frontier_pub_;

int self_id_;
int self_id_in_bridge_;
int drone_num_;
int ground_station_num_;
double odom_broadcast_freq_;
bool is_groundstation_;

unique_ptr<ReliableBridge> bridge;

inline int remap_ground_station_id(int id)
{
  return id + drone_num_;
}

template <typename T>
int send_to_all_drone_except_me(const string &topic, T &msg)
{
  int err_code = 0;
  for (int i = 0; i < drone_num_; ++i)
  {
    if (i == self_id_in_bridge_)
    {
      continue;
    }
    err_code += bridge->send_msg_to_one(i, topic, msg);
    if (err_code < 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR %s !!", typeid(T).name());
    }
  }
  return err_code;
}

template <typename T>
int send_to_all_groundstation_except_me(const string &topic, T &msg)
{
  int err_code = 0;
  for (int i = 0; i < ground_station_num_; ++i)
  {
    int ind = remap_ground_station_id(i);
    if (ind == self_id_in_bridge_)
    {
      continue;
    }
    err_code += bridge->send_msg_to_one(ind, topic, msg);
    if (err_code < 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR %s !!", typeid(T).name());
    }
  }
  return err_code;
}

void register_callbak_to_all_groundstation(const string &topic_name, function<void(int, BridgeSerializedMessage &)> callback)
{
  for (int i = 0; i < ground_station_num_; ++i)
  {
    int ind = remap_ground_station_id(i);
    if (ind == self_id_in_bridge_)
    {
      continue;
    }
    bridge->register_callback(ind, topic_name, callback);
  }
}

void register_callbak_to_all_drones(const string &topic_name, function<void(int, BridgeSerializedMessage &)> callback)
{
  for (int i = 0; i < drone_num_; ++i)
  {
    if (i == self_id_in_bridge_)
    {
      continue;
    }
    bridge->register_callback(i, topic_name, callback);
  }
}

void odom_sub_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  static rclcpp::Time t_last(0, 0, RCL_ROS_TIME);
  const rclcpp::Time t_now = node_->now();
  if ((t_now - t_last).seconds() * odom_broadcast_freq_ < 1.0)
  {
    return;
  }
  t_last = t_now;

  nav_msgs::msg::Odometry local = *msg;
  local.child_frame_id = string("drone_") + std::to_string(self_id_);

  other_odoms_pub_->publish(local);
  send_to_all_drone_except_me("/odom", local);
  send_to_all_groundstation_except_me("/odom", local);
}

void object_odom_sub_udp_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  nav_msgs::msg::Odometry local = *msg;
  local.child_frame_id = string("obj_") + std::to_string(self_id_);

  object_odoms_pub_->publish(local);
  send_to_all_drone_except_me("/object_odom", local);
  send_to_all_groundstation_except_me("/object_odom", local);
}

void one_traj_sub_cb(const traj_utils::msg::MINCOTraj::SharedPtr msg)
{
  one_traj_pub_->publish(*msg);
  if (bridge->send_msg_to_all("/traj_from_planner", *msg))
  {
    RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR (ONE_TRAJ)!!!");
  }
}

void joystick_sub_cb(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  joystick_pub_->publish(*msg);
  send_to_all_drone_except_me("/joystick", *msg);
}

void goal_sub_cb(const quadrotor_msgs::msg::GoalSet::SharedPtr msg)
{
  if (msg->drone_id == self_id_in_bridge_)
  {
    goal_pub_->publish(*msg);
    return;
  }

  if (bridge->send_msg_to_one(msg->drone_id, "/goal", *msg) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR (GOAL)!!!");
  }
}

void goal_exploration_sub_cb(const quadrotor_msgs::msg::GoalSet::SharedPtr msg)
{
  if (bridge->send_msg_to_all("/goal_exploration", *msg))
  {
    RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR (goal_exploration)!!!");
  }
}

void star_cvx_sub_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (bridge->send_msg_to_all("/star_cvx", *msg))
  {
    RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR (star_cvx)!!!");
  }
}

void frontier_sub_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (bridge->send_msg_to_all("/frontier", *msg))
  {
    RCLCPP_ERROR(node_->get_logger(), "[Bridge] SEND ERROR (frontier)!!!");
  }
}

void odom_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  nav_msgs::msg::Odometry odom_msg;
  bridge_deserialize_message(m, odom_msg);
  other_odoms_pub_->publish(odom_msg);
}

void object_odom_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  nav_msgs::msg::Odometry object_odom_msg;
  bridge_deserialize_message(m, object_odom_msg);
  object_odoms_pub_->publish(object_odom_msg);
}

void goal_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  quadrotor_msgs::msg::GoalSet goal_msg;
  bridge_deserialize_message(m, goal_msg);
  goal_pub_->publish(goal_msg);
}

void traj_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  traj_utils::msg::MINCOTraj traj_msg;
  bridge_deserialize_message(m, traj_msg);
  one_traj_pub_->publish(traj_msg);
}

void joystick_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  sensor_msgs::msg::Joy joystick_msg;
  bridge_deserialize_message(m, joystick_msg);
  joystick_pub_->publish(joystick_msg);
}

void goal_exploration_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  quadrotor_msgs::msg::GoalSet goal_msg;
  bridge_deserialize_message(m, goal_msg);
  goal_exploration_pub_->publish(goal_msg);
}

void star_cvx_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  sensor_msgs::msg::PointCloud2 point_msg;
  bridge_deserialize_message(m, point_msg);
  star_cvx_pub_->publish(point_msg);
}

void frontier_bridge_cb(int ID, BridgeSerializedMessage &m)
{
  (void)ID;
  sensor_msgs::msg::PointCloud2 point_msg;
  bridge_deserialize_message(m, point_msg);
  frontier_pub_->publish(point_msg);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  node_ = std::make_shared<rclcpp::Node>("swarm_bridge_tcp");

  node_->declare_parameter<int>("self_id", -1);
  node_->declare_parameter<bool>("is_ground_station", false);
  node_->declare_parameter<int>("drone_num", 0);
  node_->declare_parameter<int>("ground_station_num", 0);
  node_->declare_parameter<double>("odom_max_freq", 1000.0);

  node_->get_parameter("self_id", self_id_);
  node_->get_parameter("is_ground_station", is_groundstation_);
  node_->get_parameter("drone_num", drone_num_);
  node_->get_parameter("ground_station_num", ground_station_num_);
  node_->get_parameter("odom_max_freq", odom_broadcast_freq_);

  id_list_.resize(drone_num_ + ground_station_num_);
  ip_list_.resize(drone_num_ + ground_station_num_);
  for (int i = 0; i < drone_num_ + ground_station_num_; ++i)
  {
    const string key = (i < drone_num_) ? ("drone_ip_" + to_string(i)) : ("ground_station_ip_" + to_string(i - drone_num_));
    node_->declare_parameter<string>(key, "127.0.0.1");
    node_->get_parameter(key, ip_list_[i]);
    id_list_[i] = i;
  }

  self_id_in_bridge_ = self_id_;
  if (is_groundstation_)
  {
    self_id_in_bridge_ = remap_ground_station_id(self_id_);
  }

  if (self_id_in_bridge_ < 0 || self_id_in_bridge_ > 99)
  {
    RCLCPP_WARN(node_->get_logger(), "[swarm bridge] Wrong self_id!");
    return -1;
  }

  bridge.reset(new ReliableBridge(self_id_in_bridge_, ip_list_, id_list_, 100000));

  other_odoms_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("my_odom", 10, odom_sub_cb);
  other_odoms_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/others_odom", 10);
  register_callbak_to_all_drones("/odom", odom_bridge_cb);

  object_odoms_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("/object_odom_dtc2brig", 10, object_odom_sub_udp_cb);
  object_odoms_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/object_odom_brig2plner", 10);
  register_callbak_to_all_drones("/object_odom", object_odom_bridge_cb);

  one_traj_sub_ = node_->create_subscription<traj_utils::msg::MINCOTraj>("/broadcast_traj_from_planner", 100, one_traj_sub_cb);
  one_traj_pub_ = node_->create_publisher<traj_utils::msg::MINCOTraj>("/broadcast_traj_to_planner", 100);
  bridge->register_callback_for_all("/traj_from_planner", traj_bridge_cb);

  joystick_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>("/joystick_from_users", 100, joystick_sub_cb);
  joystick_pub_ = node_->create_publisher<sensor_msgs::msg::Joy>("/joystick_from_bridge", 100);
  register_callbak_to_all_groundstation("/joystick", joystick_bridge_cb);

  goal_sub_ = node_->create_subscription<quadrotor_msgs::msg::GoalSet>("/goal_user2brig", 100, goal_sub_cb);
  goal_pub_ = node_->create_publisher<quadrotor_msgs::msg::GoalSet>("/goal_brig2plner", 100);
  register_callbak_to_all_groundstation("/goal", goal_bridge_cb);

  rclcpp::spin(node_);

  bridge->StopThread();
  rclcpp::shutdown();
  return 0;
}
