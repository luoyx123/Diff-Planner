#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <quadrotor_msgs/msg/goal_set.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>
#include <traj_utils/msg/minco_traj.hpp>

#define UDP_PORT 8081
#define BUF_LEN 1048576

using namespace std;

int udp_server_fd_, udp_send_fd_;
rclcpp::Node::SharedPtr node_;

rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr other_odoms_sub_;
rclcpp::Subscription<traj_utils::msg::MINCOTraj>::SharedPtr one_traj_sub_;
rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr mandatory_stop_sub_;
rclcpp::Subscription<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_sub_;
rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr other_odoms_pub_;
rclcpp::Publisher<traj_utils::msg::MINCOTraj>::SharedPtr one_traj_pub_;
rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr mandatory_stop_pub_;
rclcpp::Publisher<quadrotor_msgs::msg::GoalSet>::SharedPtr goal_pub_;
rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;

string udp_ip_;
int drone_id_;
double odom_broadcast_freq_;
char udp_recv_buf_[BUF_LEN], udp_send_buf_[BUF_LEN];
struct sockaddr_in addr_udp_send_;

nav_msgs::msg::Odometry odom_msg_;
traj_utils::msg::MINCOTraj minco_traj_msg_;
std_msgs::msg::Empty stop_msg_;
quadrotor_msgs::msg::GoalSet goal_msg_;
sensor_msgs::msg::Joy joy_msg_;

enum MESSAGE_TYPE
{
  ODOM = 100,
  ONE_TRAJ,
  STOP,
  GOAL,
  JOY
};

int init_broadcast(const char *ip, const int port)
{
  int fd;

  if ((fd = socket(AF_INET, SOCK_DGRAM, 0)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "[bridge_node] Socket sender creation error!");
    exit(EXIT_FAILURE);
  }

  int so_broadcast = 1;
  if (setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &so_broadcast, sizeof(so_broadcast)) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "Error in setting Broadcast option");
    exit(EXIT_FAILURE);
  }

  addr_udp_send_.sin_family = AF_INET;
  addr_udp_send_.sin_port = htons(port);

  if (inet_pton(AF_INET, ip, &addr_udp_send_.sin_addr) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "Invalid address/Address not supported");
    return -1;
  }

  return fd;
}

int udp_bind_to_port(const int port, int &server_fd)
{
  struct sockaddr_in address;
  int opt = 1;

  if ((server_fd = socket(AF_INET, SOCK_DGRAM, 0)) == 0)
  {
    perror("socket failed");
    exit(EXIT_FAILURE);
  }

  if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt)))
  {
    perror("setsockopt");
    exit(EXIT_FAILURE);
  }

  address.sin_family = AF_INET;
  address.sin_addr.s_addr = INADDR_ANY;
  address.sin_port = htons(port);

  if (bind(server_fd, (struct sockaddr *)&address, sizeof(address)) < 0)
  {
    perror("bind failed");
    exit(EXIT_FAILURE);
  }

  return server_fd;
}

template <typename T>
int serialize_topic(const MESSAGE_TYPE msg_type, const T &msg)
{
  auto ptr = reinterpret_cast<uint8_t *>(udp_send_buf_);

  *reinterpret_cast<MESSAGE_TYPE *>(ptr) = msg_type;
  ptr += sizeof(MESSAGE_TYPE);

  rclcpp::Serialization<T> serializer;
  rclcpp::SerializedMessage serialized_msg;
  serializer.serialize_message(&msg, &serialized_msg);

  const auto &rmw_msg = serialized_msg.get_rcl_serialized_message();
  uint32_t msg_size = static_cast<uint32_t>(rmw_msg.buffer_length);

  *reinterpret_cast<uint32_t *>(ptr) = msg_size;
  ptr += sizeof(uint32_t);

  memcpy(ptr, rmw_msg.buffer, msg_size);
  return static_cast<int>(msg_size + sizeof(MESSAGE_TYPE) + sizeof(uint32_t));
}

template <typename T>
int deserialize_topic(T &msg)
{
  auto ptr = reinterpret_cast<uint8_t *>(udp_recv_buf_ + sizeof(MESSAGE_TYPE));

  uint32_t msg_size = *reinterpret_cast<uint32_t *>(ptr);
  ptr += sizeof(uint32_t);

  rclcpp::SerializedMessage serialized_msg(msg_size);
  auto &rmw_msg = serialized_msg.get_rcl_serialized_message();
  memcpy(rmw_msg.buffer, ptr, msg_size);
  rmw_msg.buffer_length = msg_size;

  rclcpp::Serialization<T> serializer;
  serializer.deserialize_message(&serialized_msg, &msg);

  return static_cast<int>(msg_size + sizeof(MESSAGE_TYPE) + sizeof(uint32_t));
}

void odom_sub_udp_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  static rclcpp::Time t_last(0, 0, RCL_ROS_TIME);
  const rclcpp::Time t_now = node_->now();
  if ((t_now - t_last).seconds() * odom_broadcast_freq_ < 1.0)
  {
    return;
  }
  t_last = t_now;

  nav_msgs::msg::Odometry odom = *msg;
  odom.child_frame_id = string("drone_") + std::to_string(drone_id_);

  int len = serialize_topic(MESSAGE_TYPE::ODOM, odom);

  if (sendto(udp_send_fd_, udp_send_buf_, len, 0, (struct sockaddr *)&addr_udp_send_, sizeof(addr_udp_send_)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "UDP SEND ERROR (ODOM)");
  }
}

void one_traj_sub_udp_cb(const traj_utils::msg::MINCOTraj::SharedPtr msg)
{
  int len = serialize_topic(MESSAGE_TYPE::ONE_TRAJ, *msg);

  if (sendto(udp_send_fd_, udp_send_buf_, len, 0, (struct sockaddr *)&addr_udp_send_, sizeof(addr_udp_send_)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "UDP SEND ERROR (ONE_TRAJ)");
  }
}

void mandatory_stop_sub_udp_cb(const std_msgs::msg::Empty::SharedPtr msg)
{
  int len = serialize_topic(MESSAGE_TYPE::STOP, *msg);

  if (sendto(udp_send_fd_, udp_send_buf_, len, 0, (struct sockaddr *)&addr_udp_send_, sizeof(addr_udp_send_)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "UDP SEND ERROR (STOP)");
  }
}

void goal_sub_udp_cb(const quadrotor_msgs::msg::GoalSet::SharedPtr msg)
{
  int len = serialize_topic(MESSAGE_TYPE::GOAL, *msg);

  if (sendto(udp_send_fd_, udp_send_buf_, len, 0, (struct sockaddr *)&addr_udp_send_, sizeof(addr_udp_send_)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "UDP SEND ERROR (GOAL)");
  }
}

void joy_sub_udp_cb(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  int len = serialize_topic(MESSAGE_TYPE::JOY, *msg);

  if (sendto(udp_send_fd_, udp_send_buf_, len, 0, (struct sockaddr *)&addr_udp_send_, sizeof(addr_udp_send_)) <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "UDP SEND ERROR (JOY)");
  }
}

void udp_recv_fun()
{
  int valread;
  struct sockaddr_in addr_client;
  socklen_t addr_len = sizeof(addr_client);

  if (udp_bind_to_port(UDP_PORT, udp_server_fd_) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "[bridge_node] Socket receiver creation error!");
    exit(EXIT_FAILURE);
  }

  while (rclcpp::ok())
  {
    valread = recvfrom(udp_server_fd_, udp_recv_buf_, BUF_LEN, 0, (struct sockaddr *)&addr_client, &addr_len);
    if (valread < 0)
    {
      perror("recvfrom() < 0, error:");
      continue;
    }

    char *ptr = udp_recv_buf_;
    switch (*reinterpret_cast<MESSAGE_TYPE *>(ptr))
    {
    case MESSAGE_TYPE::ODOM:
      if (valread == deserialize_topic(odom_msg_))
      {
        other_odoms_pub_->publish(odom_msg_);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Received length mismatch (ODOM)");
      }
      break;

    case MESSAGE_TYPE::ONE_TRAJ:
      if (valread == deserialize_topic(minco_traj_msg_))
      {
        one_traj_pub_->publish(minco_traj_msg_);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Received length mismatch (ONE_TRAJ)");
      }
      break;

    case MESSAGE_TYPE::STOP:
      if (valread == deserialize_topic(stop_msg_))
      {
        mandatory_stop_pub_->publish(stop_msg_);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Received length mismatch (STOP)");
      }
      break;

    case MESSAGE_TYPE::GOAL:
      if (valread == deserialize_topic(goal_msg_))
      {
        goal_pub_->publish(goal_msg_);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Received length mismatch (GOAL)");
      }
      break;

    case MESSAGE_TYPE::JOY:
      if (valread == deserialize_topic(joy_msg_))
      {
        joy_pub_->publish(joy_msg_);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Received length mismatch (JOY)");
      }
      break;

    default:
      RCLCPP_ERROR(node_->get_logger(), "Unknown received message type");
      break;
    }
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  node_ = std::make_shared<rclcpp::Node>("swarm_bridge_udp");

  node_->declare_parameter<string>("broadcast_ip", "127.0.0.255");
  node_->declare_parameter<int>("drone_id", -1);
  node_->declare_parameter<double>("odom_max_freq", 1000.0);

  node_->get_parameter("broadcast_ip", udp_ip_);
  node_->get_parameter("drone_id", drone_id_);
  node_->get_parameter("odom_max_freq", odom_broadcast_freq_);

  if (drone_id_ == -1)
  {
    RCLCPP_WARN(node_->get_logger(), "[swarm bridge] Wrong drone_id!");
    return -1;
  }

  other_odoms_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "my_odom", 10, odom_sub_udp_cb);
  other_odoms_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/others_odom", 10);

  one_traj_sub_ = node_->create_subscription<traj_utils::msg::MINCOTraj>(
      "/broadcast_traj_from_planner", 100, one_traj_sub_udp_cb);
  one_traj_pub_ = node_->create_publisher<traj_utils::msg::MINCOTraj>("/broadcast_traj_to_planner", 100);

  goal_sub_ = node_->create_subscription<quadrotor_msgs::msg::GoalSet>(
      "/goal_user2brig", 100, goal_sub_udp_cb);
  goal_pub_ = node_->create_publisher<quadrotor_msgs::msg::GoalSet>("/goal_brig2plner", 100);

  joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
      "/joystick_from_users", 100, joy_sub_udp_cb);
  joy_pub_ = node_->create_publisher<sensor_msgs::msg::Joy>("/joystick_from_bridge", 100);

  std::thread udp_recv_thd(udp_recv_fun);
  udp_recv_thd.detach();

  rclcpp::sleep_for(std::chrono::milliseconds(100));
  udp_send_fd_ = init_broadcast(udp_ip_.c_str(), UDP_PORT);

  std::cout << "[ros2_udp_bridge] start running" << std::endl;
  rclcpp::spin(node_);

  close(udp_server_fd_);
  close(udp_send_fd_);
  rclcpp::shutdown();
  return 0;
}
