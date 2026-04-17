#include <rclcpp/rclcpp.hpp>

#include "tracking_manage/TrackingManager.h"
#include "tracking_manage/TrackingNode.h"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<TrackingNode>();
  TrackingManager manager;
  manager.init(node);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
