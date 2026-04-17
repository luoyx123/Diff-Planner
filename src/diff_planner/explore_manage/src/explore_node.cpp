#include <rclcpp/rclcpp.hpp>

#include <explore_manage/explore_fsm.h>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("explore_manage_node");

  explore_manage::ExploreFSM fsm;
  fsm.init(node);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
