#pragma once

#include <rclcpp/rclcpp.hpp>

class TrackingNode : public rclcpp::Node {
public:
  explicit TrackingNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : rclcpp::Node("tracking_manage_node", options) {}
};
