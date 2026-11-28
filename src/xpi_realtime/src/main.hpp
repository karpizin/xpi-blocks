// Shared main(): spin one node; exit 1 when the hardware is missing (no silent mock).
#pragma once

#include <cstdio>
#include <memory>

#include "rclcpp/rclcpp.hpp"

template<typename NodeT>
int run_node(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<NodeT>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
