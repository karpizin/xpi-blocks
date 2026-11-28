// Parameter helpers that accept what launch files and YAML actually pass.
//
// launch_ros turns '2' into an integer and '2.0' into a double, and an empty list has no
// element type; a statically typed rclcpp parameter rejects the "wrong" one with an
// exception at startup. These helpers declare the parameter with dynamic typing and convert.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace xpi_realtime
{

double declare_number(rclcpp::Node & node, const std::string & name, double default_value,
  const std::string & description = "");

int64_t declare_int(rclcpp::Node & node, const std::string & name, int64_t default_value,
  const std::string & description = "");

bool declare_bool(rclcpp::Node & node, const std::string & name, bool default_value,
  const std::string & description = "");

std::string declare_string(rclcpp::Node & node, const std::string & name,
  const std::string & default_value, const std::string & description = "");

// Integer list; also accepts an empty list, a list of numeric strings, or a string like "[22, 23]".
std::vector<int64_t> declare_int_list(rclcpp::Node & node, const std::string & name,
  const std::string & description = "");

}  // namespace xpi_realtime
