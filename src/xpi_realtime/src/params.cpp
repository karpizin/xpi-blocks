#include "xpi_realtime/params.hpp"

#include <cctype>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace xpi_realtime
{

namespace
{
rclcpp::ParameterValue declare(rclcpp::Node & node, const std::string & name,
  const rclcpp::ParameterValue & def, const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = description;
  d.dynamic_typing = true;
  return node.declare_parameter(name, def, d);
}

[[noreturn]] void bad_type(const std::string & name, const rclcpp::ParameterValue & v,
  const char * expected)
{
  throw std::invalid_argument("parameter '" + name + "' must be " + expected + ", got " +
          rclcpp::to_string(v));
}

int64_t parse_int(const std::string & name, const std::string & s)
{
  try {
    size_t used = 0;
    const int64_t v = std::stoll(s, &used);
    if (used == s.size()) {
      return v;
    }
  } catch (const std::exception &) {
  }
  throw std::invalid_argument("parameter '" + name + "': '" + s + "' is not an integer");
}
}  // namespace

double declare_number(rclcpp::Node & node, const std::string & name, double default_value,
  const std::string & description)
{
  const auto v = declare(node, name, rclcpp::ParameterValue(default_value), description);
  switch (v.get_type()) {
    case rclcpp::PARAMETER_DOUBLE: return v.get<double>();
    case rclcpp::PARAMETER_INTEGER: return static_cast<double>(v.get<int64_t>());
    default: bad_type(name, v, "a number");
  }
}

int64_t declare_int(rclcpp::Node & node, const std::string & name, int64_t default_value,
  const std::string & description)
{
  const auto v = declare(node, name, rclcpp::ParameterValue(default_value), description);
  switch (v.get_type()) {
    case rclcpp::PARAMETER_INTEGER: return v.get<int64_t>();
    case rclcpp::PARAMETER_DOUBLE: {
        const double d = v.get<double>();
        if (d == std::floor(d)) {
          return static_cast<int64_t>(d);
        }
        break;
      }
    case rclcpp::PARAMETER_STRING: {
        // 'None' / '' from older launch files: "not used"
        const std::string s = v.get<std::string>();
        if (s.empty() || s == "None" || s == "none") {
          return -1;
        }
        return parse_int(name, s);
      }
    default: break;
  }
  bad_type(name, v, "an integer");
}

bool declare_bool(rclcpp::Node & node, const std::string & name, bool default_value,
  const std::string & description)
{
  const auto v = declare(node, name, rclcpp::ParameterValue(default_value), description);
  if (v.get_type() == rclcpp::PARAMETER_BOOL) {
    return v.get<bool>();
  }
  if (v.get_type() == rclcpp::PARAMETER_STRING) {
    std::string s = v.get<std::string>();
    for (auto & c : s) {
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (s == "true") {
      return true;
    }
    if (s == "false") {
      return false;
    }
  }
  bad_type(name, v, "a boolean");
}

std::string declare_string(rclcpp::Node & node, const std::string & name,
  const std::string & default_value, const std::string & description)
{
  const auto v = declare(node, name, rclcpp::ParameterValue(default_value), description);
  if (v.get_type() != rclcpp::PARAMETER_STRING) {
    bad_type(name, v, "a string");
  }
  return v.get<std::string>();
}

std::vector<int64_t> declare_int_list(rclcpp::Node & node, const std::string & name,
  const std::string & description)
{
  const auto v = declare(node, name, rclcpp::ParameterValue(std::vector<int64_t>{}), description);
  switch (v.get_type()) {
    case rclcpp::PARAMETER_INTEGER_ARRAY: return v.get<std::vector<int64_t>>();
    case rclcpp::PARAMETER_BYTE_ARRAY: {
        std::vector<int64_t> out;
        for (auto b : v.get<std::vector<uint8_t>>()) {
          out.push_back(b);
        }
        return out;
      }
    case rclcpp::PARAMETER_STRING_ARRAY: {
        std::vector<int64_t> out;
        for (const auto & s : v.get<std::vector<std::string>>()) {
          out.push_back(parse_int(name, s));
        }
        return out;
      }
    case rclcpp::PARAMETER_STRING: {
        std::string s = v.get<std::string>();
        for (auto & c : s) {
          if (c == '[' || c == ']' || c == ',') {
            c = ' ';
          }
        }
        std::istringstream in(s);
        std::vector<int64_t> out;
        std::string tok;
        while (in >> tok) {
          out.push_back(parse_int(name, tok));
        }
        return out;
      }
    case rclcpp::PARAMETER_NOT_SET: return {};
    default: bad_type(name, v, "a list of integers");
  }
}

}  // namespace xpi_realtime
