cmake_minimum_required(VERSION 3.8)
project(xpi_realtime)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED libgpiod)

# Core without ROS: decoders, motion profile, LD19 protocol, GPIO.
add_library(xpi_realtime_core
  src/quadrature.cpp
  src/motion_profile.cpp
  src/ld19_protocol.cpp
  src/hx711.cpp
  src/realtime.cpp
  src/stepper.cpp
  src/sonar.cpp
  src/frequency.cpp
  src/odometry.cpp
  src/gpio_fake.cpp
  src/gpio_gpiod.cpp
)
target_include_directories(xpi_realtime_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${GPIOD_INCLUDE_DIRS})
target_link_libraries(xpi_realtime_core ${GPIOD_LIBRARIES} Threads::Threads)
if(GPIOD_VERSION VERSION_GREATER_EQUAL "2.0")
  target_compile_definitions(xpi_realtime_core PRIVATE XPI_GPIOD_V2)
endif()
set_target_properties(xpi_realtime_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
message(STATUS "xpi_realtime: libgpiod ${GPIOD_VERSION}")

# ROS nodes
add_library(xpi_realtime_nodes
  src/params.cpp
  src/rotary_encoder_node.cpp
  src/stepper_node_base.cpp
  src/a4988_driver_node.cpp
  src/unipolar_stepper_node.cpp
  src/l298_stepper_node.cpp
  src/ld19_node.cpp
  src/hx711_node.cpp
  src/sonar_node.cpp
  src/tcs3200_node.cpp
  src/wheel_odometry_node.cpp
)
target_link_libraries(xpi_realtime_nodes xpi_realtime_core)
ament_target_dependencies(xpi_realtime_nodes rclcpp std_msgs sensor_msgs std_srvs diagnostic_msgs nav_msgs geometry_msgs tf2_ros)

set(NODES rotary_encoder_node a4988_driver_node unipolar_stepper_node l298_stepper_node ld19_node hx711_node sonar_node tcs3200_node wheel_odometry_node)
foreach(node ${NODES})
  add_executable(${node} src/${node}_main.cpp)
  target_link_libraries(${node} xpi_realtime_nodes)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(TARGETS xpi_realtime_core xpi_realtime_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core
    test/test_quadrature.cpp
    test/test_motion_profile.cpp
    test/test_ld19.cpp
    test/test_stepper.cpp
    test/test_hx711.cpp
    test/test_sonar.cpp
    test/test_frequency.cpp
    test/test_odometry.cpp
    TIMEOUT 120)
  target_link_libraries(test_core xpi_realtime_core)

  ament_add_gtest(test_nodes test/test_nodes.cpp TIMEOUT 120)
  target_link_libraries(test_nodes xpi_realtime_nodes)
endif()

ament_package()
