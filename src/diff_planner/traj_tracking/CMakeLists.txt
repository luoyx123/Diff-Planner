cmake_minimum_required(VERSION 3.10)
project(traj_tracking)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(traj_opt REQUIRED)
find_package(ocs2_core REQUIRED)
find_package(ocs2_mpc REQUIRED)
find_package(ocs2_oc REQUIRED)
find_package(ocs2_sqp REQUIRED)
find_package(Boost REQUIRED COMPONENTS log log_setup)
find_package(Eigen3 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RefState.msg"
  DEPENDENCIES std_msgs
)

add_executable(mpc_tracker_node
  src/mpc_tracker_node.cpp
  src/ocs2_sentry/SentryRobotInterface.cpp
  src/ocs2_sentry/cost/SentryRobotQuadraticTrackingCost.cpp
  src/ocs2_sentry/dynamics/SentryRobotDynamtics.cpp
  src/ocs2_sentry/constraint/SentryRobotStateInputConstraint.cpp
)
ament_target_dependencies(mpc_tracker_node
  rclcpp
  ament_index_cpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  traj_utils
  traj_opt
  ocs2_core
  ocs2_mpc
  ocs2_oc
  ocs2_sqp
)

target_include_directories(mpc_tracker_node PRIVATE
  include
  ${EIGEN3_INCLUDE_DIRS}
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(mpc_tracker_node "${cpp_typesupport_target}")

target_link_libraries(mpc_tracker_node ${traj_utils_LIBRARIES})

install(TARGETS
  mpc_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  cfg
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
