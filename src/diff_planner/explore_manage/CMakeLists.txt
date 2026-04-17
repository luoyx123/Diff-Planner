cmake_minimum_required(VERSION 3.8)
project(explore_manage)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -O3 -g)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(explore_manage_node
  src/explore_node.cpp
  src/explore_fsm.cpp
)

ament_target_dependencies(explore_manage_node
  rclcpp
  nav_msgs
  geometry_msgs
  traj_utils
  visualization_msgs
)

target_link_libraries(explore_manage_node
  ${OpenCV_LIBS}
)

install(TARGETS
  explore_manage_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
