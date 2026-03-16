cmake_minimum_required(VERSION 3.8)
project(multipoint)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(multipointplan src/multipointplan.cpp)

ament_target_dependencies(multipointplan
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  quadrotor_msgs
)

target_link_libraries(multipointplan yaml-cpp)

install(TARGETS multipointplan DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()

