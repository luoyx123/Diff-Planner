cmake_minimum_required(VERSION 3.8)
project(swarm_bridge)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(traj_opt REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  include
)

add_executable(bridge_node_udp src/bridge_node_udp.cpp)
ament_target_dependencies(bridge_node_udp rclcpp std_msgs sensor_msgs geometry_msgs quadrotor_msgs traj_utils traj_opt)

target_link_libraries(bridge_node_udp Eigen3::Eigen)

option(ENABLE_TCP "Enable TCP bridge node (requires zmq, zmqpp)" OFF)
if(ENABLE_TCP)
  find_package(PkgConfig QUIET)
  find_package(zmq QUIET)
  find_package(zmqpp QUIET)

  if(NOT zmqpp_FOUND)
    # ROS2 Humble commonly ships zmqpp via vendor package.
    find_package(zmqpp_vendor QUIET)
    find_package(zmqpp QUIET)
  endif()

  if(PkgConfig_FOUND)
    pkg_check_modules(PC_ZMQ QUIET libzmq)
  endif()

  if((zmq_FOUND OR PC_ZMQ_FOUND) AND zmqpp_FOUND)
    add_executable(bridge_node_tcp src/bridge_node_tcp.cpp)
    ament_target_dependencies(bridge_node_tcp rclcpp std_msgs sensor_msgs geometry_msgs quadrotor_msgs traj_utils traj_opt)

    if(zmq_FOUND)
      target_link_libraries(bridge_node_tcp zmq)
    else()
      target_include_directories(bridge_node_tcp PRIVATE ${PC_ZMQ_INCLUDE_DIRS})
      target_link_libraries(bridge_node_tcp ${PC_ZMQ_LIBRARIES})
      target_compile_options(bridge_node_tcp PRIVATE ${PC_ZMQ_CFLAGS_OTHER})
    endif()

    target_link_libraries(bridge_node_tcp zmqpp Eigen3::Eigen)
  else()
    message(WARNING "ENABLE_TCP=ON but zmq/zmqpp CMake packages are not both available. Skip building bridge_node_tcp.")
    set(ENABLE_TCP OFF)
  endif()
endif()

add_executable(traj2odom_node src/traj2odom_node.cpp)
ament_target_dependencies(traj2odom_node rclcpp std_msgs sensor_msgs geometry_msgs quadrotor_msgs traj_utils traj_opt)
target_link_libraries(traj2odom_node Eigen3::Eigen)

install(TARGETS bridge_node_udp traj2odom_node
  DESTINATION lib/${PROJECT_NAME})
if(ENABLE_TCP)
  install(TARGETS bridge_node_tcp DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/)

ament_package()


