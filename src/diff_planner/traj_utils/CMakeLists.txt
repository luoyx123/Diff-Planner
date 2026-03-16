cmake_minimum_required(VERSION 3.8)
project(traj_utils)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

# Generate messages in the 'msg' folder
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DataDisp.msg"
  "msg/PolyTraj.msg"
  "msg/MINCOTraj.msg"
  DEPENDENCIES
  builtin_interfaces
  std_msgs
  geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

include_directories( 
    SYSTEM 
    include 
    ${Eigen3_INCLUDE_DIRS} 
)

add_library(traj_utils_lib
    src/planning_visualization.cpp 
)
ament_target_dependencies(traj_utils_lib
  rclcpp
  std_msgs
  geometry_msgs
  visualization_msgs
)

rosidl_target_interfaces(traj_utils_lib ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(traj_utils_lib
)

install(TARGETS traj_utils_lib
  DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(traj_utils_lib)

ament_package()
