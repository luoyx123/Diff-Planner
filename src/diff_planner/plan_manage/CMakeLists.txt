cmake_minimum_required(VERSION 3.8)
project(diff_planner)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -O3 -g)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(plan_env REQUIRED)
find_package(path_searching REQUIRED)
find_package(traj_opt REQUIRED)
find_package(traj_utils REQUIRED)
find_package(trajectory_generation_msgs REQUIRED)

include_directories(
  include
  SYSTEM
  ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_executable(diff_planner_node
  src/diff_planner_node.cpp 
  src/diff_replan_fsm.cpp
  src/planner_manager.cpp
  )
ament_target_dependencies(diff_planner_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  quadrotor_msgs
  plan_env
  path_searching
  traj_opt
  traj_utils
  trajectory_generation_msgs
)
target_link_libraries(diff_planner_node ${PCL_LIBRARIES})
target_link_libraries(diff_planner_node ${traj_utils_LIBRARIES})

add_executable(traj_server src/traj_server.cpp)
ament_target_dependencies(traj_server
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  quadrotor_msgs
  traj_opt
  traj_utils
)
target_link_libraries(traj_server ${PCL_LIBRARIES})
target_link_libraries(traj_server ${traj_utils_LIBRARIES})

install(TARGETS
  diff_planner_node
  traj_server
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  quadrotor_msgs
  plan_env
  path_searching
  traj_opt
  traj_utils
  trajectory_generation_msgs
  Eigen3
  PCL
)
# ===== 新增：安装非代码资源文件 =====
install(DIRECTORY 
  launch
  # config  # 如果你包里有 yaml 参数文件夹，请取消注释这行
  # rviz    # 如果你包里有 rviz 配置文件，请取消注释这行
  DESTINATION share/${PROJECT_NAME}
)
# ==================================
ament_package()
# add_executable(monitor_node src/monitor_node.cpp)
# target_link_libraries(monitor_node ${catkin_LIBRARIES})
