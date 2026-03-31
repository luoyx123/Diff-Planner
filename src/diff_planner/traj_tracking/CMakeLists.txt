cmake_minimum_required(VERSION 3.10)
project(traj_tracking)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(traj_opt REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(OsqpEigen QUIET)
find_package(osqp QUIET)

if(OsqpEigen_FOUND AND osqp_FOUND)
  set(HAS_OSQP_BACKEND 1)
  message(STATUS "traj_tracking: OsqpEigen + osqp found, building full MPC backend")
else()
  set(HAS_OSQP_BACKEND 0)
  message(WARNING "traj_tracking: OsqpEigen/osqp not found, building node without MPC backend")
endif()

add_executable(mpc_tracker_node src/mpc_tracker_node.cpp)
ament_target_dependencies(mpc_tracker_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  traj_utils
  traj_opt
)

target_include_directories(mpc_tracker_node PRIVATE
  include
  ${EIGEN3_INCLUDE_DIR}
)

target_compile_definitions(mpc_tracker_node PRIVATE HAS_OSQP_BACKEND=${HAS_OSQP_BACKEND})

if(HAS_OSQP_BACKEND)
  target_link_libraries(mpc_tracker_node OsqpEigen::OsqpEigen)

  # Ensure runtime can locate OsqpEigen shared library (commonly in /usr/local/lib).
  get_target_property(OSQPEIGEN_IMPORTED_LOCATION OsqpEigen::OsqpEigen IMPORTED_LOCATION)
  if(NOT OSQPEIGEN_IMPORTED_LOCATION)
    get_target_property(OSQPEIGEN_IMPORTED_LOCATION OsqpEigen::OsqpEigen IMPORTED_LOCATION_RELEASE)
  endif()
  if(OSQPEIGEN_IMPORTED_LOCATION)
    get_filename_component(OSQPEIGEN_LIB_DIR "${OSQPEIGEN_IMPORTED_LOCATION}" DIRECTORY)
    set_target_properties(mpc_tracker_node PROPERTIES
      BUILD_RPATH "${OSQPEIGEN_LIB_DIR}"
      INSTALL_RPATH "${OSQPEIGEN_LIB_DIR}"
    )
  endif()
endif()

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

ament_package()
