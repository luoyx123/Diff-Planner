cmake_minimum_required(VERSION 3.8)
project(plan_env)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -O3 -g)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(plan_env
    src/grid_map.cpp
    src/raycast.cpp
)

target_include_directories(plan_env
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${EIGEN3_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(plan_env
    rclcpp
    std_msgs
    visualization_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    cv_bridge
    message_filters
    pcl_conversions
    tf2
    tf2_ros
    tf2_geometry_msgs
)

target_link_libraries(plan_env
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
)

install(
    TARGETS plan_env
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(
    DIRECTORY include/
    DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(plan_env)
ament_export_dependencies(
    rclcpp
    std_msgs
    visualization_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    cv_bridge
    message_filters
    Eigen3
    PCL
    pcl_conversions
    OpenCV
    tf2
    tf2_ros
    tf2_geometry_msgs

)
ament_export_targets(export_${PROJECT_NAME})

ament_package()
