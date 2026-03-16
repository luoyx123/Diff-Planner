from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pm_share = get_package_share_directory("diff_planner")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        arguments=["-d", os.path.join(pm_share, "launch", "include", "exp.rviz")],
        output="screen",
    )
    return LaunchDescription([rviz])
