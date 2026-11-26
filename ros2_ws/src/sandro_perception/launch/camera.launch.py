"""The depth camera with the odometry and the local map, beside whatever stack is running.

    ros2 launch sandro_perception camera.launch.py [driver:=false] [extra_params:=FILE] [perception:=python]

driver:=false starts only the height_profile node (a bag or a simulated camera supplies the
depth). extra_params: a parameter file applied on top, e.g. the robot overrides.
The node is sandro_perception_cpp's, the same one in C++ with the same parameters;
perception:=python starts this package's, which also runs if that one is not installed.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _package(name):
    try:
        return get_package_share_directory(name)
    except PackageNotFoundError:
        return None


def _setup(context):
    params = [os.path.join(get_package_share_directory("sandro_perception"), "config", "perception.yaml")]
    extra = LaunchConfiguration("extra_params").perform(context)
    if extra:
        params.append(extra)
    kind = LaunchConfiguration("perception").perform(context)
    package, nodes = "sandro_perception", []
    if kind == "cpp" and _package("sandro_perception_cpp"):
        package = "sandro_perception_cpp"
    elif kind == "cpp":
        nodes.append(LogInfo(msg="sandro_perception_cpp is not installed; the Python perception node "
                                 "runs instead."))
    elif kind != "python":
        nodes.append(LogInfo(msg=f"Invalid perception='{kind}'; expected python or cpp. The Python "
                                 "perception node runs."))
    nodes.append(Node(package=package, executable="height_profile", name="height_profile",
                      parameters=params, output="screen"))
    if LaunchConfiguration("driver").perform(context).lower() in ("true", "1", "yes"):
        nodes.append(Node(package="realsense2_camera", executable="realsense2_camera_node",
                          namespace="camera", name="camera", parameters=params, output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("driver", default_value="true",
                              description="start realsense2_camera (false: depth comes from elsewhere)"),
        DeclareLaunchArgument("extra_params", default_value=""),
        DeclareLaunchArgument("perception", default_value="cpp",
                              description="the height_profile node: cpp (sandro_perception_cpp) or python "
                                          "(this package)"),
        OpaqueFunction(function=_setup),
    ])
