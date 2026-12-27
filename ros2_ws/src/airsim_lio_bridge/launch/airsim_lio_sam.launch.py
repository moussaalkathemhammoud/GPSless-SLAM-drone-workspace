"""
AirSim -> LIO-SAM -> slam_web.

  ros2 launch airsim_lio_bridge airsim_lio_sam.launch.py [airsim_host:=127.0.0.1] [vehicle:=PX4]
      [lidar:=LidarSensor1] [imu:=Imu] [imu_source:=airsim|tcp|px4] [use_airsim:=true] [rviz:=false]

use_airsim:=false skips the AirSim wrapper (real drone: run your lidar driver publishing on
lidar_topic and set imu_source:=px4).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("airsim_lio_bridge")
    params = os.path.join(share, "config", "lio_sam_airsim.yaml")
    lio_rviz = os.path.join(get_package_share_directory("lio_sam"), "config", "rviz2.rviz")

    arg = lambda name, default, desc="": DeclareLaunchArgument(name, default_value=default, description=desc)  # noqa: E731
    cfg = LaunchConfiguration
    args = [
        arg("airsim_host", os.environ.get("AIRSIM_IP", "127.0.0.1"), "AirSim RPC host"),
        arg("vehicle", os.environ.get("AIRSIM_VEHICLE", "PX4"), "vehicle name in settings.json"),
        arg("lidar", "LidarSensor1", "lidar sensor name in settings.json"),
        arg("imu", "Imu", "IMU sensor name in settings.json"),
        arg("imu_source", os.environ.get("LIO_IMU_SOURCE", "airsim"), "airsim | tcp | px4"),
        arg("use_airsim", "true"),
        arg("lidar_topic", "", "raw lidar topic (default: the AirSim wrapper's)"),
        arg("rviz", "false"),
    ]
    airsim_lidar_topic = PythonExpression([
        "'", cfg("lidar_topic"), "' or '/airsim_node/", cfg("vehicle"), "/lidar/", cfg("lidar"), "'",
    ])

    airsim = Node(
        package="airsim_ros_pkgs",
        executable="airsim_node",
        name="airsim_node",
        output="screen",
        condition=IfCondition(cfg("use_airsim")),
        parameters=[{
            "is_vulkan": False,
            "host_ip": cfg("airsim_host"),
            # IMU (and odometry) at 200 Hz; lidar polled faster than its 10 Hz sweep (duplicates are dropped).
            "update_airsim_control_every_n_sec": 0.005,
            "update_lidar_every_n_sec": 0.02,
            # LIO-SAM uses no camera images: poll once an hour, i.e. effectively off.
            "update_airsim_img_response_every_n_sec": 3600.0,
            "publish_clock": False,
            # Keep AirSim's native NED/FRD output: our converters do the FLU/ENU conversion.
            # (ENU mode would make the wrapper transform the lidar as well: a double conversion.)
            "world_frame_id": "world_ned",
            "coordinate_system_enu": False,
        }],
    )

    lidar = Node(
        package="airsim_lio_bridge",
        executable="lidar_converter",
        output="screen",
        parameters=[{
            "input_topic": airsim_lidar_topic,
            "output_topic": "/points",
            "frame_id": "lidar_link",
            "input_frame": "frd",
            "n_scan": 16,
            "vfov_lower_deg": -45.0,  # = VerticalFOVLower in settings.json (looks down for a hovering drone)
            "vfov_upper_deg": 15.0,
        }],
    )

    imu = Node(
        package="airsim_lio_bridge",
        executable="imu_converter",
        output="screen",
        parameters=[{
            "source": cfg("imu_source"),
            "input_topic": PythonExpression(["'/airsim_node/", cfg("vehicle"), "/imu/", cfg("imu"), "'"]),
            "output_topic": "/imu/data",
            "frame_id": "base_link",
        }],
    )

    lio = [
        # respawn: if a LIO-SAM node dies mid-flight it comes back (with a new map; slam_web re-anchors
        # on the jump), instead of leaving the drone on the flight-controller fallback for good.
        Node(package="lio_sam", executable=exe, name=exe, parameters=[params], output="screen",
             respawn=True, respawn_delay=2.0)
        for exe in ("lio_sam_imuPreintegration", "lio_sam_imageProjection", "lio_sam_featureExtraction", "lio_sam_mapOptimization")
    ]

    return LaunchDescription(args + [
        Node(package="tf2_ros", executable="static_transform_publisher", arguments="0 0 0 0 0 0 map odom".split()),
        # LIO-SAM (ros2 branch) publishes its odom->base_link TF without a parent frame when
        # lidarFrame == baselinkFrame (tens of thousands of TF errors per minute). A separate,
        # coincident lidar frame avoids that code path.
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "base_link", "--child-frame-id", "lidar_link"]),
        airsim,
        lidar,
        imu,
        *lio,
        Node(package="airsim_lio_bridge", executable="slam_web_bridge", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", lio_rviz], condition=IfCondition(cfg("rviz"))),
    ])
