# ROS 2 Humble runtime for LIO-SAM + AirSim ROS 2 wrapper + airsim_lio_bridge.
# Ubuntu 24.04 has no ROS 1 and LIO-SAM's ros2 branch targets Humble (Ubuntu 22.04), hence the container.
# Sources are not baked in: scripts/run_lio_sam.sh mounts ~/drone_project and builds the workspace on first run.
FROM ros:humble-ros-base-jammy

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        software-properties-common \
        python3-colcon-common-extensions \
        python3-numpy \
        libyaml-cpp-dev \
        ros-humble-perception-pcl \
        ros-humble-pcl-msgs \
        ros-humble-vision-opencv \
        ros-humble-cv-bridge \
        ros-humble-image-transport \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
        ros-humble-tf2-ros \
        ros-humble-tf2-eigen \
        ros-humble-tf2-sensor-msgs \
        ros-humble-tf2-geometry-msgs \
        ros-humble-geographic-msgs \
        ros-humble-mavros-msgs \
        ros-humble-visualization-msgs \
        ros-humble-std-srvs \
        ros-humble-rviz2 \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.1 \
    && apt-get update && apt-get install -y --no-install-recommends libgtsam-dev libgtsam-unstable-dev \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_LOG_DIR=/tmp/ros_logs
