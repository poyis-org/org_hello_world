#!/bin/bash
# Start a ROS 2 Humble container on the host network and install what the
# "MAVLink 與 ROS 2" and MAVROS examples need, following the tutorial's steps.
set -ex
docker run -d --name ros --network host \
  -v "$RUNNER_TEMP:$RUNNER_TEMP" -v "$GITHUB_WORKSPACE:$GITHUB_WORKSPACE" \
  ros:humble-ros-base sleep infinity
docker exec ros bash -c "apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y \
  git build-essential cmake python3-pip python3-colcon-common-extensions \
  ros-humble-mavros ros-humble-mavros-extras && pip3 install pymavlink"
# Agent v2.4.3 (tutorial step 1)
docker exec ros bash -c "cd /tmp && git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
  && cd Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake .. && make -j4 && make install && ldconfig /usr/local/lib/"
# px4_msgs release/1.17 (tutorial step 4)
docker exec ros bash -c "mkdir -p /ws_px4/src && cd /ws_px4/src && git clone -b release/1.17 https://github.com/PX4/px4_msgs.git \
  && cd /ws_px4 && source /opt/ros/humble/setup.bash && colcon build"
# MAVROS geographiclib datasets (tools comparison tutorial)
docker exec ros bash -c "source /opt/ros/humble/setup.bash && ros2 run mavros install_geographiclib_datasets.sh" || true
