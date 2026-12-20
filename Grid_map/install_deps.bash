#!/usr/bin/env bash
# Ubuntu 22.04 with ROS 2 Humble apt repositories already configured.
set -e
sudo apt update
sudo apt install gazebo ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description \
  ros-humble-turtlebot3-cartographer ros-humble-turtlebot3-teleop \
  ros-humble-nav2-map-server ros-humble-rviz2 ros-humble-tf2-tools \
  ros-humble-demo-nodes-cpp python3-numpy python3-matplotlib python3-scipy
