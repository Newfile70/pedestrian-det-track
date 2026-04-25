#!/bin/bash

# YOLO ROS1 Build Script
# This script builds the YOLO ROS1 workspace

set -e

echo "Building YOLO ROS1 workspace..."

# Check if we're in the right directory
if [ ! -d "yolo_msgs" ] || [ ! -d "yolo_ros" ] || [ ! -d "yolo_bringup" ]; then
    echo "Error: Please run this script from the yolo_ros1 directory"
    exit 1
fi

# Check if we're already in a catkin workspace
if [ -z "$ROS_PACKAGE_PATH" ]; then
    echo "Error: Please source ROS setup.bash first"
    echo "Run: source /opt/ros/\$ROS_DISTRO/setup.bash"
    exit 1
fi

# Create catkin workspace if needed
if [ ! -f "../devel/setup.bash" ]; then
    echo "Initializing catkin workspace..."
    cd ..
    catkin_make
    cd yolo_ros1
fi

# Install Python dependencies
echo "Installing Python dependencies..."
pip3 install -r requirements.txt

# Build the packages
echo "Building ROS packages..."
cd ..
catkin_make

# Source the workspace
echo "Sourcing workspace..."
source devel/setup.bash

echo "Build completed successfully!"
echo ""
echo "To use the workspace, run:"
echo "source $(pwd)/devel/setup.bash"
echo ""
echo "To test basic functionality:"
echo "roslaunch yolo_bringup yolov8.launch"