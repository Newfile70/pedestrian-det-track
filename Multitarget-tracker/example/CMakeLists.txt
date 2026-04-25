cmake_minimum_required(VERSION 3.10)

# Point tracking example
project(PointTrackingExample)

# Find required packages
find_package(OpenCV REQUIRED)

# Include directories
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(../src)

# Add executable
add_executable(point_tracking_example point_tracking_example.cpp)

# Link libraries
target_link_libraries(point_tracking_example ${OpenCV_LIBS} mtracking)

# If you want to link with the main Multitarget-tracker library
# (uncomment these lines after building the main project)
# find_package(MTTracking REQUIRED)
# target_link_libraries(point_tracking_example MTTracking::MTTracking)

# Set C++ standard
set_property(TARGET point_tracking_example PROPERTY CXX_STANDARD 17)