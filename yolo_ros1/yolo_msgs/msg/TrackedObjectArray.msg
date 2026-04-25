# TrackedObjectArray.msg
# Array of tracked objects with 3D position information from a single frame

# Standard ROS header with timestamp and frame information
std_msgs/Header header

# Array of tracked objects detected in the current frame
TrackedObject[] objects