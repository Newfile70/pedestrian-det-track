# TrackedAgentArray.msg
# Array of tracked agents with 3D position and velocity information from a single frame

# Standard ROS header with timestamp and frame information
std_msgs/Header header

# Array of tracked agents detected and tracked in the current frame
TrackedAgent[] agents
