# TrackedAgent.msg
# Represents a single tracked agent with 3D position and velocity information

# Unique tracking ID for the agent
string id

# Object class name (e.g., "person", "car", "bicycle")
string class_name

# Detection confidence score (0.0 to 1.0)
float32 score

# 3D position of the agent in world coordinates
geometry_msgs/Point position

# 3D velocity vector of the agent (m/s)
geometry_msgs/Vector3 velocity

# Additional tracking metadata
bool is_static              # Whether the agent is considered static
int32 track_length          # Number of frames this track has been maintained
time last_seen             # Timestamp of last detection
