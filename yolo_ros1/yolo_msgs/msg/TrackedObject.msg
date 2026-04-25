# TrackedObject.msg
# Represents a single tracked object with 3D position information

# Unique tracking ID for the object
string id

# Object class name (e.g., "person", "car", "backpack")
string class_name

# Detection confidence score (0.0 to 1.0)
float32 score

# 3D position of the object in world coordinates
geometry_msgs/Point position