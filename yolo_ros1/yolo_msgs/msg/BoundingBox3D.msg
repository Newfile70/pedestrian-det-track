# A 3D bounding box that can be rotated about its center
# All dimensions are in meters

# The 3D position (in meters) and orientation of the bounding box center
geometry_msgs/Pose center

# The size (in meters) of the bounding box surrounding the object relative to the center
# size.x: width
# size.y: depth  
# size.z: height
geometry_msgs/Vector3 size

# frame of the 3D bounding box
string frame_id 