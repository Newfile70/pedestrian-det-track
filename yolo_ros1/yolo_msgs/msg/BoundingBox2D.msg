# A 2D bounding box that can be rotated about its center
# All dimensions are in pixels

# The 2D position (in pixels) and orientation of the bounding box center
yolo_msgs/Pose2D center

# The size (in pixels) of the bounding box surrounding the object relative to the center
# size.x: width
# size.y: height
yolo_msgs/Vector2 size 