#!/usr/bin/env python3

# Copyright (C) 2025 ROS Visualization Node for Tracked Objects
# This node subscribes to tracked objects and publishes visualization markers for RViz

import rospy
import sys
from visualization_msgs.msg import Marker, MarkerArray
from yolo_msgs.msg import TrackedObjectArray, TrackedObject
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA


class VisualizeObjectNode:
    """
    ROS Node for visualizing tracked objects in RViz
    
    This node subscribes to /tracked_objects_3d topic containing yolo_msgs/TrackedObjectArray
    and publishes visualization_msgs/MarkerArray to /tracked_objects_markers for RViz display.
    
    For each tracked object, it creates:
    1. A sphere marker at the object's 3D position
    2. A text label showing object ID, class name, and confidence score
    """

    def __init__(self):
        """Initialize the visualization node"""
        try:
            # Initialize ROS node
            rospy.init_node('visualize_object', anonymous=True)
            rospy.loginfo(f"[{rospy.get_name()}] Initializing object visualization node...")
            
            # Setup ROS communication
            self._setup_ros_communication()
            
            # Configuration parameters
            self._setup_configuration()
            
            rospy.loginfo(f"[{rospy.get_name()}] Object visualization node initialized successfully")
            
        except Exception as e:
            rospy.logfatal(f"[{rospy.get_name()}] Fatal error during initialization: {e}")
            sys.exit(1)

    def _setup_configuration(self):
        """Setup visualization configuration parameters"""
        # Marker appearance parameters
        self.sphere_scale = rospy.get_param('~sphere_scale', 0.1)  # 30cm sphere
        self.text_scale = rospy.get_param('~text_scale', 0.1)      # Text height
        self.text_offset_z = rospy.get_param('~text_offset_z', 0.3)  # Text position above sphere
        self.marker_lifetime = rospy.get_param('~marker_lifetime', 1.0)  # Marker lifetime in seconds
        
        # Color configuration
        self.sphere_color = {
            'r': rospy.get_param('~sphere_color_r', 0.0),
            'g': rospy.get_param('~sphere_color_g', 0.0),
            'b': rospy.get_param('~sphere_color_b', 1.0),
            'a': rospy.get_param('~sphere_color_a', 0.8)
        }
        
        self.text_color = {
            'r': rospy.get_param('~text_color_r', 1.0),
            'g': rospy.get_param('~text_color_g', 1.0),
            'b': rospy.get_param('~text_color_b', 1.0),
            'a': rospy.get_param('~text_color_a', 1.0)
        }
        
        rospy.loginfo(f"[{rospy.get_name()}] Configuration loaded - "
                     f"Sphere scale: {self.sphere_scale}m, "
                     f"Text scale: {self.text_scale}m, "
                     f"Marker lifetime: {self.marker_lifetime}s")

    def _setup_ros_communication(self):
        """Setup ROS publishers and subscribers"""
        # Subscriber to tracked objects
        self.tracked_objects_sub = rospy.Subscriber(
            '/tracked_objects_3d',
            TrackedObjectArray,
            self.tracked_objects_callback,
            queue_size=10
        )
        rospy.loginfo(f"[{rospy.get_name()}] Subscribed to /tracked_objects_3d")
        
        # Publisher for visualization markers
        self.markers_pub = rospy.Publisher(
            '/tracked_objects_markers',
            MarkerArray,
            queue_size=10,
            latch=False
        )
        rospy.loginfo(f"[{rospy.get_name()}] Publisher initialized for /tracked_objects_markers")

    def tracked_objects_callback(self, msg: TrackedObjectArray):
        """
        Callback function for processing tracked objects and creating visualization markers
        
        Args:
            msg (TrackedObjectArray): Incoming message with tracked objects data
        """
        try:
            rospy.logdebug(f"[{rospy.get_name()}] Processing {len(msg.objects)} tracked objects")
            
            # Create marker array for this frame
            marker_array = MarkerArray()
            
            # Step 1: Create DELETE_ALL marker to clear previous frame markers
            # This prevents ghost objects from appearing in RViz
            delete_marker = self._create_delete_all_marker(msg.header)
            marker_array.markers.append(delete_marker)
            
            # Step 2: Process each tracked object and create visualization markers
            for i, obj in enumerate(msg.objects):
                if not self._validate_tracked_object(obj):
                    rospy.logwarn(f"[{rospy.get_name()}] Invalid tracked object at index {i}, skipping")
                    continue
                
                # Create sphere marker for the object
                sphere_marker = self._create_sphere_marker(msg.header, obj, i)
                marker_array.markers.append(sphere_marker)
                
                # Create text label marker for the object
                text_marker = self._create_text_marker(msg.header, obj, i)
                marker_array.markers.append(text_marker)
            
            # Step 3: Publish the complete marker array
            self.markers_pub.publish(marker_array)
            rospy.logdebug(f"[{rospy.get_name()}] Published {len(marker_array.markers)} markers")
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in tracked objects callback: {e}")

    def _validate_tracked_object(self, obj: TrackedObject) -> bool:
        """
        Validate tracked object data
        
        Args:
            obj (TrackedObject): Object to validate
            
        Returns:
            bool: True if object is valid, False otherwise
        """
        try:
            # Check if required fields are present and valid
            if not obj.id or not obj.class_name:
                return False
            
            if obj.score < 0.0 or obj.score > 1.0:
                return False
            
            # Check if position contains valid coordinates
            pos = obj.position
            if not (abs(pos.x) < float('inf') and abs(pos.y) < float('inf') and abs(pos.z) < float('inf')):
                return False
            
            return True
            
        except Exception:
            return False

    def _create_delete_all_marker(self, header) -> Marker:
        """
        Create a DELETE_ALL marker to clear previous markers
        
        Args:
            header: ROS header from the tracked objects message
            
        Returns:
            Marker: DELETE_ALL marker
        """
        marker = Marker()
        marker.header = header
        marker.ns = "tracked_spheres"  # This will clear both namespaces
        marker.id = 0
        marker.action = Marker.DELETEALL
        return marker

    def _create_sphere_marker(self, header, obj: TrackedObject, index: int) -> Marker:
        """
        Create a sphere marker for a tracked object
        
        Args:
            header: ROS header from the tracked objects message
            obj (TrackedObject): The tracked object
            index (int): Loop index for unique marker ID
            
        Returns:
            Marker: Configured sphere marker
        """
        marker = Marker()
        
        # Header information - critical for correct TF transforms and timing
        marker.header = header
        
        # Marker identification
        marker.ns = "tracked_spheres"
        marker.id = index
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Position and orientation
        marker.pose.position = obj.position
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        
        # Scale (30cm sphere)
        marker.scale.x = self.sphere_scale
        marker.scale.y = self.sphere_scale
        marker.scale.z = self.sphere_scale
        
        # Color (blue with transparency)
        marker.color.r = self.sphere_color['r']
        marker.color.g = self.sphere_color['g']
        marker.color.b = self.sphere_color['b']
        marker.color.a = self.sphere_color['a']
        
        # Lifetime
        marker.lifetime = rospy.Duration(self.marker_lifetime)
        
        return marker

    def _create_text_marker(self, header, obj: TrackedObject, index: int) -> Marker:
        """
        Create a text label marker for a tracked object
        
        Args:
            header: ROS header from the tracked objects message
            obj (TrackedObject): The tracked object
            index (int): Loop index for unique marker ID
            
        Returns:
            Marker: Configured text marker
        """
        marker = Marker()
        
        # Header information
        marker.header = header
        
        # Marker identification (offset ID to avoid collision with sphere markers)
        marker.ns = "tracked_labels"
        marker.id = index + 1000
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        
        # Position (slightly above the sphere)
        marker.pose.position.x = obj.position.x
        marker.pose.position.y = obj.position.y
        marker.pose.position.z = obj.position.z + self.text_offset_z
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        
        # Scale (text height)
        marker.scale.x = 0.0  # Not used for text
        marker.scale.y = 0.0  # Not used for text
        marker.scale.z = self.text_scale
        
        # Color (white)
        marker.color.r = self.text_color['r']
        marker.color.g = self.text_color['g']
        marker.color.b = self.text_color['b']
        marker.color.a = self.text_color['a']
        
        # Text content with object information
        marker.text = f"ID: {obj.id}\n{obj.class_name} ({obj.score:.2f})"
        
        # Lifetime
        marker.lifetime = rospy.Duration(self.marker_lifetime)
        
        return marker

    def run(self):
        """Main run loop for the node"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Object visualization node is running...")
            rospy.loginfo(f"[{rospy.get_name()}] Subscribed to: /tracked_objects_3d")
            rospy.loginfo(f"[{rospy.get_name()}] Publishing to: /tracked_objects_markers")
            rospy.loginfo(f"[{rospy.get_name()}] Ready to visualize tracked objects in RViz")
            
            # Spin to keep the node alive
            rospy.spin()
            
        except rospy.ROSInterruptException:
            rospy.loginfo(f"[{rospy.get_name()}] Node interrupted by user")
        except KeyboardInterrupt:
            rospy.loginfo(f"[{rospy.get_name()}] Node interrupted by keyboard")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error in main loop: {e}")
        finally:
            rospy.loginfo(f"[{rospy.get_name()}] Object visualization node shutting down")


if __name__ == '__main__':
    try:
        # Create and run the visualization node
        node = VisualizeObjectNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal(f"Fatal error: {e}")
        sys.exit(1)