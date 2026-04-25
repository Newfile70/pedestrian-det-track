#!/usr/bin/env python3

# Copyright (C) 2023 Miguel Ángel González Santamarta

import rospy
import numpy as np
import message_filters
from cv_bridge import CvBridge

import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped, Point
from sensor_msgs.msg import Image, CameraInfo
from yolo_msgs.msg import Detection, DetectionArray, KeyPoint3D, KeyPoint3DArray


class Detect3DNode:

    def __init__(self):
        rospy.init_node('detect_3d_node', anonymous=True)
        
        # Parameters
        self.target_frame = rospy.get_param('~target_frame', 'base_link')
        self.depth_image_units_divisor = rospy.get_param('~depth_image_units_divisor', 1000)
        self.maximum_detection_threshold = rospy.get_param('~maximum_detection_threshold', 0.3)
        
        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # ROS setup
        self.cv_bridge = CvBridge()
        self.pub = rospy.Publisher('detections_3d', DetectionArray, queue_size=10)
        
        # Synchronized subscribers
        self.depth_image_sub = message_filters.Subscriber('depth/image_raw', Image)
        self.depth_info_sub = message_filters.Subscriber('depth/camera_info', CameraInfo)
        self.detections_sub = message_filters.Subscriber('detections', DetectionArray)
        
        # Synchronize depth image, camera info, and detections
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.depth_image_sub, self.depth_info_sub, self.detections_sub], 
            queue_size=10, 
            slop=0.5
        )
        self.ts.registerCallback(self.detections_callback)
        
        rospy.loginfo(f"[{rospy.get_name()}] 3D Detection node initialized")

    def project_depth_to_3d(self, u, v, depth, camera_info):
        """Project 2D pixel coordinates to 3D world coordinates"""
        # Get camera intrinsic parameters
        fx = camera_info.K[0]
        fy = camera_info.K[4]
        cx = camera_info.K[2]
        cy = camera_info.K[5]
        
        # Convert depth units
        z = depth / self.depth_image_units_divisor
        
        # Project to 3D
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy
        
        return x, y, z

    def detections_callback(self, depth_msg: Image, camera_info_msg: CameraInfo, detections_msg: DetectionArray):
        """Callback for synchronized depth, camera info, and detections"""
        detections_3d_msg = DetectionArray()
        detections_3d_msg.header = depth_msg.header

        try:
            # Convert depth image
            depth_image = self.cv_bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        except Exception as e:
            rospy.logerr(f"CV Bridge error: {e}")
            return

        for detection in detections_msg.detections:
            detection_3d = Detection()
            
            # Copy 2D detection data
            detection_3d.class_id = detection.class_id
            detection_3d.class_name = detection.class_name
            detection_3d.score = detection.score
            detection_3d.id = detection.id
            detection_3d.bbox = detection.bbox
            detection_3d.mask = detection.mask
            detection_3d.keypoints = detection.keypoints

            # Get bounding box center
            center_u = int(detection.bbox.center.position.x)
            center_v = int(detection.bbox.center.position.y)
            
            # Get depth at center
            if (0 <= center_u < depth_image.shape[1] and 
                0 <= center_v < depth_image.shape[0]):
                
                center_depth = depth_image[center_v, center_u]
                
                if center_depth > 0:  # Valid depth
                    # Project center to 3D
                    x, y, z = self.project_depth_to_3d(center_u, center_v, center_depth, camera_info_msg)
                    
                    # Skip if detection is too far
                    if z > self.maximum_detection_threshold:
                        continue
                    
                    # Create 3D bounding box
                    detection_3d.bbox3d.frame_id = depth_msg.header.frame_id
                    detection_3d.bbox3d.center.position.x = x
                    detection_3d.bbox3d.center.position.y = y
                    detection_3d.bbox3d.center.position.z = z
                    
                    # Estimate 3D size (simplified approach)
                    pixel_size_x = detection.bbox.size.x
                    pixel_size_y = detection.bbox.size.y
                    
                    # Estimate real world size based on distance
                    fx = camera_info_msg.K[0]
                    fy = camera_info_msg.K[4]
                    
                    real_width = (pixel_size_x * z) / fx
                    real_height = (pixel_size_y * z) / fy
                    real_depth = min(real_width, real_height)  # Rough estimate
                    
                    detection_3d.bbox3d.size.x = real_width
                    detection_3d.bbox3d.size.y = real_depth
                    detection_3d.bbox3d.size.z = real_height

                    detections_3d_msg.detections.append(detection_3d)

        # Publish 3D detections
        self.pub.publish(detections_3d_msg)

    def run(self):
        """Main run loop"""
        rospy.spin()


if __name__ == '__main__':
    try:
        node = Detect3DNode()
        node.run()
    except rospy.ROSInterruptException:
        pass