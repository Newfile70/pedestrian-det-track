#!/usr/bin/env python3

# Copyright (C) 2023 Miguel Ángel González Santamarta
   
import cv2
import rospy
import numpy as np
import message_filters
import traceback
import sys
import time
from cv_bridge import CvBridge, CvBridgeError

from sensor_msgs.msg import Image
from yolo_msgs.msg import Detection, DetectionArray


class DebugNode:

    def __init__(self):
        """Initialize debug node with enhanced error handling"""
        try:
            rospy.init_node('debug_node', anonymous=True)
            rospy.loginfo(f"[{rospy.get_name()}] Initializing debug node...")
            
            # Configuration validation
            self._validate_configuration()
            
            # ROS setup with validation
            self._setup_ros_communication()
            
            rospy.loginfo(f"[{rospy.get_name()}] Debug node initialized successfully")
            
        except Exception as e:
            rospy.logfatal(f"[{rospy.get_name()}] Fatal error during initialization: {e}")
            rospy.logfatal(f"[{rospy.get_name()}] Traceback: {traceback.format_exc()}")
            sys.exit(1)

    def _validate_configuration(self):
        """Validate node configuration parameters"""
        try:
            # Get parameters with defaults
            self.max_detection_age = rospy.get_param('~max_detection_age', 1.0)
            self.error_recovery_enabled = rospy.get_param('~error_recovery_enabled', True)
            
            # Validate parameters
            if self.max_detection_age <= 0: # type: ignore
                rospy.logwarn(f"[{rospy.get_name()}] Invalid max_detection_age: {self.max_detection_age}, using 1.0")
                self.max_detection_age = 1.0
                
            rospy.logdebug(f"[{rospy.get_name()}] Configuration validated successfully")
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error validating configuration: {e}")
            # Use safe defaults
            self.max_detection_age = 1.0
            self.error_recovery_enabled = True

    def _setup_ros_communication(self):
        """Setup ROS communication with enhanced error handling"""
        try:
            # Initialize CV Bridge
            self.cv_bridge = CvBridge()
            
            # Create publisher with retry mechanism
            self._create_publisher_with_retry()
            
            # Create synchronized subscribers with validation
            self._create_subscribers_with_validation()
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error setting up ROS communication: {e}")
            raise

    def _create_publisher_with_retry(self, max_retries=3):
        """Create publisher with retry mechanism"""
        for attempt in range(max_retries):
            try:
                self.pub = rospy.Publisher('debug_image', Image, queue_size=10)
                rospy.logdebug(f"[{rospy.get_name()}] Publisher created successfully")
                return
            except Exception as e:
                rospy.logwarn(f"[{rospy.get_name()}] Publisher creation attempt {attempt + 1} failed: {e}")
                if attempt == max_retries - 1:
                    raise
                time.sleep(1.0)

    def _create_subscribers_with_validation(self):
        """Create subscribers with topic validation"""
        try:
            # Validate topic existence
            self._validate_topics()
            
            # Create synchronized subscribers
            self.image_sub = message_filters.Subscriber('/rgb/image_raw', Image)
            self.detections_sub = message_filters.Subscriber('tracking', DetectionArray)
            
            # Setup synchronizer
            self.ts = message_filters.ApproximateTimeSynchronizer(
                [self.image_sub, self.detections_sub], 
                queue_size=10, 
                slop=0.5,
                allow_headerless=False
            )
            self.ts.registerCallback(self._safe_debug_callback)
            rospy.loginfo(f"[{rospy.get_name()}] Subscribed to synchronized topics: /rgb/image_raw, tracking")
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error creating subscribers: {e}")
            raise

    def _validate_topics(self):
        """Validate that required topics exist"""
        try:
            required_topics = ['/image_raw', '/tracking']
            available_topics = rospy.get_published_topics()
            available_topic_names = [topic[0] for topic in available_topics]
            
            for topic in required_topics:
                if topic not in available_topic_names:
                    rospy.logwarn(f"[{rospy.get_name()}] Required topic {topic} not found in published topics")
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error validating topics: {e}")

    def _safe_debug_callback(self, img_msg: Image, detections_msg: DetectionArray):
        """Enhanced safe wrapper for debug callback"""
        try:
            # Validate message freshness
            if not self._validate_message_freshness(img_msg, detections_msg):
                return
                
            # Process the callback
            self.debug_callback(img_msg, detections_msg)
            
        except MemoryError as e:
            self._handle_memory_error(e)
        except rospy.ROSException as e:
            self._handle_ros_error(e)
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in debug callback: {e}")
            rospy.logdebug(f"[{rospy.get_name()}] Callback error traceback: {traceback.format_exc()}")

    def _validate_message_freshness(self, img_msg: Image, detections_msg: DetectionArray) -> bool:
        """Validate that messages are fresh enough to process"""
        try:
            current_time = rospy.Time.now()
            
            # Check image timestamp
            if img_msg.header.stamp.to_sec() > 0:
                img_age = (current_time - img_msg.header.stamp).to_sec()
                if img_age > self.max_detection_age: # type: ignore
                    rospy.logdebug(f"[{rospy.get_name()}] Dropping old image: {img_age:.2f}s old")
                    return False
            
            # Check detections timestamp  
            if detections_msg.header.stamp.to_sec() > 0:
                det_age = (current_time - detections_msg.header.stamp).to_sec()
                if det_age > self.max_detection_age: # type: ignore
                    rospy.logdebug(f"[{rospy.get_name()}] Dropping old detections: {det_age:.2f}s old")
                    return False
                    
            return True
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error validating message freshness: {e}")
            return True  # Process anyway if validation fails

    def _handle_memory_error(self, error):
        """Handle memory-related errors"""
        rospy.logerr(f"[{rospy.get_name()}] Memory error: {error}")
        
        # Attempt memory cleanup
        try:
            import gc
            gc.collect()
            rospy.loginfo(f"[{rospy.get_name()}] Performed garbage collection")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Failed to perform garbage collection: {e}")

    def _handle_ros_error(self, error):
        """Handle ROS-specific errors"""
        rospy.logerr(f"[{rospy.get_name()}] ROS error: {error}")
        
        # Attempt to reconnect if error recovery is enabled
        if self.error_recovery_enabled:
            try:
                rospy.loginfo(f"[{rospy.get_name()}] Attempting error recovery...")
                # Could implement reconnection logic here
            except Exception as e:
                rospy.logerr(f"[{rospy.get_name()}] Error recovery failed: {e}")

    def debug_callback(self, img_msg: Image, detections_msg: DetectionArray):
        """Enhanced callback for image and detections"""
        # Convert image with enhanced error handling
        cv_image = self._convert_image_enhanced(img_msg)
        if cv_image is None:
            return

        # Validate image properties
        if not self._validate_image_properties(cv_image):
            return

        # Draw detections with enhanced error handling
        self._draw_detections_enhanced(cv_image, detections_msg)

        # Add information overlay
        info_text = f"Detections: {len(detections_msg.detections)}" # type: ignore
        cv2.putText(cv_image, info_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        # Publish with enhanced error handling
        self._publish_debug_image_enhanced(cv_image, img_msg)

    def _convert_image_enhanced(self, img_msg: Image):
        """Enhanced image conversion with detailed error handling"""
        try:
            # Validate message format
            if not self._validate_image_message(img_msg):
                return None
                
            cv_image = self.cv_bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8")
            return cv_image
            
        except CvBridgeError as e:
            rospy.logwarn(f"[{rospy.get_name()}] CV Bridge error: {e}")
            return None
        except ValueError as e:
            rospy.logwarn(f"[{rospy.get_name()}] Image format error: {e}")
            return None
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error in image conversion: {e}")
            return None

    def _validate_image_message(self, img_msg: Image) -> bool:
        """Validate image message properties"""
        try:
            if img_msg.width <= 0 or img_msg.height <= 0:
                rospy.logwarn(f"[{rospy.get_name()}] Invalid image dimensions: {img_msg.width}x{img_msg.height}")
                return False
                
            if len(img_msg.data) == 0:
                rospy.logwarn(f"[{rospy.get_name()}] Empty image data")
                return False
                
            return True
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error validating image message: {e}")
            return False

    def _validate_image_properties(self, cv_image) -> bool:
        """Validate OpenCV image properties"""
        try:
            if cv_image is None or cv_image.size == 0:
                rospy.logwarn(f"[{rospy.get_name()}] Invalid CV image")
                return False
                
            height, width = cv_image.shape[:2]
            if height <= 0 or width <= 0:
                rospy.logwarn(f"[{rospy.get_name()}] Invalid CV image dimensions: {width}x{height}")
                return False
                
            return True
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error validating image properties: {e}")
            return False

    def _draw_detections_enhanced(self, cv_image, detections_msg: DetectionArray):
        """Enhanced detection drawing with detailed error handling"""
        try:
            for i, detection in enumerate(detections_msg.detections): # type: ignore
                try:
                    if self._validate_detection(detection):
                        self.draw_detection_safe(cv_image, detection, color=(0, 255, 0))
                    else:
                        rospy.logdebug(f"[{rospy.get_name()}] Skipping invalid detection {i}")
                except Exception as e:
                    rospy.logwarn(f"[{rospy.get_name()}] Error drawing detection {i}: {e}")
                
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error drawing detections: {e}")

    def _validate_detection(self, detection: Detection) -> bool:
        """Validate detection data"""
        try:
            # Check if bounding box is valid
            if (detection.bbox.center.position.x <= 0 or 
                detection.bbox.center.position.y <= 0 or
                detection.bbox.size.x <= 0 or 
                detection.bbox.size.y <= 0):
                return False
                
            # Check score range
            if detection.score < 0.0 or detection.score > 1.0:
                return False
                
            return True
            
        except Exception as e:
            rospy.logdebug(f"[{rospy.get_name()}] Error validating detection: {e}")
            return False

    def draw_detection_safe(self, image, detection: Detection, color=(0, 255, 0)):
        """Enhanced safe detection drawing"""
        try:
            # Get image dimensions for bounds checking
            img_height, img_width = image.shape[:2]
            
            # Get bounding box coordinates with bounds checking
            center_x = max(0, min(img_width, int(detection.bbox.center.position.x)))
            center_y = max(0, min(img_height, int(detection.bbox.center.position.y)))
            width = max(1, int(detection.bbox.size.x))
            height = max(1, int(detection.bbox.size.y))
            
            x1 = max(0, center_x - width // 2)
            y1 = max(0, center_y - height // 2)
            x2 = min(img_width, center_x + width // 2)
            y2 = min(img_height, center_y + height // 2)
            
            # Validate coordinates
            if x2 <= x1 or y2 <= y1:
                rospy.logdebug(f"[{rospy.get_name()}] Invalid bounding box coordinates")
                return
            
            # Draw bounding box
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            
            # Prepare and draw label safely
            self._draw_label_safe(image, detection, x1, y1, color)
            
            # Draw keypoints safely
            self._draw_keypoints_safe(image, detection, img_width, img_height)
            
            # Draw mask safely
            self._draw_mask_safe(image, detection)
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error drawing detection: {e}")

    def _draw_label_safe(self, image, detection: Detection, x1: int, y1: int, color):
        """Safely draw detection label"""
        try:
            label = f"{detection.class_name} {detection.score:.2f}"
            if detection.id:
                label += f" ID:{detection.id}"
            
            # Ensure label fits in image
            label_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)[0]
            img_height, img_width = image.shape[:2]
            
            # Adjust label position if needed
            label_y = max(label_size[1] + 10, y1)
            label_x = min(x1, img_width - label_size[0])
            
            # Draw label background
            cv2.rectangle(image, 
                         (label_x, label_y - label_size[1] - 10), 
                         (label_x + label_size[0], label_y), 
                         color, -1)
            
            # Draw label text
            cv2.putText(image, label, (label_x, label_y - 5), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
                       
        except Exception as e:
            rospy.logdebug(f"[{rospy.get_name()}] Error drawing label: {e}")

    def _draw_keypoints_safe(self, image, detection: Detection, img_width: int, img_height: int):
        """Safely draw keypoints"""
        try:
            if len(detection.keypoints.data) > 0: # type: ignore
                for kpt in detection.keypoints.data: # type: ignore
                    kpt_x = max(0, min(img_width - 1, int(kpt.point.x)))
                    kpt_y = max(0, min(img_height - 1, int(kpt.point.y)))
                    cv2.circle(image, (kpt_x, kpt_y), 3, (255, 0, 0), -1)
        except Exception as e:
            rospy.logdebug(f"[{rospy.get_name()}] Error drawing keypoints: {e}")

    def _draw_mask_safe(self, image, detection: Detection):
        """
        Safely draws a filled mask for the detection on the image.
        It treats the mask data as a contour and fills it to create a semi-transparent overlay.
        """
        try:
            if not detection.mask.data:
                return

            img_height, img_width = image.shape[:2]

            contour_points = np.array(
                [[[max(0, min(img_width - 1, int(p.x))), max(0, min(img_height - 1, int(p.y)))]] for p in detection.mask.data],
                dtype=np.int32
            )

            if len(contour_points) < 3:
                return

            mask_color = (0, 255, 255)  # Yellow
            alpha = 0.4  # Transparency factor

            # Create a semi-transparent overlay
            overlay = image.copy()
            cv2.fillPoly(overlay, [contour_points], color=mask_color)
            cv2.addWeighted(overlay, alpha, image, 1 - alpha, 0, image)
            
            # Draw the contour on top for clarity
            cv2.polylines(image, [contour_points], isClosed=True, color=mask_color, thickness=2)

        except Exception as e:
            rospy.logdebug(f"[{rospy.get_name()}] Error drawing mask: {e}")

    def _publish_debug_image_enhanced(self, cv_image, img_msg: Image):
        """Enhanced debug image publishing with retry mechanism"""
        max_retries = 3
        for attempt in range(max_retries):
            try:
                debug_msg = self.cv_bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
                debug_msg.header = img_msg.header
                debug_msg.header.stamp = rospy.Time.now()  # Update timestamp
                
                self.pub.publish(debug_msg)
                return  # Success
                
            except CvBridgeError as e:
                rospy.logwarn(f"[{rospy.get_name()}] CV Bridge error in publishing attempt {attempt + 1}: {e}")
            except rospy.ROSException as e:
                rospy.logwarn(f"[{rospy.get_name()}] ROS error in publishing attempt {attempt + 1}: {e}")
            except Exception as e:
                rospy.logerr(f"[{rospy.get_name()}] Error publishing debug image attempt {attempt + 1}: {e}")
            
            # Wait before retry
            if attempt < max_retries - 1:
                time.sleep(0.1)

    def run(self):
        """Enhanced main run loop with graceful shutdown"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Starting debug node...")
            rospy.on_shutdown(self._shutdown_callback)
            rospy.spin()
            
        except rospy.ROSInterruptException:
            rospy.loginfo(f"[{rospy.get_name()}] Received shutdown signal")
        except KeyboardInterrupt:
            rospy.loginfo(f"[{rospy.get_name()}] Received keyboard interrupt")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error in main loop: {e}")
            rospy.logerr(f"[{rospy.get_name()}] Traceback: {traceback.format_exc()}")
        finally:
            self._cleanup()

    def _shutdown_callback(self):
        """Graceful shutdown callback"""
        rospy.loginfo(f"[{rospy.get_name()}] Shutdown callback triggered")

    def _cleanup(self):
        """Cleanup resources"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Debug node shutting down...")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error during cleanup: {e}")


if __name__ == '__main__':
    try:
        node = DebugNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal(f"Fatal error: {e}")
        rospy.logfatal(f"Traceback: {traceback.format_exc()}")
        sys.exit(1)