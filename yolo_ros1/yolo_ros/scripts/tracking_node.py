#!/usr/bin/env python3

# Copyright (C) 2023 Miguel Ángel González Santamarta

# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import rospy
import cv2
import numpy as np
import message_filters
from cv_bridge import CvBridge, CvBridgeError
import contextlib
import os
import traceback
import sys

from ultralytics.engine.results import Boxes
from ultralytics.trackers.basetrack import BaseTrack
from ultralytics.trackers import BOTSORT, BYTETracker
from ultralytics.utils import IterableSimpleNamespace, yaml_load
from ultralytics.utils.checks import check_requirements, check_yaml

from sensor_msgs.msg import Image
from yolo_msgs.msg import Detection
from yolo_msgs.msg import DetectionArray


class TrackingNode:

    def __init__(self):
        """Initialize tracking node with comprehensive error handling"""
        try:
            rospy.init_node('tracking_node', anonymous=True)
            rospy.loginfo(f"[{rospy.get_name()}] Initializing tracking node...")
            
            # Get parameters with validation
            self.tracker_name = self._get_param_with_validation('~tracker', 'bytetrack.yaml', str)
            
            # Initialize tracker with error handling
            self.tracker = self._initialize_tracker()
            if self.tracker is None:
                rospy.logfatal(f"[{rospy.get_name()}] Failed to initialize tracker. Shutting down...")
                sys.exit(1)
            
            # ROS setup with error handling
            self._setup_ros_communication()
            
            rospy.loginfo(f"[{rospy.get_name()}] Tracking node initialized successfully")
            
        except Exception as e:
            rospy.logfatal(f"[{rospy.get_name()}] Fatal error during initialization: {e}")
            rospy.logfatal(f"[{rospy.get_name()}] Traceback: {traceback.format_exc()}")
            sys.exit(1)

    def _get_param_with_validation(self, param_name: str, default_value, expected_type):
        """Get ROS parameter with type validation and error handling"""
        try:
            value = rospy.get_param(param_name, default_value)
            
            # Type validation
            if not isinstance(value, expected_type):
                rospy.logwarn(f"[{rospy.get_name()}] Parameter {param_name} has wrong type. "
                             f"Expected {expected_type.__name__}, got {type(value).__name__}. "
                             f"Using default: {default_value}")
                return default_value
            
            rospy.loginfo(f"[{rospy.get_name()}] Parameter {param_name}: {value}")
            return value
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error getting parameter {param_name}: {e}. "
                         f"Using default: {default_value}")
            return default_value

    def _initialize_tracker(self):
        """Initialize tracker with comprehensive error handling"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Creating tracker: {self.tracker_name}")
            tracker = self.create_tracker(self.tracker_name) # type: ignore
            rospy.loginfo(f"[{rospy.get_name()}] Tracker created successfully")
            return tracker
            
        except FileNotFoundError as e:
            rospy.logerr(f"[{rospy.get_name()}] Tracker config file not found: {e}")
            return None
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error creating tracker: {e}")
            rospy.logerr(f"[{rospy.get_name()}] Traceback: {traceback.format_exc()}")
            return None

    def _setup_ros_communication(self):
        """Setup ROS communication with error handling"""
        try:
            # Initialize CV Bridge
            self.cv_bridge = CvBridge()
            
            # Create publisher
            self.pub = rospy.Publisher('tracking', DetectionArray, queue_size=10)
            
            # Create synchronized subscribers
            self.image_sub = message_filters.Subscriber('image_raw', Image)
            self.detections_sub = message_filters.Subscriber('detections', DetectionArray)
            
            # Setup synchronizer with error handling
            self.ts = message_filters.ApproximateTimeSynchronizer(
                [self.image_sub, self.detections_sub], 
                queue_size=10, 
                slop=0.5
            )
            self.ts.registerCallback(self._safe_detections_callback)
            
            rospy.loginfo(f"[{rospy.get_name()}] ROS communication setup complete")
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error setting up ROS communication: {e}")
            raise

    def create_tracker(self, tracker_yaml: str) -> BaseTrack:
        """Create tracker from YAML configuration with error handling"""
        try:
            TRACKER_MAP = {"bytetrack": BYTETracker, "botsort": BOTSORT}
            
            # Check requirements
            check_requirements("lap") # type: ignore # for linear_assignment

            # Validate and load tracker config
            if not os.path.exists(tracker_yaml):
                # Try to find in common paths
                common_paths = [
                    os.path.join(os.path.dirname(__file__), '..', 'config', tracker_yaml),
                    os.path.join('/opt/ros/noetic/share/yolo_ros/config', tracker_yaml),
                    tracker_yaml
                ]
                
                tracker_yaml_found = None
                for path in common_paths:
                    if os.path.exists(path):
                        tracker_yaml_found = path
                        break
                
                if tracker_yaml_found is None:
                    raise FileNotFoundError(f"Tracker config file not found: {tracker_yaml}")
                
                tracker_yaml = tracker_yaml_found

            tracker = check_yaml(tracker_yaml)
            cfg = IterableSimpleNamespace(**yaml_load(tracker)) # type: ignore

            # Validate tracker type
            if not hasattr(cfg, 'tracker_type'):
                raise ValueError("Tracker config missing 'tracker_type' field")
            
            if cfg.tracker_type not in ["bytetrack", "botsort"]:
                raise ValueError(f"Unsupported tracker type: {cfg.tracker_type}. "
                               f"Only 'bytetrack' and 'botsort' are supported")
            
            tracker = TRACKER_MAP[cfg.tracker_type](args=cfg, frame_rate=1)
            return tracker
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in create_tracker: {e}")
            raise

    def _safe_detections_callback(self, img_msg: Image, detections_msg: DetectionArray):
        """Safe wrapper for detections callback with error handling"""
        try:
            self.detections_callback(img_msg, detections_msg)
                
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in detections callback: {e}")
            rospy.logdebug(f"[{rospy.get_name()}] Callback error traceback: {traceback.format_exc()}")

    def detections_callback(self, img_msg: Image, detections_msg: DetectionArray):
        """Callback for synchronized image and detections with error handling"""
        tracked_detections_msg = DetectionArray()
        tracked_detections_msg.header = img_msg.header

        # Convert image with error handling
        cv_image = self._convert_image(img_msg)
        if cv_image is None:
            return

        # Parse detections with error handling
        detection_list = self._parse_detections(detections_msg)
        if detection_list is None:
            return

        # Run tracking with error handling
        tracked_detections = self._run_tracking(detection_list, cv_image, img_msg, detections_msg)
        if tracked_detections is not None:
            tracked_detections_msg.detections = tracked_detections

        # Publish with error handling
        self._publish_safely(tracked_detections_msg)

    def _convert_image(self, img_msg: Image):
        """Convert ROS image to OpenCV format with error handling"""
        try:
            cv_image = self.cv_bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8")
            cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            return cv_image
            
        except CvBridgeError as e:
            rospy.logwarn(f"[{rospy.get_name()}] CV Bridge error: {e}")
            return None
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error in image conversion: {e}")
            return None

    def _parse_detections(self, detections_msg: DetectionArray):
        """Parse detection messages with error handling"""
        try:
            if not detections_msg.detections:
                return []
            
            detection_list = []
            for i, detection in enumerate(detections_msg.detections):
                try:
                    # Validate detection data
                    if not hasattr(detection, 'bbox') or not hasattr(detection.bbox, 'center'):
                        rospy.logwarn(f"[{rospy.get_name()}] Invalid detection format at index {i}")
                        continue
                    
                    # Extract bbox coordinates
                    x1 = detection.bbox.center.position.x - detection.bbox.size.x / 2
                    y1 = detection.bbox.center.position.y - detection.bbox.size.y / 2
                    x2 = detection.bbox.center.position.x + detection.bbox.size.x / 2
                    y2 = detection.bbox.center.position.y + detection.bbox.size.y / 2
                    
                    # Validate coordinates
                    if any(not np.isfinite(coord) for coord in [x1, y1, x2, y2]):
                        rospy.logwarn(f"[{rospy.get_name()}] Invalid coordinates in detection {i}")
                        continue
                    
                    detection_list.append([x1, y1, x2, y2, detection.score, detection.class_id])
                    
                except Exception as e:
                    rospy.logwarn(f"[{rospy.get_name()}] Error parsing detection {i}: {e}")
                    continue
            
            return detection_list
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error parsing detections: {e}")
            return None

    def _run_tracking(self, detection_list, cv_image, img_msg: Image, detections_msg: DetectionArray):
        """Run tracking with error handling"""
        try:
            if len(detection_list) == 0:
                return []
            
            # Create Boxes object
            det = Boxes(np.array(detection_list), (img_msg.height, img_msg.width))
            
            # Update tracker
            tracks = self.tracker.update(det, cv_image) # type: ignore
            
            if len(tracks) == 0:
                return []
            
            # Process tracked results
            tracked_detections = []
            for t in tracks:
                try:
                    tracked_detection = self._create_tracked_detection(t, img_msg, detections_msg)
                    if tracked_detection is not None:
                        tracked_detections.append(tracked_detection)
                except Exception as e:
                    rospy.logwarn(f"[{rospy.get_name()}] Error creating tracked detection: {e}")
                    continue
            
            return tracked_detections
            
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in tracking: {e}")
            return None

    def _create_tracked_detection(self, track_data, img_msg: Image, detections_msg: DetectionArray):
        """Create tracked detection message with error handling"""
        try:
            tracked_box = Boxes(track_data[:-1], (img_msg.height, img_msg.width))
            
            # Get original detection based on detection index
            det_idx = int(track_data[-1])
            if det_idx >= len(detections_msg.detections): # type: ignore
                rospy.logwarn(f"[{rospy.get_name()}] Invalid detection index: {det_idx}")
                return None
            
            tracked_detection = Detection()
            
            # Copy original detection
            original_detection = detections_msg.detections[det_idx] # type: ignore
            tracked_detection.class_id = original_detection.class_id
            tracked_detection.class_name = original_detection.class_name
            tracked_detection.score = original_detection.score
            tracked_detection.mask = original_detection.mask
            tracked_detection.keypoints = original_detection.keypoints
            tracked_detection.keypoints3d = original_detection.keypoints3d
            tracked_detection.bbox3d = original_detection.bbox3d

            # Update bbox with tracked coordinates
            box = tracked_box.xywh[0]
            
            # Validate box coordinates
            if not all(np.isfinite(coord) for coord in box):
                rospy.logwarn(f"[{rospy.get_name()}] Invalid tracked box coordinates")
                return None
            
            tracked_detection.bbox.center.position.x = float(box[0])
            tracked_detection.bbox.center.position.y = float(box[1])
            tracked_detection.bbox.center.theta = 0.0
            tracked_detection.bbox.size.x = float(box[2])
            tracked_detection.bbox.size.y = float(box[3])

            # Set track ID
            track_id = ""
            if tracked_box.is_track:
                track_id = str(int(tracked_box.id)) # type: ignore
            tracked_detection.id = track_id

            return tracked_detection
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error creating tracked detection: {e}")
            return None

    def _publish_safely(self, tracked_detections_msg: DetectionArray):
        """Publish tracked detections with error handling"""
        try:
            self.pub.publish(tracked_detections_msg)
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error publishing tracked detections: {e}")

    def run(self):
        """Main run loop with error handling"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Starting tracking node...")
            rospy.spin()
        except rospy.ROSInterruptException:
            rospy.loginfo(f"[{rospy.get_name()}] Received shutdown signal")
        except KeyboardInterrupt:
            rospy.loginfo(f"[{rospy.get_name()}] Received keyboard interrupt")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error in main loop: {e}")
            rospy.logerr(f"[{rospy.get_name()}] Traceback: {traceback.format_exc()}")
        finally:
            rospy.loginfo(f"[{rospy.get_name()}] Tracking node shutting down...")


if __name__ == '__main__':
    try:
        node = TrackingNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal(f"Fatal error: {e}")
        rospy.logfatal(f"Traceback: {traceback.format_exc()}")
        sys.exit(1)