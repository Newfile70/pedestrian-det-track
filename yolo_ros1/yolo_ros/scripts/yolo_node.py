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
import torch
import numpy as np
import traceback
import time
import psutil
import os
from typing import List, Dict, Optional
from cv_bridge import CvBridge

from ultralytics import YOLO, YOLOWorld
from ultralytics.engine.results import Results
from ultralytics.engine.results import Boxes
from ultralytics.engine.results import Masks
from ultralytics.engine.results import Keypoints

from std_srvs.srv import SetBool, SetBoolResponse
from sensor_msgs.msg import Image
from yolo_msgs.msg import Point2D
from yolo_msgs.msg import BoundingBox2D
from yolo_msgs.msg import Mask
from yolo_msgs.msg import KeyPoint2D
from yolo_msgs.msg import KeyPoint2DArray
from yolo_msgs.msg import Detection
from yolo_msgs.msg import DetectionArray
from yolo_msgs.srv import SetClasses, SetClassesResponse


class YoloNode:

    def __init__(self):
        """Initialize YOLO node with comprehensive error handling"""
        try:
            rospy.init_node('yolo_node', anonymous=True)
            
            # Error tracking
            self.consecutive_errors = 0
            self.max_consecutive_errors = rospy.get_param('~max_consecutive_errors', 10)
            self.error_recovery_time = rospy.get_param('~error_recovery_time', 5.0)
            self.last_successful_inference = time.time()
            
            # Memory monitoring
            self.memory_threshold = rospy.get_param('~memory_threshold_mb', 8000)  # 8GB
            self.check_memory_interval = rospy.get_param('~memory_check_interval', 100)  # every 100 frames
            self.frame_count = 0
            
            # Parameters with validation
            self._load_and_validate_parameters()
            
            # Model type validation
            self.type_to_model = {"YOLO": YOLO, "World": YOLOWorld}
            
            # Initialize YOLO model with retries
            if not self._initialize_model_with_retries():
                raise RuntimeError("Failed to initialize YOLO model after multiple attempts")
            
            # ROS setup with error handling
            self._setup_ros_components()
            
            rospy.loginfo(f"[{rospy.get_name()}] YOLO node initialized successfully")
            
        except Exception as e:
            rospy.logerr(f"Failed to initialize YOLO node: {e}")
            rospy.logerr(f"Traceback: {traceback.format_exc()}")
            rospy.signal_shutdown("Initialization failed")
            raise

    def _load_and_validate_parameters(self):
        """Load and validate ROS parameters with error checking"""
        try:
            # Model parameters
            self.model_type = str(rospy.get_param('~model_type', 'YOLO'))
            if self.model_type not in ['YOLO', 'World']:
                raise ValueError(f"Invalid model_type: {self.model_type}. Must be 'YOLO' or 'World'")
            
            self.model = rospy.get_param('~model', 'yolov8m.pt')
            self.device = rospy.get_param('~device', 'cuda:0')
            self.yolo_encoding = rospy.get_param('~yolo_encoding', 'bgr8')
            self.enable = rospy.get_param('~enable', True)
            
            # Inference parameters with validation
            self.threshold = float(rospy.get_param('~threshold', 0.5)) # type: ignore
            if not 0.0 <= self.threshold <= 1.0:
                raise ValueError(f"threshold must be between 0.0 and 1.0, got {self.threshold}")
            
            self.iou = float(rospy.get_param('~iou', 0.5)) # type: ignore
            if not 0.0 <= self.iou <= 1.0:
                raise ValueError(f"iou must be between 0.0 and 1.0, got {self.iou}")
            
            self.imgsz_height = int(rospy.get_param('~imgsz_height', 640)) # type: ignore
            self.imgsz_width = int(rospy.get_param('~imgsz_width', 640)) # type: ignore
            if self.imgsz_height <= 0 or self.imgsz_width <= 0:
                raise ValueError("Image size must be positive")
            
            self.half = bool(rospy.get_param('~half', False))
            self.max_det = int(rospy.get_param('~max_det', 300)) # type: ignore
            if self.max_det <= 0:
                raise ValueError("max_det must be positive")
            
            self.augment = bool(rospy.get_param('~augment', False))
            self.agnostic_nms = bool(rospy.get_param('~agnostic_nms', False))
            self.retina_masks = bool(rospy.get_param('~retina_masks', False))
            
            # Input topic
            self.input_image_topic = rospy.get_param('~input_image_topic', '/rgb/image_raw')
            
            rospy.loginfo("Parameters loaded and validated successfully")
            
        except Exception as e:
            rospy.logerr(f"Parameter validation failed: {e}")
            raise

    def _setup_ros_components(self):
        """Setup ROS components with error handling"""
        try:
            # CV Bridge
            self.cv_bridge = CvBridge()
            
            # Publisher
            self.pub = rospy.Publisher('detections', DetectionArray, queue_size=10)
            
            # Subscriber with error handling
            self.sub = rospy.Subscriber(
                self.input_image_topic, 
                Image, 
                self._safe_image_callback, 
                queue_size=1, 
                buff_size=2**24
            )
            
            # Services
            self.enable_srv = rospy.Service('enable', SetBool, self._safe_enable_callback)
            
            if isinstance(self.yolo, YOLOWorld):
                self.set_classes_srv = rospy.Service('set_classes', SetClasses, self._safe_set_classes_callback)
            
            rospy.loginfo("ROS components setup successfully")
            
        except Exception as e:
            rospy.logerr(f"ROS components setup failed: {e}")
            raise

    def _initialize_model_with_retries(self, max_retries: int = 3) -> bool:
        """Initialize YOLO model with retry mechanism"""
        for attempt in range(max_retries):
            try:
                rospy.loginfo(f"Attempting to load model (attempt {attempt + 1}/{max_retries})")
                
                # Check if model file exists
                if not os.path.exists(self.model): # type: ignore
                    rospy.logwarn(f"Model file '{self.model}' not found locally, will attempt download")
                
                # Check device availability
                if not self._check_device_availability():
                    rospy.logerr("Required device not available")
                    return False
                
                # Load model
                self.yolo = self.type_to_model[self.model_type](self.model)
                rospy.loginfo(f"Model {self.model} loaded successfully")
                
                # Try to fuse model
                try:
                    rospy.loginfo("Attempting to fuse model...")
                    self.yolo.fuse()
                    rospy.loginfo("Model fused successfully")
                except Exception as e:
                    rospy.logwarn(f"Model fusion failed (non-critical): {e}")
                
                # Test inference to ensure model is working
                if self._test_model_inference():
                    rospy.loginfo("Model test inference successful")
                    return True
                else:
                    rospy.logerr("Model test inference failed")
                    
            except FileNotFoundError as e:
                rospy.logerr(f"Model file error: {e}")
                if attempt == max_retries - 1:
                    return False
            except RuntimeError as e:
                rospy.logerr(f"Runtime error during model loading: {e}")
                if "CUDA" in str(e) and "cuda" in self.device: # type: ignore
                    rospy.logwarn("CUDA error detected, falling back to CPU")
                    self.device = "cpu"
                if attempt == max_retries - 1:
                    return False
            except Exception as e:
                rospy.logerr(f"Unexpected error during model loading: {e}")
                rospy.logerr(f"Traceback: {traceback.format_exc()}")
                if attempt == max_retries - 1:
                    return False
            
            # Wait before retry
            if attempt < max_retries - 1:
                wait_time = 2 ** attempt  # Exponential backoff
                rospy.loginfo(f"Waiting {wait_time} seconds before retry...")
                time.sleep(wait_time)
        
        return False

    def _check_device_availability(self) -> bool:
        """Check if the specified device is available"""
        try:
            if "cuda" in self.device: # type: ignore
                if not torch.cuda.is_available():
                    rospy.logerr("CUDA not available but CUDA device specified")
                    rospy.loginfo("Available devices: CPU only")
                    return False
            
            return True
            
        except Exception as e:
            rospy.logerr(f"Device availability check failed: {e}")
            return False

    def _test_model_inference(self) -> bool:
        """Test model with dummy input to ensure it's working"""
        try:
            import numpy as np
            dummy_image = np.zeros((640, 640, 3), dtype=np.uint8)
            results = self.yolo.predict(
                source=dummy_image,
                imgsz=(self.imgsz_height, self.imgsz_width),
                conf=self.threshold,
                device=self.device,
                verbose=False
            )
            
            # Clean up
            del results
            del dummy_image
            
            return True
            
        except Exception as e:
            rospy.logerr(f"Model test inference failed: {e}")
            return False

    def _check_memory_usage(self):
        """Monitor memory usage and warn if too high"""
        try:
            process = psutil.Process(os.getpid())
            memory_mb = process.memory_info().rss / 1024 / 1024
            
            if memory_mb > self.memory_threshold:
                rospy.logwarn(f"High memory usage: {memory_mb:.1f} MB (threshold: {self.memory_threshold} MB)")
                
                # If CUDA is being used, clear cache
                if "cuda" in self.device: # type: ignore
                    torch.cuda.empty_cache()
                    rospy.loginfo("Cleared CUDA cache")
                    
        except Exception as e:
            rospy.logwarn(f"Memory check failed: {e}")

    def _safe_enable_callback(self, req):
        """Safe wrapper for enable callback"""
        try:
            return self.enable_callback(req)
        except Exception as e:
            rospy.logerr(f"Enable callback error: {e}")
            response = SetBoolResponse()
            response.success = False
            response.message = f"Enable callback failed: {e}"
            return response

    def _safe_set_classes_callback(self, req):
        """Safe wrapper for set classes callback"""
        try:
            return self.set_classes_callback(req)
        except Exception as e:
            rospy.logerr(f"Set classes callback error: {e}")
            response = SetClassesResponse()
            response.success = False
            response.message = f"Set classes callback failed: {e}"
            return response

    def _safe_image_callback(self, msg: Image):
        """Safe wrapper for image callback with comprehensive error handling"""
        try:
            self.frame_count += 1
            
            # Periodic memory check
            if self.frame_count % self.check_memory_interval == 0: # type: ignore
                self._check_memory_usage()
            
            # Check if too many consecutive errors
            if self.consecutive_errors >= self.max_consecutive_errors: # type: ignore
                rospy.logerr(f"Too many consecutive errors ({self.consecutive_errors}). Stopping processing.")
                return
            
            # Check if we're in error recovery period
            if time.time() - self.last_successful_inference > self.error_recovery_time: # type: ignore
                if self.consecutive_errors > 0:
                    rospy.logwarn("Attempting to recover from errors...")
                    self._attempt_error_recovery()
            
            # Process image
            self.image_callback(msg)
            
            # Reset error count on success
            self.consecutive_errors = 0
            self.last_successful_inference = time.time()
            
        except Exception as e:
            self.consecutive_errors += 1
            rospy.logerr(f"Image callback error ({self.consecutive_errors}/{self.max_consecutive_errors}): {e}")
            rospy.logerr(f"Traceback: {traceback.format_exc()}")

    def _attempt_error_recovery(self):
        """Attempt to recover from errors"""
        try:
            rospy.loginfo("Attempting error recovery...")
            
            # Clear CUDA cache if using CUDA
            if "cuda" in self.device: # type: ignore
                torch.cuda.empty_cache()
            
            # Test model inference
            if not self._test_model_inference():
                rospy.logwarn("Model test failed during recovery")
                # Could attempt to reload model here
            
            rospy.loginfo("Error recovery attempt completed")
            
        except Exception as e:
            rospy.logerr(f"Error recovery failed: {e}")

    def enable_callback(self, req):
        """Service callback to enable/disable YOLO detection"""
        self.enable = req.data
        response = SetBoolResponse()
        response.success = True
        response.message = f"YOLO {'enabled' if self.enable else 'disabled'}"
        rospy.loginfo(response.message)
        return response

    def set_classes_callback(self, req):
        """Service callback to set YOLO-World classes"""
        response = SetClassesResponse()
        try:
            # Validate classes
            if not req.classes or len(req.classes) == 0:
                raise ValueError("Classes list cannot be empty")
            
            # Check for valid class names
            for cls in req.classes:
                if not isinstance(cls, str) or len(cls.strip()) == 0:
                    raise ValueError(f"Invalid class name: {cls}")
            
            self.yolo.set_classes(req.classes)
            response.success = True
            response.message = f"Classes set: {req.classes}"
            rospy.loginfo(response.message)
            
        except Exception as e:
            response.success = False
            response.message = f"Failed to set classes: {e}"
            rospy.logerr(response.message)
            rospy.logerr(f"Traceback: {traceback.format_exc()}")
            
        return response

    def parse_hypothesis(self, results: Results) -> List[Dict]:
        """Parse YOLO results into hypothesis dictionaries with error handling"""
        hypothesis_list = []
        
        try:
            if results.boxes is not None:
                for box_data in results.boxes:
                    try:
                        class_id = int(box_data.cls)
                        confidence = float(box_data.conf)
                        
                        # Validate class_id
                        if class_id < 0 or class_id >= len(self.yolo.names):
                            rospy.logwarn(f"Invalid class_id: {class_id}")
                            continue
                        
                        hypothesis = {
                            "class_id": class_id,
                            "class_name": self.yolo.names[class_id],
                            "score": confidence
                        }
                        hypothesis_list.append(hypothesis)
                        
                    except Exception as e:
                        rospy.logwarn(f"Error parsing individual box: {e}")
                        continue
        except Exception as e:
            rospy.logerr(f"Error parsing hypotheses: {e}")
        
        return hypothesis_list

    def parse_boxes(self, results: Results) -> List[BoundingBox2D]:
        """Parse YOLO bounding boxes with error handling"""
        boxes_list = []
        
        try:
            if results.boxes is not None:
                for box_data in results.boxes:
                    try:
                        msg = BoundingBox2D()
                        box = box_data.xywh[0]
                        
                        # Validate box coordinates
                        if len(box) < 4:
                            rospy.logwarn("Invalid box format")
                            continue
                        
                        msg.center.position.x = float(box[0])
                        msg.center.position.y = float(box[1])
                        msg.center.theta = 0.0
                        msg.size.x = float(box[2])
                        msg.size.y = float(box[3])
                        
                        # Validate values
                        if any(not isinstance(val, (int, float)) or val < 0 for val in [msg.size.x, msg.size.y]):
                            rospy.logwarn("Invalid box dimensions")
                            continue
                        
                        boxes_list.append(msg)
                        
                    except Exception as e:
                        rospy.logwarn(f"Error parsing individual box: {e}")
                        continue
            else:
                # Add empty box if no detections
                boxes_list.append(BoundingBox2D())
                
        except Exception as e:
            rospy.logerr(f"Error parsing boxes: {e}")
            boxes_list.append(BoundingBox2D())
        
        return boxes_list

    def parse_masks(self, results: Results) -> List[Mask]:
        """Parse YOLO segmentation masks with error handling"""
        masks_list = []
        
        def create_point2d(x: float, y: float) -> Point2D:
            p = Point2D()
            p.x = x
            p.y = y
            return p
        
        try:
            if results.masks is not None:
                for mask_data in results.masks:
                    try:
                        msg = Mask()
                        
                        msg.data = [
                            create_point2d(float(ele[0]), float(ele[1]))
                            for ele in mask_data.xy[0].tolist()
                        ]
   
                        msg.height = results.orig_img.shape[0]
                        msg.width = results.orig_img.shape[1]
                        masks_list.append(msg)
                        
                    except Exception as e:
                        rospy.logwarn(f"Error parsing individual mask: {e}")
                        continue
            else:
                masks_list.append(Mask())
                
        except Exception as e:
            rospy.logerr(f"Error parsing masks: {e}")
            masks_list.append(Mask())
        
        return masks_list

    # def parse_binarymasks(self, results: Results) -> List[Mask]:
    #     binary_masks_list = []

    #     def create_point2d(x: float, y: float) -> Point2D:
    #         p = Point2D()
    #         p.x = x
    #         p.y = y
    #         return p

    #     if results.masks is not None:
    #         orig_h, orig_w = results.orig_img.shape[:2]

    #         for mask_data in results.masks:
    #             msg = Mask()

    #             try:
    #                 contour = mask_data.xy[0]
    #                 contour = np.array(contour, dtype=np.int32)

    #                 binary_mask_np = np.zeros((orig_h, orig_w), dtype=np.uint8)
    #                 cv2.fillPoly(binary_mask_np, [contour], (1,))

    #                 y_indices, x_indices = np.where(binary_mask_np > 0)

    #                 msg.data = [
    #                     create_point2d(float(x), float(y))
    #                     for x, y in zip(x_indices, y_indices)
    #                 ]
    #                 msg.height = orig_h
    #                 msg.width = orig_w

    #                 binary_masks_list.append(msg)

    #             except Exception as e:
    #                 rospy.logwarn(
    #                     f"Error processing individual binary mask: {e}")
    #                 continue

    #     else:
    #         binary_masks_list.append(Mask())

    #     return binary_masks_list

    def parse_keypoints(self, results: Results) -> List[KeyPoint2DArray]:
        """Parse YOLO keypoints with error handling"""
        keypoints_list = []
        
        if results.keypoints is not None:
            for kpts in results.keypoints.xy:
                keypoint_array = KeyPoint2DArray()
                keypoint_array.data = []
                
                # 检查置信度是否存在，如果不存在则跳过（与ROS2版本一致）
                if results.keypoints.conf is None:
                    continue
                    
                for i, kpt in enumerate(kpts):
                        conf = float(results.keypoints.conf[0][i])
                        if conf >= self.threshold:  # type: ignore
                            msg = KeyPoint2D()
                            msg.id = i + 1  # 从1开始编号（与ROS2版本一致）
                            msg.point.x = float(kpt[0])
                            msg.point.y = float(kpt[1])
                            msg.score = conf
                            keypoint_array.data.append(msg)
                        
                keypoints_list.append(keypoint_array)
        else:
            # Empty keypoints if no pose detection (保留空结果处理)
            keypoint_array = KeyPoint2DArray()
            keypoints_list.append(keypoint_array)
        
        return keypoints_list

    def image_callback(self, msg: Image) -> None:
        """Main image processing callback with enhanced error handling"""
        if not self.enable:
            return

        cv_image = None
        results = None
        
        try:
            # Validate input message
            if msg is None:
                rospy.logwarn("Received None image message")
                return
            
            if msg.width <= 0 or msg.height <= 0:
                rospy.logwarn(f"Invalid image dimensions: {msg.width}x{msg.height}")
                return
            
            # Convert ROS image to OpenCV
            try:
                cv_image = self.cv_bridge.imgmsg_to_cv2(
                    msg, desired_encoding=self.yolo_encoding # type: ignore
                )
                
                # Validate converted image
                if cv_image is None or cv_image.size == 0:
                    rospy.logerr("Failed to convert image or empty image")
                    return
                    
            except Exception as e:
                rospy.logerr(f"CV Bridge conversion error: {e}")
                return

            # Run YOLO inference with comprehensive error handling
            try:
                results = self.yolo.predict(
                    source=cv_image,
                    imgsz=(self.imgsz_height, self.imgsz_width),
                    conf=self.threshold,
                    iou=self.iou,
                    max_det=self.max_det,
                    half=self.half,
                    augment=self.augment,
                    agnostic_nms=self.agnostic_nms,
                    retina_masks=self.retina_masks,
                    verbose=False,
                    stream=False,
                    device=self.device
                )
                
                if not results or len(results) == 0:
                    rospy.logwarn("YOLO inference returned no results")
                    return
                
                results = results[0].cpu()
                
            except RuntimeError as e:
                if "CUDA out of memory" in str(e):
                    rospy.logerr("CUDA out of memory error")
                    torch.cuda.empty_cache()
                    return
                else:
                    raise
            except Exception as e:
                rospy.logerr(f"YOLO inference error: {e}")
                return

            # Parse results with error handling
            try:
                hypothesis_list = self.parse_hypothesis(results)
                boxes_list = self.parse_boxes(results)
                masks_list = self.parse_masks(results)
                keypoints_list = self.parse_keypoints(results)
            except Exception as e:
                rospy.logerr(f"Results parsing error: {e}")
                return

            # Create and populate detection message
            try:
                detections_msg = DetectionArray()
                detections_msg.header = msg.header
                
                if detections_msg.detections is None:
                    detections_msg.detections = []

                # Ensure all lists have the same length
                max_len = max(len(hypothesis_list), len(boxes_list), len(masks_list), len(keypoints_list))
                
                for i in range(len(hypothesis_list)):
                    try:
                        detection = Detection()
                        
                        # Basic detection info
                        detection.class_id = hypothesis_list[i]["class_id"]
                        detection.class_name = hypothesis_list[i]["class_name"]
                        detection.score = hypothesis_list[i]["score"]
                        detection.id = "" #Will be filled in by the tracking node
                        
                        # Add other components if available
                        if i < len(boxes_list):
                            detection.bbox = boxes_list[i]
                        if i < len(masks_list):
                            detection.mask = masks_list[i]
                        if i < len(keypoints_list):
                            detection.keypoints = keypoints_list[i]
                        
                        detections_msg.detections.append(detection)
                        
                    except Exception as e:
                        rospy.logwarn(f"Error creating detection {i}: {e}")
                        continue

                # Publish detections
                self.pub.publish(detections_msg)
                
            except Exception as e:
                rospy.logerr(f"Detection message creation/publishing error: {e}")
                return

        except Exception as e:
            rospy.logerr(f"Unexpected error in image callback: {e}")
            rospy.logerr(f"Traceback: {traceback.format_exc()}")
        
        finally:
            # Clean up resources
            try:
                if results is not None:
                    del results
                if cv_image is not None:
                    del cv_image
            except Exception:
                pass  # Ignore cleanup errors

    def run(self):
        """Main run loop with error handling"""
        try:
            rospy.loginfo("Starting YOLO node main loop")
            rospy.spin()
        except rospy.ROSInterruptException:
            rospy.loginfo("YOLO node interrupted")
        except Exception as e:
            rospy.logerr(f"Error in main loop: {e}")
            rospy.logerr(f"Traceback: {traceback.format_exc()}")
        finally:
            self._cleanup()

    def _cleanup(self):
        """Comprehensive cleanup"""
        try:
            rospy.loginfo("Cleaning up YOLO node...")
            
            # Disable processing
            self.enable = False
            
            # Clean up model
            if hasattr(self, 'yolo'):
                del self.yolo
            
            # Clear CUDA cache
            if hasattr(self, 'device') and "cuda" in self.device: # type: ignore
                torch.cuda.empty_cache()
            
            rospy.loginfo("YOLO node cleanup completed")
            
        except Exception as e:
            rospy.logerr(f"Error during cleanup: {e}")

    def __del__(self):
        """Safe destructor"""
        try:
            self._cleanup()
        except Exception:
            pass  # Ignore all exceptions in destructor


if __name__ == '__main__':
    node = None
    try:
        node = YoloNode()
        node.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("YOLO node interrupted by user")
    except KeyboardInterrupt:
        rospy.loginfo("YOLO node interrupted by keyboard")
    except Exception as e:
        rospy.logerr(f"YOLO node crashed: {e}")
        rospy.logerr(f"Traceback: {traceback.format_exc()}")
    finally:
        if node is not None:
            try:
                node._cleanup()
            except Exception:
                pass