#include "yolo_tracker_bridge/yolo_tracker_bridge.h"
#include <yolo_msgs/TrackedObjectArray.h>
#include <yolo_tracker_msgs/TrackedAgentArray.h>
#include <geometry_msgs/PointStamped.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/ColorRGBA.h>
#include <tf/tf.h>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <opencv2/opencv.hpp>

namespace yolo_tracker_bridge
{
    YoloTrackerBridge::YoloTrackerBridge(ros::NodeHandle& nh)
        : nh_(nh)
        , confidence_threshold_(0.5)
        , tracked_objects_topic_("/tracked_objects_3d")
        , output_topic_("/tracker/detections")
        , visualization_topic_("/tracker/visualization_markers")
        , id_mapping_topic_("/tracker/id_mappings")
        , target_frame_("base_link")
        
        // Tracker configuration - optimized for point tracking
        , tracker_dt_(0.2f)                    // 10 FPS default
        , tracker_dist_threshold_(0.8f)        // 80% threshold for association
        , tracker_accel_noise_mag_(0.9f)       // Low noise for smooth tracking  
        , tracker_max_skipped_frames_(10)      // Keep lost tracks for 1 second at 10 FPS
        , tracker_max_trace_length_(50)        // 5 seconds of history at 10 FPS
        , tracker_use_acceleration_(false)     // Constant velocity model for ground objects
        
        // State variables
        , initialized_(false)
        , tracker_initialized_(false)
        , frame_count_(0)
        , tf_listener_(std::make_unique<tf::TransformListener>())
        
        // Error reporting and diagnostics
        , enable_diagnostics_(true)
        , diagnostics_publish_rate_(1.0)       // Publish diagnostics at 1 Hz
    {
        ROS_INFO("YoloTrackerBridge constructor called - optimized for person tracking with error reporting");
    }
    
    YoloTrackerBridge::~YoloTrackerBridge()
    {
        ROS_INFO("YoloTrackerBridge destructor called");
        
        // Print final error statistics
        printErrorStatistics();
    }
    
    bool YoloTrackerBridge::initialize()
    {
        // Load ROS parameters
        nh_.param<double>("confidence_threshold", confidence_threshold_, 0.5);
        nh_.param<std::string>("tracked_objects_topic", tracked_objects_topic_, "/tracked_objects_3d");
        nh_.param<std::string>("output_topic", output_topic_, "/tracker/detections");
        nh_.param<std::string>("visualization_topic", visualization_topic_, "/tracker/visualization_markers");
        nh_.param<std::string>("id_mapping_topic", id_mapping_topic_, "/tracker/id_mappings");
        nh_.param<std::string>("target_frame", target_frame_, "base_link");
        
        // Note: Class filtering is handled by mask2point_node (only processes "person")
        
        // Load tracker configuration parameters
        nh_.param<float>("tracker_dt", tracker_dt_, 0.1f);
        nh_.param<float>("tracker_dist_threshold", tracker_dist_threshold_, 0.8f);
        nh_.param<float>("tracker_accel_noise_mag", tracker_accel_noise_mag_, 0.1f);
        nh_.param<int>("tracker_max_skipped_frames", tracker_max_skipped_frames_, 10);
        nh_.param<int>("tracker_max_trace_length", tracker_max_trace_length_, 50);
        nh_.param<bool>("tracker_use_acceleration", tracker_use_acceleration_, false);
        
        // Load error reporting and diagnostics parameters
        nh_.param<bool>("enable_diagnostics", enable_diagnostics_, true);
        nh_.param<double>("diagnostics_publish_rate", diagnostics_publish_rate_, 1.0);
        nh_.param<double>("performance_time_threshold_ms", performance_metrics_.processing_time_threshold_ms, 100.0);
        nh_.param<double>("performance_fps_threshold", performance_metrics_.fps_threshold, 5.0);
        
        ROS_INFO("YoloTrackerBridge initialized with:");
        ROS_INFO("  - Tracked objects topic: %s", tracked_objects_topic_.c_str());
        ROS_INFO("  - Output topic: %s", output_topic_.c_str());
        ROS_INFO("  - Visualization topic: %s", visualization_topic_.c_str());
        ROS_INFO("  - Target frame: %s", target_frame_.c_str());
        ROS_INFO("  - Confidence threshold: %.2f", confidence_threshold_);
        ROS_INFO("  - Object type: person only (filtered by mask2point_node)");
        ROS_INFO("  - Tracker dt: %.3f, dist_threshold: %.2f", tracker_dt_, tracker_dist_threshold_);
        
        // Initialize multitarget tracker
        if (!initializeTracker())
        {
            reportError(ErrorType::TRACKER_INITIALIZATION_FAILURE, 
                       "Failed to initialize multitarget tracker", "ERROR");
            return false;
        }
        
        // Initialize subscribers and publishers
        tracked_objects_subscriber_ = nh_.subscribe(tracked_objects_topic_, 10, 
            &YoloTrackerBridge::trackedObjectsCallback, this);
            
        // Use our custom TrackedAgentArray message type with velocity information
        tracker_publisher_ = nh_.advertise<yolo_tracker_msgs::TrackedAgentArray>(output_topic_, 10);
        visualization_publisher_ = nh_.advertise<visualization_msgs::MarkerArray>(visualization_topic_, 10);
        id_mapping_publisher_ = nh_.advertise<yolo_tracker_msgs::TrackedIDMappingArray>(id_mapping_topic_, 10);
        
        // Initialize diagnostic publishers
        if (enable_diagnostics_)
        {
            diagnostics_publisher_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/diagnostics", 10);
            error_log_publisher_ = nh_.advertise<std_msgs::String>("/tracker/error_log", 10);
            
            // Start diagnostics timer
            diagnostics_timer_ = nh_.createTimer(
                ros::Duration(1.0 / diagnostics_publish_rate_),
                &YoloTrackerBridge::diagnosticsTimerCallback, this);
            
            ROS_INFO("Diagnostics enabled: publishing at %.1f Hz", diagnostics_publish_rate_);
        }
        
        initialized_ = true;
        ROS_INFO("YoloTrackerBridge successfully initialized with error reporting");
        
        return true;
    }
    
    bool YoloTrackerBridge::initializeTracker()
    {
        ROS_INFO("Initializing multitarget tracker for point tracking...");
        
        try 
        {
            // Configure tracker settings optimized for point tracking
            tracker_settings_.m_filterGoal = tracking::FilterCenter;    // CRITICAL: Point tracking mode
            tracker_settings_.m_kalmanType = tracking::KalmanLinear;    // Linear Kalman filter (4-state: x, y, vx, vy)
            tracker_settings_.m_matchType = tracking::MatchHungrian;    // Hungarian algorithm for optimal assignment
            tracker_settings_.m_lostTrackType = tracking::TrackNone;    // No single object tracking needed
            
            // Set distance calculation to center points
            tracker_settings_.m_distType.fill(0.0f);  // Clear all distance types
            tracker_settings_.m_distType[tracking::DistCenters] = 1.0f;  // Use only center-to-center distance
            
            // Time and motion parameters
            tracker_settings_.m_dt = tracker_dt_;                       // Time step for Kalman filter
            tracker_settings_.m_useAcceleration = tracker_use_acceleration_;  // Usually false for ground objects
            tracker_settings_.m_accelNoiseMag = tracker_accel_noise_mag_;     // Process noise
            
            // Association and lifecycle parameters
            tracker_settings_.m_distThres = tracker_dist_threshold_;           // Distance threshold for association
            tracker_settings_.m_maximumAllowedSkippedFrames = tracker_max_skipped_frames_;
            tracker_settings_.m_maxTraceLength = tracker_max_trace_length_;
            
            // Area parameters (minimal for point tracking)
            tracker_settings_.m_minAreaRadiusK = 0.5f;                   // Minimal area radius ratio for points
            
            // Create the tracker instance
            tracker_ = BaseTracker::CreateTracker(tracker_settings_);
            if (!tracker_)
            {
                ROS_ERROR("Failed to create BaseTracker instance");
                return false;
            }
            
            // Create dummy UMat frame for GPU-optimized processing
            cv::Mat dummy_mat = cv::Mat::zeros(100, 100, CV_8UC3);  // Small dummy frame
            dummy_mat.copyTo(dummy_frame_);  // Convert to UMat for GPU processing
            
            tracker_initialized_ = true;
            last_update_time_ = ros::Time::now();
            
            ROS_INFO("Multitarget tracker initialized successfully:");
            ROS_INFO("  - Filter goal: FilterCenter (point tracking mode)");
            ROS_INFO("  - Kalman type: KalmanLinear (4-state model)");
            ROS_INFO("  - Match type: MatchHungrian (optimal assignment)");
            ROS_INFO("  - Distance type: DistCenters (center-to-center)");
            ROS_INFO("  - Time step dt: %.3f", tracker_settings_.m_dt);
            ROS_INFO("  - Distance threshold: %.2f", tracker_settings_.m_distThres);
            ROS_INFO("  - Max skipped frames: %zu", tracker_settings_.m_maximumAllowedSkippedFrames);
            
            return true;
        }
        catch (const std::exception& e)
        {
            ROS_ERROR("Exception during tracker initialization: %s", e.what());
            return false;
        }
    }
    
    void YoloTrackerBridge::trackedObjectsCallback(const yolo_msgs::TrackedObjectArray::ConstPtr& msg)
    {
        // Update callback statistics
        {
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_callbacks_received++;
            error_stats_.total_detections_received += msg->objects.size();
        }
        
        // Validate initialization
        if (!initialized_ || !tracker_initialized_)
        {
            reportError(ErrorType::INITIALIZATION_FAILURE, 
                       "Bridge or tracker not initialized, ignoring callback", "WARN");
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_callbacks_failed++;
            return;
        }
        
        // Validate input data
        if (msg->objects.empty())
        {
            ROS_DEBUG("Received empty tracked objects array");
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_callbacks_processed++;
            return;
        }
        
        ROS_DEBUG("Received tracked objects array with %zu objects", msg->objects.size());
        ros::Time start_time = ros::Time::now();
        
        // Wrap entire callback in try-catch for robustness
        try
        {
            // Prepare vector for coordinate transformation results
            std::vector<ProcessedObject> processed_objects;
            processed_objects.reserve(msg->objects.size());
            
            // Process each detection: 3D -> 2D ground projection
            for (const auto& obj : msg->objects)
            {
                // Filter by confidence threshold
                if (obj.score < confidence_threshold_)
                {
                    ROS_DEBUG("Skipping object %s with low confidence: %.3f < %.3f", 
                             obj.id.c_str(), obj.score, confidence_threshold_);
                    
                    std::lock_guard<std::mutex> lock(error_stats_mutex_);
                    error_stats_.total_detections_filtered++;
                    continue;
                }
                
                // Note: Class filtering is already done by mask2point_node (only "person" objects are received)
                
                // Transform coordinates: camera frame -> base_link -> 2D ground projection
                geometry_msgs::PointStamped point_camera;
                point_camera.header = msg->header;
                point_camera.point = obj.position;
                
                try
                {
                    // Transform to target frame (usually base_link)
                    geometry_msgs::PointStamped point_base_link;
                    tf_listener_->transformPoint(target_frame_, ros::Time(0), point_camera, msg->header.frame_id, point_base_link);
                    
                    // Create processed detection
                    ProcessedObject processed_obj;
                    processed_obj.id = obj.id;
                    processed_obj.class_name = obj.class_name;
                    processed_obj.score = obj.score;
                    processed_obj.point_3d_base_link = point_base_link.point;
                    
                    // Project to 2D ground plane (X, Y coordinates, Z = 0)
                    processed_obj.point_2d_ground.x = point_base_link.point.x;
                    processed_obj.point_2d_ground.y = point_base_link.point.y;
                    processed_obj.point_2d_ground.z = 0.0;
                    
                    processed_objects.push_back(processed_obj);
                    
                    {
                        std::lock_guard<std::mutex> lock(error_stats_mutex_);
                        error_stats_.total_detections_processed++;
                    }
                    
                    ROS_DEBUG("Processed object %s: 3D(%.3f, %.3f, %.3f) -> 2D(%.3f, %.3f)",
                              obj.id.c_str(),
                              point_base_link.point.x, point_base_link.point.y, point_base_link.point.z,
                              processed_obj.point_2d_ground.x, processed_obj.point_2d_ground.y);
                }
                catch (tf::TransformException& ex)
                {
                    std::ostringstream oss;
                    oss << "Failed to transform object " << obj.id 
                        << " from frame " << msg->header.frame_id 
                        << " to " << target_frame_ << ": " << ex.what();
                    reportError(ErrorType::TF_TRANSFORM_FAILURE, oss.str(), "WARN");
                    
                    std::lock_guard<std::mutex> lock(error_stats_mutex_);
                    error_stats_.total_tf_failures++;
                    continue;
                }
            }
            
            // Update tracker with processed detections
            size_t tracked_count = updateTracker(processed_objects, msg->header.stamp);
            
            // Performance logging and statistics
            double processing_time_sec = (ros::Time::now() - start_time).toSec();
            double processing_time_ms = processing_time_sec * 1000.0;
            
            // Update processing time statistics
            {
                std::lock_guard<std::mutex> lock(error_stats_mutex_);
                
                // Update average (running average)
                if (error_stats_.total_callbacks_processed == 0)
                {
                    error_stats_.avg_processing_time_ms = processing_time_ms;
                }
                else
                {
                    error_stats_.avg_processing_time_ms = 
                        (error_stats_.avg_processing_time_ms * error_stats_.total_callbacks_processed + 
                         processing_time_ms) / (error_stats_.total_callbacks_processed + 1);
                }
                
                // Update min/max
                if (processing_time_ms < error_stats_.min_processing_time_ms)
                {
                    error_stats_.min_processing_time_ms = processing_time_ms;
                }
                if (processing_time_ms > error_stats_.max_processing_time_ms)
                {
                    error_stats_.max_processing_time_ms = processing_time_ms;
                }
                
                error_stats_.total_callbacks_processed++;
            }
            
            // Calculate FPS
            double fps = 0.0;
            if (last_update_time_.toSec() > 0)
            {
                double time_diff = (msg->header.stamp - last_update_time_).toSec();
                if (time_diff > 0.001)
                {
                    fps = 1.0 / time_diff;
                }
            }
            
            // Check performance metrics
            checkPerformanceMetrics(processing_time_ms, fps);
            
            ROS_INFO("Processed %zu/%zu detections, tracked %zu objects in %.3f ms (%.1f FPS)",
                     processed_objects.size(), msg->objects.size(), tracked_count, 
                     processing_time_ms, fps);
            
            frame_count_++;
        }
        catch (const std::exception& e)
        {
            std::ostringstream oss;
            oss << "Exception in trackedObjectsCallback: " << e.what();
            reportError(ErrorType::CALLBACK_EXCEPTION, oss.str(), "ERROR");
            
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_callbacks_failed++;
        }
        catch (...)
        {
            reportError(ErrorType::CALLBACK_EXCEPTION, 
                       "Unknown exception in trackedObjectsCallback", "ERROR");
            
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_callbacks_failed++;
        }
    }
    
    size_t YoloTrackerBridge::updateTracker(const std::vector<ProcessedObject>& processed_objects, 
                                           const ros::Time& timestamp)
    {
        if (!tracker_initialized_)
        {
            reportError(ErrorType::TRACKER_INITIALIZATION_FAILURE, 
                       "Tracker not initialized in updateTracker", "ERROR");
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_tracker_failures++;
            return 0;
        }
        
        try
        {
            {
                std::lock_guard<std::mutex> lock(error_stats_mutex_);
                error_stats_.total_tracker_updates++;
            }
            
            // Calculate FPS based on time difference
            float fps = 10.0f;  // Default fallback
            if (last_update_time_.toSec() > 0)
            {
                double time_diff = (timestamp - last_update_time_).toSec();
                if (time_diff > 0.001)  // Avoid division by zero
                {
                    fps = static_cast<float>(1.0 / time_diff);
                    fps = std::max(1.0f, std::min(fps, 100.0f));  // Clamp to reasonable range
                }
            }
            
            // Convert processed objects to Point_t vector for tracker
            points_t detection_points;
            detection_points.reserve(processed_objects.size());
            
            for (const auto& obj : processed_objects)
            {
                // Use 2D ground projection for tracking
                Point_t point(obj.point_2d_ground.x, obj.point_2d_ground.y);
                detection_points.emplace_back(point);
                
                ROS_DEBUG("Adding detection point: (%.3f, %.3f) for object %s",
                         point.x, point.y, obj.id.c_str());
            }
            
            // Call UMat version of UpdateWithPoints - CRITICAL GPU-optimized call
            ROS_DEBUG("Updating tracker with %zu points at %.1f FPS", detection_points.size(), fps);
            tracker_->UpdateWithPoints(detection_points,     // 2D points vector
                                     dummy_frame_,           // UMat frame (GPU optimized)
                                     fps,                    // Calculated frame rate  
                                     bad_type,               // Use default object type
                                     1.0f,                   // High confidence
                                     1.0f);                  // Point size
            
            // Get tracking results using GetTracksCopy interface
            std::vector<TrackingObject> tracking_objects = tracker_->GetTracksCopy();
            
            // Create set to store all currently active tracking IDs
            std::set<size_t> active_track_ids;
            for (const auto& track_obj : tracking_objects) {
                active_track_ids.insert(track_obj.m_ID.m_val);
            }
            
            // Create tracking results with rich information
            std::vector<TrackedPoint> tracked_points;
            tracked_points.reserve(tracking_objects.size());
            
            for (const auto& track_obj : tracking_objects)
            {
                TrackedPoint tracked_point;
                
                // Core tracking information
                tracked_point.track_id = track_obj.m_ID;
                tracked_point.position_2d.x = track_obj.m_rrect.center.x;
                tracked_point.position_2d.y = track_obj.m_rrect.center.y;
                tracked_point.position_2d.z = 0.0;
                
                // Velocity information (from Kalman filter)
                tracked_point.velocity.x = track_obj.m_velocity[0];
                tracked_point.velocity.y = track_obj.m_velocity[1];
                tracked_point.velocity.z = 0.0;
                
                // Try to find corresponding original 3D position
                tracked_point.position_3d = tracked_point.position_2d;  // Default to 2D
                if (!processed_objects.empty())
                {
                    // Find closest detection for 3D position
                    float min_dist = std::numeric_limits<float>::max();
                    size_t best_idx = 0;
                    
                    for (size_t i = 0; i < processed_objects.size(); ++i)
                    {
                        float dx = processed_objects[i].point_2d_ground.x - tracked_point.position_2d.x;
                        float dy = processed_objects[i].point_2d_ground.y - tracked_point.position_2d.y;
                        float dist = std::sqrt(dx*dx + dy*dy);
                        
                        if (dist < min_dist)
                        {
                            min_dist = dist;
                            best_idx = i;
                        }
                    }
                    
                    // Use 3D position from closest detection if within reasonable distance
                    if (min_dist < 2.0f && best_idx < processed_objects.size())
                    {
                        tracked_point.position_3d = processed_objects[best_idx].point_3d_base_link;
                        tracked_point.confidence = processed_objects[best_idx].score;
                        
                        // Update ID mappings table
                        {
                            std::lock_guard<std::mutex> lock(id_mappings_mutex_);
                            id_mappings_[track_obj.m_ID.m_val] = {processed_objects[best_idx].id, timestamp};
                        }
                    }
                }
                
                // Additional tracking metadata
                tracked_point.is_static = track_obj.m_isStatic;
                tracked_point.track_length = static_cast<int>(track_obj.m_trace.size());
                tracked_point.last_seen = timestamp;
                
                tracked_points.push_back(tracked_point);
                
                ROS_DEBUG("Track %zu: pos(%.3f, %.3f), vel(%.3f, %.3f), static: %s",
                         track_obj.m_ID.m_val,
                         tracked_point.position_2d.x, tracked_point.position_2d.y,
                         tracked_point.velocity.x, tracked_point.velocity.y,
                         tracked_point.is_static ? "true" : "false");
            }
            
            // Publish results
            std_msgs::Header header;
            header.stamp = timestamp;
            header.frame_id = target_frame_;
            
            publishTrackingResults(tracked_points, header);
            publishVisualizationMarkers(tracked_points, header);
            publishIdMappings(active_track_ids, header);
            
            // Update timing
            last_update_time_ = timestamp;
            
            ROS_DEBUG("Tracker update completed: %zu detections -> %zu tracks", 
                     detection_points.size(), tracked_points.size());
            
            return tracked_points.size();
        }
        catch (const cv::Exception& e)
        {
            std::ostringstream oss;
            oss << "OpenCV exception in tracker update: " << e.what();
            reportError(ErrorType::TRACKER_EXCEPTION, oss.str(), "ERROR");
            
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_tracker_failures++;
            return 0;
        }
        catch (const std::exception& e)
        {
            std::ostringstream oss;
            oss << "Exception in tracker update: " << e.what();
            reportError(ErrorType::TRACKER_EXCEPTION, oss.str(), "ERROR");
            
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_tracker_failures++;
            return 0;
        }
        catch (...)
        {
            reportError(ErrorType::TRACKER_EXCEPTION, 
                       "Unknown exception in tracker update", "ERROR");
            
            std::lock_guard<std::mutex> lock(error_stats_mutex_);
            error_stats_.total_tracker_failures++;
            return 0;
        }
    }
    
    void YoloTrackerBridge::publishIdMappings(const std::set<size_t>& active_ids, const std_msgs::Header& header)
    {
        try
        {
            yolo_tracker_msgs::TrackedIDMappingArray msg;
            msg.header = header;

            std::lock_guard<std::mutex> lock(id_mappings_mutex_);
            msg.mappings.reserve(id_mappings_.size());

            for (const auto& pair : id_mappings_)
            {
                yolo_tracker_msgs::TrackedIDMapping mapping;
                mapping.tracked_id = pair.first;
                mapping.original_id = pair.second.original_id;
                mapping.is_active = (active_ids.count(pair.first) > 0);
                msg.mappings.push_back(mapping);
            }

            id_mapping_publisher_.publish(msg);
        }
        catch (const std::exception& e)
        {
            std::ostringstream oss;
            oss << "Exception in publishIdMappings: " << e.what();
            reportError(ErrorType::PUBLISH_FAILURE, oss.str(), "ERROR");
        }
    }
    
    void YoloTrackerBridge::publishTrackingResults(const std::vector<TrackedPoint>& tracked_points, 
                                                  const std_msgs::Header& header)
    {
        if (tracked_points.empty())
        {
            ROS_DEBUG("No tracked points to publish");
            return;
        }
        
        try
        {
            // Create TrackedAgentArray message with velocity information
            yolo_tracker_msgs::TrackedAgentArray tracking_msg;
            tracking_msg.header = header;
            tracking_msg.agents.reserve(tracked_points.size());
            
            for (const auto& tracked_point : tracked_points)
            {
                yolo_tracker_msgs::TrackedAgent agent;
                
                // Convert track_id_t to string
                agent.id = std::to_string(tracked_point.track_id.m_val);
                agent.class_name = "person";  // Fixed class name since only tracking persons
                agent.score = tracked_point.confidence;
                
                // Use 3D position if available, otherwise use 2D
                agent.position = tracked_point.position_3d;
                
                // Add velocity information (key enhancement)
                agent.velocity.x = tracked_point.velocity.x;
                agent.velocity.y = tracked_point.velocity.y;
                agent.velocity.z = tracked_point.velocity.z;
                
                // Additional tracking metadata
                agent.is_static = tracked_point.is_static;
                agent.track_length = tracked_point.track_length;
                agent.last_seen = tracked_point.last_seen;
                
                tracking_msg.agents.push_back(agent);
            }
            
            tracker_publisher_.publish(tracking_msg);
            
            // Update statistics
            {
                std::lock_guard<std::mutex> lock(error_stats_mutex_);
                error_stats_.total_tracks_published += tracked_points.size();
            }
            
            ROS_DEBUG("Published tracking results: %zu tracked agents with velocity information", 
                     tracked_points.size());
        }
        catch (const std::exception& e)
        {
            std::ostringstream oss;
            oss << "Exception in publishTrackingResults: " << e.what();
            reportError(ErrorType::PUBLISH_FAILURE, oss.str(), "ERROR");
        }
    }
    
    void YoloTrackerBridge::publishVisualizationMarkers(const std::vector<TrackedPoint>& tracked_points,
                                                       const std_msgs::Header& header)
    {
        try
        {
            visualization_msgs::MarkerArray marker_array;
            marker_array.markers.reserve(tracked_points.size() * 2);  // Position + velocity arrow
            
            int marker_id = 0;
        
            for (const auto& tracked_point : tracked_points)
            {
                // Position marker (sphere)
                visualization_msgs::Marker position_marker;
            position_marker.header = header;
            position_marker.ns = "tracked_positions";
            position_marker.id = marker_id++;
            position_marker.type = visualization_msgs::Marker::SPHERE;
            position_marker.action = visualization_msgs::Marker::ADD;
            
            position_marker.pose.position = tracked_point.position_2d;
            position_marker.pose.orientation.w = 1.0;
            
            // Marker size
            position_marker.scale.x = 0.3;
            position_marker.scale.y = 0.3;
            position_marker.scale.z = 0.3;
            
            // Color based on movement state (simplified for person tracking)
            std_msgs::ColorRGBA color;
            color.a = 0.8;  // Alpha
            
            if (tracked_point.is_static)
            {
                // Static persons - blue
                color.r = 0.0; color.g = 0.0; color.b = 1.0;
            }
            else
            {
                // Moving persons - red
                color.r = 1.0; color.g = 0.0; color.b = 0.0;
            }
            
            position_marker.color = color;
            position_marker.lifetime = ros::Duration(1.0);  // 1 second lifetime
            
            marker_array.markers.push_back(position_marker);
            
            // Velocity arrow
            float velocity_magnitude = std::sqrt(tracked_point.velocity.x * tracked_point.velocity.x + 
                                               tracked_point.velocity.y * tracked_point.velocity.y);
            
            if (velocity_magnitude > 0.1f)  // Only show velocity if significant
            {
                visualization_msgs::Marker velocity_marker;
                velocity_marker.header = header;
                velocity_marker.ns = "tracked_velocities";
                velocity_marker.id = marker_id++;
                velocity_marker.type = visualization_msgs::Marker::ARROW;
                velocity_marker.action = visualization_msgs::Marker::ADD;
                
                // Start point
                velocity_marker.points.resize(2);
                velocity_marker.points[0] = tracked_point.position_2d;
                
                // End point (scaled velocity)
                geometry_msgs::Point end_point = tracked_point.position_2d;
                float scale = 0.5f;  // Scale factor for visualization
                end_point.x += tracked_point.velocity.x * scale;
                end_point.y += tracked_point.velocity.y * scale;
                velocity_marker.points[1] = end_point;
                
                // Arrow appearance
                velocity_marker.scale.x = 0.1;  // Shaft diameter
                velocity_marker.scale.y = 0.15; // Head diameter
                velocity_marker.scale.z = 0.0;  // Not used for arrow
                
                // Arrow color (lighter version of position color)
                std_msgs::ColorRGBA arrow_color = color;
                arrow_color.a = 0.6;
                velocity_marker.color = arrow_color;
                velocity_marker.lifetime = ros::Duration(1.0);
                
                marker_array.markers.push_back(velocity_marker);
            }
            
            // Track ID text
            visualization_msgs::Marker text_marker;
            text_marker.header = header;
            text_marker.ns = "track_ids";
            text_marker.id = marker_id++;
            text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            text_marker.action = visualization_msgs::Marker::ADD;
            
            text_marker.pose.position = tracked_point.position_2d;
            text_marker.pose.position.z += 0.5;  // Offset text above position
            text_marker.pose.orientation.w = 1.0;
            
            text_marker.scale.z = 0.3;  // Text size
            
            text_marker.color.r = 1.0;
            text_marker.color.g = 1.0;
            text_marker.color.b = 1.0;
            text_marker.color.a = 1.0;
            
            text_marker.text = "ID:" + std::to_string(tracked_point.track_id.m_val) + 
                              "\nPerson" +
                              "\nL:" + std::to_string(tracked_point.track_length);
            
            text_marker.lifetime = ros::Duration(1.0);
            
                marker_array.markers.push_back(text_marker);
            }
        
            // Publish visualization
            visualization_publisher_.publish(marker_array);
            
            ROS_DEBUG("Published %zu visualization markers for %zu tracked objects",
                     marker_array.markers.size(), tracked_points.size());
        }
        catch (const std::exception& e)
        {
            std::ostringstream oss;
            oss << "Exception in publishVisualizationMarkers: " << e.what();
            reportError(ErrorType::PUBLISH_FAILURE, oss.str(), "WARN");
        }
    }
    
    void YoloTrackerBridge::reportError(ErrorType error_type, const std::string& message, 
                                       const std::string& severity)
    {
        std::lock_guard<std::mutex> lock(error_stats_mutex_);
        
        // Update error statistics
        error_stats_.error_counts[error_type]++;
        error_stats_.last_error_type = error_type;
        error_stats_.last_error_message = message;
        error_stats_.last_error_time = ros::Time::now();
        
        // Log to ROS console
        std::string error_type_str = errorTypeToString(error_type);
        std::string full_message = "[" + error_type_str + "] " + message;
        
        if (severity == "ERROR")
        {
            ROS_ERROR("%s", full_message.c_str());
        }
        else if (severity == "WARN")
        {
            ROS_WARN("%s", full_message.c_str());
        }
        else if (severity == "INFO")
        {
            ROS_INFO("%s", full_message.c_str());
        }
        else
        {
            ROS_DEBUG("%s", full_message.c_str());
        }
        
        // Publish error log message
        if (enable_diagnostics_ && error_log_publisher_)
        {
            std_msgs::String error_msg;
            std::ostringstream time_oss;
            time_oss << std::fixed << std::setprecision(3) << ros::Time::now().toSec();
            error_msg.data = time_oss.str() + " [" + severity + "] " + full_message;
            error_log_publisher_.publish(error_msg);
        }
    }
    
    void YoloTrackerBridge::publishDiagnostics()
    {
        if (!enable_diagnostics_ || !diagnostics_publisher_)
        {
            return;
        }
        
        std::lock_guard<std::mutex> lock(error_stats_mutex_);
        
        diagnostic_msgs::DiagnosticArray diag_array;
        diag_array.header.stamp = ros::Time::now();
        
        diagnostic_msgs::DiagnosticStatus diag_status;
        diag_status.name = "yolo_tracker_bridge";
        diag_status.hardware_id = "tracker_node";
        
        // Determine overall status
        if (!initialized_ || !tracker_initialized_)
        {
            diag_status.level = diagnostic_msgs::DiagnosticStatus::ERROR;
            diag_status.message = "Bridge or tracker not initialized";
        }
        else if (error_stats_.total_callbacks_failed > error_stats_.total_callbacks_processed * 0.1)
        {
            diag_status.level = diagnostic_msgs::DiagnosticStatus::ERROR;
            diag_status.message = "High callback failure rate detected";
        }
        else if (error_stats_.total_tf_failures > error_stats_.total_detections_received * 0.2)
        {
            diag_status.level = diagnostic_msgs::DiagnosticStatus::WARN;
            diag_status.message = "High TF transformation failure rate";
        }
        else if (error_stats_.avg_processing_time_ms > performance_metrics_.processing_time_threshold_ms)
        {
            diag_status.level = diagnostic_msgs::DiagnosticStatus::WARN;
            diag_status.message = "Processing time above threshold";
        }
        else
        {
            diag_status.level = diagnostic_msgs::DiagnosticStatus::OK;
            diag_status.message = "Operating normally";
        }
        
        // Add detailed key-value pairs
        diagnostic_msgs::KeyValue kv;
        
        kv.key = "callbacks_received";
        kv.value = std::to_string(error_stats_.total_callbacks_received);
        diag_status.values.push_back(kv);
        
        kv.key = "callbacks_processed";
        kv.value = std::to_string(error_stats_.total_callbacks_processed);
        diag_status.values.push_back(kv);
        
        kv.key = "callbacks_failed";
        kv.value = std::to_string(error_stats_.total_callbacks_failed);
        diag_status.values.push_back(kv);
        
        kv.key = "detections_received";
        kv.value = std::to_string(error_stats_.total_detections_received);
        diag_status.values.push_back(kv);
        
        kv.key = "detections_processed";
        kv.value = std::to_string(error_stats_.total_detections_processed);
        diag_status.values.push_back(kv);
        
        kv.key = "detections_filtered";
        kv.value = std::to_string(error_stats_.total_detections_filtered);
        diag_status.values.push_back(kv);
        
        kv.key = "tf_failures";
        kv.value = std::to_string(error_stats_.total_tf_failures);
        diag_status.values.push_back(kv);
        
        kv.key = "tracker_updates";
        kv.value = std::to_string(error_stats_.total_tracker_updates);
        diag_status.values.push_back(kv);
        
        kv.key = "tracker_failures";
        kv.value = std::to_string(error_stats_.total_tracker_failures);
        diag_status.values.push_back(kv);
        
        kv.key = "tracks_published";
        kv.value = std::to_string(error_stats_.total_tracks_published);
        diag_status.values.push_back(kv);
        
        kv.key = "avg_processing_time_ms";
        kv.value = std::to_string(error_stats_.avg_processing_time_ms);
        diag_status.values.push_back(kv);
        
        kv.key = "max_processing_time_ms";
        kv.value = std::to_string(error_stats_.max_processing_time_ms);
        diag_status.values.push_back(kv);
        
        kv.key = "min_processing_time_ms";
        kv.value = std::to_string(error_stats_.min_processing_time_ms);
        diag_status.values.push_back(kv);
        
        kv.key = "frame_count";
        kv.value = std::to_string(frame_count_);
        diag_status.values.push_back(kv);
        
        if (error_stats_.last_error_type != ErrorType::NONE)
        {
            kv.key = "last_error_type";
            kv.value = errorTypeToString(error_stats_.last_error_type);
            diag_status.values.push_back(kv);
            
            kv.key = "last_error_message";
            kv.value = error_stats_.last_error_message;
            diag_status.values.push_back(kv);
            
            kv.key = "last_error_time";
            kv.value = std::to_string(error_stats_.last_error_time.toSec());
            diag_status.values.push_back(kv);
        }
        
        // Add error counts for each type
        for (const auto& error_pair : error_stats_.error_counts)
        {
            kv.key = "error_" + errorTypeToString(error_pair.first);
            kv.value = std::to_string(error_pair.second);
            diag_status.values.push_back(kv);
        }
        
        diag_array.status.push_back(diag_status);
        diagnostics_publisher_.publish(diag_array);
    }
    
    void YoloTrackerBridge::checkPerformanceMetrics(double processing_time_ms, double fps)
    {
        // Check processing time
        if (processing_time_ms > performance_metrics_.processing_time_threshold_ms)
        {
            std::ostringstream oss;
            oss << "Processing time (" << processing_time_ms << " ms) exceeds threshold ("
                << performance_metrics_.processing_time_threshold_ms << " ms)";
            reportError(ErrorType::PERFORMANCE_WARNING, oss.str(), "WARN");
        }
        
        // Check FPS
        if (fps > 0 && fps < performance_metrics_.fps_threshold)
        {
            std::ostringstream oss;
            oss << "FPS (" << fps << ") below threshold (" 
                << performance_metrics_.fps_threshold << ")";
            reportError(ErrorType::PERFORMANCE_WARNING, oss.str(), "WARN");
        }
    }
    
    void YoloTrackerBridge::printErrorStatistics()
    {
        std::lock_guard<std::mutex> lock(error_stats_mutex_);
        
        ROS_INFO("========== YoloTrackerBridge Error Statistics ==========");
        ROS_INFO("Callbacks:");
        ROS_INFO("  - Total received: %zu", error_stats_.total_callbacks_received);
        ROS_INFO("  - Successfully processed: %zu", error_stats_.total_callbacks_processed);
        ROS_INFO("  - Failed: %zu", error_stats_.total_callbacks_failed);
        
        if (error_stats_.total_callbacks_received > 0)
        {
            double success_rate = 100.0 * error_stats_.total_callbacks_processed / 
                                 error_stats_.total_callbacks_received;
            ROS_INFO("  - Success rate: %.2f%%", success_rate);
        }
        
        ROS_INFO("Detections:");
        ROS_INFO("  - Total received: %zu", error_stats_.total_detections_received);
        ROS_INFO("  - Successfully processed: %zu", error_stats_.total_detections_processed);
        ROS_INFO("  - Filtered (low confidence): %zu", error_stats_.total_detections_filtered);
        ROS_INFO("  - TF transformation failures: %zu", error_stats_.total_tf_failures);
        
        if (error_stats_.total_detections_received > 0)
        {
            double process_rate = 100.0 * error_stats_.total_detections_processed / 
                                 error_stats_.total_detections_received;
            ROS_INFO("  - Process rate: %.2f%%", process_rate);
        }
        
        ROS_INFO("Tracker:");
        ROS_INFO("  - Total updates: %zu", error_stats_.total_tracker_updates);
        ROS_INFO("  - Failed updates: %zu", error_stats_.total_tracker_failures);
        ROS_INFO("  - Total tracks published: %zu", error_stats_.total_tracks_published);
        
        if (error_stats_.total_tracker_updates > 0)
        {
            double tracker_success_rate = 100.0 * (error_stats_.total_tracker_updates - 
                                          error_stats_.total_tracker_failures) / 
                                          error_stats_.total_tracker_updates;
            ROS_INFO("  - Tracker success rate: %.2f%%", tracker_success_rate);
        }
        
        ROS_INFO("Performance:");
        ROS_INFO("  - Average processing time: %.3f ms", error_stats_.avg_processing_time_ms);
        ROS_INFO("  - Min processing time: %.3f ms", error_stats_.min_processing_time_ms);
        ROS_INFO("  - Max processing time: %.3f ms", error_stats_.max_processing_time_ms);
        
        if (!error_stats_.error_counts.empty())
        {
            ROS_INFO("Error Counts by Type:");
            for (const auto& error_pair : error_stats_.error_counts)
            {
                ROS_INFO("  - %s: %zu", errorTypeToString(error_pair.first).c_str(), 
                        error_pair.second);
            }
        }
        
        if (error_stats_.last_error_type != ErrorType::NONE)
        {
            ROS_INFO("Last Error:");
            ROS_INFO("  - Type: %s", errorTypeToString(error_stats_.last_error_type).c_str());
            ROS_INFO("  - Message: %s", error_stats_.last_error_message.c_str());
            ROS_INFO("  - Time: %.3f", error_stats_.last_error_time.toSec());
        }
        
        ROS_INFO("=======================================================");
    }
    
    void YoloTrackerBridge::diagnosticsTimerCallback(const ros::TimerEvent& event)
    {
        publishDiagnostics();
    }
    
    std::string YoloTrackerBridge::errorTypeToString(ErrorType type) const
    {
        switch (type)
        {
            case ErrorType::NONE:
                return "NONE";
            case ErrorType::INITIALIZATION_FAILURE:
                return "INITIALIZATION_FAILURE";
            case ErrorType::TRACKER_INITIALIZATION_FAILURE:
                return "TRACKER_INITIALIZATION_FAILURE";
            case ErrorType::TF_TRANSFORM_FAILURE:
                return "TF_TRANSFORM_FAILURE";
            case ErrorType::TRACKER_UPDATE_FAILURE:
                return "TRACKER_UPDATE_FAILURE";
            case ErrorType::PUBLISH_FAILURE:
                return "PUBLISH_FAILURE";
            case ErrorType::LOW_CONFIDENCE_DETECTION:
                return "LOW_CONFIDENCE_DETECTION";
            case ErrorType::INVALID_INPUT_DATA:
                return "INVALID_INPUT_DATA";
            case ErrorType::PERFORMANCE_WARNING:
                return "PERFORMANCE_WARNING";
            case ErrorType::CALLBACK_EXCEPTION:
                return "CALLBACK_EXCEPTION";
            case ErrorType::TRACKER_EXCEPTION:
                return "TRACKER_EXCEPTION";
            default:
                return "UNKNOWN";
        }
    }
}
