#ifndef YOLO_TRACKER_BRIDGE_H
#define YOLO_TRACKER_BRIDGE_H

#include <ros/ros.h>
#include <std_msgs/Header.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Point.h>
#include <sensor_msgs/Image.h>
#include <yolo_msgs/DetectionArray.h>
#include <yolo_msgs/Detection.h>
#include <yolo_msgs/BoundingBox2D.h>
#include <yolo_msgs/TrackedObjectArray.h>
#include <yolo_tracker_msgs/TrackedAgentArray.h>
#include <yolo_tracker_msgs/TrackedIDMappingArray.h>
#include <geometry_msgs/PointStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <tf/transform_listener.h>
#include <map>
#include <set>
#include <mutex>

// Multitarget-tracker includes  
#include "Tracker/Ctracker.h"
#include "Tracker/TrackerSettings.h"
#include "common/defines.h"

namespace yolo_tracker_bridge
{
    /**
     * @brief Error types for detailed error reporting
     */
    enum class ErrorType
    {
        NONE = 0,
        INITIALIZATION_FAILURE,
        TRACKER_INITIALIZATION_FAILURE,
        TF_TRANSFORM_FAILURE,
        TRACKER_UPDATE_FAILURE,
        PUBLISH_FAILURE,
        LOW_CONFIDENCE_DETECTION,
        INVALID_INPUT_DATA,
        PERFORMANCE_WARNING,
        CALLBACK_EXCEPTION,
        TRACKER_EXCEPTION
    };

    /**
     * @brief Error statistics structure
     */
    struct ErrorStatistics
    {
        std::map<ErrorType, size_t> error_counts;
        size_t total_callbacks_received;
        size_t total_callbacks_processed;
        size_t total_callbacks_failed;
        size_t total_detections_received;
        size_t total_detections_processed;
        size_t total_detections_filtered;
        size_t total_tf_failures;
        size_t total_tracker_updates;
        size_t total_tracker_failures;
        size_t total_tracks_published;
        
        double avg_processing_time_ms;
        double max_processing_time_ms;
        double min_processing_time_ms;
        
        ros::Time last_error_time;
        std::string last_error_message;
        ErrorType last_error_type;
        
        ErrorStatistics() 
            : total_callbacks_received(0)
            , total_callbacks_processed(0)
            , total_callbacks_failed(0)
            , total_detections_received(0)
            , total_detections_processed(0)
            , total_detections_filtered(0)
            , total_tf_failures(0)
            , total_tracker_updates(0)
            , total_tracker_failures(0)
            , total_tracks_published(0)
            , avg_processing_time_ms(0.0)
            , max_processing_time_ms(0.0)
            , min_processing_time_ms(std::numeric_limits<double>::max())
            , last_error_type(ErrorType::NONE)
        {}
    };
    
    /**
     * @brief Performance metrics structure
     */
    struct PerformanceMetrics
    {
        double processing_time_threshold_ms;      // Warning threshold
        double fps_threshold;                      // Minimum acceptable FPS
        size_t max_detection_age_frames;          // Maximum acceptable detection age
        
        PerformanceMetrics()
            : processing_time_threshold_ms(100.0)  // 100ms warning threshold
            , fps_threshold(5.0)                    // Minimum 5 FPS
            , max_detection_age_frames(30)          // 3 seconds at 10 FPS
        {}
    };
    /**
     * @brief Data structure for processed objects after coordinate transformation
     */
    struct ProcessedObject
    {
        std::string id;
        std::string class_name;
        float score;
        geometry_msgs::Point point_3d_base_link;  // 3D position in target frame
        geometry_msgs::Point point_2d_ground;     // 2D projection on ground plane
    };

    /**
     * @brief Data structure for tracking results (optimized for person tracking)
     */
    struct TrackedPoint
    {
        track_id_t track_id;                      // Unique tracking ID
        geometry_msgs::Point position_3d;         // Original 3D position
        geometry_msgs::Point position_2d;         // Tracked 2D ground position
        geometry_msgs::Point velocity;            // Estimated velocity
        float confidence;                         // Tracking confidence
        bool is_static;                          // Static object flag
        int track_length;                        // Tracking history length
        ros::Time last_seen;                     // Last detection timestamp
    };

    /**
     * @brief Bridge class to connect YOLO detection results with tracking system
     * 
     * This class subscribes to YOLO detection results and converts them into
     * a format suitable for the Multitarget-tracker system.
     */
    class YoloTrackerBridge
    {
    public:
        /**
         * @brief Constructor
         * @param nh ROS NodeHandle
         */
        explicit YoloTrackerBridge(ros::NodeHandle& nh);
        
        /**
         * @brief Destructor
         */
        ~YoloTrackerBridge();
        
        /**
         * @brief Initialize the bridge
         * @return true if initialization successful, false otherwise
         */
        bool initialize();
        
    private:
        /**
         * @brief Callback for tracked object results
         * @param msg Tracked object array message with 3D positions
         */
        void trackedObjectsCallback(const yolo_msgs::TrackedObjectArray::ConstPtr& msg);
        
        /**
         * @brief Initialize the multitarget tracker with optimized settings for point tracking
         * @return true if initialization successful, false otherwise
         */
        bool initializeTracker();
        
        /**
         * @brief Process detections and update tracker
         * @param processed_objects Vector of processed objects
         * @param timestamp Current message timestamp
         * @return Number of successfully tracked objects
         */
        size_t updateTracker(const std::vector<ProcessedObject>& processed_objects, 
                           const ros::Time& timestamp);
        
        /**
         * @brief Publish tracking results
         * @param tracked_points Vector of tracked points to publish
         * @param header Original message header for timestamp and frame info
         */
        void publishTrackingResults(const std::vector<TrackedPoint>& tracked_points, 
                                  const std_msgs::Header& header);
        
        /**
         * @brief Publish visualization markers for RViz
         * @param tracked_points Vector of tracked points
         * @param header Message header
         */
        void publishVisualizationMarkers(const std::vector<TrackedPoint>& tracked_points,
                                       const std_msgs::Header& header);
        
        /**
         * @brief Publish ID mappings for tracked objects
         * @param active_ids Set of currently active tracking IDs
         * @param header Message header
         */
        void publishIdMappings(const std::set<size_t>& active_ids, const std_msgs::Header& header);
        
        /**
         * @brief Report an error with detailed information
         * @param error_type Type of error
         * @param message Detailed error message
         * @param severity Error severity (ERROR, WARN, INFO)
         */
        void reportError(ErrorType error_type, const std::string& message, 
                        const std::string& severity = "ERROR");
        
        /**
         * @brief Publish diagnostic information
         */
        void publishDiagnostics();
        
        /**
         * @brief Check performance metrics and report warnings
         * @param processing_time_ms Current processing time in milliseconds
         * @param fps Current frame rate
         */
        void checkPerformanceMetrics(double processing_time_ms, double fps);
        
        /**
         * @brief Print error statistics summary
         */
        void printErrorStatistics();
        
        /**
         * @brief Timer callback for periodic diagnostics
         */
        void diagnosticsTimerCallback(const ros::TimerEvent& event);
        
        /**
         * @brief Convert ErrorType to string for logging
         */
        std::string errorTypeToString(ErrorType type) const;

        
        // ROS components
        ros::NodeHandle nh_;
        ros::Subscriber tracked_objects_subscriber_;
        ros::Publisher tracker_publisher_;         // Publishes yolo_tracker_msgs::TrackedAgentArray
        ros::Publisher visualization_publisher_;
        ros::Publisher diagnostics_publisher_;     // Publishes diagnostic_msgs::DiagnosticArray
        ros::Publisher error_log_publisher_;       // Publishes std_msgs::String for error logs
        ros::Publisher id_mapping_publisher_;      // Publishes yolo_tracker_msgs::TrackedIDMappingArray
        ros::Timer diagnostics_timer_;             // Timer for periodic diagnostics
        
        // Parameters
        double confidence_threshold_;
        std::string tracked_objects_topic_;
        std::string output_topic_;
        std::string visualization_topic_;
        std::string id_mapping_topic_;
        std::string target_frame_;
        
        // Tracker configuration parameters
        float tracker_dt_;                         // Time step for Kalman filter
        float tracker_dist_threshold_;             // Distance threshold for association
        float tracker_accel_noise_mag_;           // Acceleration noise magnitude
        int tracker_max_skipped_frames_;          // Maximum frames to keep lost tracks
        int tracker_max_trace_length_;            // Maximum trajectory history length
        bool tracker_use_acceleration_;           // Use acceleration model (usually false for ground objects)
        
        // State
        bool initialized_;
        bool tracker_initialized_;
        ros::Time last_update_time_;
        size_t frame_count_;
        
        // ID 映射状态
        struct IdMappingInfo {
            std::string original_id;
            ros::Time last_seen;
        };
        std::map<size_t, IdMappingInfo> id_mappings_;
        std::mutex id_mappings_mutex_;
        
        // Multitarget-tracker components
        std::unique_ptr<BaseTracker> tracker_;
        TrackerSettings tracker_settings_;
        cv::UMat dummy_frame_;                    // UMat frame for tracker (GPU optimized)
        
        // TF listener for coordinate transformations
        std::unique_ptr<tf::TransformListener> tf_listener_;
        
        // Error reporting and diagnostics
        ErrorStatistics error_stats_;
        PerformanceMetrics performance_metrics_;
        std::mutex error_stats_mutex_;             // Thread-safe access to error statistics
        bool enable_diagnostics_;                  // Enable/disable diagnostic publishing
        double diagnostics_publish_rate_;          // Diagnostics publishing rate (Hz)
    };
}

#endif // YOLO_TRACKER_BRIDGE_H

