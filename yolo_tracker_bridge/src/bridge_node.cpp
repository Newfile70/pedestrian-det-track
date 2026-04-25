#include <ros/ros.h>
#include "yolo_tracker_bridge/yolo_tracker_bridge.h"

int main(int argc, char** argv)
{
    // Initialize ROS
    ros::init(argc, argv, "yolo_tracker_bridge_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("Starting YOLO Tracker Bridge Node");
    
    try
    {
        // Create bridge instance
        yolo_tracker_bridge::YoloTrackerBridge bridge(private_nh);
        
        // Initialize the bridge
        if (!bridge.initialize())
        {
            ROS_ERROR("Failed to initialize YOLO Tracker Bridge");
            return -1;
        }
        
        ROS_INFO("YOLO Tracker Bridge Node started successfully");
        ROS_INFO("Waiting for YOLO detections on input topic...");
        
        // Process callbacks
        ros::spin();
        
        ROS_INFO("YOLO Tracker Bridge Node shutting down");
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("Exception in YOLO Tracker Bridge Node: %s", e.what());
        return -1;
    }
    catch (...)
    {
        ROS_ERROR("Unknown exception in YOLO Tracker Bridge Node");
        return -1;
    }
    
    return 0;
}
