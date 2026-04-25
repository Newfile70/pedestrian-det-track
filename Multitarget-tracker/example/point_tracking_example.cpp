#include <iostream>
#include <vector>
#include <opencv2/opencv.hpp>

// Include the Multitarget-tracker headers
#include "common/defines.h"
#include "Tracker/Ctracker.h"
#include "Tracker/TrackerSettings.h"

int main()
{
    std::cout << "Point Tracking Example using Multitarget-tracker" << std::endl;
    
    // Create a dummy frame for demonstration
    cv::Mat frame = cv::Mat::zeros(480, 640, CV_8UC3);
    
    // Configure tracker settings for point tracking
    TrackerSettings tracker_settings;
    
    // Key setting: Use FilterCenter for point tracking
    tracker_settings.m_filterGoal = tracking::FilterCenter;
    tracker_settings.m_kalmanType = tracking::KalmanLinear;
    tracker_settings.m_matchType = tracking::MatchHungrian;
    tracker_settings.SetDistance(tracking::DistCenters);  // Use center distance
    
    // Other important settings
    tracker_settings.m_useAcceleration = false;
    tracker_settings.m_dt = 0.033f;  // ~30 fps
    tracker_settings.m_accelNoiseMag = 0.1f;
    tracker_settings.m_distThres = 0.8f;
    tracker_settings.m_maximumAllowedSkippedFrames = 10;
    tracker_settings.m_maxTraceLength = 50;
    
    // Create the tracker
    auto tracker = BaseTracker::CreateTracker(tracker_settings);
    
    // Example 1: Using points_t and UpdateWithPoints
    std::cout << "\n=== Example 1: Direct point tracking ===" << std::endl;
    
    // Your 2D points from real-world coordinates
    points_t input_points = {
        Point_t(100.5f, 150.2f),
        Point_t(200.8f, 250.1f),
        Point_t(300.3f, 350.7f)
    };
    
    std::cout << "Input points: ";
    for (const auto& pt : input_points) {
        std::cout << "(" << pt.x << "," << pt.y << ") ";
    }
    std::cout << std::endl;
    
    // Update tracker with points directly
    tracker->UpdateWithPointsMat(input_points, frame, 30.0f);
    
    // Get tracking results as points
    points_t tracked_points;
    std::vector<track_id_t> track_ids;
    tracker->GetTrackPoints(tracked_points, &track_ids);
    
    std::cout << "Tracked points with IDs: ";
    for (size_t i = 0; i < tracked_points.size(); ++i) {
        std::cout << "ID" << track_ids[i].m_val << ":(" 
                  << tracked_points[i].x << "," << tracked_points[i].y << ") ";
    }
    std::cout << std::endl;
    
    // Example 2: Using CRegion constructors with points
    std::cout << "\n=== Example 2: Using CRegion point constructors ===" << std::endl;
    
    regions_t regions;
    
    // Method 2a: Using Point_t constructor
    regions.emplace_back(Point_t(120.5f, 160.2f), 0, 0.9f, 2.0f);
    
    // Method 2b: Using x,y constructor
    regions.emplace_back(220.8f, 260.1f, 1, 0.8f, 1.5f);
    
    // Method 2c: Using convenience function
    points_t more_points = {
        Point_t(320.3f, 360.7f),
        Point_t(420.1f, 460.4f)
    };
    auto converted_regions = PointsToRegions(more_points, 2, 0.95f, 1.0f);
    regions.insert(regions.end(), converted_regions.begin(), converted_regions.end());
    
    std::cout << "Created " << regions.size() << " regions from points" << std::endl;
    
    // Update tracker with regions
    tracker->UpdateMat(regions, frame, 30.0f);
    
    // Get all tracking objects
    auto tracks = tracker->GetTracksCopy();
    std::cout << "Total tracks: " << tracks.size() << std::endl;
    
    for (const auto& track : tracks) {
        std::cout << "Track ID " << track.m_ID.m_val 
                  << " at (" << track.m_rrect.center.x << "," << track.m_rrect.center.y << ")"
                  << " type: " << track.m_type
                  << " confidence: " << track.m_confidence << std::endl;
    }
    
    // Example 3: Simulate tracking over multiple frames
    std::cout << "\n=== Example 3: Multi-frame tracking simulation ===" << std::endl;
    
    // Simulate object movement
    std::vector<points_t> frame_points = {
        {{100, 100}, {200, 200}},  // Frame 1
        {{105, 102}, {198, 205}},  // Frame 2 - slight movement
        {{110, 104}, {196, 210}},  // Frame 3 - continued movement
        {{115, 106}, {194, 215}}   // Frame 4
    };
    
    for (size_t frame_idx = 0; frame_idx < frame_points.size(); ++frame_idx) {
        std::cout << "Frame " << (frame_idx + 1) << ": ";
        
        tracker->UpdateWithPointsMat(frame_points[frame_idx], frame, 30.0f);
        
        auto result = tracker->GetTrackPointsWithIDs();
        const auto& points = result.first;
        const auto& ids = result.second;
        
        for (size_t i = 0; i < points.size(); ++i) {
            std::cout << "ID" << ids[i].m_val << ":(" 
                      << points[i].x << "," << points[i].y << ") ";
        }
        std::cout << std::endl;
    }
    
    std::cout << "\nPoint tracking example completed successfully!" << std::endl;
    
    return 0;
}
