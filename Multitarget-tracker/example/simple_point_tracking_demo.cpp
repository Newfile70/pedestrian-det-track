/**
 * Simple Point Tracking Demo
 * 
 * This is a standalone demonstration of the point tracking concepts
 * without requiring the full Multitarget-tracker build.
 * 
 * It shows how the new point tracking interface would work.
 */

#include <iostream>
#include <vector>
#include <opencv2/opencv.hpp>

// Simulate the basic types from defines.h
typedef float track_t;
typedef cv::Point_<track_t> Point_t;
typedef int objtype_t;
constexpr objtype_t bad_type = -1;

// Simulate the enhanced CRegion class
class CRegion_Enhanced
{
public:
    CRegion_Enhanced() = default;
    
    // Original constructors (simplified)
    CRegion_Enhanced(const cv::Rect& rect) : m_brect(rect), m_type(bad_type), m_confidence(-1)
    {
        m_rrect = cv::RotatedRect(cv::Point2f(rect.x + rect.width/2, rect.y + rect.height/2),
                                 cv::Size2f(rect.width, rect.height), 0.0f);
    }
    
    // NEW: Point coordinate constructors
    CRegion_Enhanced(const Point_t& center, objtype_t type = bad_type, 
                    float confidence = 1.0f, float size = 1.0f)
        : m_type(type), m_confidence(confidence)
    {
        // Create minimal bounding rectangle centered at the point
        m_brect = cv::Rect(static_cast<int>(center.x - size/2), 
                          static_cast<int>(center.y - size/2), 
                          static_cast<int>(size), 
                          static_cast<int>(size));
        
        // Create rotated rectangle
        m_rrect = cv::RotatedRect(center, cv::Size2f(size, size), 0.0f);
        
        // Ensure minimum size
        if (m_rrect.size.width < 1)
            m_rrect.size.width = 1;
        if (m_rrect.size.height < 1)
            m_rrect.size.height = 1;
    }
    
    // NEW: Separate x, y constructor
    CRegion_Enhanced(track_t x, track_t y, objtype_t type = bad_type, 
                    float confidence = 1.0f, float size = 1.0f)
        : CRegion_Enhanced(Point_t(x, y), type, confidence, size)
    {
    }
    
    // Member variables
    objtype_t m_type = bad_type;
    cv::RotatedRect m_rrect;
    cv::Rect m_brect;
    track_t m_confidence = -1;
};

typedef std::vector<CRegion_Enhanced> regions_enhanced_t;
typedef std::vector<Point_t> points_t;

// NEW: Convenience function to convert points to regions
regions_enhanced_t PointsToRegions(const points_t& points, objtype_t type = bad_type, 
                                  float confidence = 1.0f, float size = 1.0f)
{
    regions_enhanced_t regions;
    regions.reserve(points.size());
    for (const auto& point : points)
    {
        regions.emplace_back(point, type, confidence, size);
    }
    return regions;
}

// Simulate a simple tracker interface
class SimplePointTracker
{
private:
    struct Track
    {
        size_t id;
        Point_t position;
        Point_t velocity;
        int age;
        
        Track(size_t id, Point_t pos) : id(id), position(pos), velocity(0, 0), age(0) {}
    };
    
    std::vector<Track> m_tracks;
    size_t m_nextId = 1;
    float m_maxDistance = 50.0f; // Maximum distance for association
    
public:
    // NEW: Direct point tracking interface
    void UpdateWithPoints(const points_t& points)
    {
        std::cout << "Updating tracker with " << points.size() << " points" << std::endl;
        
        // Simple nearest neighbor association
        std::vector<Track> newTracks;
        std::vector<bool> pointUsed(points.size(), false);
        
        // Try to associate existing tracks
        for (auto& track : m_tracks)
        {
            int bestPoint = -1;
            float bestDistance = m_maxDistance;
            
            for (size_t i = 0; i < points.size(); ++i)
            {
                if (pointUsed[i]) continue;
                
                float distance = cv::norm(points[i] - track.position);
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    bestPoint = static_cast<int>(i);
                }
            }
            
            if (bestPoint >= 0)
            {
                // Update existing track
                Point_t newPos = points[bestPoint];
                track.velocity = newPos - track.position;
                track.position = newPos;
                track.age++;
                newTracks.push_back(track);
                pointUsed[bestPoint] = true;
                
                std::cout << "  Updated track " << track.id 
                          << " at (" << track.position.x << ", " << track.position.y << ")" << std::endl;
            }
        }
        
        // Create new tracks for unassociated points
        for (size_t i = 0; i < points.size(); ++i)
        {
            if (!pointUsed[i])
            {
                Track newTrack(m_nextId++, points[i]);
                newTracks.push_back(newTrack);
                
                std::cout << "  Created new track " << newTrack.id 
                          << " at (" << newTrack.position.x << ", " << newTrack.position.y << ")" << std::endl;
            }
        }
        
        m_tracks = newTracks;
    }
    
    // NEW: Get track points
    void GetTrackPoints(points_t& points, std::vector<size_t>& trackIds) const
    {
        points.clear();
        trackIds.clear();
        points.reserve(m_tracks.size());
        trackIds.reserve(m_tracks.size());
        
        for (const auto& track : m_tracks)
        {
            points.push_back(track.position);
            trackIds.push_back(track.id);
        }
    }
    
    size_t GetTracksCount() const { return m_tracks.size(); }
};

int main()
{
    std::cout << "=== Simple Point Tracking Demo ===" << std::endl;
    
    // Example 1: Test point-based CRegion constructors
    std::cout << "\n1. Testing CRegion point constructors:" << std::endl;
    
    // Create regions from points using different methods
    CRegion_Enhanced region1(Point_t(100.5f, 150.2f), 0, 0.9f, 2.0f);
    CRegion_Enhanced region2(200.8f, 250.1f, 1, 0.8f, 1.5f);
    
    std::cout << "Region 1: center=(" << region1.m_rrect.center.x << ", " << region1.m_rrect.center.y 
              << "), brect=(" << region1.m_brect.x << ", " << region1.m_brect.y 
              << ", " << region1.m_brect.width << ", " << region1.m_brect.height << ")" << std::endl;
    
    std::cout << "Region 2: center=(" << region2.m_rrect.center.x << ", " << region2.m_rrect.center.y 
              << "), brect=(" << region2.m_brect.x << ", " << region2.m_brect.y 
              << ", " << region2.m_brect.width << ", " << region2.m_brect.height << ")" << std::endl;
    
    // Example 2: Test PointsToRegions function
    std::cout << "\n2. Testing PointsToRegions function:" << std::endl;
    
    points_t points = {
        Point_t(10.5f, 20.3f),
        Point_t(15.8f, 25.1f),
        Point_t(30.2f, 40.7f)
    };
    
    auto regions = PointsToRegions(points, 2, 0.95f, 1.0f);
    std::cout << "Converted " << points.size() << " points to " << regions.size() << " regions:" << std::endl;
    
    for (size_t i = 0; i < regions.size(); ++i)
    {
        const auto& region = regions[i];
        std::cout << "  Region " << i << ": center=(" << region.m_rrect.center.x 
                  << ", " << region.m_rrect.center.y << "), type=" << region.m_type 
                  << ", confidence=" << region.m_confidence << std::endl;
    }
    
    // Example 3: Test direct point tracking
    std::cout << "\n3. Testing direct point tracking:" << std::endl;
    
    SimplePointTracker tracker;
    
    // Simulate tracking over multiple frames
    std::vector<points_t> frameData = {
        {{100, 100}, {200, 200}},           // Frame 1
        {{105, 102}, {198, 205}},           // Frame 2 - slight movement
        {{110, 104}, {196, 210}, {50, 50}}, // Frame 3 - new object appears
        {{115, 106}, {194, 215}, {55, 52}}  // Frame 4 - all objects move
    };
    
    for (size_t frameIdx = 0; frameIdx < frameData.size(); ++frameIdx)
    {
        std::cout << "\nFrame " << (frameIdx + 1) << ":" << std::endl;
        tracker.UpdateWithPoints(frameData[frameIdx]);
        
        points_t trackedPoints;
        std::vector<size_t> trackIds;
        tracker.GetTrackPoints(trackedPoints, trackIds);
        
        std::cout << "Active tracks: " << tracker.GetTracksCount() << std::endl;
        for (size_t i = 0; i < trackedPoints.size(); ++i)
        {
            std::cout << "  Track " << trackIds[i] << ": (" 
                      << trackedPoints[i].x << ", " << trackedPoints[i].y << ")" << std::endl;
        }
    }
    
    // Example 4: Real-world coordinate simulation
    std::cout << "\n4. Real-world coordinate simulation:" << std::endl;
    
    SimplePointTracker worldTracker;
    
    // Simulate GPS coordinates or other real-world measurements
    std::vector<points_t> worldData = {
        {{37.7749f, -122.4194f}, {37.7849f, -122.4094f}},  // GPS coordinates
        {{37.7751f, -122.4192f}, {37.7847f, -122.4096f}},  // Slight movement
        {{37.7753f, -122.4190f}, {37.7845f, -122.4098f}}   // Continued movement
    };
    
    for (size_t step = 0; step < worldData.size(); ++step)
    {
        std::cout << "\nTime step " << (step + 1) << ":" << std::endl;
        worldTracker.UpdateWithPoints(worldData[step]);
        
        points_t worldPoints;
        std::vector<size_t> worldIds;
        worldTracker.GetTrackPoints(worldPoints, worldIds);
        
        for (size_t i = 0; i < worldPoints.size(); ++i)
        {
            std::cout << "  Object " << worldIds[i] << " at GPS: (" 
                      << std::fixed << std::setprecision(4)
                      << worldPoints[i].x << ", " << worldPoints[i].y << ")" << std::endl;
        }
    }
    
    std::cout << "\n=== Demo completed successfully! ===" << std::endl;
    std::cout << "\nThis demonstrates how the enhanced Multitarget-tracker" << std::endl;
    std::cout << "can be used for direct 2D point tracking in real-world coordinates." << std::endl;
    
    return 0;
}



