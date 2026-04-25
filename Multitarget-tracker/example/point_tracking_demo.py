#!/usr/bin/env python3
"""
Point Tracking Demo using Multitarget-tracker

This example demonstrates how to use the extended Multitarget-tracker
for tracking 2D points directly, which is useful for tracking objects
in real-world coordinate systems.
"""

import sys
import numpy as np
import cv2 as cv
import pymtracking as mt

print("Point Tracking Demo")
print("OpenCV Version: {}".format(cv.__version__))

def create_dummy_frame(width=640, height=480):
    """Create a dummy frame for demonstration"""
    return np.zeros((height, width, 3), dtype=np.uint8)

def setup_point_tracker():
    """Setup tracker configuration optimized for point tracking"""
    
    # Configure tracker settings for point tracking
    tracker_settings = mt.TrackerSettings()
    
    # Key setting: Use FilterCenter for point tracking
    tracker_settings.filterGoal = mt.MTracker.FilterCenter
    tracker_settings.kalmanType = mt.MTracker.KalmanLinear
    tracker_settings.matchType = mt.MTracker.MatchHungrian
    
    # Use center distance for point tracking
    tracker_settings.SetDistance(mt.MTracker.DistCenters)
    
    # Other important settings
    tracker_settings.useAcceleration = False
    tracker_settings.dt = 0.033  # ~30 fps
    tracker_settings.accelNoiseMag = 0.1
    tracker_settings.distThres = 0.8
    tracker_settings.maximumAllowedSkippedFrames = 10
    tracker_settings.maxTraceLength = 50
    
    return mt.MTracker(tracker_settings)

def example1_direct_point_tracking():
    """Example 1: Direct point tracking using UpdateWithPoints"""
    print("\n=== Example 1: Direct point tracking ===")
    
    tracker = setup_point_tracker()
    frame = create_dummy_frame()
    
    # Your 2D points from real-world coordinates
    points = [
        mt.Point2f(100.5, 150.2),
        mt.Point2f(200.8, 250.1), 
        mt.Point2f(300.3, 350.7)
    ]
    
    print(f"Input points: {[(p.x, p.y) for p in points]}")
    
    # Update tracker with points directly
    tracker.UpdateWithPoints(points, frame, 30.0)
    
    # Get tracking results as points with IDs
    tracked_points, track_ids = tracker.GetTrackPoints()
    
    print("Tracked points with IDs:")
    for i in range(len(tracked_points)):
        print(f"  ID{track_ids[i].m_val}: ({tracked_points[i].x:.1f}, {tracked_points[i].y:.1f})")

def example2_region_constructors():
    """Example 2: Using CRegion point constructors"""
    print("\n=== Example 2: Using CRegion point constructors ===")
    
    tracker = setup_point_tracker()
    frame = create_dummy_frame()
    
    regions = []
    
    # Method 2a: Create region from Point2f
    point = mt.Point2f(120.5, 160.2)
    regions.append(mt.CRegion(point, 0, 0.9, 2.0))
    
    # Method 2b: Create region from x,y coordinates
    regions.append(mt.CRegion(220.8, 260.1, 1, 0.8, 1.5))
    
    # Method 2c: Using convenience function
    more_points = [mt.Point2f(320.3, 360.7), mt.Point2f(420.1, 460.4)]
    converted_regions = mt.PointsToRegions(more_points, 2, 0.95, 1.0)
    regions.extend(converted_regions)
    
    print(f"Created {len(regions)} regions from points")
    
    # Update tracker with regions
    tracker.Update(regions, frame, 30.0)
    
    # Get all tracking objects
    tracks = tracker.GetTracks()
    print(f"Total tracks: {len(tracks)}")
    
    for track in tracks:
        print(f"  Track ID {track.ID.m_val} at "
              f"({track.rrect.center.x:.1f}, {track.rrect.center.y:.1f}) "
              f"type: {track.type}, confidence: {track.confidence:.2f}")

def example3_multi_frame_tracking():
    """Example 3: Multi-frame tracking simulation"""
    print("\n=== Example 3: Multi-frame tracking simulation ===")
    
    tracker = setup_point_tracker()
    frame = create_dummy_frame()
    
    # Simulate object movement over multiple frames
    frame_points = [
        # Frame 1: Initial positions
        [mt.Point2f(100, 100), mt.Point2f(200, 200)],
        # Frame 2: Slight movement
        [mt.Point2f(105, 102), mt.Point2f(198, 205)],
        # Frame 3: Continued movement
        [mt.Point2f(110, 104), mt.Point2f(196, 210)],
        # Frame 4: More movement
        [mt.Point2f(115, 106), mt.Point2f(194, 215)]
    ]
    
    for frame_idx, points in enumerate(frame_points):
        print(f"Frame {frame_idx + 1}: ", end="")
        
        # Update tracker with current frame points
        tracker.UpdateWithPoints(points, frame, 30.0)
        
        # Get tracking results
        tracked_points, track_ids = tracker.GetTrackPoints()
        
        # Print results
        for i in range(len(tracked_points)):
            print(f"ID{track_ids[i].m_val}:({tracked_points[i].x:.1f},{tracked_points[i].y:.1f}) ", end="")
        print()

def example4_real_world_simulation():
    """Example 4: Simulate real-world coordinate tracking"""
    print("\n=== Example 4: Real-world coordinate simulation ===")
    
    tracker = setup_point_tracker()
    frame = create_dummy_frame()
    
    # Simulate tracking objects in real-world coordinates (e.g., meters)
    # This could be from GPS coordinates, lidar, radar, etc.
    real_world_data = [
        # Time step 1 (objects detected)
        [(10.5, 20.3), (15.8, 25.1), (8.2, 18.7)],
        # Time step 2 (objects moved)
        [(10.7, 20.5), (15.6, 25.4), (8.0, 18.9)],
        # Time step 3 (one object disappeared, new one appeared)
        [(10.9, 20.7), (15.4, 25.7), (12.1, 22.3)],
        # Time step 4
        [(11.1, 20.9), (15.2, 26.0), (12.3, 22.5)]
    ]
    
    for step, coordinates in enumerate(real_world_data):
        print(f"Time step {step + 1}:")
        print(f"  Input coordinates: {coordinates}")
        
        # Convert real-world coordinates to Point2f objects
        points = [mt.Point2f(x, y) for x, y in coordinates]
        
        # Update tracker
        tracker.UpdateWithPoints(points, frame, 10.0)  # 10 Hz update rate
        
        # Get results
        tracked_points, track_ids = tracker.GetTrackPoints()
        
        print(f"  Tracked objects:")
        for i in range(len(tracked_points)):
            print(f"    ID {track_ids[i].m_val}: ({tracked_points[i].x:.1f}, {tracked_points[i].y:.1f})")
        
        print(f"  Total active tracks: {tracker.GetTracksCount()}")
        print()

def main():
    """Main function running all examples"""
    try:
        # Run all examples
        example1_direct_point_tracking()
        example2_region_constructors()
        example3_multi_frame_tracking()
        example4_real_world_simulation()
        
        print("\nAll point tracking examples completed successfully!")
        
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
        return 1
    
    return 0

if __name__ == '__main__':
    sys.exit(main())



