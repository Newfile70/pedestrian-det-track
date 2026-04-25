# Point Tracking Guide

This guide explains how to use the extended Multitarget-tracker for tracking 2D point coordinates directly, which is particularly useful for tracking objects in real-world coordinate systems (e.g., GPS coordinates, lidar points, radar detections).

## Overview

The Multitarget-tracker has been extended to support direct point tracking through:

1. **Enhanced CRegion class** with point coordinate constructors
2. **New BaseTracker methods** for direct point input/output
3. **Convenience functions** for point-to-region conversion
4. **Python bindings** for all new functionality

## Key Features

- **Direct point input**: Pass 2D coordinates directly without creating bounding boxes
- **Point-optimized tracking**: Uses FilterCenter mode for optimal point tracking
- **Kalman filtering**: 4-state model (x, y, vx, vy) for smooth point trajectories
- **Hungarian algorithm**: Optimal assignment between detections and tracks
- **Real-world coordinates**: Works with any coordinate system (meters, GPS, etc.)

## C++ Usage

### Basic Setup

```cpp
#include "defines.h"
#include "Ctracker.h"
#include "TrackerSettings.h"

// Configure tracker for point tracking
TrackerSettings settings;
settings.m_filterGoal = tracking::FilterCenter;  // Key setting!
settings.m_kalmanType = tracking::KalmanLinear;
settings.m_matchType = tracking::MatchHungrian;
settings.m_distType = tracking::DistCenters;
settings.m_dt = 0.033f;  // Time between frames

auto tracker = BaseTracker::CreateTracker(settings);
```

### Method 1: Direct Point Tracking

```cpp
// Your 2D points
points_t input_points = {
    Point_t(10.5f, 20.3f),
    Point_t(15.8f, 25.1f)
};

// Update tracker directly with points
tracker->UpdateWithPointsMat(input_points, frame, fps);

// Get tracking results as points
points_t tracked_points;
std::vector<track_id_t> track_ids;
tracker->GetTrackPoints(tracked_points, &track_ids);
```

### Method 2: Using CRegion Point Constructors

```cpp
regions_t regions;

// From Point_t
regions.emplace_back(Point_t(x, y), obj_type, confidence, size);

// From separate coordinates
regions.emplace_back(x, y, obj_type, confidence, size);

// Using convenience function
auto regions = PointsToRegions(points, obj_type, confidence, size);

tracker->UpdateMat(regions, frame, fps);
```

## Python Usage

### Basic Setup

```python
import pymtracking as mt

# Configure tracker for point tracking
tracker_settings = mt.TrackerSettings()
tracker_settings.filterGoal = mt.MTracker.FilterCenter  # Key setting!
tracker_settings.kalmanType = mt.MTracker.KalmanLinear
tracker_settings.SetDistance(mt.MTracker.DistCenters)
tracker_settings.dt = 0.033

tracker = mt.MTracker(tracker_settings)
```

### Method 1: Direct Point Tracking

```python
# Your 2D points
points = [
    mt.Point2f(10.5, 20.3),
    mt.Point2f(15.8, 25.1)
]

# Update tracker with points
tracker.UpdateWithPoints(points, frame, fps)

# Get results
tracked_points, track_ids = tracker.GetTrackPoints()
```

### Method 2: Using CRegion Constructors

```python
regions = []

# From Point2f
point = mt.Point2f(x, y)
regions.append(mt.CRegion(point, obj_type, confidence, size))

# From coordinates
regions.append(mt.CRegion(x, y, obj_type, confidence, size))

# Using convenience function
regions = mt.PointsToRegions(points, obj_type, confidence, size)

tracker.Update(regions, frame, fps)
```

## Important Configuration Settings

### For Point Tracking

```cpp
// C++
settings.m_filterGoal = tracking::FilterCenter;    // Use point tracking mode
settings.m_distType = tracking::DistCenters;       // Distance between centers
settings.m_kalmanType = tracking::KalmanLinear;    // Linear Kalman filter
settings.m_matchType = tracking::MatchHungrian;    // Hungarian algorithm
```

```python
# Python
tracker_settings.filterGoal = mt.MTracker.FilterCenter
tracker_settings.SetDistance(mt.MTracker.DistCenters)
tracker_settings.kalmanType = mt.MTracker.KalmanLinear
tracker_settings.matchType = mt.MTracker.MatchHungrian
```

### Key Parameters

- **dt**: Time interval between updates (seconds)
- **distThres**: Maximum distance for association (0.0-1.0)
- **maximumAllowedSkippedFrames**: Max frames to keep lost tracks
- **accelNoiseMag**: Process noise for acceleration
- **useAcceleration**: Enable acceleration model (usually false for point tracking)

## Real-World Applications

### GPS Coordinate Tracking

```cpp
// GPS coordinates (latitude, longitude)
points_t gps_points = {
    Point_t(37.7749f, -122.4194f),  // San Francisco
    Point_t(37.7849f, -122.4094f)   // Nearby location
};
```

### Lidar Point Tracking

```cpp
// Lidar coordinates (x, y in meters)
points_t lidar_points = {
    Point_t(10.5f, 5.2f),    // Object 1
    Point_t(-3.8f, 12.1f)    // Object 2
};
```

### Radar Detection Tracking

```cpp
// Radar coordinates (range, bearing converted to x, y)
points_t radar_points = {
    Point_t(100.0f * cos(0.1f), 100.0f * sin(0.1f)),  // 100m at 0.1 rad
    Point_t(150.0f * cos(0.3f), 150.0f * sin(0.3f))   // 150m at 0.3 rad
};
```

## Performance Considerations

1. **FilterCenter mode**: Optimized for point tracking with 4-state Kalman filter
2. **DistCenters**: Fastest distance calculation for point-to-point matching
3. **Memory efficient**: Minimal bounding boxes (1x1 pixel) reduce memory usage
4. **Hungarian algorithm**: O(n³) complexity for optimal assignment

## Troubleshooting

### Common Issues

1. **Poor tracking**: Adjust `distThres` parameter
2. **ID switching**: Increase `maximumAllowedSkippedFrames`
3. **Noisy tracks**: Reduce `accelNoiseMag`
4. **Lost tracks**: Check `dt` parameter matches actual frame rate

### Debug Tips

```cpp
// Check number of active tracks
std::cout << "Active tracks: " << tracker->GetTracksCount() << std::endl;

// Print track details
auto tracks = tracker->GetTracksCopy();
for (const auto& track : tracks) {
    std::cout << "Track " << track.m_ID.m_val 
              << " at (" << track.m_rrect.center.x << "," << track.m_rrect.center.y << ")"
              << std::endl;
}
```

## Examples

See the provided example files:
- `example/point_tracking_example.cpp` - Complete C++ example
- `example/point_tracking_demo.py` - Complete Python example

## Building

Make sure to rebuild the project after making these changes:

```bash
cd build
cmake ..
make -j4
```

For Python bindings:
```bash
python setup.py build_ext --inplace
```


