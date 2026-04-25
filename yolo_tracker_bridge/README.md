# YOLO Tracker Bridge

A ROS package that serves as a bridge between the YOLO object detection system (`yolo_ros1`) and the Multitarget-tracker. This bridge node receives YOLO detection results and converts them into the format expected by the tracking system.

## Features

- **Detection Filtering**: Filter detections by confidence threshold and object classes
- **Format Conversion**: Convert YOLO detection format to tracker-compatible format
- **Configurable Parameters**: Easily configurable via ROS parameters and launch files
- **Modular Design**: Clean separation between detection processing and format conversion

## Dependencies

This package depends on the following ROS packages:

- `roscpp` - ROS C++ client library
- `std_msgs` - Standard ROS messages
- `geometry_msgs` - Geometry-related messages
- `sensor_msgs` - Sensor data messages
- `yolo_msgs` - YOLO detection messages (from yolo_ros1)
- `yolo_ros` - YOLO ROS integration package

## Installation

1. Navigate to your catkin workspace source directory:
   ```bash
   cd ~/catkin_ws/src
   ```

2. Build the package:
   ```bash
   cd ~/catkin_ws
   catkin_make
   # or if using catkin_tools:
   catkin build yolo_tracker_bridge
   ```

3. Source your workspace:
   ```bash
   source ~/catkin_ws/devel/setup.bash
   ```

## Usage

### Launch the bridge node

```bash
roslaunch yolo_tracker_bridge bridge.launch
```

### Launch with custom parameters

```bash
roslaunch yolo_tracker_bridge bridge.launch confidence_threshold:=0.7 input_topic:=/custom/detections
```

### Parameters

- `confidence_threshold` (double, default: 0.5): Minimum confidence for detections
- `input_topic` (string, default: "/yolo/detections"): Input topic for YOLO detections
- `output_topic` (string, default: "/tracker/detections"): Output topic for tracker
- `target_classes` (list): List of object classes to track (empty = all classes)

## Topics

### Subscribed Topics

- `/yolo/detections` (`yolo_msgs/DetectionArray`): YOLO detection results

### Published Topics

- `/tracker/detections` (TBD): Converted detections for tracker input

## Configuration Files

- `config/bridge_params.yaml`: Main configuration parameters
- `config/logger.conf`: Logging configuration

## Development

### Project Structure

```
yolo_tracker_bridge/
├── CMakeLists.txt
├── package.xml
├── README.md
├── include/yolo_tracker_bridge/
│   └── yolo_tracker_bridge.h
├── src/
│   ├── bridge_node.cpp
│   └── yolo_tracker_bridge/
│       └── yolo_tracker_bridge.cpp
├── launch/
│   └── bridge.launch
└── config/
    ├── bridge_params.yaml
    └── logger.conf
```

### Extending the Bridge

To adapt this bridge for your specific tracker:

1. **Update Message Types**: Modify the output message type in the header and source files
2. **Implement Conversion Logic**: Complete the `convertDetectionToTrackerFormat()` method
3. **Add Custom Parameters**: Extend the parameter loading in `initialize()`
4. **Update Launch Files**: Modify launch files to include your tracker

## TODO

- [ ] Implement specific message conversion for Multitarget-tracker
- [ ] Add coordinate frame transformations
- [ ] Implement Non-Maximum Suppression (NMS)
- [ ] Add performance monitoring and statistics
- [ ] Add unit tests

## Contributing

When contributing to this package:

1. Follow ROS coding standards
2. Update documentation for any new features
3. Test your changes thoroughly
4. Update the TODO list above

## License

[Specify your license here]


