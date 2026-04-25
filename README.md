# YOLO ROS1 行人检测与跟踪系统

本仓库整理了一套基于 ROS1 的行人感知与多目标跟踪流程，用于从 RGB 图像和点云中检测行人、计算三维位置，并输出连续稳定的跟踪结果和速度信息。

整体数据流如下：

```text
RGB 图像 + 点云
  -> yolo_ros1
  -> /tracked_objects_3d
  -> yolo_tracker_bridge
  -> /tracker/detections
```

## 仓库结构

本仓库包含四个主要部分：

- `yolo_ros1`：ROS1 版 YOLO 检测、跟踪、mask 点云融合节点。
- `yolo_tracker_msgs`：桥接跟踪结果使用的自定义消息包。
- `yolo_tracker_bridge`：连接 `yolo_ros1` 和 `Multitarget-tracker` 的 C++ 桥接包。
- `Multitarget-tracker`：第三方多目标跟踪库，供 `yolo_tracker_bridge` 调用。

## 各包作用

### `yolo_ros1`

`yolo_ros1` 是感知前端，负责运行 YOLO、生成检测结果、跟踪 ID，并把 YOLO 分割 mask 与点云结合，计算每个行人的三维位置。

它内部包含三个 catkin 包：

- `yolo_msgs`：YOLO 检测相关的自定义消息和服务。
- `yolo_ros`：Python 节点，包括 YOLO 推理、跟踪、调试图像、mask 点云融合。
- `yolo_bringup`：启动文件和 RViz 配置。

主要节点：

- `yolo_node.py`：订阅 RGB 图像，运行 Ultralytics YOLO 推理。
- `tracking_node.py`：使用 ByteTrack 或 BoT-SORT 为检测结果添加跟踪 ID。
- `mask2point_node.py`：同步 RGB 图像、YOLO 跟踪结果和点云，计算行人三维质心。
- `visualize_object.py`：把 `/tracked_objects_3d` 转成 RViz Marker 显示。

主要输出：

```text
/tracked_objects_3d
类型：yolo_msgs/TrackedObjectArray
```

其中每个目标包含：

```text
id
class_name
score
position
```

### `yolo_tracker_msgs`

`yolo_tracker_msgs` 是消息定义包，本身不运行节点。它定义了 `yolo_tracker_bridge` 输出使用的消息类型。

主要消息：

- `TrackedAgent`：一个被稳定跟踪的目标，包含位置、速度、是否静止、轨迹长度和最后观测时间。
- `TrackedAgentArray`：一帧中的多个跟踪目标。
- `TrackedIDMapping`：原始 YOLO 跟踪 ID 和桥接跟踪器 ID 的对应关系。
- `TrackedIDMappingArray`：多个 ID 映射关系。

完整系统的最终输出是：

```text
/tracker/detections
类型：yolo_tracker_msgs/TrackedAgentArray
```

### `yolo_tracker_bridge`

`yolo_tracker_bridge` 是 C++ 桥接包，负责把 `yolo_ros1` 输出的行人三维位置交给 `Multitarget-tracker` 做连续跟踪。

它订阅：

```text
/tracked_objects_3d
类型：yolo_msgs/TrackedObjectArray
```

处理流程：

1. 按置信度过滤目标。
2. 将输入点从点云坐标系转换到 `base_link` 或指定坐标系。
3. 将 3D 位置投影到地面 2D 平面。
4. 调用 `Multitarget-tracker` 的点跟踪接口。
5. 发布带速度、跟踪 ID 和轨迹状态的结果。

主要输出：

```text
/tracker/detections
/tracker/visualization_markers
/tracker/id_mappings
/tracker/error_log
/diagnostics
```

### `Multitarget-tracker`

`Multitarget-tracker` 是第三方 C++ 多目标跟踪库。本系统只使用其中的点跟踪能力，主要调用 `UpdateWithPoints` 接口。

注意：`Multitarget-tracker/data/` 中的 demo 视频、模型权重和示例数据不参与本 ROS 流程，已经通过 `.gitignore` 忽略。

## 环境要求

推荐环境：

- ROS1 Noetic 或 Melodic
- Python 3
- Catkin 工作空间
- OpenCV
- CMake
- Ultralytics YOLO
- CUDA GPU 可选；没有 GPU 时可以用 CPU

安装 ROS 依赖：

```bash
sudo apt update
sudo apt install \
  ros-$ROS_DISTRO-ros-numpy \
  ros-$ROS_DISTRO-visualization-msgs \
  ros-$ROS_DISTRO-diagnostic-msgs
```

安装 Python 依赖：

```bash
pip3 install -r yolo_ros1/requirements.txt
```

如果环境中没有 PyTorch，请根据自己的 CUDA 或 CPU 环境安装对应版本的 PyTorch。

## 编译方法

将仓库克隆到 catkin 工作空间：

```bash
cd ~/catkin_ws/src
git clone <repo-url> yolo_tracking_stack
```

先编译 `Multitarget-tracker`：

```bash
cd ~/catkin_ws/src/yolo_tracking_stack/Multitarget-tracker
mkdir -p build
cd build
cmake .. -DBUILD_EXAMPLES=OFF
make -j$(nproc)
```

再编译 ROS 包：

```bash
cd ~/catkin_ws
pip3 install -r src/yolo_tracking_stack/yolo_ros1/requirements.txt
catkin_make
source devel/setup.bash
```

## 快速启动

终端 1：启动 YOLO、mask 点云融合节点和 RViz 可视化。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch yolo_bringup start.launch
```

终端 2：启动 `yolo_tracker_bridge`，输出稳定跟踪结果。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch yolo_tracker_bridge bridge.launch
```

查看最终行人跟踪结果：

```bash
rostopic echo /tracker/detections
```

## 默认输入话题

默认流程需要以下输入：

```text
/rgb/image_raw       sensor_msgs/Image
/points2             sensor_msgs/PointCloud2
/tf                  需要能从点云坐标系转换到 base_link
```

`mask2point_node.py` 当前直接订阅以下话题：

```text
/rgb/image_raw
/yolo/tracking
/points2
```

如果你的机器人话题名称不同，需要修改 launch 文件或节点中的话题配置。

## 输出话题

YOLO 和三维定位中间结果：

```text
/yolo/detections         yolo_msgs/DetectionArray
/yolo/tracking           yolo_msgs/DetectionArray
/yolo/debug_image        sensor_msgs/Image
/tracked_objects_3d      yolo_msgs/TrackedObjectArray
/tracked_objects_markers visualization_msgs/MarkerArray
```

桥接跟踪结果：

```text
/tracker/detections             yolo_tracker_msgs/TrackedAgentArray
/tracker/visualization_markers  visualization_msgs/MarkerArray
/tracker/id_mappings            yolo_tracker_msgs/TrackedIDMappingArray
/tracker/error_log              std_msgs/String
/diagnostics                    diagnostic_msgs/DiagnosticArray
```

## 常用配置

使用 CPU 运行：

```bash
roslaunch yolo_bringup start.launch device:=cpu
```

使用其他 YOLO 分割模型：

```bash
roslaunch yolo_bringup start.launch model:=yolov8n-seg.pt
```

修改桥接输出坐标系：

```bash
roslaunch yolo_tracker_bridge bridge.launch target_frame:=base_link
```

修改桥接置信度阈值：

```bash
roslaunch yolo_tracker_bridge bridge.launch confidence_threshold:=0.6
```

## 重要说明

- `start.launch` 默认使用 `yolov8m-seg.pt`，因为 `mask2point_node.py` 需要 YOLO segmentation mask。
- `mask2point_node.py` 当前只处理 `class_name` 为 `person` 的目标。
- `mask2point_node.py` 中的相机内参需要与实际 RGB-D 相机匹配；更换相机或分辨率时需要检查并修改。
- `yolo_tracker_bridge` 依赖 `Multitarget-tracker/build/libmtracking.so`，所以必须先编译 `Multitarget-tracker`。
- `Multitarget-tracker/data/` 对本流程不是必需的。

## 常见问题排查

检查 YOLO 跟踪结果是否存在：

```bash
rostopic hz /yolo/tracking
rostopic echo /yolo/tracking
```

检查三维行人位置是否输出：

```bash
rostopic hz /tracked_objects_3d
rostopic echo /tracked_objects_3d
```

检查桥接后的最终跟踪结果：

```bash
rostopic hz /tracker/detections
rostopic echo /tracker/detections
```

如果 `/tracker/detections` 没有数据，请检查：

1. `/tracked_objects_3d` 是否正在发布。
2. TF 是否能从 `/tracked_objects_3d` 的 header 坐标系转换到 `base_link`。
3. `Multitarget-tracker/build/libmtracking.so` 是否存在。
4. `confidence_threshold` 是否设置过高。
5. YOLO 模型是否是分割模型，例如 `yolov8m-seg.pt`。

