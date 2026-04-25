# YOLO ROS1

这是一个面向 ROS1 的 Ultralytics YOLO 集成包。仓库中包含三个 Catkin 包，用于完成 YOLO 推理、目标跟踪、可选的深度图 3D 检测，以及一个结合点云输出人员三维位置的项目化处理链路。

本仓库是 ROS1 Python 代码。所有启动命令都使用 `roslaunch`，没有 ROS2 launch 文件。

## 包结构

- `yolo_msgs`：自定义消息和 `SetClasses` 服务。
- `yolo_ros`：Python 节点和跟踪器配置。
- `yolo_bringup`：launch 文件和 RViz 配置。
- `requirements.txt`：YOLO 和跟踪节点使用的 Python 依赖。
- `build.sh`：在 Catkin 工作空间中构建的辅助脚本。

## 安装

### 环境要求

- ROS1 Melodic 或 Noetic。
- Python 3。
- 一个 Catkin 工作空间。
- CUDA 可选。没有兼容 GPU 时使用 `device:=cpu`。
- 一个相机图像话题。部分 launch 文件默认使用 `/rgb/image_raw`，其他文件默认使用 `/camera/rgb/image_raw`。

当前 Python 代码还会直接使用 `torch`、`psutil` 和 `ros_numpy`。如果你的环境中尚未安装，请额外安装：

```bash
pip3 install psutil ros_numpy
```

`torch` 的安装命令取决于 CUDA 和驱动版本。请按 PyTorch 官方说明安装，或者直接用 CPU 运行。

### 构建

将本目录克隆或复制到 Catkin 工作空间的 `src` 目录下：

```bash
cd ~/catkin_ws/src
git clone <repo-url> yolo_ros1

cd ~/catkin_ws/src/yolo_ros1
pip3 install -r requirements.txt

cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

也可以在 source ROS 后，从 `yolo_ros1` 目录运行辅助脚本：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/catkin_ws/src/yolo_ros1
./build.sh
source ../devel/setup.bash
```

## 快速运行

使用 `yolov8.launch` 默认图像话题启动 YOLOv8 检测和跟踪：

```bash
roslaunch yolo_bringup yolov8.launch
```

如果你的相机话题不同，请显式指定：

```bash
roslaunch yolo_bringup yolov8.launch input_image_topic:=/camera/rgb/image_raw
```

使用 CPU 运行：

```bash
roslaunch yolo_bringup yolov8.launch device:=cpu
```

使用 Ultralytics 模型名或本地模型路径：

```bash
roslaunch yolo_bringup yolov8.launch model:=yolov8m-seg.pt
roslaunch yolo_bringup yolo.launch model:=/absolute/path/to/model.pt
```

查看结果：

```bash
rostopic echo /yolo/detections
rostopic echo /yolo/tracking
rosrun image_view image_view image:=/yolo/debug_image
```

## 核心功能

### 2D 检测

`yolo_ros/scripts/yolo_node.py` 加载 Ultralytics 模型并发布 `yolo_msgs/DetectionArray` 消息。它支持普通 YOLO 模型和 YOLO-World 模型。

主要输出：

- `/yolo/detections`：原始 YOLO 检测结果。
- `/yolo/debug_image`：`use_debug:=true` 时的可视化图像。

### 目标跟踪

`yolo_ros/scripts/tracking_node.py` 使用 Ultralytics 的 ByteTrack 或 BoT-SORT 配置，并发布带有 `Detection.id` 的跟踪结果。

主要输出：

- `/yolo/tracking`：带跟踪 ID 的检测结果。

默认跟踪器配置是 `yolo_ros/config/bytetrack.yaml`。

### 基于深度图的 3D 检测

`yolo_ros/scripts/detect_3d_node.py` 可以将检测结果与深度图、相机内参结合。

主要输出：

- `/yolo/detections_3d`：填充了 `bbox3d` 的检测结果。

注意：当前实现会在深度图坐标系中生成 3D 框。代码会读取 `target_frame` 参数，但目前不会把输出转换到该坐标系。

### 点云与分割掩码融合的人员三维位置

`yolo_ros/scripts/mask2point_node.py` 是一个项目化节点，用于把分割 mask 和点云融合成三维目标位置。它同步订阅：

- `/rgb/image_raw`
- `/yolo/tracking`
- `/points2`

它发布：

- `/tracked_objects_3d`

当前节点只处理 `class_name` 为 `person` 的检测结果，要求检测结果中包含分割 mask。节点会把点云点投影到图像平面，筛选落在每个 mask 内的点，计算有效点云质心，并发布每个有效跟踪人员的三维位置。

`yolo_ros/scripts/visualize_object.py` 订阅 `/tracked_objects_3d`，并在 `/tracked_objects_markers` 上发布 RViz Marker。

## Launch 文件

- `yolo.launch`：主配置 launch 文件。
- `yolov5.launch`：使用 `yolov5m.pt` 的封装入口。
- `yolov8.launch`：使用 `yolov8m.pt` 的封装入口；默认图像话题是 `/rgb/image_raw`。
- `yolov9.launch`：使用 `yolov9m.pt` 的封装入口。
- `yolov10.launch`：使用 `yolov10m.pt` 的封装入口。
- `yolov11.launch`：使用 `yolo11m.pt` 的封装入口。
- `yolov12.launch`：使用 `yolov12m.pt` 的封装入口。
- `yolo-world.launch`：YOLO-World 入口。
- `start.launch`：项目化完整链路，包含 RViz、YOLO 分割、Mask2Point 和 Marker 可视化。

详细参数和场景示例请查看 `USAGE.md`。

## 话题表

下表假设使用 `yolo.launch` 的默认 `namespace:=yolo`。

| 话题 | 类型 | 方向 | 生产者 / 消费者 | 说明 |
| --- | --- | --- | --- | --- |
| `/rgb/image_raw` 或自定义图像话题 | `sensor_msgs/Image` | 输入 | `yolo_node`、`tracking_node`、`debug_node`、`mask2point_node` | `yolo_node` 使用 `input_image_topic` 参数。部分辅助节点当前使用硬编码绝对话题。 |
| `/yolo/detections` | `yolo_msgs/DetectionArray` | 输出 | `yolo_node` | 原始 2D 检测结果；模型支持时包含 mask 和关键点。 |
| `/yolo/tracking` | `yolo_msgs/DetectionArray` | 输出 | `tracking_node` | 带 `id` 的跟踪检测结果。 |
| `/yolo/detections_3d` | `yolo_msgs/DetectionArray` | 输出 | `detect_3d_node` | 可选的深度图 3D 结果。 |
| `/yolo/debug_image` | `sensor_msgs/Image` | 输出 | `debug_node` | 标注后的调试图像。 |
| `/points2` | `sensor_msgs/PointCloud2` | 输入 | `mask2point_node`、RViz 配置 | Mask2Point 链路需要该点云。 |
| `/tracked_objects_3d` | `yolo_msgs/TrackedObjectArray` | 输出 | `mask2point_node` | 跟踪人员的三维质心结果。 |
| `/tracked_objects_markers` | `visualization_msgs/MarkerArray` | 输出 | `visualize_object.py` | 用于 RViz 显示 `/tracked_objects_3d`。 |

## 服务

- `/yolo/enable` (`std_srvs/SetBool`)：启用或停用 YOLO 推理。
- `/yolo/set_classes` (`yolo_msgs/SetClasses`)：仅 YOLO-World 模式下存在，用于设置类别。

示例：

```bash
rosservice call /yolo/enable "data: false"
rosservice call /yolo/enable "data: true"
rosservice call /yolo/set_classes "classes: ['person', 'car', 'bicycle']"
```

## 当前已知限制

- `debug_node.py` 当前直接订阅 `/rgb/image_raw`，因此 launch remap 不能完全控制它的图像输入。
- `mask2point_node.py` 当前直接订阅 `/rgb/image_raw`、`/yolo/tracking` 和 `/points2`。修改 `namespace` 不会自动修改这些输入话题。
- `mask2point_node.py` 当前只发布 `class_name` 为 `person` 的目标。
- `detect_3d_node.py` 会读取 `target_frame`，但不会把输出框转换到该坐标系。
- 当前安装规则没有安装 `mask2point_node.py`、`visualize_object.py`、测试脚本、`config/` 或 `.rviz` 文件。源码空间下 `catkin_make` 后可以使用，但纯 install space 使用可能需要补充 CMake 安装规则。

## 常见问题

### 没有检测结果

检查图像话题，以及节点是否订阅了你期望的话题：

```bash
rostopic hz /rgb/image_raw
rosnode info /yolo/yolo_node
```

尝试降低置信度阈值：

```bash
roslaunch yolo_bringup yolov8.launch threshold:=0.3
```

### CUDA 不可用

使用 CPU：

```bash
roslaunch yolo_bringup yolov8.launch device:=cpu
```

如果出现 CUDA 显存不足，使用更小模型、更小图像尺寸或 CPU：

```bash
roslaunch yolo_bringup yolov8.launch model:=yolov8n.pt imgsz_width:=320 imgsz_height:=240
```

### 没有跟踪输出

检查是否启用了跟踪，以及是否安装了 `lap`：

```bash
roslaunch yolo_bringup yolov8.launch use_tracking:=true
pip3 install lap
rostopic hz /yolo/tracking
```

### 没有 Mask2Point 输出

完整 Mask2Point 链路需要三个同步话题都有数据：

```bash
rostopic hz /rgb/image_raw
rostopic hz /yolo/tracking
rostopic hz /points2
```

它还需要分割 mask，因此请使用 `yolov8m-seg.pt` 等分割模型。

### RViz 中没有 Marker

检查三维目标和 Marker 话题：

```bash
rostopic echo /tracked_objects_3d
rostopic echo /tracked_objects_markers
```

确认 RViz 的 Fixed Frame 与 `/tracked_objects_3d.header.frame_id` 一致，或 TF 树中存在对应转换。
