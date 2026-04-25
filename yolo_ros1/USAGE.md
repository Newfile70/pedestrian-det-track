# YOLO ROS1 使用指南

本文档说明当前 ROS1 包的 launch 参数和常见运行场景。安装步骤和快速概览请查看 `README.md`。

以下所有命令都假设 Catkin 工作空间已经完成构建并 source：

```bash
source ~/catkin_ws/devel/setup.bash
```

## Launch 文件

### `yolo.launch`

`yolo_bringup/launch/yolo.launch` 是主配置 launch 文件。它会启动 YOLO 推理，并可选启动目标跟踪、基于深度图的 3D 检测和调试图像可视化。

默认命名空间：

```bash
namespace:=yolo
```

使用默认命名空间时，相对话题会变为 `/yolo/detections`、`/yolo/tracking`、`/yolo/detections_3d` 和 `/yolo/debug_image`。

### 模型封装入口

以下 launch 文件都会 include `yolo.launch`，并提供对应模型的默认值：

- `yolov5.launch`：默认模型 `yolov5m.pt`。
- `yolov8.launch`：默认模型 `yolov8m.pt`，默认图像话题 `/rgb/image_raw`。
- `yolov9.launch`：默认模型 `yolov9m.pt`。
- `yolov10.launch`：默认模型 `yolov10m.pt`。
- `yolov11.launch`：默认模型 `yolo11m.pt`。
- `yolov12.launch`：默认模型 `yolov12m.pt`。
- `yolo-world.launch`：默认模型 `yolov8s-worldv2.pt`，并设置 `model_type:=World`。

大多数封装入口默认使用 `/camera/rgb/image_raw`；`yolov8.launch` 默认使用 `/rgb/image_raw`。给他人分享命令时，建议显式传入 `input_image_topic:=...`。

### 项目完整链路

`start.launch` 是项目化完整启动入口。它会启动：

- RViz，并加载 `rviz1.rviz`。
- 使用 `yolov8m-seg.pt` 的 YOLO 分割。
- 跟踪节点。
- 调试图像输出。
- `mask2point_node.py`。
- `visualize_object.py`。

它期望以下输入话题存在：

- `/rgb/image_raw`
- `/points2`

它还需要 `/yolo/tracking` 上的跟踪结果，该结果由包含在 `start.launch` 中的 YOLO 链路产生。

## 主要参数

### 模型参数

- `model_type`：`YOLO` 或 `World`。只有 YOLO-World 使用 `World`。
- `model`：Ultralytics 模型名或本地 `.pt` 路径。
- `device`：推理设备，例如 `cuda:0` 或 `cpu`。
- `yolo_encoding`：传给 `cv_bridge` 的图像编码，默认是 `bgr8`。
- `enable`：YOLO 启动时是否默认启用。

示例：

```bash
roslaunch yolo_bringup yolov8.launch model:=yolov8n.pt
roslaunch yolo_bringup yolov8.launch model:=/home/user/models/custom.pt
roslaunch yolo_bringup yolov8.launch device:=cpu
```

### 推理参数

- `threshold`：置信度阈值。
- `iou`：NMS 的 IoU 阈值。
- `imgsz_width`：推理图像宽度。
- `imgsz_height`：推理图像高度。
- `half`：在支持时使用 FP16 推理。
- `max_det`：每帧最大检测数。
- `augment`：启用测试时增强。
- `agnostic_nms`：启用类别无关 NMS。
- `retina_masks`：使用高分辨率分割 mask。

示例：

```bash
roslaunch yolo_bringup yolov8.launch \
  threshold:=0.35 \
  iou:=0.6 \
  imgsz_width:=640 \
  imgsz_height:=480 \
  max_det:=100
```

### 输入参数

- `input_image_topic`：YOLO 和跟踪节点使用的 RGB 图像话题。
- `input_depth_topic`：`detect_3d_node.py` 使用的深度图话题。
- `input_depth_info_topic`：`detect_3d_node.py` 使用的相机内参话题。

示例：

```bash
roslaunch yolo_bringup yolo.launch \
  input_image_topic:=/camera/color/image_raw \
  input_depth_topic:=/camera/depth/image_rect_raw \
  input_depth_info_topic:=/camera/depth/camera_info
```

### 功能开关

- `use_tracking`：启动 `tracking_node.py`。
- `use_3d`：启动 `detect_3d_node.py`。
- `use_debug`：启动 `debug_node.py`。

示例：

```bash
roslaunch yolo_bringup yolov8.launch use_tracking:=true use_3d:=false use_debug:=true
```

### 3D 检测参数

这些参数用于 `detect_3d_node.py`，不用于 `mask2point_node.py`。

- `target_frame`：当前代码会读取该参数，但不会把输出转换到该坐标系。
- `depth_image_units_divisor`：把深度图数值转换为米。毫米单位深度图通常使用 `1000`。
- `maximum_detection_threshold`：允许的最大 `z` 距离，单位为米。超过该距离的检测会被跳过。

示例：

```bash
roslaunch yolo_bringup yolov8.launch \
  use_3d:=true \
  input_depth_topic:=/camera/depth/image_raw \
  input_depth_info_topic:=/camera/depth/camera_info \
  depth_image_units_divisor:=1000 \
  maximum_detection_threshold:=3.0
```

## 常见运行场景

### 1. 基础 2D 检测

```bash
roslaunch yolo_bringup yolov8.launch \
  input_image_topic:=/rgb/image_raw \
  use_tracking:=false \
  use_3d:=false
```

验证：

```bash
rostopic hz /yolo/detections
rostopic echo /yolo/detections
```

### 2. 检测并跟踪

```bash
roslaunch yolo_bringup yolov8.launch \
  input_image_topic:=/rgb/image_raw \
  use_tracking:=true
```

验证：

```bash
rostopic hz /yolo/tracking
rostopic echo /yolo/tracking
```

默认跟踪器配置文件是 `yolo_ros/config/bytetrack.yaml`。也可以传入其他 tracker YAML 文件：

```bash
roslaunch yolo_bringup yolov8.launch tracker:=/absolute/path/to/tracker.yaml
```

### 3. 使用分割模型输出 Mask

当下游节点需要 `Detection.mask` 时，请使用分割模型。

```bash
roslaunch yolo_bringup yolov8.launch \
  model:=yolov8m-seg.pt \
  input_image_topic:=/rgb/image_raw \
  use_tracking:=true
```

检查跟踪结果中是否包含 mask：

```bash
rostopic echo /yolo/tracking
```

当模型检测到可分割目标时，每个 `Detection` 中的 `mask.data` 应该非空。

### 4. 基于深度图的 3D 检测

当你有深度图和对应相机内参时，可以使用该模式：

```bash
roslaunch yolo_bringup yolov8.launch \
  input_image_topic:=/camera/color/image_raw \
  use_tracking:=true \
  use_3d:=true \
  input_depth_topic:=/camera/depth/image_raw \
  input_depth_info_topic:=/camera/depth/camera_info \
  maximum_detection_threshold:=3.0
```

验证：

```bash
rostopic echo /yolo/detections_3d
```

当前实现会在深度图坐标系中填充 `bbox3d`。如果下游代码需要其他坐标系，请在自己的节点中执行 TF 转换，或修改 `detect_3d_node.py`。

### 5. YOLO-World 自定义类别

启动 YOLO-World：

```bash
roslaunch yolo_bringup yolo-world.launch \
  input_image_topic:=/rgb/image_raw
```

设置类别：

```bash
rosservice call /yolo/set_classes "classes: ['person', 'car', 'bicycle']"
```

查看检测结果：

```bash
rostopic echo /yolo/detections
```

### 6. RGB + 点云人员三维位置完整链路

当你具备以下条件时，可以使用 `start.launch`：

- RGB 图像发布在 `/rgb/image_raw`。
- 点云发布在 `/points2`。
- 使用支持分割的 YOLO 模型。
- 系统中可以使用 RViz。

```bash
roslaunch yolo_bringup start.launch
```

预期输出：

```bash
rostopic echo /tracked_objects_3d
rostopic echo /tracked_objects_markers
```

当前重要行为：

- `mask2point_node.py` 直接订阅 `/rgb/image_raw`、`/yolo/tracking` 和 `/points2`。
- 它当前只发布 `class_name` 为 `person` 的目标。
- 它要求检测结果中包含分割 mask。请使用 `yolov8m-seg.pt` 等分割模型。
- 它发布的位置位于点云消息的坐标系中。

### 7. 仅 CPU 运行

```bash
roslaunch yolo_bringup yolov8.launch \
  device:=cpu \
  model:=yolov8n.pt \
  imgsz_width:=320 \
  imgsz_height:=240
```

### 8. 高精度运行

```bash
roslaunch yolo_bringup yolov8.launch \
  device:=cuda:0 \
  model:=yolov8x.pt \
  threshold:=0.6 \
  imgsz_width:=960 \
  imgsz_height:=640
```

## 服务

启用或停用 YOLO 推理：

```bash
rosservice call /yolo/enable "data: false"
rosservice call /yolo/enable "data: true"
```

设置 YOLO-World 类别：

```bash
rosservice call /yolo/set_classes "classes: ['person', 'chair']"
```

`/yolo/set_classes` 只在 `model_type` 为 `World` 时存在。

## 输出消息类型

### `yolo_msgs/DetectionArray`

以下话题会发布该消息：

- `/yolo/detections`
- `/yolo/tracking`
- `/yolo/detections_3d`

主要字段：

- `header`：时间戳和坐标系。
- `detections[]`：`yolo_msgs/Detection` 数组。

每个 `Detection` 包含：

- `class_id`
- `class_name`
- `score`
- `id`
- `bbox`
- `bbox3d`
- `mask`
- `keypoints`
- `keypoints3d`

### `yolo_msgs/TrackedObjectArray`

由 `/tracked_objects_3d` 发布。

主要字段：

- `header`：来自同步后的点云消息。
- `objects[]`：目标数组，包含 `id`、`class_name`、`score` 和 `geometry_msgs/Point position`。

## 常用检查命令

列出相关节点：

```bash
rosnode list | grep -E "yolo|tracking|debug|mask2point|visualize"
```

列出相关话题：

```bash
rostopic list | grep -E "yolo|tracked_objects|points2|rgb"
```

检查发布频率：

```bash
rostopic hz /yolo/detections
rostopic hz /yolo/tracking
rostopic hz /tracked_objects_3d
```

检查节点连接：

```bash
rosnode info /yolo/yolo_node
rosnode info /yolo/tracking_node
rosnode info /mask2point_node
```

查看消息定义：

```bash
rosmsg show yolo_msgs/DetectionArray
rosmsg show yolo_msgs/TrackedObjectArray
rossrv show yolo_msgs/SetClasses
```

## 集成示例

订阅跟踪检测结果：

```python
#!/usr/bin/env python3
import rospy
from yolo_msgs.msg import DetectionArray

def callback(msg):
    for detection in msg.detections:
        rospy.loginfo(
            "id=%s class=%s score=%.3f",
            detection.id,
            detection.class_name,
            detection.score,
        )

rospy.init_node("yolo_tracking_listener")
rospy.Subscriber("/yolo/tracking", DetectionArray, callback, queue_size=10)
rospy.spin()
```

订阅 Mask2Point 输出的人员三维位置：

```python
#!/usr/bin/env python3
import rospy
from yolo_msgs.msg import TrackedObjectArray

def callback(msg):
    for obj in msg.objects:
        rospy.loginfo(
            "id=%s class=%s score=%.3f position=(%.3f, %.3f, %.3f)",
            obj.id,
            obj.class_name,
            obj.score,
            obj.position.x,
            obj.position.y,
            obj.position.z,
        )

rospy.init_node("tracked_objects_listener")
rospy.Subscriber("/tracked_objects_3d", TrackedObjectArray, callback, queue_size=10)
rospy.spin()
```

## 故障排查

### 模型下载或加载失败

如果 `model` 是 `yolov8m.pt` 这类模型名，Ultralytics 可能会尝试自动下载。请确保机器可以联网，或提供本地 `.pt` 路径。

```bash
roslaunch yolo_bringup yolov8.launch model:=/absolute/path/to/yolov8m.pt
```

### CUDA 不可用

使用 CPU：

```bash
roslaunch yolo_bringup yolov8.launch device:=cpu
```

### CUDA 显存不足

使用更小模型或更小推理尺寸：

```bash
roslaunch yolo_bringup yolov8.launch \
  model:=yolov8n.pt \
  imgsz_width:=320 \
  imgsz_height:=240
```

### 没有调试图像

当前 `debug_node.py` 直接订阅 `/rgb/image_raw` 和 `tracking`。如果你的相机话题不是 `/rgb/image_raw`，YOLO 可能仍然正常运行，但调试图像不会更新。

检查：

```bash
rostopic hz /rgb/image_raw
rostopic hz /yolo/tracking
rostopic hz /yolo/debug_image
```

### Mask2Point 没有发布目标

检查同步输入：

```bash
rostopic hz /rgb/image_raw
rostopic hz /yolo/tracking
rostopic hz /points2
```

然后检查以下条件：

- YOLO 模型必须能产生分割 mask。
- 跟踪检测类别必须是 `person`。
- 点云必须包含有效的 `x`、`y`、`z` 字段。
- 点云和图像时间戳必须足够接近，才能通过同步器。
- `mask2point_node.py` 中写死的相机内参必须匹配你的相机，或者需要在代码中调整。

### RViz 中没有 Marker

检查 Marker 话题和 Fixed Frame：

```bash
rostopic echo /tracked_objects_3d
rostopic echo /tracked_objects_markers
```

在 RViz 中，将 Fixed Frame 设置为 `/tracked_objects_3d.header.frame_id` 使用的坐标系，或提供所需 TF 树。
