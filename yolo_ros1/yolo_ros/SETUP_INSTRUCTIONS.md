# Mask2Point 与 TrackedObject 设置说明

本文档说明本仓库当前 `mask2point_node.py` 与 `TrackedObjectArray` 链路的使用方式。

安装和快速运行请查看 `README.md`。详细 launch 场景请查看 `USAGE.md`。

## 功能目的

`mask2point_node.py` 会把带跟踪 ID 的分割检测结果和点云融合，输出简化后的三维目标消息。

它同步订阅：

- `/rgb/image_raw` (`sensor_msgs/Image`)
- `/yolo/tracking` (`yolo_msgs/DetectionArray`)
- `/points2` (`sensor_msgs/PointCloud2`)

它发布：

- `/tracked_objects_3d` (`yolo_msgs/TrackedObjectArray`)

当前实现主要面向跟踪人员，只处理 `class_name` 为 `person` 的检测结果。

## 必需输入

### RGB 图像

默认话题：

```bash
/rgb/image_raw
```

该话题当前硬编码在 `mask2point_node.py` 中。

### YOLO 跟踪检测结果

默认话题：

```bash
/yolo/tracking
```

该话题由启用跟踪后的 `tracking_node.py` 发布。

检测结果必须包含分割 mask。请使用支持分割的模型，例如：

```bash
yolov8m-seg.pt
```

### 点云

默认话题：

```bash
/points2
```

点云必须包含有效的 `x`、`y`、`z` 字段。`mask2point_node.py` 使用 `ros_numpy.numpify()` 将其转换为 NumPy 数据。

## 输出消息

### `yolo_msgs/TrackedObject.msg`

```text
string id
string class_name
float32 score
geometry_msgs/Point position
```

### `yolo_msgs/TrackedObjectArray.msg`

```text
std_msgs/Header header
TrackedObject[] objects
```

输出消息的 header 来自同步后的点云消息。因此，发布出的 `position` 坐标位于点云消息的坐标系中。

## 构建要求

相关消息已经在 `yolo_msgs` 包中定义，并已加入 `yolo_msgs/CMakeLists.txt`。

从 Catkin 工作空间根目录构建：

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

验证消息是否可用：

```bash
rosmsg show yolo_msgs/TrackedObject
rosmsg show yolo_msgs/TrackedObjectArray
```

如果上述命令失败，请重新构建并重新 source 工作空间。

## Python 依赖

安装标准依赖：

```bash
cd ~/catkin_ws/src/yolo_ros1
pip3 install -r requirements.txt
```

`mask2point_node.py` 还需要 `ros_numpy`：

```bash
pip3 install ros_numpy
```

根据 ROS 发行版和 Python 环境，也可以优先使用系统包管理器安装 `ros_numpy`，如果该包可用。

## 运行完整链路

最直接的项目化启动入口是：

```bash
roslaunch yolo_bringup start.launch
```

`start.launch` 会启动：

- RViz。
- 使用 `yolov8m-seg.pt` 的 YOLO 分割。
- 目标跟踪。
- 调试图像输出。
- `mask2point_node.py`。
- `visualize_object.py`。

启动前，请确认这些话题存在：

```bash
rostopic hz /rgb/image_raw
rostopic hz /points2
```

启动后，检查：

```bash
rostopic hz /yolo/tracking
rostopic hz /tracked_objects_3d
rostopic hz /tracked_objects_markers
```

## 手动运行节点

启动 YOLO 分割和跟踪：

```bash
roslaunch yolo_bringup yolov8.launch \
  model:=yolov8m-seg.pt \
  input_image_topic:=/rgb/image_raw \
  use_tracking:=true
```

启动 Mask2Point：

```bash
rosrun yolo_ros mask2point_node.py
```

启动 RViz Marker 可视化：

```bash
rosrun yolo_ros visualize_object.py
```

启动简单的终端测试订阅者：

```bash
rosrun yolo_ros test_subscriber.py
```

注意：当前 `yolo_ros/CMakeLists.txt` 只安装了 `yolo_node.py`、`tracking_node.py`、`detect_3d_node.py` 和 `debug_node.py`。上面的手动 `rosrun` 命令适用于普通源码空间 Catkin 工作流，即 `catkin_make` 后执行 `source devel/setup.bash`。如果使用纯 install space，可能需要为额外脚本补充安装规则。

## Mask2Point 参数

使用 `rosrun` 时，可以通过 `_param_name:=value` 传入私有参数；也可以在 launch 文件中定义这些参数。

### 滤波参数

- `~min_mask_area`：二值 mask 的最小面积，单位为像素。默认值：`100`。
- `~depth_outlier_threshold`：相对目标深度中位数允许的最大深度偏差，单位为米。默认值：`0.1`。
- `~min_valid_points`：有效目标所需的最少滤波后 3D 点数量。默认值：`10`。

示例：

```bash
rosrun yolo_ros mask2point_node.py \
  _min_mask_area:=200 \
  _depth_outlier_threshold:=0.15 \
  _min_valid_points:=20
```

### 发布参数

- `~track_topic`：输出话题。默认值：`/tracked_objects_3d`。
- `~track_queue`：发布队列大小。默认值：`10`。
- `~track_latch`：输出 publisher 是否 latch。默认值：`false`。

示例：

```bash
rosrun yolo_ros mask2point_node.py \
  _track_topic:=/tracked_objects_3d \
  _track_queue:=10 \
  _track_latch:=false
```

## 相机内参

`mask2point_node.py` 当前使用硬编码的基础相机配置：

```text
width: 1280
height: 720
fx: 640.570312
fy: 365.107208
cx: 608.058472
cy: 607.734375
```

当输入 RGB 图像分辨率变化时，节点会把这些基础内参缩放到当前图像尺寸。

为了得到准确的三维位置，这些值必须匹配实际相机和点云几何关系。如果你的相机不同，请在使用输出做导航或控制前，修改 `mask2point_node.py` 中的 `_base_camera_intrinsics`。

## 处理算法

对于每一组同步帧，节点会执行以下步骤：

1. 使用 `cv_bridge` 转换 RGB 图像。
2. 使用 `ros_numpy` 将点云转换为 NumPy 数组。
3. 过滤 NaN、无穷大等无效点云值。
4. 将有效 3D 点投影到 RGB 图像平面。
5. 对每个跟踪到的 `person` 检测结果，根据 `Detection.mask.data` 创建二值 mask。
6. 选择投影后落在 mask 内的 3D 点。
7. 基于深度中位数过滤离群点。
8. 计算 3D 质心。
9. 发布 `TrackedObjectArray`。

如果没有找到有效目标，节点会使用当前点云 header 发布一个空的 `TrackedObjectArray`。

## 可视化

`visualize_object.py` 订阅：

```bash
/tracked_objects_3d
```

它发布：

```bash
/tracked_objects_markers
```

RViz 中应将 `/tracked_objects_markers` 显示为 `MarkerArray`。Fixed Frame 必须与 `/tracked_objects_3d.header.frame_id` 一致，或通过 TF 与该坐标系连通。

提供的 RViz 配置使用：

- 点云：`/points2`
- MarkerArray：`/tracked_objects_markers`
- 调试图像：`/yolo/debug_image`
- Fixed Frame：`camera_base`

如果你的点云使用其他坐标系，请调整 RViz 的 Fixed Frame。

## 验证命令

检查同步输入：

```bash
rostopic hz /rgb/image_raw
rostopic hz /yolo/tracking
rostopic hz /points2
```

检查输出：

```bash
rostopic echo /tracked_objects_3d
```

检查消息类型：

```bash
rostopic info /tracked_objects_3d
rosmsg show yolo_msgs/TrackedObjectArray
```

检查 Marker：

```bash
rostopic echo /tracked_objects_markers
```

检查节点：

```bash
rosnode info /mask2point_node
rosnode info /visualize_object_node
```

## 常见问题

### 没有 `/tracked_objects_3d` 消息

检查 `mask2point_node.py` 是否正在运行：

```bash
rosnode list | grep mask2point
```

然后检查所有同步输入话题是否都在发布：

```bash
rostopic hz /rgb/image_raw
rostopic hz /yolo/tracking
rostopic hz /points2
```

如果某个话题不存在，或时间戳相差过大，同步器就不会触发处理回调。

### 有消息但 `objects` 为空

常见原因：

- YOLO 模型不是分割模型，因此 `Detection.mask.data` 为空。
- 检测类别不是 `person`。
- 太少点云点投影到了目标 mask 内。
- `~min_valid_points` 对你的点云密度来说过高。
- `~depth_outlier_threshold` 过于严格。
- 硬编码相机内参与实际相机不匹配。

有用的检查命令：

```bash
rostopic echo /yolo/tracking
rostopic echo /tracked_objects_3d
```

### 位置看起来不正确

请检查：

- RGB 图像和点云是否来自同一个相机，或是否已经完成几何对齐。
- 点云坐标系是否符合下游节点预期。
- `_base_camera_intrinsics` 是否匹配你的相机。
- RViz Fixed Frame 是否与输出坐标系一致，或是否存在有效 TF 转换。

### RViz 不显示 Marker

检查 Marker 话题是否存在：

```bash
rostopic hz /tracked_objects_markers
```

如果话题存在但 RViz 不显示，请检查 RViz Fixed Frame 和 TF 树。

### `ros_numpy` 导入错误

在 ROS 使用的 Python 环境中安装 `ros_numpy`：

```bash
pip3 install ros_numpy
```

然后重启节点。

## 当前实现说明

- 消息包是 `yolo_msgs`，不是 `yolo_ros`。
- `mask2point_node.py` 是 ROS 节点脚本，不是已安装的可复用 Python 库模块。
- 当前实现中不存在旧版辅助方法，例如 `get_3d_point_from_2d()`、`get_3d_point_from_centroid()`；也不存在旧参数 `filtering_radius`。
- 当前链路围绕 `/rgb/image_raw`、`/yolo/tracking` 和 `/points2` 设计。修改全局 YOLO 命名空间不会自动修改这些硬编码的 Mask2Point 输入话题。
