# YOLO Tracker Bridge - Person Tracking System

## 概述

这个专门针对行人跟踪优化的YOLO跟踪器桥接节点，将RGBD相机检测的3D行人坐标转换为2D地面点，并使用扩展的Multitarget-tracker包进行高效点跟踪。

## 系统架构

```
RGBD相机 → YOLO检测 → mask2point_node.py(行人过滤) → /tracked_objects_3d → yolo_tracker_bridge → 行人跟踪结果
```

### 关键特性

✅ **专门的行人跟踪**: 针对人类行走模式优化的跟踪参数  
✅ **GPU加速处理**: 使用UMat版本的点跟踪接口，支持GPU加速  
✅ **实时性能**: 支持多行人同时跟踪，保持实时性能  
✅ **轨迹稳定性**: 处理行人遮挡、交叉等复杂场景  
✅ **简化可视化**: 红色(运动) / 蓝色(静止)标记行人状态  

## 快速开始

### 1. 构建系统

```bash
cd /home/newfile/project/hunterNav
catkin build yolo_tracker_bridge
```

### 2. 启动跟踪系统

```bash
# 基础启动
roslaunch yolo_tracker_bridge bridge.launch

# 自定义参数启动
roslaunch yolo_tracker_bridge bridge.launch \
  confidence_threshold:=0.7 \
  tracker_dt:=0.1 \
  tracker_dist_threshold:=0.8
```

### 3. 验证运行

```bash
# 检查话题状态
rostopic list | grep tracker

# 监控跟踪结果
rostopic echo /tracker/detections

# 在RViz中可视化
# 添加 MarkerArray 类型，话题: /tracker/visualization_markers
```

## 核心配置参数

### 行人跟踪专用参数

| 参数 | 默认值 | 说明 | 行人优化建议 |
|------|--------|------|-------------|
| `tracker_dt` | 0.1 | Kalman滤波器时间步长(秒) | 0.1s (10FPS) |
| `tracker_dist_threshold` | 0.8 | 关联距离阈值[0-1] | 0.7-0.9 |
| `tracker_accel_noise_mag` | 0.1 | 加速度噪声强度 | 0.1-0.3 |
| `tracker_max_skipped_frames` | 10 | 最大丢失帧数 | 10帧 (1秒) |
| `tracker_use_acceleration` | false | 启用加速度模型 | false(步行) |

### 不同行人场景的配置

#### 🚶 室内缓慢行走
```yaml
tracker_dt: 0.1                    # 10 FPS
tracker_dist_threshold: 0.9        # 较松关联，行走平稳
tracker_accel_noise_mag: 0.05      # 低噪声，平滑轨迹
tracker_max_skipped_frames: 15     # 1.5秒超时
tracker_use_acceleration: false    # 恒速模型
```

#### 🏃 快速移动或拥挤环境
```yaml
tracker_dt: 0.067                  # 15 FPS
tracker_dist_threshold: 0.7        # 严格关联，避免ID切换
tracker_accel_noise_mag: 0.2       # 较高响应性
tracker_max_skipped_frames: 8      # 0.5秒快速超时
tracker_use_acceleration: false    # 恒速模型
```

#### 🏃‍♂️ 运动场景(跑步等)
```yaml
tracker_dt: 0.033                  # 30 FPS
tracker_dist_threshold: 0.8        # 中等关联阈值
tracker_accel_noise_mag: 0.3       # 高响应性
tracker_max_skipped_frames: 10     # 0.33秒超时
tracker_use_acceleration: true     # 加速度模型
```

## 可视化说明

### RViz标记含义

- 🔴 **红色球体**: 移动的行人
- 🔵 **蓝色球体**: 静止的行人  
- ➡️ **箭头**: 速度方向和大小
- 🏷️ **文本**: 轨迹ID、类型(Person)、轨迹长度

### 轨迹信息

- **ID**: 每个行人的唯一标识符
- **Person**: 固定显示为行人类型
- **L**: 轨迹历史长度(帧数)

## 系统集成

### 完整启动顺序

```bash
# 1. 启动RGBD相机
roslaunch realsense_ros realsense.launch

# 2. 启动YOLO检测
roslaunch yolo_detection detection.launch

# 3. 启动行人3D定位(已包含行人过滤)
roslaunch yolo_ros mask2point.launch

# 4. 启动行人跟踪器桥接
roslaunch yolo_tracker_bridge bridge.launch
```

### 话题连接图

```
/rgb/image_raw        ←─ RGBD相机
/points2              ←─ RGBD相机
/yolo/tracking        ←─ YOLO检测
    ↓
mask2point_node (行人过滤)
    ↓
/tracked_objects_3d   →─ yolo_tracker_bridge
    ↓
/tracker/detections   →─ 跟踪结果
/tracker/visualization_markers →─ RViz可视化
```

## 性能监控

### 关键指标

```bash
# 处理频率
rostopic hz /tracked_objects_3d      # 输入频率
rostopic hz /tracker/detections      # 输出频率

# 数据量监控
rostopic bw /tracked_objects_3d      # 输入带宽
rostopic bw /tracker/detections      # 输出带宽

# 实时性能
# 检查日志中的处理时间信息
```

### 性能优化

```bash
# 1. GPU使用率
nvidia-smi

# 2. 检查OpenCV GPU支持
python -c "import cv2; print('CUDA:', cv2.cuda.getCudaEnabledDeviceCount())"

# 3. 调整处理负载
# 在配置文件中设置 max_detections_per_frame: 20
```

## 故障排除

### 常见问题

#### 1. 轨迹ID频繁切换
```yaml
# 解决方案：放宽关联条件
tracker_dist_threshold: 0.9
tracker_max_skipped_frames: 15
```

#### 2. 跟踪反应迟钝
```yaml
# 解决方案：增加响应性
tracker_accel_noise_mag: 0.2
tracker_dt: 0.067  # 提高频率
```

#### 3. 轨迹抖动
```yaml
# 解决方案：平滑参数
tracker_accel_noise_mag: 0.05
tracker_use_acceleration: false
```

### 调试命令

```bash
# 查看日志
rosrun rqt_console rqt_console

# 检查话题连接
rostopic info /tracked_objects_3d
rostopic info /tracker/detections

# 实时数据查看
rostopic echo /tracker/detections | grep -A5 -B5 "id:"
```

## API接口

### 输入消息格式

```yaml
# /tracked_objects_3d (yolo_msgs/TrackedObjectArray)
header:
  stamp: time
  frame_id: "camera_color_optical_frame"
objects:
  - id: "person_001"
    class_name: "person"
    score: 0.85
    position:  # 3D位置
      x: 2.5
      y: -1.0
      z: 1.2
```

### 输出消息格式

```yaml
# /tracker/detections (yolo_msgs/TrackedObjectArray)
header:
  stamp: time
  frame_id: "base_link"
objects:
  - id: "1"              # 跟踪ID
    class_name: "person" # 固定为行人
    score: 0.85         # 置信度
    position:           # 3D或2D位置
      x: 2.5
      y: -1.0
      z: 0.0
```

## 技术细节

### 核心算法流程

1. **3D→2D转换**: 将相机系3D坐标投影到地面2D平面
2. **GPU加速跟踪**: 使用UMat接口进行GPU加速的点跟踪
3. **Kalman滤波**: 4状态模型(x, y, vx, vy)平滑轨迹
4. **匈牙利分配**: 最优关联算法避免ID切换

### 性能特点

- **专用优化**: 针对人类行走模式的参数设置
- **GPU加速**: 充分利用GPU资源进行实时处理
- **内存高效**: 最小化内存分配和数据拷贝
- **轨迹稳定**: 处理遮挡和交叉场景

---

*这个行人跟踪系统专门针对人类检测场景进行了优化，通过mask2point_node的预过滤和专用的跟踪参数，提供了高效稳定的行人跟踪能力。*

