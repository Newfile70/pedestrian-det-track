# YOLO Tracker Bridge 监控节点使用指南

## 概述

`yolo_tracker_monitor` 是一个专门为 `yolo_tracker_bridge` 节点设计的综合监控工具。它通过订阅跟踪节点发布的关键话题，在终端中以实时仪表盘的形式展示运行状态、性能指标、跟踪数据和错误日志。

## 功能特性

### 1. 实时状态监控
- **节点健康状态**：显示 OK、WARN、ERROR 等状态级别
- **性能指标**：平均处理时间、FPS、最小/最大处理时间
- **错误统计**：TF变换失败次数、回调失败次数

### 2. 跟踪数据展示
- 当前所有被跟踪目标的详细信息
- 每个目标的3D位置和速度
- 静止状态和跟踪持续帧数
- 以表格形式清晰展示

### 3. 错误日志追踪
- 显示最近的错误和警告日志
- 支持配置显示的日志条数
- 按时间倒序排列（最新的在上面）

### 4. 详细统计信息
- 回调处理统计（接收/处理/失败）
- 检测目标统计（接收/处理/过滤）
- 跟踪器更新统计
- 发布的跟踪总数

## 安装与配置

### 前提条件

确保以下ROS包已正确安装并编译：
- `yolo_tracker_bridge`
- `yolo_tracker_msgs`
- `diagnostic_msgs`
- `std_msgs`

### 文件结构

```
yolo_tracker_bridge/
├── scripts/
│   └── monitor.py              # 监控节点主程序
├── launch/
│   └── monitor.launch          # 监控节点启动文件
├── MONITOR_GUIDE.md           # 本使用指南
└── ...
```

## 使用方法

### 方法1：使用Launch文件启动（推荐）

```bash
# 启动监控节点（使用默认参数）
roslaunch yolo_tracker_bridge monitor.launch

# 自定义话题名称
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/custom/detections \
    diagnostics_topic:=/custom/diagnostics \
    error_log_topic:=/custom/error_log

# 调整更新频率和日志显示数量
roslaunch yolo_tracker_bridge monitor.launch \
    update_rate:=10.0 \
    max_error_logs:=10
```

### 方法2：直接运行节点

```bash
# 确保 roscore 正在运行
roscore &

# 运行监控节点
rosrun yolo_tracker_bridge monitor.py
```

## 配置参数

### Launch文件参数

| 参数名称 | 类型 | 默认值 | 说明 |
|---------|------|--------|------|
| `detections_topic` | string | `/tracker/detections` | 跟踪数据话题名称 |
| `diagnostics_topic` | string | `/diagnostics` | 诊断信息话题名称 |
| `error_log_topic` | string | `/tracker/error_log` | 错误日志话题名称 |
| `update_rate` | double | `5.0` | 仪表盘刷新频率（Hz） |
| `max_error_logs` | int | `5` | 显示的最大日志条数 |

### ROS参数设置

如果直接运行节点，可以通过ROS参数服务器设置：

```bash
rosparam set /yolo_tracker_monitor/detections_topic "/custom/detections"
rosparam set /yolo_tracker_monitor/update_rate 10.0
rosparam set /yolo_tracker_monitor/max_error_logs 10
```

## 仪表盘界面说明

### 界面布局

```
=========================================================================================
                              YOLO Tracker Bridge Monitor                               
                        Last Updated: 2025-11-05 14:30:15.123                          
=========================================================================================

--- [ 1. Overall Status ] ---------------------------------------------------------------
Node Status      : OK
Status Message   : Operating normally
Avg Proc Time    :   12.58 ms  (Threshold: 100.0 ms)
Current FPS      :    9.80 Hz   (Threshold: 5.0 Hz)
TF Failures      : 0
Callback Fails   : 2

--- [ 2. Recent Error Logs (Latest 3) ] -------------------------------------------------
  [1667651410.123] [WARN] [PERFORMANCE_WARNING] Processing time (105.2 ms) exceeds...
  [1667651405.541] [WARN] [TF_TRANSFORM_FAILURE] Failed to transform object...

--- [ 3. Currently Tracked Agents (Total: 4) ] ------------------------------------------
------------------------------------------------------------------------------------------
| ID     | Position (x, y, z)           | Velocity (x, y, z)           | Static | Len   |
------------------------------------------------------------------------------------------
| 101    | (  2.51,   1.03,   0.05)     | (  0.88,  -0.15,   0.00)     | False  | 88    |
| 102    | (  5.12,  -2.45,   0.06)     | (  0.01,   0.02,   0.00)     | True   | 150   |
| 104    | ( -1.33,   0.50,   0.04)     | (  0.00,   0.00,   0.00)     | True   | 24    |
| 105    | (  3.00,  -4.89,   0.05)     | ( -1.20,  -0.21,   0.00)     | False  | 45    |
------------------------------------------------------------------------------------------

--- [ 4. Detailed Statistics ] ----------------------------------------------------------
Callbacks (Received/Processed/Failed)  : 1250 / 1248 / 2
Detections (Rcvd/Proc/Filtered)        : 6250 / 5890 / 360
Tracker (Updates/Failures)             : 1248 / 0
Total Tracks Published                 : 5890
Processing Time (Min/Max)              : 8.25 ms / 125.40 ms
Last Error Type                        : PERFORMANCE_WARNING

=========================================================================================
Press Ctrl+C to exit monitor
=========================================================================================
```

### 状态颜色编码

监控节点使用ANSI颜色代码标识状态：
- **绿色 (OK)**：节点运行正常
- **黄色 (WARN)**：有警告，但仍可运行
- **红色 (ERROR)**：发生错误，需要关注

### 各部分说明

#### 1. Overall Status（总体状态）
显示节点的整体健康状况和关键性能指标：
- **Node Status**：当前状态级别
- **Status Message**：状态描述信息
- **Avg Proc Time**：平均处理时间（毫秒）
- **Current FPS**：当前处理帧率
- **TF Failures**：坐标变换失败累计次数
- **Callback Fails**：回调处理失败累计次数

#### 2. Recent Error Logs（最新错误日志）
显示最近发生的错误和警告消息，帮助快速定位问题。日志格式：
```
[时间戳] [级别] [错误类型] 详细描述
```

#### 3. Currently Tracked Agents（当前跟踪目标）
以表格形式展示所有正在被跟踪的目标：
- **ID**：目标的唯一标识符
- **Position**：3D空间位置 (x, y, z) 单位：米
- **Velocity**：3D速度向量 (x, y, z) 单位：米/秒
- **Static**：是否为静止目标
- **Len**：该目标被持续跟踪的帧数

**注意**：为避免屏幕溢出，默认只显示前10个目标。

#### 4. Detailed Statistics（详细统计）
提供更全面的运行统计数据：
- **Callbacks**：回调统计
- **Detections**：检测目标统计
- **Tracker**：跟踪器更新统计
- **Total Tracks Published**：总共发布的跟踪数据量
- **Processing Time**：处理时间范围
- **Last Error Type**：最近一次错误的类型

## 使用场景

### 1. 开发调试
在开发过程中运行监控节点，实时观察跟踪效果：
```bash
# 终端1：启动跟踪节点
roslaunch yolo_tracker_bridge bridge.launch

# 终端2：启动监控节点
roslaunch yolo_tracker_bridge monitor.launch update_rate:=10.0
```

### 2. 性能分析
观察处理时间和FPS，评估系统性能：
- 如果平均处理时间超过阈值，考虑优化算法
- 如果FPS低于阈值，检查输入数据频率或硬件性能

### 3. 问题诊断
当系统出现异常时，查看错误日志和统计数据：
- **TF Failures增加**：检查坐标系配置
- **Callback Failures增加**：检查消息格式或处理逻辑
- **大量目标被过滤**：检查过滤条件设置

### 4. 长时间运行监控
在实际部署环境中，监控节点稳定性：
```bash
# 后台运行并记录日志
roslaunch yolo_tracker_bridge monitor.launch > monitor.log 2>&1 &
```

## 故障排除

### 问题1：无法连接到话题

**症状**：仪表盘显示 "Waiting for data..." 或 "No agents currently tracked."

**解决方法**：
1. 检查 `yolo_tracker_bridge` 节点是否正在运行：
   ```bash
   rosnode list | grep tracker
   ```

2. 检查话题是否存在：
   ```bash
   rostopic list | grep tracker
   ```

3. 验证话题名称是否匹配：
   ```bash
   rostopic info /tracker/detections
   rostopic info /diagnostics
   rostopic info /tracker/error_log
   ```

### 问题2：刷新率过低或过高

**症状**：界面更新太慢或CPU占用过高

**解决方法**：
调整 `update_rate` 参数：
```bash
# 降低刷新率（降低CPU占用）
roslaunch yolo_tracker_bridge monitor.launch update_rate:=2.0

# 提高刷新率（更实时）
roslaunch yolo_tracker_bridge monitor.launch update_rate:=20.0
```

**建议值**：
- 开发调试：5-10 Hz
- 正常监控：2-5 Hz
- 演示展示：10-20 Hz

### 问题3：错误日志显示不完整

**症状**：重要的错误信息被新消息覆盖

**解决方法**：
增加显示的日志条数：
```bash
roslaunch yolo_tracker_bridge monitor.launch max_error_logs:=20
```

### 问题4：终端显示混乱

**症状**：字符重叠或格式错乱

**解决方法**：
1. 确保终端窗口足够大（建议至少 90 列宽）
2. 重新启动监控节点
3. 尝试不同的终端模拟器

## 高级用法

### 同时监控多个跟踪节点

如果运行多个 `yolo_tracker_bridge` 实例，可以为每个启动一个监控节点：

```bash
# 监控第一个跟踪节点
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/tracker1/detections \
    diagnostics_topic:=/diagnostics \
    error_log_topic:=/tracker1/error_log

# 监控第二个跟踪节点（另一个终端）
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/tracker2/detections \
    diagnostics_topic:=/diagnostics \
    error_log_topic:=/tracker2/error_log
```

### 与RViz配合使用

同时使用RViz进行可视化和终端监控：

```bash
# 终端1：跟踪节点
roslaunch yolo_tracker_bridge bridge.launch

# 终端2：RViz可视化
rviz -d $(rospack find yolo_tracker_bridge)/rviz/tracker.rviz

# 终端3：终端监控
roslaunch yolo_tracker_bridge monitor.launch
```

### 录制监控数据

录制话题数据以便后续分析：

```bash
# 录制所有相关话题
rosbag record /tracker/detections /diagnostics /tracker/error_log -O tracker_monitor.bag

# 回放并监控
rosbag play tracker_monitor.bag &
roslaunch yolo_tracker_bridge monitor.launch
```

## 技术细节

### 线程安全
监控节点使用互斥锁（`threading.Lock`）确保数据访问的线程安全，避免回调函数和显示函数之间的竞态条件。

### 性能影响
监控节点设计为轻量级：
- 异步订阅，不阻塞跟踪节点
- 队列大小适中，避免内存溢出
- 可配置刷新率，平衡实时性和性能

### 消息类型依赖
- `yolo_tracker_msgs/TrackedAgentArray`
- `diagnostic_msgs/DiagnosticArray`
- `std_msgs/String`

### 兼容性
- ROS版本：Noetic（推荐），Melodic
- Python版本：Python 3.6+
- 终端：支持ANSI颜色代码的现代终端

## 参考资源

- [yolo_tracker_bridge 主文档](README.md)
- [错误报告指南](ERROR_REPORTING.md)
- [人员跟踪指南](PERSON_TRACKING_GUIDE.md)
- [ROS Diagnostics](http://wiki.ros.org/diagnostics)

## 常见问题 (FAQ)

**Q: 监控节点会影响跟踪性能吗？**  
A: 几乎不会。监控节点只是订阅者，不会干扰跟踪节点的运行。

**Q: 可以远程监控吗？**  
A: 可以。配置ROS网络后，可以在不同机器上运行监控节点。

**Q: 能否保存监控数据到文件？**  
A: 可以使用输出重定向或 `rosbag` 录制话题数据。

**Q: 为什么有时候看不到跟踪目标？**  
A: 可能是因为当前没有检测到目标，或者检测到的目标被过滤掉了。

**Q: 可以自定义仪表盘显示吗？**  
A: 可以。修改 `monitor.py` 中的 `_print_*` 方法即可。

## 贡献与反馈

如有问题或改进建议，请提交Issue或Pull Request。

---

**最后更新**：2025-11-05  
**版本**：1.0.0

