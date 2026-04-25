# YOLO Tracker Bridge - 错误报告系统文档

## 概述

本文档描述了为 `yolo_tracker_bridge` 节点添加的详细错误报告机制。该系统提供全面的错误跟踪、诊断和性能监控功能。

## 主要功能

### 1. 错误类型分类

系统定义了以下错误类型（`ErrorType` 枚举）：

- **INITIALIZATION_FAILURE**: 初始化失败
- **TRACKER_INITIALIZATION_FAILURE**: 跟踪器初始化失败
- **TF_TRANSFORM_FAILURE**: TF坐标变换失败
- **TRACKER_UPDATE_FAILURE**: 跟踪器更新失败
- **PUBLISH_FAILURE**: 消息发布失败
- **LOW_CONFIDENCE_DETECTION**: 低置信度检测（被过滤）
- **INVALID_INPUT_DATA**: 无效输入数据
- **PERFORMANCE_WARNING**: 性能警告
- **CALLBACK_EXCEPTION**: 回调函数异常
- **TRACKER_EXCEPTION**: 跟踪器异常

### 2. 详细错误统计

系统自动收集以下统计信息：

#### 回调统计
- 总接收回调数 (`total_callbacks_received`)
- 成功处理回调数 (`total_callbacks_processed`)
- 失败回调数 (`total_callbacks_failed`)
- 回调成功率

#### 检测统计
- 总接收检测数 (`total_detections_received`)
- 成功处理检测数 (`total_detections_processed`)
- 过滤的检测数 (`total_detections_filtered`)
- TF变换失败数 (`total_tf_failures`)
- 检测处理率

#### 跟踪器统计
- 总更新次数 (`total_tracker_updates`)
- 失败更新次数 (`total_tracker_failures`)
- 发布的轨迹总数 (`total_tracks_published`)
- 跟踪器成功率

#### 性能统计
- 平均处理时间 (ms)
- 最小处理时间 (ms)
- 最大处理时间 (ms)
- 实时FPS计算

### 3. ROS 诊断消息发布

系统通过标准ROS诊断话题 `/diagnostics` 发布 `diagnostic_msgs/DiagnosticArray` 消息：

**诊断状态级别：**
- **OK**: 正常运行
- **WARN**: 警告（高TF失败率、处理时间超阈值等）
- **ERROR**: 错误（初始化失败、高回调失败率等）

**包含的键值对信息：**
- 所有统计计数器
- 性能指标
- 最后一次错误的详细信息
- 各类型错误的计数

### 4. 错误日志发布

系统通过 `/tracker/error_log` 话题发布 `std_msgs/String` 消息，包含：
- 时间戳
- 错误级别 (ERROR/WARN/INFO)
- 错误类型
- 详细错误消息

### 5. 性能监控和警告

系统自动监控以下性能指标并在超出阈值时发出警告：

- **处理时间**: 默认阈值 100ms
- **FPS**: 默认最小值 5.0 FPS

## 配置参数

在 `bridge_params.yaml` 中添加以下配置：

```yaml
# Error Reporting and Diagnostics Configuration
diagnostics:
  enable_diagnostics: true                  # 启用/禁用诊断发布
  diagnostics_publish_rate: 1.0             # 诊断发布频率 (Hz)
  
  # Performance thresholds for warnings
  performance_time_threshold_ms: 100.0      # 处理时间警告阈值 (ms)
  performance_fps_threshold: 5.0            # FPS警告阈值
```

## 使用方法

### 1. 监听诊断消息

```bash
# 查看标准诊断信息
rostopic echo /diagnostics

# 查看详细错误日志
rostopic echo /tracker/error_log
```

### 2. 使用 rqt_runtime_monitor

```bash
# 启动运行时监控器（可视化诊断信息）
rqt_runtime_monitor
```

### 3. 查看错误统计摘要

错误统计会在以下时刻输出到ROS日志：
- 节点启动时
- 节点关闭时（析构函数）
- 发生关键错误时

查看方法：
```bash
# 实时查看ROS日志
rostopic echo /rosout

# 或查看节点输出
rosnode info /yolo_tracker_bridge_node
```

### 4. 程序化访问统计数据

诊断消息包含所有统计信息，可以通过订阅 `/diagnostics` 话题获取：

```python
import rospy
from diagnostic_msgs.msg import DiagnosticArray

def diagnostics_callback(msg):
    for status in msg.status:
        if status.name == "yolo_tracker_bridge":
            print(f"Status: {status.level}")
            print(f"Message: {status.message}")
            for kv in status.values:
                print(f"  {kv.key}: {kv.value}")

rospy.Subscriber("/diagnostics", DiagnosticArray, diagnostics_callback)
```

## 错误处理流程

### 1. 回调异常处理

所有回调函数都包含完整的异常捕获：
- 初始化状态检查
- 输入数据验证
- Try-catch 包装
- 详细错误报告
- 统计信息更新

### 2. TF变换错误

每个TF变换失败都会：
- 记录详细的变换信息（源帧、目标帧）
- 增加TF失败计数
- 输出警告日志
- 跳过该检测继续处理其他检测

### 3. 跟踪器异常

跟踪器更新中的异常分类处理：
- OpenCV 异常（`cv::Exception`）
- 标准C++异常（`std::exception`）
- 未知异常（`...`）

每种异常都会记录详细信息并更新相应统计。

## 性能影响

错误报告系统设计为低开销：

- **互斥锁保护**: 使用 `std::mutex` 保护统计数据访问
- **异步发布**: 诊断信息通过定时器异步发布（默认1Hz）
- **条件编译**: 可通过配置完全禁用诊断功能
- **最小化日志**: 只在必要时输出详细日志

预计性能影响：< 1% CPU 开销

## 故障排查指南

### 高TF失败率

**症状**: `total_tf_failures` 高
**可能原因**:
- TF树不完整
- 帧之间缺少变换
- 时间戳不同步

**解决方法**:
```bash
# 检查TF树
rosrun tf view_frames
# 或
rosrun rqt_tf_tree rqt_tf_tree
```

### 高回调失败率

**症状**: `total_callbacks_failed` 高
**可能原因**:
- 初始化未完成
- 输入数据格式错误
- 内存不足

**解决方法**:
- 检查节点日志中的具体错误消息
- 验证输入话题的消息格式
- 监控系统资源使用

### 处理时间超阈值

**症状**: 频繁出现 `PERFORMANCE_WARNING`
**可能原因**:
- 检测数量过多
- CPU负载高
- 算法参数需要优化

**解决方法**:
- 降低输入帧率
- 减少最大检测数 (`max_detections_per_frame`)
- 调整跟踪器参数（如 `tracker_max_trace_length`）

### FPS过低

**症状**: FPS低于阈值警告
**可能原因**:
- 上游节点发布频率低
- 网络延迟
- 处理时间过长

**解决方法**:
- 检查输入话题的发布频率
- 优化网络配置
- 降低处理复杂度

## 示例输出

### 正常运行的诊断输出

```
[yolo_tracker_bridge/INFO] ========== YoloTrackerBridge Error Statistics ==========
[yolo_tracker_bridge/INFO] Callbacks:
[yolo_tracker_bridge/INFO]   - Total received: 1000
[yolo_tracker_bridge/INFO]   - Successfully processed: 998
[yolo_tracker_bridge/INFO]   - Failed: 2
[yolo_tracker_bridge/INFO]   - Success rate: 99.80%
[yolo_tracker_bridge/INFO] Detections:
[yolo_tracker_bridge/INFO]   - Total received: 15432
[yolo_tracker_bridge/INFO]   - Successfully processed: 14890
[yolo_tracker_bridge/INFO]   - Filtered (low confidence): 490
[yolo_tracker_bridge/INFO]   - TF transformation failures: 52
[yolo_tracker_bridge/INFO]   - Process rate: 96.49%
[yolo_tracker_bridge/INFO] Tracker:
[yolo_tracker_bridge/INFO]   - Total updates: 998
[yolo_tracker_bridge/INFO]   - Failed updates: 0
[yolo_tracker_bridge/INFO]   - Total tracks published: 23456
[yolo_tracker_bridge/INFO]   - Tracker success rate: 100.00%
[yolo_tracker_bridge/INFO] Performance:
[yolo_tracker_bridge/INFO]   - Average processing time: 12.345 ms
[yolo_tracker_bridge/INFO]   - Min processing time: 8.123 ms
[yolo_tracker_bridge/INFO]   - Max processing time: 45.678 ms
[yolo_tracker_bridge/INFO] =======================================================
```

## 架构设计

### 类结构

```cpp
class YoloTrackerBridge {
private:
    // Error reporting components
    ErrorStatistics error_stats_;           // 错误统计数据
    PerformanceMetrics performance_metrics_; // 性能指标
    std::mutex error_stats_mutex_;          // 线程安全保护
    
    ros::Publisher diagnostics_publisher_;   // 诊断消息发布器
    ros::Publisher error_log_publisher_;     // 错误日志发布器
    ros::Timer diagnostics_timer_;          // 定时器
    
    // Error reporting methods
    void reportError(...);                  // 报告错误
    void publishDiagnostics();              // 发布诊断信息
    void checkPerformanceMetrics(...);      // 检查性能指标
    void printErrorStatistics();            // 打印统计摘要
    void diagnosticsTimerCallback(...);     // 定时器回调
    std::string errorTypeToString(...);     // 错误类型转字符串
};
```

### 数据流

```
检测输入 → 回调函数 (统计更新) 
           ↓
    错误检测 & 异常捕获
           ↓
    reportError() (记录详细信息)
           ↓
    更新 ErrorStatistics
           ↓
    ROS日志 & 错误日志话题
    
定时器 → publishDiagnostics()
           ↓
    生成 DiagnosticArray
           ↓
    发布到 /diagnostics
```

## 扩展建议

如需进一步扩展错误报告系统，建议考虑：

1. **添加错误历史记录**: 保存最近N个错误的完整上下文
2. **错误率趋势分析**: 计算移动平均和趋势
3. **自动恢复机制**: 某些错误类型的自动重试或重置
4. **可配置的警报阈值**: 不同错误类型的独立阈值
5. **性能剖析**: 更细粒度的性能测量（各子函数）
6. **可视化工具**: 创建rqt插件用于实时监控

## 参考资料

- ROS Diagnostics: http://wiki.ros.org/diagnostics
- diagnostic_msgs: http://docs.ros.org/api/diagnostic_msgs/html/index-msg.html
- rqt_runtime_monitor: http://wiki.ros.org/rqt_runtime_monitor

## 版本信息

- 添加日期: 2025-11-02
- 兼容性: ROS Melodic/Noetic
- 依赖: diagnostic_msgs, std_msgs


