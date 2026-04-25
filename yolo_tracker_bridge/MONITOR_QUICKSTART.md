# 监控节点快速入门

## 一键启动

最简单的方式启动监控节点：

```bash
cd /path/to/hunterNav/src/yolo_tracker_bridge
./scripts/start_monitor.sh
```

或使用roslaunch：

```bash
roslaunch yolo_tracker_bridge monitor.launch
```

## 5分钟快速上手

### 步骤1：确保跟踪节点正在运行

```bash
# 终端1：启动yolo_tracker_bridge
roslaunch yolo_tracker_bridge bridge.launch
```

### 步骤2：启动监控节点

```bash
# 终端2：启动监控
roslaunch yolo_tracker_bridge monitor.launch
```

### 步骤3：观察仪表盘

你将看到一个实时更新的仪表盘，显示：
- ✅ 节点状态（OK/WARN/ERROR）
- 📊 性能指标（处理时间、FPS）
- 🎯 当前跟踪的所有目标
- 📝 最新的错误日志
- 📈 详细统计数据

## 常用启动方式

### 方式1：使用默认参数（推荐）

```bash
roslaunch yolo_tracker_bridge monitor.launch
```

### 方式2：自定义更新频率

```bash
# 更快的更新（10Hz）- 更实时但占用更多CPU
roslaunch yolo_tracker_bridge monitor.launch update_rate:=10.0

# 更慢的更新（2Hz）- 节省CPU
roslaunch yolo_tracker_bridge monitor.launch update_rate:=2.0
```

### 方式3：显示更多错误日志

```bash
roslaunch yolo_tracker_bridge monitor.launch max_error_logs:=10
```

### 方式4：监控自定义话题

```bash
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/robot1/tracker/detections \
    error_log_topic:=/robot1/tracker/error_log
```

### 方式5：使用配置文件

```bash
# 编辑配置文件
nano config/monitor_params.yaml

# 使用配置文件启动
roslaunch yolo_tracker_bridge monitor_with_config.launch
```

### 方式6：使用便捷脚本

```bash
# 基本使用
./scripts/start_monitor.sh

# 带参数
./scripts/start_monitor.sh --rate 10.0 --logs 10

# 查看帮助
./scripts/start_monitor.sh --help
```

## 仪表盘说明

```
===================================================================================
                         YOLO Tracker Bridge Monitor                               
                    Last Updated: 2025-11-05 14:30:15.123                          
===================================================================================

--- [ 1. Overall Status ] --------------------------------------------------------
Node Status      : OK                          ← 绿色=正常，黄色=警告，红色=错误
Status Message   : Operating normally          ← 状态描述
Avg Proc Time    :   12.58 ms  (Threshold: 100.0 ms)  ← 平均处理时间
Current FPS      :    9.80 Hz   (Threshold: 5.0 Hz)   ← 当前帧率
TF Failures      : 0                           ← 坐标变换失败次数
Callback Fails   : 2                           ← 回调失败次数

--- [ 2. Recent Error Logs (Latest 3) ] ------------------------------------------
  [时间戳] [级别] [错误类型] 详细描述           ← 最新的错误日志

--- [ 3. Currently Tracked Agents (Total: 4) ] -----------------------------------
| ID  | Position (x,y,z) | Velocity (x,y,z) | Static | Len |
---------------------------------------------------------------------------
| 101 | (2.51, 1.03, 0.05) | (0.88, -0.15, 0.00) | False | 88  |  ← 每个跟踪目标
---------------------------------------------------------------------------

--- [ 4. Detailed Statistics ] ---------------------------------------------------
详细的运行统计数据                              ← 回调、检测、跟踪器统计
===================================================================================
```

## 常见使用场景

### 🔍 场景1：日常开发调试

```bash
# 适中的更新频率，平衡性能和实时性
roslaunch yolo_tracker_bridge monitor.launch update_rate:=5.0
```

### ⚡ 场景2：性能调优

```bash
# 高频更新，观察性能指标变化
roslaunch yolo_tracker_bridge monitor.launch update_rate:=15.0 max_error_logs:=10
```

### 🏭 场景3：生产环境监控

```bash
# 低频更新，降低CPU占用
roslaunch yolo_tracker_bridge monitor.launch update_rate:=1.0 max_error_logs:=3
```

### 🤖 场景4：多机器人系统

```bash
# 机器人1
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/robot1/tracker/detections \
    error_log_topic:=/robot1/tracker/error_log

# 机器人2（另一个终端）
roslaunch yolo_tracker_bridge monitor.launch \
    detections_topic:=/robot2/tracker/detections \
    error_log_topic:=/robot2/tracker/error_log
```

## 快速故障排查

### ❌ 问题：显示 "Waiting for data..."

**原因**：无法接收到跟踪数据

**解决**：
```bash
# 1. 检查跟踪节点是否运行
rosnode list | grep tracker

# 2. 检查话题是否存在
rostopic list | grep tracker

# 3. 查看话题数据
rostopic echo /tracker/detections
```

### ❌ 问题：仪表盘刷新太慢

**解决**：
```bash
# 提高更新频率
roslaunch yolo_tracker_bridge monitor.launch update_rate:=10.0
```

### ❌ 问题：终端显示混乱

**解决**：
1. 扩大终端窗口（至少90列宽）
2. 重启监控节点
3. 使用不同的终端模拟器

## 键盘快捷键

- **Ctrl+C**：退出监控节点
- **Ctrl+L**：清屏（在某些终端中）

## 文件结构

```
yolo_tracker_bridge/
├── scripts/
│   ├── monitor.py              ← 主监控程序
│   └── start_monitor.sh        ← 便捷启动脚本
├── launch/
│   ├── monitor.launch          ← 标准launch文件
│   └── monitor_with_config.launch  ← 使用配置文件的launch
├── config/
│   └── monitor_params.yaml     ← 监控参数配置文件
└── docs/
    ├── MONITOR_GUIDE.md        ← 详细使用指南
    └── MONITOR_QUICKSTART.md   ← 本文档
```

## 下一步

- 📖 阅读[完整使用指南](MONITOR_GUIDE.md)了解更多功能
- ⚙️ 编辑`config/monitor_params.yaml`自定义配置
- 🔧 根据需要修改`scripts/monitor.py`添加自定义功能

## 获取帮助

- 查看启动脚本帮助：`./scripts/start_monitor.sh --help`
- 查看详细文档：[MONITOR_GUIDE.md](MONITOR_GUIDE.md)
- 查看错误报告：[ERROR_REPORTING.md](ERROR_REPORTING.md)

---

**提示**：保持终端窗口足够大（建议至少90列宽，40行高）以获得最佳显示效果。

**祝你使用愉快！** 🚀

