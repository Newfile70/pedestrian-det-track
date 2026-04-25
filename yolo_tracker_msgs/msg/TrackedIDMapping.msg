# yolo_tracker_msgs/msg/TrackedIDMapping.msg
string original_id   # 原始检测ID
uint64 tracked_id    # 跟踪后的ID
bool is_active       # 此ID当前是否处于活跃跟踪状态
