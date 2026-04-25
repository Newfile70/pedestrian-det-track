#!/usr/bin/env python3

# Copyright (C) 2023 Test Subscriber for Tracked Objects

import rospy
import sys
from datetime import datetime
from yolo_msgs.msg import TrackedObjectArray


class TrackedObjectsTestSubscriber:
    """
    测试订阅者节点：用于验证 Mask2PointNode 发布的三维目标信息
    
    主要功能：
    1. 订阅 /tracked_objects_3d 话题
    2. 接收 TrackedObjectArray 消息
    3. 在终端清晰地打印每帧的检测结果
    4. 提供统计信息和错误处理
    
    使用场景：
    - 验证 Mask2PointNode 的发布功能是否正常工作
    - 实时监控系统中物体检测和定位的结果
    - 调试和性能评估
    """
    
    def __init__(self):
        """初始化测试订阅者节点"""
        try:
            # 初始化ROS节点
            rospy.init_node('tracked_objects_test_subscriber', anonymous=True)
            rospy.loginfo(f"[{rospy.get_name()}] Starting tracked objects test subscriber...")
            
            # 统计信息
            self.total_frames_received = 0
            self.total_objects_received = 0
            self.start_time = rospy.Time.now()
            
            # 创建订阅者
            self.subscriber = rospy.Subscriber(
                '/tracked_objects_3d',
                TrackedObjectArray,
                self.tracked_objects_callback,
                queue_size=10
            )
            
            rospy.loginfo(f"[{rospy.get_name()}] Successfully subscribed to /tracked_objects_3d")
            rospy.loginfo(f"[{rospy.get_name()}] Waiting for tracked objects data...")
            rospy.loginfo("=" * 80)
            
        except Exception as e:
            rospy.logfatal(f"[{rospy.get_name()}] Fatal error during initialization: {e}")
            sys.exit(1)
    
    def tracked_objects_callback(self, msg):
        """
        处理接收到的 TrackedObjectArray 消息的回调函数
        
        Args:
            msg (TrackedObjectArray): 包含当前帧所有三维目标信息的消息
        """
        try:
            # 更新统计信息
            self.total_frames_received += 1
            num_objects = len(msg.objects)
            self.total_objects_received += num_objects
            
            # 获取时间戳信息
            timestamp_str = self._format_timestamp(msg.header.stamp)
            frame_id = msg.header.frame_id
            
            # 打印帧头信息
            print("=" * 80)
            print(f"--- New Frame Received at {timestamp_str} ---")
            print(f"Frame ID: {frame_id}")
            print(f"Found {num_objects} objects:")
            
            if num_objects == 0:
                print("  (No objects detected in this frame)")
            else:
                # 遍历并打印每个物体的信息
                for i, obj in enumerate(msg.objects, 1):
                    # 格式化位置信息，保留3位小数
                    position_str = f"({obj.position.x:.3f}, {obj.position.y:.3f}, {obj.position.z:.3f})"
                    
                    # 格式化置信度，保留2位小数
                    score_str = f"{obj.score:.2f}"
                    
                    # 打印物体信息
                    print(f"  {i}. ID: {obj.id} | Class: {obj.class_name} | "
                          f"Score: {score_str} | Position(x,y,z): {position_str}")
            
            print("-" * 80)
            
            # 每10帧打印一次统计信息
            if self.total_frames_received % 10 == 0:
                self._print_statistics()
                
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Error in callback: {e}")
    
    def _format_timestamp(self, ros_time):
        """
        将ROS时间戳格式化为可读的字符串
        
        Args:
            ros_time (rospy.Time): ROS时间戳
            
        Returns:
            str: 格式化的时间戳字符串
        """
        try:
            # 将ROS时间转换为Python datetime
            timestamp = ros_time.to_sec()
            dt = datetime.fromtimestamp(timestamp)
            return dt.strftime("%H:%M:%S.%f")[:-3]  # 保留毫秒，移除微秒
        except Exception:
            return str(ros_time)
    
    def _print_statistics(self):
        """打印统计信息"""
        try:
            elapsed_time = (rospy.Time.now() - self.start_time).to_sec()
            avg_objects_per_frame = (self.total_objects_received / self.total_frames_received 
                                   if self.total_frames_received > 0 else 0)
            frame_rate = (self.total_frames_received / elapsed_time 
                         if elapsed_time > 0 else 0)
            
            print(f"📊 STATISTICS (after {self.total_frames_received} frames):")
            print(f"   • Total objects received: {self.total_objects_received}")
            print(f"   • Average objects per frame: {avg_objects_per_frame:.1f}")
            print(f"   • Frame rate: {frame_rate:.1f} Hz")
            print(f"   • Runtime: {elapsed_time:.1f} seconds")
            print("=" * 80)
            
        except Exception as e:
            rospy.logwarn(f"[{rospy.get_name()}] Error computing statistics: {e}")
    
    def run(self):
        """运行主循环"""
        try:
            rospy.loginfo(f"[{rospy.get_name()}] Test subscriber is running...")
            rospy.loginfo("Press Ctrl+C to stop")
            
            # 主循环 - 等待消息
            rospy.spin()
            
        except rospy.ROSInterruptException:
            rospy.loginfo(f"[{rospy.get_name()}] Received shutdown signal")
        except KeyboardInterrupt:
            rospy.loginfo(f"[{rospy.get_name()}] Received keyboard interrupt")
        except Exception as e:
            rospy.logerr(f"[{rospy.get_name()}] Unexpected error: {e}")
        finally:
            # 打印最终统计信息
            print("\n" + "=" * 80)
            print("📈 FINAL STATISTICS:")
            self._print_statistics()
            rospy.loginfo(f"[{rospy.get_name()}] Test subscriber shutting down...")


if __name__ == '__main__':
    try:
        # 创建并运行测试订阅者
        subscriber = TrackedObjectsTestSubscriber()
        subscriber.run()
        
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal(f"Fatal error: {e}")
        sys.exit(1) 