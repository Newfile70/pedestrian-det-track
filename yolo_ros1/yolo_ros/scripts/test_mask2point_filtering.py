#!/usr/bin/env python3

"""
测试脚本：演示mask2point_node的邻域滤波功能
"""

import rospy
import numpy as np
from mask2point_node import Mask2PointNode

def test_filtering_functionality():
    """测试邻域滤波功能"""
    rospy.init_node('test_mask2point_filtering', anonymous=True)
    
    # 创建节点实例
    node = Mask2PointNode()
    
    # 等待一些时间以确保点云数据可用
    rospy.loginfo("等待点云数据...")
    rospy.sleep(2.0)
    
    # 测试配置参数
    rospy.loginfo("测试配置参数...")
    node.set_filtering_parameters(radius=6, depth_threshold=0.15)
    params = node.get_filtering_parameters()
    rospy.loginfo(f"当前滤波参数: {params}")
    
    # 测试各种像素坐标的三维点查询
    test_pixels = [
        (320, 240),  # 图像中心
        (100, 100),  # 左上角区域
        (500, 400),  # 右下角区域
        (50, 50),    # 边缘区域
    ]
    
    for u, v in test_pixels:
        rospy.loginfo(f"测试像素 ({u}, {v}):")
        
        # 使用改进的查询方法
        point_3d = node.get_3d_point_from_2d(u, v)
        
        if point_3d is not None:
            rospy.loginfo(f"  -> 3D坐标: ({point_3d[0]:.3f}, {point_3d[1]:.3f}, {point_3d[2]:.3f})")
        else:
            rospy.logwarn(f"  -> 无法获取3D坐标")
    
    # 测试质心存储功能
    rospy.loginfo("测试质心存储功能...")
    centroids = node.get_all_centroids()
    rospy.loginfo(f"当前存储的质心数量: {node.get_centroid_count()}")
    
    if centroids:
        for detection_id, centroid_info in centroids.items():
            rospy.loginfo(f"检测ID {detection_id}: 质心({centroid_info['x']:.1f}, {centroid_info['y']:.1f})")
            
            # 测试从质心获取3D坐标
            point_3d_info = node.get_3d_point_from_centroid(detection_id)
            if point_3d_info:
                rospy.loginfo(f"  -> 3D坐标: ({point_3d_info['x']:.3f}, {point_3d_info['y']:.3f}, {point_3d_info['z']:.3f})")
                rospy.loginfo(f"  -> 类别: {point_3d_info['class_name']}, 置信度: {point_3d_info['score']:.2f}")
    
    rospy.loginfo("测试完成！")

if __name__ == '__main__':
    try:
        test_filtering_functionality()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"测试出错: {e}") 