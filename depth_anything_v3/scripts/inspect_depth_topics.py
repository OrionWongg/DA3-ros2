#!/usr/bin/env python3
"""
Inspect RealSense depth and aligned depth topics.
Prints: resolution, encoding, fps, min/max depth values.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
import numpy as np
import cv2
from cv_bridge import CvBridge
from collections import deque
import time

class DepthInspector(Node):
    def __init__(self):
        super().__init__('depth_inspector')
        self.bridge = CvBridge()
        self.frame_count = {
            'color': 0,
            'depth_raw': 0,
            'depth_aligned': 0,
            'color_info': 0,
        }
        self.last_time = time.time()
        
        # Subscribers
        self.sub_color = self.create_subscription(
            Image, '/camera/camera/color/image_raw',
            self.on_color, 10)
        self.sub_depth_raw = self.create_subscription(
            Image, '/camera/camera/depth/image_rect_raw',
            self.on_depth_raw, 10)
        self.sub_depth_aligned = self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw',
            self.on_depth_aligned, 10)
        self.sub_color_info = self.create_subscription(
            CameraInfo, '/camera/camera/color/camera_info',
            self.on_color_info, 10)
        
        self.get_logger().info(
            "Subscribing to:\n"
            "  - /camera/camera/color/image_raw\n"
            "  - /camera/camera/depth/image_rect_raw\n"
            "  - /camera/camera/aligned_depth_to_color/image_raw\n"
            "  - /camera/camera/color/camera_info\n"
            "Waiting for messages...")
        
        # Periodic report
        self.create_timer(2.0, self.on_timer)

    def on_color(self, msg: Image):
        self.frame_count['color'] += 1
        if self.frame_count['color'] == 1:
            self.get_logger().info(
                f"\n✓ COLOR IMAGE:\n"
                f"  - Encoding: {msg.encoding}\n"
                f"  - Resolution: {msg.width} × {msg.height}\n"
                f"  - Step (bytes per row): {msg.step}\n"
                f"  - Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")

    def on_depth_raw(self, msg: Image):
        self.frame_count['depth_raw'] += 1
        if self.frame_count['depth_raw'] == 1:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            valid_mask = cv_img > 0
            if valid_mask.any():
                min_val = cv_img[valid_mask].min()
                max_val = cv_img[valid_mask].max()
                mean_val = cv_img[valid_mask].mean()
                self.get_logger().info(
                    f"\n✓ DEPTH RAW (depth/image_rect_raw):\n"
                    f"  - Encoding: {msg.encoding}\n"
                    f"  - Resolution: {msg.width} × {msg.height}\n"
                    f"  - Step (bytes per row): {msg.step}\n"
                    f"  - Data type (inferred): {cv_img.dtype}\n"
                    f"  - Depth range (valid pixels): {min_val} ~ {max_val}\n"
                    f"  - Mean depth (valid): {mean_val:.2f}\n"
                    f"  - Valid pixels: {valid_mask.sum()} / {valid_mask.size}\n"
                    f"  - Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")
            else:
                self.get_logger().warn("  - All pixels are zero (invalid)")

    def on_depth_aligned(self, msg: Image):
        self.frame_count['depth_aligned'] += 1
        if self.frame_count['depth_aligned'] == 1:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            valid_mask = cv_img > 0
            if valid_mask.any():
                min_val = cv_img[valid_mask].min()
                max_val = cv_img[valid_mask].max()
                mean_val = cv_img[valid_mask].mean()
                self.get_logger().info(
                    f"\n✓ ALIGNED DEPTH (aligned_depth_to_color/image_raw):\n"
                    f"  - Encoding: {msg.encoding}\n"
                    f"  - Resolution: {msg.width} × {msg.height}\n"
                    f"  - Step (bytes per row): {msg.step}\n"
                    f"  - Data type (inferred): {cv_img.dtype}\n"
                    f"  - Depth range (valid pixels): {min_val} ~ {max_val}\n"
                    f"  - Mean depth (valid): {mean_val:.2f}\n"
                    f"  - Valid pixels: {valid_mask.sum()} / {valid_mask.size}\n"
                    f"  - Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}")
            else:
                self.get_logger().warn("  - All pixels are zero (invalid)")

    def on_color_info(self, msg: CameraInfo):
        self.frame_count['color_info'] += 1
        if self.frame_count['color_info'] == 1:
            self.get_logger().info(
                f"\n✓ CAMERA INFO (color/camera_info):\n"
                f"  - Resolution: {msg.width} × {msg.height}\n"
                f"  - fx={msg.k[0]:.2f}, fy={msg.k[4]:.2f}\n"
                f"  - cx={msg.k[2]:.2f}, cy={msg.k[5]:.2f}\n"
                f"  - Distortion model: {msg.distortion_model}\n"
                f"  - Distortion coeffs: {len(msg.d)} values")

    def on_timer(self):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now
        
        fps_color = self.frame_count['color'] / dt if dt > 0 else 0
        fps_depth_aligned = self.frame_count['depth_aligned'] / dt if dt > 0 else 0
        
        self.get_logger().info(
            f"\n━━ FRAME RATES (last 2s) ━━\n"
            f"  Color:          {fps_color:.1f} fps ({self.frame_count['color']} frames)\n"
            f"  Aligned Depth:  {fps_depth_aligned:.1f} fps ({self.frame_count['depth_aligned']} frames)\n"
            f"  Camera Info:    {self.frame_count['color_info']} updates\n"
            f"  Depth Raw:      {self.frame_count['depth_raw']} updates")
        
        # Reset
        for key in self.frame_count:
            self.frame_count[key] = 0


def main(args=None):
    rclpy.init(args=args)
    node = DepthInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[Ctrl-C] Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
