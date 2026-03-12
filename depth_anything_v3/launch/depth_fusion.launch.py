"""
depth_fusion.launch.py

Launches the DepthFusion node that merges:
  - RealSense aligned_depth_to_color  (accurate: 0.1 ~ 3.0 m)
  - Depth Anything V3 predicted depth (fills in beyond 3.0 m)

Result topic: /depth_fusion/output/fused_depth  (32FC1, metres)

The node expects both sources running. Start the RealSense driver and
the DA3 inference node first, then launch this file.

Usage:
  ros2 launch depth_anything_v3 depth_fusion.launch.py

  # With bag replay (both sources in the bag):
  ros2 bag play <bag_path> &
  ros2 launch depth_anything_v3 depth_fusion.launch.py

  # Override threshold:
  ros2 launch depth_anything_v3 depth_fusion.launch.py gt_max_depth:=5.0
"""

from ament_index_python.packages import get_package_share_directory
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Arguments ──────────────────────────────────────────────────────────────
    gt_depth_topic_arg = DeclareLaunchArgument(
        "gt_depth_topic",
        default_value="/camera/camera/aligned_depth_to_color/image_raw",
        description="RealSense aligned depth topic (16UC1, mm)",
    )
    pred_depth_topic_arg = DeclareLaunchArgument(
        "pred_depth_topic",
        default_value="/depth_anything_v3/output/depth_image",
        description="DA3 predicted depth topic (32FC1, metres)",
    )
    gt_max_depth_arg = DeclareLaunchArgument(
        "gt_max_depth",
        default_value="3.0",
        description="Threshold [m]: use RealSense below this, DA3 above",
    )
    vis_max_depth_arg = DeclareLaunchArgument(
        "vis_max_depth",
        default_value="10.0",
        description="Max depth [m] for false-colour visualisation",
    )
    blend_range_arg = DeclareLaunchArgument(
        "blend_range",
        default_value="0.5",
        description="Depth range [m] over which GT and DA3 are blended at the threshold",
    )

    # ── Fusion node ────────────────────────────────────────────────────────────
    fusion_node = Node(
        package="depth_anything_v3",
        executable="depth_fusion_main",
        name="depth_fusion",
        output="screen",
        parameters=[
            {
                # RealSense 16UC1 is in millimetres
                "gt_scale":               0.001,
                "gt_min_depth":           0.1,
                "gt_max_depth":           LaunchConfiguration("gt_max_depth"),
                "da3_min_depth":          0.0,
                "sync_queue":             20,
                "sync_slop":              0.05,
                "publish_visualization":  True,
                "vis_min_depth":          0.1,
                "vis_max_depth":          LaunchConfiguration("vis_max_depth"),
                "blend_range":            LaunchConfiguration("blend_range"),
            }
        ],
        remappings=[
            ("~/input/gt_depth",   LaunchConfiguration("gt_depth_topic")),
            ("~/input/pred_depth", LaunchConfiguration("pred_depth_topic")),
        ],
    )

    return LaunchDescription(
        [
            gt_depth_topic_arg,
            pred_depth_topic_arg,
            gt_max_depth_arg,
            vis_max_depth_arg,
            blend_range_arg,
            fusion_node,
        ]
    )
