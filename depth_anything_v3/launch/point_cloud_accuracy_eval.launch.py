"""
point_cloud_accuracy_eval.launch.py

Launches the point-cloud-based accuracy evaluation node.
Compares DA3 point cloud against RealSense point cloud using KD-tree nearest-neighbor.

This approach avoids resolution-mismatch issues by working directly in 3D space.

Usage:
  ros2 launch depth_anything_v3 point_cloud_accuracy_eval.launch.py \\
      pred_cloud_topic:=/depth_anything_v3/output/point_cloud \\
      gt_cloud_topic:=/camera/camera/depth/color/points
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Arguments ──────────────────────────────────────────────────────────────
    pred_cloud_topic_arg = DeclareLaunchArgument(
        "pred_cloud_topic",
        default_value="/depth_anything_v3/output/point_cloud",
        description="Full topic name of predicted point cloud from DA3",
    )
    gt_cloud_topic_arg = DeclareLaunchArgument(
        "gt_cloud_topic",
        default_value="/camera/camera/depth/color/points",
        description="Full topic name of GT point cloud from camera",
    )
    max_search_radius_arg = DeclareLaunchArgument(
        "max_search_radius",
        default_value="0.5",
        description="Max distance for KD-tree nearest-neighbor search [m]",
    )

    # ── Eval node ──────────────────────────────────────────────────────────────
    eval_node = Node(
        package="depth_anything_v3",
        executable="point_cloud_accuracy_eval_main",
        name="point_cloud_accuracy_eval",
        output="screen",
        parameters=[
            {
                "sync_queue":          20,
                "sync_slop":           0.05,
                "log_per_frame":       True,
                "running_avg_window":  30,
                "max_search_radius":   LaunchConfiguration("max_search_radius"),
            }
        ],
        remappings=[
            ("~/input/pred_cloud", LaunchConfiguration("pred_cloud_topic")),
            ("~/input/gt_cloud",   LaunchConfiguration("gt_cloud_topic")),
        ],
    )

    return LaunchDescription(
        [
            pred_cloud_topic_arg,
            gt_cloud_topic_arg,
            max_search_radius_arg,
            eval_node,
        ]
    )
