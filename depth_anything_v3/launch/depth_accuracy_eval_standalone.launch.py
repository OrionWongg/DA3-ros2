"""
depth_accuracy_eval_standalone.launch.py

Launches ONLY the accuracy-evaluation node.  Use this when the Depth Anything V3
inference node is already running in a separate terminal / launch.

Assumptions:
  - DA3 node is running with name  depth_anything_v3
    → publishes predicted depth on  /depth_anything_v3/output/depth_image  (32FC1 m)
  - RealSense camera is publishing
    → /camera/camera/aligned_depth_to_color/image_raw  (16UC1 mm)

Usage:
  ros2 launch depth_anything_v3 depth_accuracy_eval_standalone.launch.py

  # Override the predicted-depth topic (e.g. different node name):
  ros2 launch depth_anything_v3 depth_accuracy_eval_standalone.launch.py \\
      pred_depth_topic:=/my_da3_node/output/depth_image

  # Adjust GT depth range:
  ros2 launch depth_anything_v3 depth_accuracy_eval_standalone.launch.py \\
      gt_min_depth:=0.3  gt_max_depth:=5.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Arguments ──────────────────────────────────────────────────────────────
    pred_depth_topic_arg = DeclareLaunchArgument(
        "pred_depth_topic",
        default_value="/depth_anything_v3/output/depth_image",
        description="Full topic name of the predicted metric depth (32FC1, metres)",
    )
    gt_depth_topic_arg = DeclareLaunchArgument(
        "gt_depth_topic",
        default_value="/camera/camera/aligned_depth_to_color/image_raw",
        description="Full topic name of the GT aligned depth (16UC1, millimetres for RealSense)",
    )
    gt_min_depth_arg = DeclareLaunchArgument(
        "gt_min_depth",
        default_value="0.1",
        description="Minimum valid GT depth [m] (RealSense min ≈ 0.1 m)",
    )
    gt_max_depth_arg = DeclareLaunchArgument(
        "gt_max_depth",
        default_value="10.0",
        description="Maximum valid GT depth [m] (RealSense max ≈ 10 m)",
    )
    error_vis_max_arg = DeclareLaunchArgument(
        "error_vis_max",
        default_value="1.0",
        description="Absolute error [m] that maps to maximum colour in error image",
    )

    # ── Eval node ──────────────────────────────────────────────────────────────
    eval_node = Node(
        package="depth_anything_v3",
        executable="depth_accuracy_eval_main",
        name="depth_accuracy_eval",
        output="screen",
        parameters=[
            {
                "gt_min_depth":           LaunchConfiguration("gt_min_depth"),
                "gt_max_depth":           LaunchConfiguration("gt_max_depth"),
                "gt_depth_scale":         0.001,   # RealSense 16UC1 is in mm → metres
                "sync_queue":             20,
                "sync_slop":              0.05,
                "publish_visualizations": True,
                "log_per_frame":          True,
                "running_avg_window":     30,
                "error_vis_max":          LaunchConfiguration("error_vis_max"),
            }
        ],
        remappings=[
            ("~/input/pred_depth", LaunchConfiguration("pred_depth_topic")),
            ("~/input/gt_depth",   LaunchConfiguration("gt_depth_topic")),
        ],
    )

    return LaunchDescription(
        [
            pred_depth_topic_arg,
            gt_depth_topic_arg,
            gt_min_depth_arg,
            gt_max_depth_arg,
            error_vis_max_arg,
            eval_node,
        ]
    )
