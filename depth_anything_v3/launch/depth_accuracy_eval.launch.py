"""
depth_accuracy_eval.launch.py

Launches both the Depth Anything V3 inference node and the accuracy-evaluation
node side by side.

The inference node receives the colour stream from the RealSense camera and
produces predicted metric depth.  The evaluation node compares that prediction
against the camera's own aligned depth image (ground truth).

Topic wiring:
  RealSense colour   /camera/camera/color/image_raw
                        └─► depth_anything_v3 node
                               └─ ~/output/depth_image (32FC1, m)
                                        │
                                        └─► depth_accuracy_eval node
                                               ◄── /camera/camera/aligned_depth_to_color/image_raw (16UC1, mm)

Usage:
  ros2 launch depth_anything_v3 depth_accuracy_eval.launch.py \\
      engine_path:=/path/to/model.engine
"""

from ament_index_python.packages import get_package_share_directory
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_share = get_package_share_directory("depth_anything_v3")


def generate_launch_description():
    # ── Declare arguments ─────────────────────────────────────────────────────
    engine_path_arg = DeclareLaunchArgument(
        "engine_path",
        default_value=os.path.join(_share, "models", "DA3METRIC-LARGE.fp16-batch1.engine"),
        description="Absolute path to the TensorRT engine file for Depth Anything V3",
    )
    use_compressed_arg = DeclareLaunchArgument(
        "use_compressed",
        default_value="false",
        description="Subscribe to CompressedImage (true) or raw Image (false)",
    )
    gt_min_depth_arg = DeclareLaunchArgument(
        "gt_min_depth",
        default_value="0.1",
        description="Minimum valid GT depth [m] (RealSense min range ≈ 0.1 m)",
    )
    gt_max_depth_arg = DeclareLaunchArgument(
        "gt_max_depth",
        default_value="10.0",
        description="Maximum valid GT depth [m] (RealSense max range ≈ 10 m)",
    )
    error_vis_max_arg = DeclareLaunchArgument(
        "error_vis_max",
        default_value="1.0",
        description="Absolute error [m] that maps to maximum colour in error image",
    )

    # ── Depth Anything V3 inference node ──────────────────────────────────────
    da3_node = Node(
        package="depth_anything_v3",
        executable="depth_anything_v3_main",
        name="depth_anything_v3",
        output="screen",
        parameters=[
            {
                "onnx_path": LaunchConfiguration("engine_path"),
                "precision": "fp16",
                "use_compressed": LaunchConfiguration("use_compressed"),
                "enable_debug": False,
                "point_cloud_downsample_factor": 10,
                "colorize_point_cloud": True,
            }
        ],
        remappings=[
            # Feed RealSense colour image
            ("~/input/image",       "/camera/camera/color/image_raw"),
            ("~/input/camera_info", "/camera/camera/color/camera_info"),
        ],
    )

    # ── Accuracy-evaluation node ───────────────────────────────────────────────
    eval_node = Node(
        package="depth_anything_v3",
        executable="depth_accuracy_eval_main",
        name="depth_accuracy_eval",
        output="screen",
        parameters=[
            {
                "gt_min_depth":           LaunchConfiguration("gt_min_depth"),
                "gt_max_depth":           LaunchConfiguration("gt_max_depth"),
                "gt_depth_scale":         0.001,   # RealSense 16UC1 is in mm
                "sync_queue":             20,
                "sync_slop":              0.05,
                "publish_visualizations": True,
                "log_per_frame":          True,
                "running_avg_window":     30,
                "error_vis_max":          LaunchConfiguration("error_vis_max"),
            }
        ],
        remappings=[
            # Predicted depth from DA3
            ("~/input/pred_depth", "/depth_anything_v3/output/depth_image"),
            # Ground-truth aligned depth from RealSense
            ("~/input/gt_depth",
             "/camera/camera/aligned_depth_to_color/image_raw"),
        ],
    )

    return LaunchDescription(
        [
            engine_path_arg,
            use_compressed_arg,
            gt_min_depth_arg,
            gt_max_depth_arg,
            error_vis_max_arg,
            da3_node,
            eval_node,
        ]
    )
