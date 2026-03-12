// Copyright 2025 HKU Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DEPTH_ANYTHING_V3__DEPTH_ACCURACY_EVAL_NODE_HPP_
#define DEPTH_ANYTHING_V3__DEPTH_ACCURACY_EVAL_NODE_HPP_

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <memory>
#include <string>
#include <vector>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>

namespace depth_anything_v3
{

/**
 * @brief Node that compares Depth Anything V3 predictions against
 *        ground-truth depth from an RGB-D camera (e.g. RealSense aligned depth).
 *
 * Subscriptions:
 *   ~/input/pred_depth   – predicted depth map (sensor_msgs/Image, 32FC1, metres)
 *   ~/input/gt_depth     – ground-truth depth  (sensor_msgs/Image, 16UC1, mm)
 *
 * Publications:
 *   ~/output/error_image      – colour-mapped absolute error image  (bgr8)
 *   ~/output/comparison_image – side-by-side pred | gt | error       (bgr8)
 *   ~/output/metrics          – Float64MultiArray with numeric metrics
 *   ~/output/metrics_text     – String containing a human-readable report
 */
class DepthAccuracyEvalNode : public rclcpp::Node
{
public:
  explicit DepthAccuracyEvalNode(const rclcpp::NodeOptions & options);

  /// Metrics computed every frame.  Accessible for testing.
  struct Metrics
  {
    double mae{0.0};           ///< Mean Absolute Error [m]
    double rmse{0.0};          ///< Root Mean Square Error [m]
    double abs_rel{0.0};       ///< Mean |pred-gt|/gt
    double sq_rel{0.0};        ///< Mean (pred-gt)^2/gt
    double log_rmse{0.0};      ///< RMSE of log(pred)-log(gt)
    double delta1{0.0};        ///< % pixels where max(pred/gt,gt/pred) < 1.25
    double delta2{0.0};        ///< % pixels where max(pred/gt,gt/pred) < 1.25^2
    double delta3{0.0};        ///< % pixels where max(pred/gt,gt/pred) < 1.25^3
    int valid_pixels{0};       ///< Number of valid pixel pairs used
  };

private:
  // ── Parameters ──────────────────────────────────────────────────────────────
  struct NodeParam
  {
    double gt_min_depth{0.1};           ///< Discard GT pixels below this [m]
    double gt_max_depth{10.0};          ///< Discard GT pixels above this [m]
    double gt_depth_scale{0.001};       ///< Scale from raw GT units → metres (default 1e-3 for mm→m)
    int    sync_queue{20};              ///< ApproximateTime queue depth
    double sync_slop{0.05};             ///< ApproximateTime time slop [s]
    bool   publish_visualizations{true};
    bool   log_per_frame{true};
    int    running_avg_window{30};      ///< Frames for rolling-average stats
    int    colormap{cv::COLORMAP_JET};  ///< cv::ColormapTypes value
    double error_vis_max{1.0};          ///< Max error [m] mapped to full colour
  };
  NodeParam param_;

  // ── Synchronised subscribers ────────────────────────────────────────────────
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image,   // pred depth
      sensor_msgs::msg::Image>;  // gt depth

  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> sub_pred_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> sub_gt_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  // ── Publishers ──────────────────────────────────────────────────────────────
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr           pub_error_image_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr           pub_comparison_image_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr  pub_metrics_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr             pub_metrics_text_;

  // ── Callback ────────────────────────────────────────────────────────────────
  void onSyncedImages(
    const sensor_msgs::msg::Image::ConstSharedPtr & pred_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & gt_msg);

  // ── Helpers ─────────────────────────────────────────────────────────────────
  Metrics computeMetrics(const cv::Mat & pred_m, const cv::Mat & gt_m) const;

  cv::Mat buildColourDepth(const cv::Mat & depth_m,
                           double min_d, double max_d) const;

  cv::Mat buildErrorImage(const cv::Mat & abs_error_m) const;

  std::string formatMetrics(const Metrics & m) const;

  // ── Rolling average ──────────────────────────────────────────────────────
  std::deque<Metrics>  history_;
  Metrics              avg_;
  void updateRunningAvg(const Metrics & m);
};

}  // namespace depth_anything_v3

#endif  // DEPTH_ANYTHING_V3__DEPTH_ACCURACY_EVAL_NODE_HPP_
