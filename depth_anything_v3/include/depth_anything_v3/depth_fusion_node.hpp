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

#ifndef DEPTH_ANYTHING_V3__DEPTH_FUSION_NODE_HPP_
#define DEPTH_ANYTHING_V3__DEPTH_FUSION_NODE_HPP_

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>

namespace depth_anything_v3
{

/**
 * @brief Fuses RealSense aligned depth with Depth Anything V3 predicted depth.
 *
 * Strategy:
 *   - 0.1 m ~ threshold_m  : use RealSense aligned depth (accurate range)
 *   - threshold_m ~ max     : use DA3 predicted depth (long range)
 *   - invalid in both       : output 0 (unknown)
 *
 * The two depth images may differ in resolution; DA3 output is upscaled
 * (nearest-neighbour) to the RealSense aligned depth resolution before fusion.
 *
 * Subscriptions (remappable):
 *   ~/input/gt_depth    – RealSense aligned depth  (16UC1, mm by default)
 *   ~/input/pred_depth  – DA3 predicted depth      (32FC1, metres)
 *
 * Publications:
 *   ~/output/fused_depth       – fused depth map         (32FC1, metres)
 *   ~/output/fused_depth_vis   – false-colour visualisation (bgr8)
 */
class DepthFusionNode : public rclcpp::Node
{
public:
  explicit DepthFusionNode(const rclcpp::NodeOptions & options);

private:
  struct NodeParam
  {
    double gt_scale{0.001};          ///< Raw GT units → metres (default: mm → m)
    double gt_min_depth{0.1};        ///< Min valid GT depth [m] (RealSense blind zone)
    double gt_max_depth{3.0};        ///< Switch-over threshold [m]
    double da3_min_depth{0.0};       ///< Min valid DA3 depth [m]
    int    sync_queue{20};
    double sync_slop{0.05};
    bool   publish_visualization{true};
    double vis_min_depth{0.1};       ///< Colour-map min [m]
    double vis_max_depth{10.0};      ///< Colour-map max [m]
    double blend_range{0.5};         ///< Depth range [m] over which GT→DA3 is blended
  };
  NodeParam param_;

  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image,   // gt depth
      sensor_msgs::msg::Image>;  // pred depth

  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> sub_gt_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> sub_pred_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_fused_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_vis_;

  void onSyncedImages(
    const sensor_msgs::msg::Image::ConstSharedPtr & gt_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & pred_msg);

  cv::Mat colouriseDepth(const cv::Mat & depth_m) const;
};

}  // namespace depth_anything_v3

#endif  // DEPTH_ANYTHING_V3__DEPTH_FUSION_NODE_HPP_
