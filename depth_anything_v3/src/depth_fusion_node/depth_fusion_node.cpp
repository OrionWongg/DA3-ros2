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

/**
 * depth_fusion_node.cpp
 *
 * Fuses two depth sources into one output:
 *
 *   Source A  –  RealSense aligned_depth_to_color  (16UC1, mm)
 *                Accurate in  [gt_min_depth, gt_max_depth]  (default 0.1 ~ 3.0 m)
 *
 *   Source B  –  Depth Anything V3 output          (32FC1, metres)
 *                Used for pixels where source A is invalid/out-of-range.
 *
 * Per-pixel decision:
 *
 *   1. Convert source A from mm to float32 metres.
 *   2. Upscale source B to the same resolution as source A (nearest-neighbour).
 *   3. For each pixel (row, col):
 *        if  gt_min_depth < gt[row,col] < gt_max_depth:
 *            fused[row,col] = gt[row,col]          ← RealSense (< 3 m)
 *        elif da3[row,col] > da3_min_depth:
 *            fused[row,col] = da3[row,col]          ← DA3 (>= 3 m)
 *        else:
 *            fused[row,col] = 0                     ← unknown
 *
 * Output:
 *   ~/output/fused_depth      – 32FC1  [m]
 *   ~/output/fused_depth_vis  – bgr8 false colour (JET colormap)
 */

#include "depth_anything_v3/depth_fusion_node.hpp"

#include <cmath>

namespace depth_anything_v3
{

// ── Constructor ──────────────────────────────────────────────────────────────

DepthFusionNode::DepthFusionNode(const rclcpp::NodeOptions & options)
: Node("depth_fusion", options)
{
  // Parameters
  param_.gt_scale            = declare_parameter<double>("gt_scale",            0.001);
  param_.gt_min_depth        = declare_parameter<double>("gt_min_depth",        0.1);
  param_.gt_max_depth        = declare_parameter<double>("gt_max_depth",        3.0);
  param_.da3_min_depth       = declare_parameter<double>("da3_min_depth",       0.0);
  param_.sync_queue          = declare_parameter<int>   ("sync_queue",          20);
  param_.sync_slop           = declare_parameter<double>("sync_slop",           0.05);
  param_.publish_visualization = declare_parameter<bool>("publish_visualization", true);
  param_.vis_min_depth       = declare_parameter<double>("vis_min_depth",       0.1);
  param_.vis_max_depth       = declare_parameter<double>("vis_max_depth",       10.0);
  param_.blend_range         = declare_parameter<double>("blend_range",         0.5);

  // Subscribers (ApproximateTime synchronised)
  sub_gt_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
    this, "~/input/gt_depth", rclcpp::SensorDataQoS().get_rmw_qos_profile());
  sub_pred_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
    this, "~/input/pred_depth", rclcpp::SensorDataQoS().get_rmw_qos_profile());

  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(param_.sync_queue), *sub_gt_, *sub_pred_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(param_.sync_slop));
  sync_->registerCallback(
    std::bind(&DepthFusionNode::onSyncedImages, this,
              std::placeholders::_1, std::placeholders::_2));

  // Publishers
  pub_fused_ = create_publisher<sensor_msgs::msg::Image>(
    "~/output/fused_depth", rclcpp::SensorDataQoS());
  if (param_.publish_visualization) {
    pub_vis_ = create_publisher<sensor_msgs::msg::Image>(
      "~/output/fused_depth_vis", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  }

  RCLCPP_INFO(get_logger(),
    "DepthFusionNode started.\n"
    "  GT depth    : ~/input/gt_depth   (16UC1, raw × %.4f = m)\n"
    "  Pred depth  : ~/input/pred_depth (32FC1, m)\n"
    "  Fusion rule : GT if %.2f–%.2f m | blend %.2f–%.2f m | DA3 beyond %.2f m\n"
    "  Sync slop   : %.3f s  queue: %d",
    param_.gt_scale,
    param_.gt_min_depth, param_.gt_max_depth - param_.blend_range,
    param_.gt_max_depth - param_.blend_range, param_.gt_max_depth,
    param_.gt_max_depth,
    param_.sync_slop, param_.sync_queue);
}

// ── Synced callback ──────────────────────────────────────────────────────────

void DepthFusionNode::onSyncedImages(
  const sensor_msgs::msg::Image::ConstSharedPtr & gt_msg,
  const sensor_msgs::msg::Image::ConstSharedPtr & pred_msg)
{
  // ── 1. Decode GT depth (RealSense aligned, 16UC1 mm → float32 m) ─────────
  cv::Mat gt_m;
  try {
    if (gt_msg->encoding == "16UC1" || gt_msg->encoding == "mono16") {
      auto cv_gt = cv_bridge::toCvShare(gt_msg, gt_msg->encoding);
      cv_gt->image.convertTo(gt_m, CV_32FC1, param_.gt_scale);
    } else if (gt_msg->encoding == "32FC1") {
      auto cv_gt = cv_bridge::toCvShare(gt_msg, "32FC1");
      gt_m = cv_gt->image.clone();
      if (param_.gt_scale != 1.0) {
        gt_m *= static_cast<float>(param_.gt_scale);
      }
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Unsupported GT encoding: '%s'", gt_msg->encoding.c_str());
      return;
    }
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "cv_bridge GT error: %s", e.what());
    return;
  }

  // ── 2. Decode predicted depth (DA3, 32FC1 m) ─────────────────────────────
  cv::Mat pred_m;
  try {
    auto cv_pred = cv_bridge::toCvShare(pred_msg, "32FC1");
    pred_m = cv_pred->image.clone();
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "cv_bridge pred error: %s", e.what());
    return;
  }

  // ── 3. Upscale DA3 to GT resolution (nearest-neighbour) ──────────────────
  //   Preserves exact DA3 depth values without interpolation artifacts.
  //   GT (RealSense): 848×480  DA3: 504×388  → upscale DA3
  cv::Mat pred_scaled;
  if (pred_m.size() != gt_m.size()) {
    cv::resize(pred_m, pred_scaled, gt_m.size(), 0, 0, cv::INTER_NEAREST);
  } else {
    pred_scaled = pred_m;
  }

  // ── 4. Per-pixel fusion ───────────────────────────────────────────────────
  //
  // Three zones:
  //   [gt_min,  gt_max - blend_range)  → pure GT
  //   [gt_max - blend_range, gt_max]   → linear blend GT→DA3
  //   (gt_max, ∞)                      → pure DA3
  //
  // The blend zone prevents a hard depth discontinuity at the threshold.

  const float gt_min    = static_cast<float>(param_.gt_min_depth);
  const float gt_max    = static_cast<float>(param_.gt_max_depth);
  const float da3_min   = static_cast<float>(param_.da3_min_depth);
  const float blend_lo  = gt_max - static_cast<float>(param_.blend_range);
  const float blend_hi  = gt_max;  // = gt_max

  cv::Mat fused = cv::Mat::zeros(gt_m.size(), CV_32FC1);

  const float * gt_ptr   = reinterpret_cast<const float *>(gt_m.data);
  const float * pred_ptr = reinterpret_cast<const float *>(pred_scaled.data);
  float       * out_ptr  = reinterpret_cast<float *>(fused.data);
  const int N = gt_m.rows * gt_m.cols;

  int cnt_gt = 0, cnt_blend = 0, cnt_da3 = 0, cnt_unknown = 0;

  for (int i = 0; i < N; ++i) {
    const float gt   = gt_ptr[i];
    const float pred = pred_ptr[i];

    const bool gt_valid   = std::isfinite(gt)   && gt   > gt_min;
    const bool pred_valid = std::isfinite(pred)  && pred > da3_min;

    if (gt_valid && gt < blend_lo) {
      // Pure GT zone (reliable RealSense range)
      out_ptr[i] = gt;
      ++cnt_gt;
    } else if (gt_valid && gt < blend_hi && pred_valid) {
      // Blend zone: linearly interpolate GT → DA3
      // alpha=0 at blend_lo (all GT), alpha=1 at blend_hi (all DA3)
      const float alpha = (gt - blend_lo) / (blend_hi - blend_lo);
      out_ptr[i] = (1.0f - alpha) * gt + alpha * pred;
      ++cnt_blend;
    } else if (pred_valid) {
      // Pure DA3 zone (beyond GT range, or GT invalid)
      out_ptr[i] = pred;
      ++cnt_da3;
    } else if (gt_valid) {
      // DA3 unavailable but GT is valid (fallback)
      out_ptr[i] = gt;
      ++cnt_gt;
    } else {
      out_ptr[i] = 0.0f;
      ++cnt_unknown;
    }
  }

  RCLCPP_DEBUG(get_logger(),
    "Fused: GT=%d (%.1f%%)  Blend=%d (%.1f%%)  DA3=%d (%.1f%%)  unknown=%d (%.1f%%)",
    cnt_gt,      100.0 * cnt_gt      / N,
    cnt_blend,   100.0 * cnt_blend   / N,
    cnt_da3,     100.0 * cnt_da3     / N,
    cnt_unknown, 100.0 * cnt_unknown / N);

  // ── 5. Publish fused depth (32FC1, metres) ───────────────────────────────
  auto fused_msg = cv_bridge::CvImage(gt_msg->header, "32FC1", fused).toImageMsg();
  pub_fused_->publish(*fused_msg);

  // ── 6. Publish false-colour visualisation ────────────────────────────────
  if (param_.publish_visualization && pub_vis_) {
    cv::Mat vis = colouriseDepth(fused);

    // Small label only — no drawn seam lines
    const int font = cv::FONT_HERSHEY_SIMPLEX;
    cv::putText(vis, "Fused depth (RS<3m + DA3)", {10, 24}, font, 0.55,
      {255, 255, 255}, 1, cv::LINE_AA);

    auto vis_msg = cv_bridge::CvImage(gt_msg->header, "bgr8", vis).toImageMsg();
    pub_vis_->publish(*vis_msg);
  }
}

// ── Helpers ──────────────────────────────────────────────────────────────────

cv::Mat DepthFusionNode::colouriseDepth(const cv::Mat & depth_m) const
{
  const float d_min = static_cast<float>(param_.vis_min_depth);
  const float d_max = static_cast<float>(param_.vis_max_depth);

  // Clamp to [vis_min, vis_max], rescale to [0, 255]
  cv::Mat clamped;
  cv::min(cv::max(depth_m, d_min), d_max, clamped);

  cv::Mat norm8;
  clamped.convertTo(norm8, CV_8UC1,
    255.0 / (d_max - d_min),
    -255.0 * d_min / (d_max - d_min));

  // Black out pixels that are zero (unknown)
  cv::Mat mask_zero = (depth_m == 0.0f);

  // INFERNO: dark→purple→orange→yellow — near=dark, far=bright
  // Much better than JET for depth: no confusing blue at short range
  cv::Mat coloured;
  cv::applyColorMap(norm8, coloured, cv::COLORMAP_INFERNO);
  coloured.setTo(cv::Scalar(0, 0, 0), mask_zero);

  return coloured;
}

}  // namespace depth_anything_v3

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depth_anything_v3::DepthFusionNode)
