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
 * depth_accuracy_eval_node.cpp
 *
 * Compares Depth Anything V3 predicted depth (32FC1, metres) against
 * ground-truth aligned depth from an RGB-D camera (16UC1, millimetres by default).
 *
 * The two images are time-synchronised via ApproximateTime.  If their
 * resolutions differ the GT image is resized (nearest-neighbour) to match
 * the prediction before computing metrics.
 *
 * Standard monocular-depth-evaluation metrics are reported:
 *   MAE, RMSE, Abs Rel, Sq Rel, log-RMSE, δ<1.25 / δ<1.25² / δ<1.25³
 *
 * Topics:
 *   Input  (remappable via launch):
 *     ~/input/pred_depth   – sensor_msgs/Image  32FC1  [m]
 *     ~/input/gt_depth     – sensor_msgs/Image  16UC1  [mm] (default RealSense)
 *
 *   Output:
 *     ~/output/error_image      – colour-mapped |pred-gt| image (bgr8)
 *     ~/output/comparison_image – side-by-side pred | gt | error (bgr8)
 *     ~/output/metrics          – std_msgs/Float64MultiArray
 *     ~/output/metrics_text     – std_msgs/String (human-readable)
 */

#include "depth_anything_v3/depth_accuracy_eval_node.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>

namespace depth_anything_v3
{

// ── Constructor ──────────────────────────────────────────────────────────────

DepthAccuracyEvalNode::DepthAccuracyEvalNode(const rclcpp::NodeOptions & options)
: Node("depth_accuracy_eval", options)
{
  // ── Parameters ──────────────────────────────────────────────────────────
  param_.gt_min_depth   = declare_parameter<double>("gt_min_depth",   0.1);
  param_.gt_max_depth   = declare_parameter<double>("gt_max_depth",  10.0);
  param_.gt_depth_scale = declare_parameter<double>("gt_depth_scale", 0.001);  // mm → m
  param_.sync_queue     = declare_parameter<int>   ("sync_queue",    20);
  param_.sync_slop      = declare_parameter<double>("sync_slop",      0.05);
  param_.publish_visualizations =
    declare_parameter<bool>("publish_visualizations", true);
  param_.log_per_frame  = declare_parameter<bool>  ("log_per_frame",  true);
  param_.running_avg_window =
    declare_parameter<int>("running_avg_window", 30);
  param_.error_vis_max  = declare_parameter<double>("error_vis_max",  1.0);

  // ── Synchronised subscribers ────────────────────────────────────────────
  sub_pred_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
    this, "~/input/pred_depth", rclcpp::SensorDataQoS().get_rmw_qos_profile());
  sub_gt_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
    this, "~/input/gt_depth", rclcpp::SensorDataQoS().get_rmw_qos_profile());

  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(param_.sync_queue), *sub_pred_, *sub_gt_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(param_.sync_slop));
  sync_->registerCallback(
    std::bind(&DepthAccuracyEvalNode::onSyncedImages, this,
              std::placeholders::_1, std::placeholders::_2));

  // ── Publishers ──────────────────────────────────────────────────────────
  if (param_.publish_visualizations) {
    pub_error_image_ = create_publisher<sensor_msgs::msg::Image>(
      "~/output/error_image", rclcpp::SensorDataQoS());
    pub_comparison_image_ = create_publisher<sensor_msgs::msg::Image>(
      "~/output/comparison_image", rclcpp::SensorDataQoS());
  }
  pub_metrics_      = create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/output/metrics", rclcpp::SystemDefaultsQoS());
  pub_metrics_text_ = create_publisher<std_msgs::msg::String>(
    "~/output/metrics_text", rclcpp::SystemDefaultsQoS());

  RCLCPP_INFO(get_logger(),
    "DepthAccuracyEvalNode started.\n"
    "  Pred depth  : ~/input/pred_depth  (32FC1, metres) → upscaled to GT resolution\n"
    "  GT depth    : ~/input/gt_depth    (16UC1, raw units × %.4f = metres, native res)\n"
    "  Valid GT range: [%.2f, %.2f] m\n"
    "  Comparison strategy: UPSCALE pred to match GT (preserves GT accuracy)\n"
    "  Sync slop   : %.3f s  queue: %d",
    param_.gt_depth_scale,
    param_.gt_min_depth, param_.gt_max_depth,
    param_.sync_slop, param_.sync_queue);
}

// ── Synced callback ──────────────────────────────────────────────────────────

void DepthAccuracyEvalNode::onSyncedImages(
  const sensor_msgs::msg::Image::ConstSharedPtr & pred_msg,
  const sensor_msgs::msg::Image::ConstSharedPtr & gt_msg)
{
  // ── 1. Decode predicted depth (32FC1, metres) ──────────────────────────
  cv::Mat pred_m;
  try {
    auto cv_pred = cv_bridge::toCvShare(pred_msg, "32FC1");
    pred_m = cv_pred->image.clone();
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "cv_bridge error decoding pred_depth: %s", e.what());
    return;
  }

  // ── 2. Decode ground-truth depth ──────────────────────────────────────
  //   RealSense aligned_depth_to_color is typically 16UC1 in millimetres.
  //   We accept any encoding and convert to float metres.
  cv::Mat gt_raw;
  try {
    // Try native encoding first to avoid unnecessary copies.
    if (gt_msg->encoding == "16UC1" || gt_msg->encoding == "mono16") {
      auto cv_gt = cv_bridge::toCvShare(gt_msg, gt_msg->encoding);
      cv_gt->image.convertTo(gt_raw, CV_32FC1, param_.gt_depth_scale);
    } else if (gt_msg->encoding == "32FC1") {
      auto cv_gt = cv_bridge::toCvShare(gt_msg, "32FC1");
      gt_raw = cv_gt->image.clone();
      // Assume already in metres; scale only if user has set a non-1 scale.
      if (param_.gt_depth_scale != 1.0) {
        gt_raw *= static_cast<float>(param_.gt_depth_scale);
      }
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Unsupported GT depth encoding: '%s'. Expected 16UC1 or 32FC1.",
        gt_msg->encoding.c_str());
      return;
    }
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "cv_bridge error decoding gt_depth: %s", e.what());
    return;
  }

  // ── 3. Align resolutions ───────────────────────────────────────────────
  //   Upscale predicted depth to match GT resolution using nearest-neighbour.
  //   This preserves GT accuracy (especially for RealSense aligned depth at native 
  //   resolution 848×480) rather than downscaling and losing information.
  //   Nearest-neighbour preserves the exact predicted values without interpolation artifacts.
  //   Example: DA3 outputs 504×388, GT is 848×480 (aligned depth's native size).
  cv::Mat pred_m_scaled;
  if (pred_m.size() != gt_raw.size()) {
    // Upscale pred using nearest-neighbour (preserves exact values, avoids smoothing)
    cv::resize(pred_m, pred_m_scaled, gt_raw.size(), 0, 0, cv::INTER_NEAREST);
  } else {
    pred_m_scaled = pred_m;
  }
  
  // GT stays at native resolution (no downscaling)
  const cv::Mat & gt_m = gt_raw;

  // ── 4. Compute metrics ────────────────────────────────────────────────
  const Metrics m = computeMetrics(pred_m_scaled, gt_m);

  if (m.valid_pixels == 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "No valid pixels found for comparison. "
      "Check GT depth topic and gt_min_depth/gt_max_depth parameters.");
    return;
  }

  updateRunningAvg(m);

  // ── 5. Log ────────────────────────────────────────────────────────────
  if (param_.log_per_frame) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "\n%s", formatMetrics(m).c_str());
  }

  // ── 6. Publish metrics ────────────────────────────────────────────────
  {
    std_msgs::msg::Float64MultiArray metrics_msg;
    // Layout: [mae, rmse, abs_rel, sq_rel, log_rmse, delta1, delta2, delta3, valid_pixels]
    metrics_msg.data = {
      m.mae, m.rmse, m.abs_rel, m.sq_rel, m.log_rmse,
      m.delta1, m.delta2, m.delta3,
      static_cast<double>(m.valid_pixels)
    };
    pub_metrics_->publish(metrics_msg);
  }
  {
    std_msgs::msg::String text_msg;
    text_msg.data = formatMetrics(m);
    pub_metrics_text_->publish(text_msg);
  }

  // ── 7. Visualisations ─────────────────────────────────────────────────
  if (param_.publish_visualizations) {
    // Absolute error map (using upscaled prediction)
    cv::Mat abs_err;
    cv::absdiff(pred_m_scaled, gt_m, abs_err);
    // Mask invalid GT pixels (zero after conversion or out of range)
    cv::Mat valid_mask = (gt_m > static_cast<float>(param_.gt_min_depth)) &
                         (gt_m < static_cast<float>(param_.gt_max_depth));
    abs_err.setTo(0.0f, ~valid_mask);

    cv::Mat error_vis = buildErrorImage(abs_err);

    // Colour-mapped pred and gt for comparison strip (at native GT resolution now)
    cv::Mat pred_vis = buildColourDepth(pred_m_scaled, param_.gt_min_depth, param_.gt_max_depth);
    cv::Mat gt_vis   = buildColourDepth(gt_m,          param_.gt_min_depth, param_.gt_max_depth);
    // Zero-out invalid GT pixels in gt_vis
    cv::Mat gt_vis_masked;
    gt_vis.copyTo(gt_vis_masked);
    cv::Mat inv = ~valid_mask;
    cv::Mat inv_3ch;
    cv::cvtColor(inv, inv_3ch, cv::COLOR_GRAY2BGR);
    gt_vis_masked.setTo(cv::Scalar(0, 0, 0), inv_3ch);

    // Text labels
    const int font = cv::FONT_HERSHEY_SIMPLEX;
    constexpr double scale = 0.6;
    constexpr int    thick = 1;
    cv::putText(pred_vis,       "Pred (DA3§↑)",{5, 20}, font, scale, {255,255,255}, thick);
    cv::putText(gt_vis_masked,  "GT (RealS.)", {5, 20}, font, scale, {255,255,255}, thick);
    cv::putText(error_vis,      "Abs Error",   {5, 20}, font, scale, {255,255,255}, thick);

    // Add metrics summary to error panel
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "MAE=" << m.mae << "m  Rel=" << m.abs_rel
        << "  d1=" << std::setprecision(1) << m.delta1 * 100.0 << "%";
    cv::putText(error_vis, oss.str(), {5, error_vis.rows - 8},
      font, 0.5, {255, 255, 255}, 1);

    // Publish error image
    auto err_out = cv_bridge::CvImage(pred_msg->header, "bgr8", error_vis).toImageMsg();
    pub_error_image_->publish(*err_out);

    // Side-by-side comparison
    cv::Mat comparison;
    cv::hconcat(std::vector<cv::Mat>{pred_vis, gt_vis_masked, error_vis}, comparison);
    auto cmp_out = cv_bridge::CvImage(pred_msg->header, "bgr8", comparison).toImageMsg();
    pub_comparison_image_->publish(*cmp_out);
  }
}

// ── Metric computation ────────────────────────────────────────────────────────

DepthAccuracyEvalNode::Metrics
DepthAccuracyEvalNode::computeMetrics(const cv::Mat & pred_m, const cv::Mat & gt_m) const
{
  CV_Assert(pred_m.type() == CV_32FC1);
  CV_Assert(gt_m.type()   == CV_32FC1);
  CV_Assert(pred_m.size() == gt_m.size());

  const float min_d = static_cast<float>(param_.gt_min_depth);
  const float max_d = static_cast<float>(param_.gt_max_depth);

  Metrics m;
  double sum_ae   = 0.0;
  double sum_se   = 0.0;
  double sum_rel  = 0.0;
  double sum_sqrel= 0.0;
  double sum_loge = 0.0;
  int    cnt_d1   = 0;
  int    cnt_d2   = 0;
  int    cnt_d3   = 0;

  const float * pred_ptr = reinterpret_cast<const float *>(pred_m.data);
  const float * gt_ptr   = reinterpret_cast<const float *>(gt_m.data);
  const int N = pred_m.rows * pred_m.cols;

  for (int i = 0; i < N; ++i) {
    const float gt   = gt_ptr[i];
    const float pred = pred_ptr[i];

    // Validity checks
    if (gt <= min_d || gt >= max_d) continue;
    if (!std::isfinite(gt) || !std::isfinite(pred)) continue;
    if (pred <= 0.0f) continue;

    const double g  = static_cast<double>(gt);
    const double p  = static_cast<double>(pred);
    const double ae = std::abs(p - g);

    sum_ae    += ae;
    sum_se    += ae * ae;
    sum_rel   += ae / g;
    sum_sqrel += (p - g) * (p - g) / g;
    sum_loge  += (std::log(p) - std::log(g)) * (std::log(p) - std::log(g));

    const double ratio = std::max(p / g, g / p);
    if (ratio < 1.25)              ++cnt_d1;
    if (ratio < 1.25 * 1.25)      ++cnt_d2;
    if (ratio < 1.25 * 1.25 * 1.25) ++cnt_d3;

    ++m.valid_pixels;
  }

  if (m.valid_pixels > 0) {
    const double inv_n = 1.0 / m.valid_pixels;
    m.mae     = sum_ae   * inv_n;
    m.rmse    = std::sqrt(sum_se    * inv_n);
    m.abs_rel = sum_rel  * inv_n;
    m.sq_rel  = sum_sqrel* inv_n;
    m.log_rmse= std::sqrt(sum_loge  * inv_n);
    m.delta1  = cnt_d1  * inv_n;
    m.delta2  = cnt_d2  * inv_n;
    m.delta3  = cnt_d3  * inv_n;
  }
  return m;
}

// ── Rolling average ────────────────────────────────────────────────────────────

void DepthAccuracyEvalNode::updateRunningAvg(const Metrics & m)
{
  history_.push_back(m);
  if (static_cast<int>(history_.size()) > param_.running_avg_window) {
    history_.pop_front();
  }

  const int n = static_cast<int>(history_.size());
  avg_ = Metrics{};
  for (const auto & h : history_) {
    avg_.mae      += h.mae;
    avg_.rmse     += h.rmse;
    avg_.abs_rel  += h.abs_rel;
    avg_.sq_rel   += h.sq_rel;
    avg_.log_rmse += h.log_rmse;
    avg_.delta1   += h.delta1;
    avg_.delta2   += h.delta2;
    avg_.delta3   += h.delta3;
    avg_.valid_pixels += h.valid_pixels;
  }
  const double inv = 1.0 / n;
  avg_.mae      *= inv;
  avg_.rmse     *= inv;
  avg_.abs_rel  *= inv;
  avg_.sq_rel   *= inv;
  avg_.log_rmse *= inv;
  avg_.delta1   *= inv;
  avg_.delta2   *= inv;
  avg_.delta3   *= inv;
  avg_.valid_pixels = static_cast<int>(avg_.valid_pixels * inv);
}

// ── Formatting ────────────────────────────────────────────────────────────────

std::string DepthAccuracyEvalNode::formatMetrics(const Metrics & m) const
{
  std::ostringstream oss;
  oss << std::fixed;
  oss << "─── Depth Accuracy Evaluation ───────────────────────────────\n";
  oss << "  Valid pixels  : " << m.valid_pixels << "\n";
  oss << std::setprecision(4);
  oss << "  MAE           : " << m.mae      << " m\n";
  oss << "  RMSE          : " << m.rmse     << " m\n";
  oss << "  Abs Rel       : " << m.abs_rel  << "\n";
  oss << "  Sq  Rel       : " << m.sq_rel   << "\n";
  oss << "  log-RMSE      : " << m.log_rmse << "\n";
  oss << std::setprecision(2);
  oss << "  δ < 1.25      : " << m.delta1 * 100.0 << " %\n";
  oss << "  δ < 1.25²     : " << m.delta2 * 100.0 << " %\n";
  oss << "  δ < 1.25³     : " << m.delta3 * 100.0 << " %\n";

  // Running average
  if (static_cast<int>(history_.size()) > 1) {
    oss << std::setprecision(4);
    oss << "  ── Rolling avg (last " << history_.size() << " frames) ──\n";
    oss << "  MAE avg       : " << avg_.mae      << " m\n";
    oss << "  Abs Rel avg   : " << avg_.abs_rel  << "\n";
    oss << std::setprecision(2);
    oss << "  δ<1.25 avg    : " << avg_.delta1 * 100.0 << " %\n";
  }
  oss << "─────────────────────────────────────────────────────────────";
  return oss.str();
}

// ── Visualisation helpers ──────────────────────────────────────────────────────

cv::Mat DepthAccuracyEvalNode::buildColourDepth(
  const cv::Mat & depth_m, double min_d, double max_d) const
{
  cv::Mat clamped;
  cv::min(cv::max(depth_m, static_cast<float>(min_d)),
          static_cast<float>(max_d), clamped);

  cv::Mat normalised;
  clamped.convertTo(normalised, CV_8UC1,
    255.0 / (max_d - min_d),
    -255.0 * min_d / (max_d - min_d));

  cv::Mat coloured;
  cv::applyColorMap(normalised, coloured, param_.colormap);
  return coloured;
}

cv::Mat DepthAccuracyEvalNode::buildErrorImage(const cv::Mat & abs_error_m) const
{
  cv::Mat normalised;
  abs_error_m.convertTo(normalised, CV_8UC1,
    255.0 / param_.error_vis_max);

  cv::Mat coloured;
  cv::applyColorMap(normalised, coloured, cv::COLORMAP_HOT);
  return coloured;
}

}  // namespace depth_anything_v3

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depth_anything_v3::DepthAccuracyEvalNode)
