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

#include "depth_anything_v3/point_cloud_accuracy_eval_node.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>

#include <pcl_conversions/pcl_conversions.h>

namespace depth_anything_v3
{

PointCloudAccuracyEvalNode::PointCloudAccuracyEvalNode(const rclcpp::NodeOptions & options)
: Node("point_cloud_accuracy_eval", options)
{
  param_.sync_queue           = declare_parameter<int>("sync_queue", 20);
  param_.sync_slop            = declare_parameter<double>("sync_slop", 0.05);
  param_.log_per_frame        = declare_parameter<bool>("log_per_frame", true);
  param_.running_avg_window   = declare_parameter<int>("running_avg_window", 30);
  param_.max_search_radius    = declare_parameter<double>("max_search_radius", 0.5);

  sub_pred_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
    this, "~/input/pred_cloud", rclcpp::SensorDataQoS().get_rmw_qos_profile());
  sub_gt_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
    this, "~/input/gt_cloud", rclcpp::SensorDataQoS().get_rmw_qos_profile());

  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(param_.sync_queue), *sub_pred_, *sub_gt_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(param_.sync_slop));
  sync_->registerCallback(
    std::bind(&PointCloudAccuracyEvalNode::onSyncedClouds, this,
              std::placeholders::_1, std::placeholders::_2));

  pub_metrics_      = create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/output/metrics", rclcpp::SystemDefaultsQoS());
  pub_metrics_text_ = create_publisher<std_msgs::msg::String>(
    "~/output/metrics_text", rclcpp::SystemDefaultsQoS());

  RCLCPP_INFO(get_logger(),
    "PointCloudAccuracyEvalNode started.\n"
    "  Pred cloud  : ~/input/pred_cloud  (from DA3)\n"
    "  GT cloud    : ~/input/gt_cloud    (from RealSense)\n"
    "  Sync slop   : %.3f s  queue: %d\n"
    "  Max search radius: %.3f m\n"
    "  Strategy    : KD-tree nearest-neighbor matching in 3D",
    param_.sync_slop, param_.sync_queue,
    param_.max_search_radius);
}

void PointCloudAccuracyEvalNode::onSyncedClouds(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pred_msg,
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & gt_msg)
{
  // Convert to PCL point clouds
  pcl::PointCloud<pcl::PointXYZ>::Ptr pred_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr gt_cloud(new pcl::PointCloud<pcl::PointXYZ>);

  try {
    pcl::fromROSMsg(*pred_msg, *pred_cloud);
    pcl::fromROSMsg(*gt_msg, *gt_cloud);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "PCL conversion error: %s", e.what());
    return;
  }

  if (pred_cloud->empty() || gt_cloud->empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "One or both point clouds are empty");
    return;
  }

  // Compute metrics
  const Metrics m = computeMetrics(pred_cloud, gt_cloud);

  if (m.matched_points == 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "No matched points found between clouds");
    return;
  }

  updateRunningAvg(m);

  // Log
  if (param_.log_per_frame) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "\n%s", formatMetrics(m).c_str());
  }

  // Publish metrics
  {
    std_msgs::msg::Float64MultiArray metrics_msg;
    // [mae, rmse, median, p90, max_dist, matched, pred_total, gt_total]
    metrics_msg.data = {
      m.mae, m.rmse, m.median, m.percentile_90, m.max_dist,
      static_cast<double>(m.matched_points),
      static_cast<double>(m.pred_points),
      static_cast<double>(m.gt_points)
    };
    pub_metrics_->publish(metrics_msg);
  }

  {
    std_msgs::msg::String text_msg;
    text_msg.data = formatMetrics(m);
    pub_metrics_text_->publish(text_msg);
  }
}

PointCloudAccuracyEvalNode::Metrics
PointCloudAccuracyEvalNode::computeMetrics(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & pred_cloud,
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & gt_cloud) const
{
  Metrics m;
  m.pred_points = static_cast<int>(pred_cloud->size());
  m.gt_points = static_cast<int>(gt_cloud->size());

  // Build KD-tree for GT cloud
  pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
  kdtree.setInputCloud(gt_cloud);

  std::vector<float> distances;
  distances.reserve(m.pred_points);

  // For each predicted point, find nearest neighbor in GT cloud
  for (const auto & pred_pt : pred_cloud->points) {
    if (!std::isfinite(pred_pt.x) || !std::isfinite(pred_pt.y) || !std::isfinite(pred_pt.z)) {
      continue;
    }

    std::vector<int> indices(1);
    std::vector<float> dists(1);
    int result = kdtree.nearestKSearch(pred_pt, 1, indices, dists);

    if (result > 0 && dists[0] <= param_.max_search_radius * param_.max_search_radius) {
      // dists[0] is squared distance, convert to actual distance
      float dist = std::sqrt(dists[0]);
      distances.push_back(dist);
      m.matched_points++;
    }
  }

  if (m.matched_points == 0) {
    return m;
  }

  // Compute statistics
  std::sort(distances.begin(), distances.end());

  double sum_dist = 0.0;
  double sum_sq_dist = 0.0;
  for (const auto & d : distances) {
    sum_dist += d;
    sum_sq_dist += d * d;
  }

  m.mae = sum_dist / m.matched_points;
  m.rmse = std::sqrt(sum_sq_dist / m.matched_points);
  m.median = distances[m.matched_points / 2];
  m.percentile_90 = distances[static_cast<int>(m.matched_points * 0.9)];
  m.max_dist = distances.back();

  return m;
}

void PointCloudAccuracyEvalNode::updateRunningAvg(const Metrics & m)
{
  history_.push_back(m);
  if (static_cast<int>(history_.size()) > param_.running_avg_window) {
    history_.pop_front();
  }

  const int n = static_cast<int>(history_.size());
  avg_ = Metrics{};
  for (const auto & h : history_) {
    avg_.mae          += h.mae;
    avg_.rmse         += h.rmse;
    avg_.median       += h.median;
    avg_.percentile_90+= h.percentile_90;
    avg_.max_dist     += h.max_dist;
    avg_.matched_points += h.matched_points;
    avg_.pred_points  += h.pred_points;
    avg_.gt_points    += h.gt_points;
  }
  const double inv = 1.0 / n;
  avg_.mae          *= inv;
  avg_.rmse         *= inv;
  avg_.median       *= inv;
  avg_.percentile_90*= inv;
  avg_.max_dist     *= inv;
  avg_.matched_points = static_cast<int>(avg_.matched_points * inv);
  avg_.pred_points  = static_cast<int>(avg_.pred_points * inv);
  avg_.gt_points    = static_cast<int>(avg_.gt_points * inv);
}

std::string PointCloudAccuracyEvalNode::formatMetrics(const Metrics & m) const
{
  std::ostringstream oss;
  oss << std::fixed;
  oss << "─── Point Cloud Accuracy Evaluation ─────────────────────────\n";
  oss << std::setprecision(0);
  oss << "  Pred points   : " << m.pred_points << "\n";
  oss << "  GT points     : " << m.gt_points << "\n";
  oss << "  Matched       : " << m.matched_points << " ("
      << std::setprecision(1) << (m.pred_points > 0 ? 100.0 * m.matched_points / m.pred_points : 0.0)
      << "%)\n";
  oss << std::setprecision(4);
  oss << "  MAE           : " << m.mae << " m\n";
  oss << "  RMSE          : " << m.rmse << " m\n";
  oss << "  Median        : " << m.median << " m\n";
  oss << "  90th percentile: " << m.percentile_90 << " m\n";
  oss << "  Max distance  : " << m.max_dist << " m\n";

  if (static_cast<int>(history_.size()) > 1) {
    oss << "  ── Running avg (last " << history_.size() << " frames) ──\n";
    oss << "  MAE avg       : " << avg_.mae << " m\n";
    oss << "  RMSE avg      : " << avg_.rmse << " m\n";
    oss << "  Matched avg   : " << avg_.matched_points << "\n";
  }
  oss << "─────────────────────────────────────────────────────────────";
  return oss.str();
}

}  // namespace depth_anything_v3

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depth_anything_v3::PointCloudAccuracyEvalNode)
