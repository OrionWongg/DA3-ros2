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

#ifndef DEPTH_ANYTHING_V3__POINT_CLOUD_ACCURACY_EVAL_NODE_HPP_
#define DEPTH_ANYTHING_V3__POINT_CLOUD_ACCURACY_EVAL_NODE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace depth_anything_v3
{

/**
 * @brief Node that compares Depth Anything V3 point cloud against
 *        ground-truth point cloud from an RGB-D camera (e.g. RealSense).
 *
 * Uses KD-tree nearest-neighbor matching to find correspondences.
 * Avoids resolution-mismatch issues by working in 3D space.
 *
 * Subscriptions:
 *   ~/input/pred_cloud   – predicted point cloud from DA3 (sensor_msgs/PointCloud2)
 *   ~/input/gt_cloud     – ground-truth point cloud from camera (sensor_msgs/PointCloud2)
 *
 * Publications:
 *   ~/output/metrics          – Float64MultiArray with numeric metrics
 *   ~/output/metrics_text     – String containing a human-readable report
 */
class PointCloudAccuracyEvalNode : public rclcpp::Node
{
public:
  explicit PointCloudAccuracyEvalNode(const rclcpp::NodeOptions & options);

  struct Metrics
  {
    double mae{0.0};           ///< Mean Absolute Distance [m]
    double rmse{0.0};          ///< Root Mean Square Distance [m]
    double median{0.0};        ///< Median distance [m]
    double percentile_90{0.0}; ///< 90th percentile distance [m]
    double max_dist{0.0};      ///< Maximum distance [m]
    int matched_points{0};     ///< Number of matched points
    int pred_points{0};        ///< Total predicted points
    int gt_points{0};          ///< Total GT points
  };

private:
  struct NodeParam
  {
    int    sync_queue{20};
    double sync_slop{0.05};
    bool   log_per_frame{true};
    int    running_avg_window{30};
    double max_search_radius{0.5};  ///< Max distance for nearest neighbor [m]
  };
  NodeParam param_;

  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::PointCloud2,   // pred cloud
      sensor_msgs::msg::PointCloud2>;  // gt cloud

  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> sub_pred_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> sub_gt_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_metrics_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_metrics_text_;

  std::deque<Metrics> history_;
  Metrics avg_;

  void onSyncedClouds(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pred_msg,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & gt_msg);

  Metrics computeMetrics(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & pred_cloud,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & gt_cloud) const;

  void updateRunningAvg(const Metrics & m);
  std::string formatMetrics(const Metrics & m) const;
};

}  // namespace depth_anything_v3

#endif  // DEPTH_ANYTHING_V3__POINT_CLOUD_ACCURACY_EVAL_NODE_HPP_
