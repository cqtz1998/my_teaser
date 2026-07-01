/**
 * @file teaser_ros.h
 * @brief TEASER++ ROS 节点 —— 订阅点云、触发配准、发布变换
 *
 * 使用方式：
 *   1. roslaunch my_teaser_ros teaser_ros.launch
 *   2. 发布 source_cloud 和 target_cloud 话题
 *   3. 调用 /trigger_registration 服务
 *   4. 订阅 /teaser_ros/transform 获取结果
 */

#pragma once

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/TransformStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <memory>
#include <mutex>
#include <chrono>

#include "my_teaser_ros/TriggerRegistration.h"
#include "my_teaser_ros/registration.h"
#include "my_teaser_ros/fpfh.h"
#include "my_teaser_ros/matcher.h"
#include "my_teaser_ros/geometry.h"

namespace my_teaser_ros {

/**
 * @brief TEASER++ ROS 节点类
 *
 * 封装完整的 TEASER++ 配准管线：
 *   FPFH 特征提取 → FLANN 匹配 → 鲁棒配准求解
 */
class TeaserROSNode {
public:
  TeaserROSNode();
  ~TeaserROSNode() = default;

  /**
   * @brief 初始化 ROS 接口和算法参数
   */
  void init(ros::NodeHandle& nh, ros::NodeHandle& pnh);

private:
  // ========== 回调函数 ==========

  void sourceCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);
  void targetCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);
  bool serviceCallback(my_teaser_ros::TriggerRegistration::Request& req,
                       my_teaser_ros::TriggerRegistration::Response& res);

  // ========== 核心管线 ==========

  /**
   * @brief 执行完整配准管线并返回结果
   */
  RegistrationSolution runPipeline();

  // ========== 辅助函数 ==========

  /**
   * @brief 将 ROS PointCloud2 转换为 TEASER PointCloud
   */
  PointCloud rosToTeaser(const sensor_msgs::PointCloud2& msg);

  /**
   * @brief 发布内点/外点可视化 MarkerArray
   */
  void publishMarkers(const PointCloud& src, const PointCloud& dst,
                      const std::vector<std::pair<int, int>>& corrs,
                      const std::vector<int>& inlier_indices);

  /**
   * @brief 发布 TF 变换
   */
  void publishTransform(const RegistrationSolution& solution);

  // ========== ROS 句柄 ==========
  ros::NodeHandle* nh_ = nullptr;
  ros::NodeHandle* pnh_ = nullptr;
  ros::Subscriber src_sub_, tgt_sub_;
  ros::Publisher transform_pub_, marker_pub_;
  ros::ServiceServer srv_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // ========== 点云缓存 ==========
  sensor_msgs::PointCloud2::ConstPtr src_cloud_msg_;
  sensor_msgs::PointCloud2::ConstPtr tgt_cloud_msg_;

  // ========== 算法实例 ==========
  RobustRegistrationSolver solver_;
  FPFHEstimation fpfh_;
  Matcher matcher_;

  // ========== 线程安全 ==========
  std::mutex mutex_;

  // ========== 参数 ==========
  RobustRegistrationSolver::Params solver_params_;
  double normal_search_radius_ = 0.03;
  double fpfh_search_radius_ = 0.05;
  bool use_absolute_scale_ = true;
  bool use_crosscheck_ = true;
  bool use_tuple_test_ = true;
  float tuple_scale_ = 0.95f;
  std::string frame_id_ = "map";
  std::string src_frame_id_ = "source";
  std::string tgt_frame_id_ = "target";
};

} // namespace my_teaser_ros
