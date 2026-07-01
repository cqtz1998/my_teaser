/**
 * @file teaser_ros.cpp
 * @brief TEASER++ ROS 节点的实现与 main() 入口
 */

#include "my_teaser_ros/teaser_ros.h"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace my_teaser_ros {

TeaserROSNode::TeaserROSNode() {
  // 设置默认求解器参数
  solver_params_.noise_bound = 0.01;
  solver_params_.cbar2 = 1.0;
  solver_params_.estimate_scaling = true;
  solver_params_.rotation_gnc_factor = 1.4;
  solver_params_.rotation_max_iterations = 100;
  solver_params_.rotation_cost_threshold = 1e-6;
  solver_params_.inlier_selection_mode =
      RobustRegistrationSolver::INLIER_SELECTION_MODE::GREEDY_CLIQUE;
}

void TeaserROSNode::init(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
  nh_ = &nh;
  pnh_ = &pnh;

  // ========== 读取 ROS 参数 ==========
  pnh_->param<double>("noise_bound", solver_params_.noise_bound, 0.01);
  pnh_->param<double>("cbar2", solver_params_.cbar2, 1.0);
  pnh_->param<bool>("estimate_scaling", solver_params_.estimate_scaling, true);
  pnh_->param<double>("rotation_gnc_factor", solver_params_.rotation_gnc_factor, 1.4);
  pnh_->param<int>("rotation_max_iterations",
                   reinterpret_cast<int&>(solver_params_.rotation_max_iterations), 100);
  pnh_->param<double>("rotation_cost_threshold", solver_params_.rotation_cost_threshold, 1e-6);
  pnh_->param<double>("normal_search_radius", normal_search_radius_, 0.03);
  pnh_->param<double>("fpfh_search_radius", fpfh_search_radius_, 0.05);
  pnh_->param<bool>("use_absolute_scale", use_absolute_scale_, true);
  pnh_->param<bool>("use_crosscheck", use_crosscheck_, true);
  pnh_->param<bool>("use_tuple_test", use_tuple_test_, true);
  pnh_->param<double>("tuple_scale", tuple_scale_, 0.95);
  pnh_->param<std::string>("frame_id", frame_id_, "map");
  pnh_->param<std::string>("source_frame_id", src_frame_id_, "source");
  pnh_->param<std::string>("target_frame_id", tgt_frame_id_, "target");

  // 对内点选择模式
  int mode;
  pnh_->param<int>("inlier_selection_mode", mode, 0);
  solver_params_.inlier_selection_mode =
      static_cast<RobustRegistrationSolver::INLIER_SELECTION_MODE>(mode);

  // 初始化求解器
  solver_ = RobustRegistrationSolver(solver_params_);

  // ========== 订阅者 ==========
  std::string src_topic, tgt_topic;
  pnh_->param<std::string>("source_cloud_topic", src_topic, "/source_cloud");
  pnh_->param<std::string>("target_cloud_topic", tgt_topic, "/target_cloud");

  src_sub_ = nh_->subscribe(src_topic, 1, &TeaserROSNode::sourceCallback, this);
  tgt_sub_ = nh_->subscribe(tgt_topic, 1, &TeaserROSNode::targetCallback, this);

  // ========== 发布者 ==========
  transform_pub_ = nh_->advertise<geometry_msgs::TransformStamped>("transform", 10);
  marker_pub_ = nh_->advertise<visualization_msgs::MarkerArray>("inlier_markers", 10);

  // ========== TF 广播器（智能指针，自动管理生命周期）==========
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();

  // ========== 服务 ==========
  std::string srv_name;
  pnh_->param<std::string>("registration_service", srv_name, "/trigger_registration");
  srv_ = nh_->advertiseService(srv_name, &TeaserROSNode::serviceCallback, this);

  ROS_INFO("[TeaserROS] Node initialized successfully.");
  ROS_INFO("[TeaserROS] Source topic: %s", src_topic.c_str());
  ROS_INFO("[TeaserROS] Target topic: %s", tgt_topic.c_str());
  ROS_INFO("[TeaserROS] Service: %s", srv_name.c_str());
}

// ========== 回调实现 ==========

void TeaserROSNode::sourceCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  src_cloud_msg_ = msg;
}

void TeaserROSNode::targetCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  tgt_cloud_msg_ = msg;
}

bool TeaserROSNode::serviceCallback(my_teaser_ros::TriggerRegistration::Request& req,
                                     my_teaser_ros::TriggerRegistration::Response& res) {
  std::lock_guard<std::mutex> lock(mutex_);

  // 检查点云是否已就绪
  if (!src_cloud_msg_ || !tgt_cloud_msg_) {
    res.success = false;
    res.message = "Source or target point cloud not received yet.";
    ROS_WARN("[TeaserROS] %s", res.message.c_str());
    return true;
  }

  // ========== 执行配准 ==========
  auto t_start = std::chrono::high_resolution_clock::now();
  RegistrationSolution solution = runPipeline();
  auto t_end = std::chrono::high_resolution_clock::now();

  std::chrono::duration<double> elapsed = t_end - t_start;
  res.duration_sec = elapsed.count();

  // ========== 填充服务响应 ==========
  res.success = solution.valid;
  res.scale = solution.scale;
  res.translation[0] = solution.translation(0);
  res.translation[1] = solution.translation(1);
  res.translation[2] = solution.translation(2);

  // 旋转矩阵展开为行主序 9 元素数组
  int idx = 0;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      res.rotation[idx++] = solution.rotation(r, c);

  res.num_inliers = static_cast<int>(solver_.getTranslationInliers().size());

  ROS_INFO("[TeaserROS] Registration %s. Time: %.3f s. Scale: %.3f. Inliers: %d.",
           solution.valid ? "SUCCESS" : "FAILED",
           res.duration_sec, res.scale, res.num_inliers);

  res.message = solution.valid ? "Registration succeeded." : "Registration failed.";

  // ========== 发布结果 ==========
  if (solution.valid) {
    publishTransform(solution);
  }

  return true;
}

// ========== 核心管线 ==========

RegistrationSolution TeaserROSNode::runPipeline() {
  // ---- 第 1 步：转换为 TEASER 格式 ----
  PointCloud src_cloud = rosToTeaser(*src_cloud_msg_);
  PointCloud tgt_cloud = rosToTeaser(*tgt_cloud_msg_);

  if (src_cloud.size() < 3 || tgt_cloud.size() < 3) {
    ROS_WARN("[TeaserROS] Point clouds too small (src=%zu, tgt=%zu).",
             src_cloud.size(), tgt_cloud.size());
    RegistrationSolution fail;
    fail.valid = false;
    return fail;
  }

  // ---- 第 2 步：FPFH 特征提取 ----
  ROS_INFO("[TeaserROS] Computing FPFH features...");
  auto src_fpfh = fpfh_.computeFPFHFeatures(src_cloud, normal_search_radius_, fpfh_search_radius_);
  auto tgt_fpfh = fpfh_.computeFPFHFeatures(tgt_cloud, normal_search_radius_, fpfh_search_radius_);

  ROS_INFO("[TeaserROS] FPFH computed: src=%zu tgt=%zu features.",
           src_fpfh->size(), tgt_fpfh->size());

  // ---- 第 3 步：特征匹配 ----
  ROS_INFO("[TeaserROS] Matching features...");
  auto correspondences = matcher_.calculateCorrespondences(
      src_cloud, tgt_cloud, *src_fpfh, *tgt_fpfh,
      use_absolute_scale_, use_crosscheck_, use_tuple_test_, tuple_scale_);

  ROS_INFO("[TeaserROS] Found %zu correspondences.", correspondences.size());

  if (correspondences.size() < 3) {
    ROS_WARN("[TeaserROS] Too few correspondences (%zu).", correspondences.size());
    RegistrationSolution fail;
    fail.valid = false;
    return fail;
  }

  // ---- 第 4 步：鲁棒配准 ----
  ROS_INFO("[TeaserROS] Running TEASER++ solver...");
  auto solution = solver_.solve(src_cloud, tgt_cloud, correspondences);

  // ---- 第 5 步：发布可视化 ----
  if (solution.valid) {
    publishMarkers(src_cloud, tgt_cloud, correspondences,
                   solver_.getTranslationInliers());
  }

  return solution;
}

// ========== 辅助函数 ==========

PointCloud TeaserROSNode::rosToTeaser(const sensor_msgs::PointCloud2& msg) {
  pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
  pcl::fromROSMsg(msg, pcl_cloud);

  PointCloud cloud;
  cloud.reserve(pcl_cloud.size());
  for (const auto& p : pcl_cloud) {
    cloud.push_back({p.x, p.y, p.z});
  }
  return cloud;
}

void TeaserROSNode::publishMarkers(const PointCloud& src, const PointCloud& dst,
                                    const std::vector<std::pair<int, int>>& corrs,
                                    const std::vector<int>& inlier_indices) {
  visualization_msgs::MarkerArray markers;

  // 将内点索引与最大团索引合并为快速查询集合
  std::unordered_set<int> inlier_set(inlier_indices.begin(), inlier_indices.end());
  const auto& max_clique = solver_.getInlierMaxClique();
  inlier_set.insert(max_clique.begin(), max_clique.end());

  // 内点：绿色球体
  visualization_msgs::Marker inlier_marker;
  inlier_marker.header.frame_id = frame_id_;
  inlier_marker.header.stamp = ros::Time::now();
  inlier_marker.ns = "inliers";
  inlier_marker.id = 0;
  inlier_marker.type = visualization_msgs::Marker::SPHERE_LIST;
  inlier_marker.action = visualization_msgs::Marker::ADD;
  inlier_marker.scale.x = inlier_marker.scale.y = inlier_marker.scale.z = 0.02;
  inlier_marker.color.r = 0.0f;
  inlier_marker.color.g = 1.0f;
  inlier_marker.color.b = 0.0f;
  inlier_marker.color.a = 1.0f;

  // 外点：红色球体
  visualization_msgs::Marker outlier_marker = inlier_marker;
  outlier_marker.ns = "outliers";
  outlier_marker.id = 1;
  outlier_marker.color.r = 1.0f;
  outlier_marker.color.g = 0.0f;

  for (size_t k = 0; k < corrs.size(); ++k) {
    const auto& si = src[corrs[k].first];
    geometry_msgs::Point pt;
    pt.x = si.x;
    pt.y = si.y;
    pt.z = si.z;

    if (inlier_set.count(static_cast<int>(k))) {
      inlier_marker.points.push_back(pt);
    } else {
      outlier_marker.points.push_back(pt);
    }
  }

  markers.markers.push_back(inlier_marker);
  markers.markers.push_back(outlier_marker);
  marker_pub_.publish(markers);
}

void TeaserROSNode::publishTransform(const RegistrationSolution& solution) {
  geometry_msgs::TransformStamped tf_msg;
  tf_msg.header.stamp = ros::Time::now();
  tf_msg.header.frame_id = frame_id_;
  tf_msg.child_frame_id = src_frame_id_;

  // 平移
  tf_msg.transform.translation.x = solution.translation(0);
  tf_msg.transform.translation.y = solution.translation(1);
  tf_msg.transform.translation.z = solution.translation(2);

  // 旋转：Matrix3d → Quaternion
  Eigen::Quaterniond q(solution.rotation);
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();
  tf_msg.transform.rotation.w = q.w();

  transform_pub_.publish(tf_msg);
  tf_broadcaster_->sendTransform(tf_msg);
}

} // namespace my_teaser_ros

// ==================== main() ====================

int main(int argc, char** argv) {
  ros::init(argc, argv, "teaser_ros");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  my_teaser_ros::TeaserROSNode node;
  node.init(nh, pnh);

  ros::spin();
  return 0;
}
