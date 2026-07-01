/**
 * @file fpfh.cc
 * @brief FPFH 特征提取的实现
 *
 * 计算流程：
 *   1. TEASER PointCloud → PCL PointCloud<PointXYZ>
 *   2. 法线估计（NormalEstimationOMP，多线程）
 *   3. FPFH 描述子计算（FPFHEstimationOMP，多线程）
 *   4. 返回 33 维 FPFH 特征点云共享指针
 */

#include "my_teaser_ros/fpfh.h"

#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

namespace my_teaser_ros {

FPFHCloudPtr FPFHEstimation::computeFPFHFeatures(const PointCloud& input_cloud,
                                                  double normal_search_radius,
                                                  double fpfh_search_radius) {
  // ========== 第一步：转换为 PCL 格式 ==========
  FPFHCloudPtr descriptors(new pcl::PointCloud<pcl::FPFHSignature33>());
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  for (const auto& pt : input_cloud) {
    pcl_cloud->push_back(pcl::PointXYZ(pt.x, pt.y, pt.z));
  }

  // ========== 第二步：法线估计 ==========
  normals_->clear();
  pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> normal_estimator;
  normal_estimator.setInputCloud(pcl_cloud);
  normal_estimator.setRadiusSearch(normal_search_radius);

  pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree(new pcl::search::KdTree<pcl::PointXYZ>);
  normal_estimator.setSearchMethod(kdtree);
  normal_estimator.compute(*normals_);

  // ========== 第三步：FPFH 特征计算 ==========
  setInputCloud(pcl_cloud);
  setInputNormals(normals_);
  setSearchMethod(kdtree);
  setRadiusSearch(fpfh_search_radius);
  compute(*descriptors);

  return descriptors;
}

} // namespace my_teaser_ros
