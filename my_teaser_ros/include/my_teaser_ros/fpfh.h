/**
 * @file fpfh.h
 * @brief FPFH（快速点特征直方图）特征提取器
 *
 * 封装 PCL 的 FPFH 计算流程：
 *   1. 将 PointCloud 转换为 PCL 格式
 *   2. 使用 NormalEstimationOMP 多线程估计法线
 *   3. 使用 FPFHEstimationOMP 多线程计算 33 维 FPFH 描述子
 */

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/features/normal_3d_omp.h>

#include "my_teaser_ros/geometry.h"

namespace my_teaser_ros {

// FPFH 特征点云类型别名
using FPFHCloud = pcl::PointCloud<pcl::FPFHSignature33>;
using FPFHCloudPtr = pcl::PointCloud<pcl::FPFHSignature33>::Ptr;

/**
 * @brief FPFH 特征估计器
 */
class FPFHEstimation : public pcl::FPFHEstimationOMP<pcl::PointXYZ, pcl::Normal,
                                                      pcl::FPFHSignature33> {
public:
  FPFHEstimation() : normals_(new pcl::PointCloud<pcl::Normal>()) {}

  /**
   * @brief 计算输入点云的 FPFH 特征
   *
   * @param input_cloud 输入点云
   * @param normal_search_radius 法线估计搜索半径（默认 0.03）
   * @param fpfh_search_radius FPFH 特征搜索半径（默认 0.05，应 >= 法线半径）
   * @return FPFH 特征点云的共享指针
   */
  FPFHCloudPtr computeFPFHFeatures(const PointCloud& input_cloud,
                                   double normal_search_radius = 0.03,
                                   double fpfh_search_radius = 0.05);

  /**
   * @brief 获取法线点云
   */
  inline pcl::PointCloud<pcl::Normal>::Ptr getNormals() const { return normals_; }

private:
  pcl::PointCloud<pcl::Normal>::Ptr normals_; // 法线点云
};

} // namespace my_teaser_ros
