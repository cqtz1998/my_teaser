/**
 * @file matcher.h
 * @brief 特征匹配器 —— 基于 FLANN KD-tree 的对应点搜索
 *
 * 匹配流程：
 *   1. normalizePoints()：去中心化 + 尺度归一化
 *   2. buildKDTree() / searchKDTree()：FLANN KD-tree 最近邻搜索
 *   3. advancedMatching()：双向匹配 + 交叉检查 + 三元组约束
 */

#pragma once

#include <flann/flann.hpp>
#include <vector>
#include <utility>
#include <Eigen/Core>

#include "my_teaser_ros/geometry.h"
#include "my_teaser_ros/fpfh.h"

namespace my_teaser_ros {

class Matcher {
public:
  using Feature = std::vector<Eigen::VectorXf>;       // 特征列表：每个点一个 Eigen 向量
  using KDTree = flann::Index<flann::L2<float>>;     // FLANN KD-tree（L2 距离）

  Matcher() = default;

  /**
   * @brief 计算源点云与目标点云的对应关系
   *
   * @param source_points 源点云
   * @param target_points 目标点云
   * @param source_features 源点云的 FPFH 特征
   * @param target_features 目标点云的 FPFH 特征
   * @param use_absolute_scale 是否使用绝对尺度（true=不缩放）
   * @param use_crosscheck 是否启用交叉检查
   * @param use_tuple_test 是否启用三元组距离约束
   * @param tuple_scale 三元组约束的容差因子（如 0.95）
   * @return 对应关系列表 (源索引, 目标索引)
   */
  std::vector<std::pair<int, int>> calculateCorrespondences(
      const PointCloud& source_points, const PointCloud& target_points,
      const FPFHCloud& source_features, const FPFHCloud& target_features,
      bool use_absolute_scale = true, bool use_crosscheck = true,
      bool use_tuple_test = true, float tuple_scale = 0.95f);

private:
  // ========== KD-tree 工具 ==========

  template <typename T> void buildKDTree(const std::vector<T>& data, KDTree* tree);
  template <typename T>
  void searchKDTree(KDTree* tree, const T& input, std::vector<int>& indices,
                    std::vector<float>& dists, int nn);

  // ========== 核心算法 ==========

  /**
   * @brief 高级匹配：双向匹配 → 交叉检查 → 三元组约束 → 去重
   */
  void advancedMatching(bool use_crosscheck, bool use_tuple_test, float tuple_scale);

  /**
   * @brief 点云归一化：去中心化（减均值）+ 尺度归一化（除以最大距离）
   */
  void normalizePoints(bool use_absolute_scale);

  // ========== 成员变量 ==========
  std::vector<PointCloud> pointcloud_;   // 归一化后的点云 [source, target]
  std::vector<Feature> features_;         // FPFH 特征 [source, target]
  std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> means_; // 各点云均值
  std::vector<std::pair<int, int>> corres_; // 最终对应关系
  float global_scale_ = 1.0f;            // 全局缩放因子
};

} // namespace my_teaser_ros
