/**
 * @file matcher.cc
 * @brief 特征匹配器的实现
 *
 * 使用 FLANN 库的 KD-tree 进行双向最近邻搜索，
 * 通过交叉检查和三元组距离约束过滤错误匹配。
 */

#include "my_teaser_ros/matcher.h"

#include <iostream>
#include <algorithm>
#include <random>
#include <unordered_set>

namespace my_teaser_ros {

std::vector<std::pair<int, int>> Matcher::calculateCorrespondences(
    const PointCloud& source_points, const PointCloud& target_points,
    const FPFHCloud& source_features, const FPFHCloud& target_features,
    bool use_absolute_scale, bool use_crosscheck, bool use_tuple_test, float tuple_scale) {

  // 存储两个点云
  pointcloud_.clear();
  pointcloud_.push_back(source_points);
  pointcloud_.push_back(target_points);

  // ========== 第一步：点云归一化 ==========
  normalizePoints(use_absolute_scale);

  // ========== 第二步：将 PCL FPFH 特征转换为 Eigen 向量 ==========
  features_.clear();
  Feature src_feat, dst_feat;

  for (const auto& f : source_features) {
    Eigen::VectorXf v(33);
    for (int i = 0; i < 33; ++i) v(i) = f.histogram[i];
    src_feat.push_back(v);
  }
  features_.push_back(src_feat);

  for (const auto& f : target_features) {
    Eigen::VectorXf v(33);
    for (int i = 0; i < 33; ++i) v(i) = f.histogram[i];
    dst_feat.push_back(v);
  }
  features_.push_back(dst_feat);

  // ========== 第三步：高级匹配 ==========
  advancedMatching(use_crosscheck, use_tuple_test, tuple_scale);

  return corres_;
}

void Matcher::normalizePoints(bool use_absolute_scale) {
  const int num = 2; // source 和 target 两个点云
  float max_global_scale = 0.0f;
  means_.clear();

  for (int i = 0; i < num; ++i) {
    // ---- 计算均值 ----
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    for (const auto& pt : pointcloud_[i]) {
      mean += Eigen::Vector3f(pt.x, pt.y, pt.z);
    }
    mean /= static_cast<float>(pointcloud_[i].size());
    means_.push_back(mean);

    // ---- 去中心化 ----
    for (auto& pt : pointcloud_[i]) {
      pt.x -= mean(0);
      pt.y -= mean(1);
      pt.z -= mean(2);
    }

    // ---- 计算尺度 ----
    float max_dist = 0.0f;
    for (const auto& pt : pointcloud_[i]) {
      float d = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
      if (d > max_dist) max_dist = d;
    }
    if (max_dist > max_global_scale) max_global_scale = max_dist;
  }

  // ---- 确定缩放因子 ----
  global_scale_ = use_absolute_scale ? 1.0f : max_global_scale;

  // ---- 应用尺度归一化 ----
  if (global_scale_ != 1.0f) {
    for (int i = 0; i < num; ++i) {
      for (auto& pt : pointcloud_[i]) {
        pt.x /= global_scale_;
        pt.y /= global_scale_;
        pt.z /= global_scale_;
      }
    }
  }
}

void Matcher::advancedMatching(bool use_crosscheck, bool use_tuple_test, float tuple_scale) {
  // 确保 fi 是点数较少的点云（优化 KD-tree）
  int fi = 0, fj = 1;
  bool swapped = false;
  if (pointcloud_[fj].size() > pointcloud_[fi].size()) {
    std::swap(fi, fj);
    swapped = true;
  }

  int nPti = static_cast<int>(pointcloud_[fi].size());
  int nPtj = static_cast<int>(pointcloud_[fj].size());

  // ========== 构建 FLANN KD-tree ==========
  KDTree tree_i(flann::KDTreeSingleIndexParams(15));
  buildKDTree(features_[fi], &tree_i);

  KDTree tree_j(flann::KDTreeSingleIndexParams(15));
  buildKDTree(features_[fj], &tree_j);

  std::vector<int> nn_idx(1);
  std::vector<float> nn_dist(1);
  std::vector<std::pair<int, int>> corres_ij, corres_ji;

  // ========== 双向最近邻匹配 ==========
  // 方向 1：fj → fi
  std::vector<int> i_to_j(nPti, -1);
  for (int j = 0; j < nPtj; ++j) {
    searchKDTree(&tree_i, features_[fj][j], nn_idx, nn_dist, 1);
    int i = nn_idx[0];
    if (i_to_j[i] == -1) {
      searchKDTree(&tree_j, features_[fi][i], nn_idx, nn_dist, 1);
      i_to_j[i] = nn_idx[0];
    }
    corres_ji.emplace_back(i, j);
  }

  // 方向 2：fi → fj
  for (int i = 0; i < nPti; ++i) {
    if (i_to_j[i] != -1) {
      corres_ij.emplace_back(i, i_to_j[i]);
    }
  }

  // 合并两个方向的匹配
  std::vector<std::pair<int, int>> corres;
  corres.insert(corres.end(), corres_ij.begin(), corres_ij.end());
  corres.insert(corres.end(), corres_ji.begin(), corres_ji.end());

  // ========== 交叉检查（可选）==========
  if (use_crosscheck) {
    std::cout << "[Matcher] Cross check enabled." << std::endl;
    // 构建 j→i 映射的快速查找表
    std::vector<std::unordered_set<int>> Mj_lookup(nPtj);
    for (const auto& c : corres_ji) {
      Mj_lookup[c.second].insert(c.first);
    }

    corres.clear();
    for (const auto& c : corres_ij) {
      int i = c.first, j = c.second;
      if (Mj_lookup[j].count(i)) {
        corres.emplace_back(i, j); // i→j 且 j→i → 保留
      }
    }
  } else {
    std::cout << "[Matcher] Skipping cross check." << std::endl;
  }

  // ========== 三元组距离约束（可选）==========
  if (use_tuple_test && tuple_scale > 0.0f && corres.size() >= 3) {
    std::cout << "[Matcher] Tuple test enabled." << std::endl;

    // 使用 <random> 替代弃用的 std::rand（线程安全、分布均匀）
    static thread_local std::mt19937 rng(std::random_device{}());

    int ncorr = static_cast<int>(corres.size());
    int num_trials = ncorr * 100;
    std::uniform_int_distribution<int> dist(0, ncorr - 1);
    std::vector<std::pair<int, int>> tuple_corres;

    for (int t = 0; t < num_trials; ++t) {
      // 随机选三对
      int i0 = corres[dist(rng)].first;
      int j0 = corres[dist(rng)].second;
      int i1 = corres[dist(rng)].first;
      int j1 = corres[dist(rng)].second;
      int i2 = corres[dist(rng)].first;
      int j2 = corres[dist(rng)].second;

      // 源三角形边长
      auto d = [&](int a, int b) {
        float dx = pointcloud_[fi][a].x - pointcloud_[fi][b].x;
        float dy = pointcloud_[fi][a].y - pointcloud_[fi][b].y;
        float dz = pointcloud_[fi][a].z - pointcloud_[fi][b].z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
      };
      float li0 = d(i0, i1), li1 = d(i1, i2), li2 = d(i2, i0);

      // 目标三角形边长
      auto d2 = [&](int a, int b) {
        float dx = pointcloud_[fj][a].x - pointcloud_[fj][b].x;
        float dy = pointcloud_[fj][a].y - pointcloud_[fj][b].y;
        float dz = pointcloud_[fj][a].z - pointcloud_[fj][b].z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
      };
      float lj0 = d2(j0, j1), lj1 = d2(j1, j2), lj2 = d2(j2, j0);

      // 边长一致性检查：scale * li < lj < li / scale
      auto check = [tuple_scale](float li, float lj) {
        return (li * tuple_scale < lj) && (lj < li / tuple_scale);
      };
      if (check(li0, lj0) && check(li1, lj1) && check(li2, lj2)) {
        tuple_corres.emplace_back(i0, j0);
        tuple_corres.emplace_back(i1, j1);
        tuple_corres.emplace_back(i2, j2);
      }
    }
    corres = std::move(tuple_corres);
  } else {
    std::cout << "[Matcher] Skipping tuple test." << std::endl;
  }

  // ========== 恢复源/目标顺序 ==========
  if (swapped) {
    for (auto& c : corres) std::swap(c.first, c.second);
  }

  // ========== 去重 ==========
  std::sort(corres.begin(), corres.end());
  corres.erase(std::unique(corres.begin(), corres.end()), corres.end());

  corres_ = std::move(corres);
}

// ==================== KD-tree 模板实现 ====================

template <typename T>
void Matcher::buildKDTree(const std::vector<T>& data, KDTree* tree) {
  int rows = static_cast<int>(data.size());
  int dim = static_cast<int>(data[0].size());

  std::vector<float> dataset(rows * dim);
  for (int i = 0; i < rows; ++i)
    for (int j = 0; j < dim; ++j)
      dataset[i * dim + j] = data[i][j];

  flann::Matrix<float> mat(&dataset[0], rows, dim);
  KDTree tmp(mat, flann::KDTreeSingleIndexParams(15));
  tmp.buildIndex();
  *tree = tmp;
}

template <typename T>
void Matcher::searchKDTree(KDTree* tree, const T& input, std::vector<int>& indices,
                           std::vector<float>& dists, int nn) {
  int dim = static_cast<int>(input.size());

  std::vector<float> query(dim);
  for (int i = 0; i < dim; ++i) query[i] = input(i);

  flann::Matrix<float> qmat(&query[0], 1, dim);
  indices.resize(nn);
  dists.resize(nn);
  flann::Matrix<int> imat(&indices[0], 1, nn);
  flann::Matrix<float> dmat(&dists[0], 1, nn);

  tree->knnSearch(qmat, imat, dmat, nn, flann::SearchParams(128));
}

// 显式实例化模板（防止链接错误）
template void Matcher::buildKDTree<Eigen::VectorXf>(const std::vector<Eigen::VectorXf>&, KDTree*);
template void Matcher::searchKDTree<Eigen::VectorXf>(KDTree*, const Eigen::VectorXf&,
                                                      std::vector<int>&, std::vector<float>&, int);

} // namespace my_teaser_ros
