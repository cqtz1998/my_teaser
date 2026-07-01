/**
 * @file utils.h
 * @brief 工具函数集（头文件专用，模板 + 内联函数）
 *
 * 包含：
 *   - hatmap：hat map 运算，将 3D 向量映射为反对称矩阵
 *   - svdRot：带权重的最小二乘旋转估计（SO(3)，基于 SVD）
 *   - calculateDiameter：点集直径计算
 *   - findNonzero：查找布尔向量中真值的索引
 */

#pragma once

#include <vector>
#include <Eigen/Core>
#include <Eigen/SVD>
#include <Eigen/Geometry>

namespace my_teaser_ros {
namespace utils {

/**
 * @brief Hat map：将 3D 向量映射为反对称矩阵
 *
 * hat(u) * v = u × v （向量叉积的矩阵表示）
 *
 * @param u 3×1 输入向量
 * @return 3×3 反对称矩阵
 */
inline Eigen::Matrix3d hatmap(const Eigen::Matrix<double, 3, 1>& u) {
  Eigen::Matrix3d x;
  // clang-format off
  x << 0,    -u(2),  u(1),
       u(2),  0,    -u(0),
      -u(1),  u(0),  0;
  // clang-format on
  return x;
}

/**
 * @brief 带权重的 SVD 旋转估计（SO(3)）
 *
 * 求解：min_{R ∈ SO(3)} Σ w_i * |Y_i - R * X_i|²
 *
 * 方法：
 *   1. 计算相关矩阵 H = X * diag(W) * Y^T
 *   2. 对 H 做 SVD：H = U * S * V^T
 *   3. R = V * U^T（若 det(VU^T) < 0，翻转 V 最后一列）
 *
 * 参考：http://igl.ethz.ch/projects/ARAP/svd_rot.pdf
 *
 * @param X 3×N 源点矩阵
 * @param Y 3×N 目标点矩阵
 * @param W 1×N 权重行向量
 * @return 3×3 旋转矩阵 R
 */
inline Eigen::Matrix3d svdRot(const Eigen::Matrix<double, 3, Eigen::Dynamic>& X,
                              const Eigen::Matrix<double, 3, Eigen::Dynamic>& Y,
                              const Eigen::Matrix<double, 1, Eigen::Dynamic>& W) {
  // 构建相关矩阵 H = X * diag(W) * Y^T
  Eigen::Matrix3d H = X * W.asDiagonal() * Y.transpose();

  // Jacobi SVD 分解（对 3×3 方阵足够快）
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d U = svd.matrixU();
  Eigen::Matrix3d V = svd.matrixV();

  // 确保 det(R) = +1（而不是 -1 的反射）
  if (U.determinant() * V.determinant() < 0) {
    V.col(2) *= -1;
  }

  return V * U.transpose();
}

/**
 * @brief 计算点集的直径 —— 2 × 最大离中心距离
 *
 * 计算步骤：
 *   1. 求中心（列均值）
 *   2. 每个点减去中心
 *   3. 返回 2 × 最大范数
 *
 * @tparam T 数值类型
 * @tparam D 空间维度
 * @param X D×N 点矩阵
 * @return 直径（浮点数）
 */
template <class T, int D>
float calculateDiameter(const Eigen::Matrix<T, D, Eigen::Dynamic>& X) {
  Eigen::Matrix<T, D, 1> cog = X.rowwise().sum() / X.cols();  // 中心
  Eigen::Matrix<T, D, Eigen::Dynamic> P = X.colwise() - cog;   // 去中心化
  Eigen::Matrix<T, 1, Eigen::Dynamic> temp = P.array().square().colwise().sum();
  return 2 * std::sqrt(temp.maxCoeff());
}

/**
 * @brief 查找布尔行向量中真值元素的索引
 *
 * @tparam T 元素类型（通常为 bool）
 * @param mask 1×N 布尔行向量
 * @return 真值元素索引列表
 */
template <class T>
inline std::vector<int> findNonzero(const Eigen::Matrix<T, 1, Eigen::Dynamic>& mask) {
  std::vector<int> result;
  for (size_t i = 0; i < mask.cols(); ++i) {
    if (mask(i)) {
      result.push_back(static_cast<int>(i));
    }
  }
  return result;
}

} // namespace utils
} // namespace my_teaser_ros
