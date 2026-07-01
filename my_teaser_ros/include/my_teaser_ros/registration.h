/**
 * @file registration.h
 * @brief TEASER++ 鲁棒配准求解器 —— 所有求解器的声明
 *
 * 配准流程（solve）：
 *   1. computeTIMs：平移不变测量（消除平移自由度）
 *   2. solveForScale：TLS 尺度估计 / 无尺度内点筛选
 *   3. 最大团内点选择（内点图 + 贪心最大团）
 *   4. 构建旋转估计 TIMs（链式图 / 完全图）
 *   5. solveForRotation：GNC-TLS 旋转估计
 *   6. solveForTranslation：TLS 分量级平移估计
 *
 * 类体系：
 *   ScalarTLSEstimator     —— 标量截断最小二乘（自适应投票）
 *   TLSScaleSolver         —— 尺度因子 TLS 估计
 *   ScaleInliersSelector   —— 无尺度差异的内点筛选
 *   GNCTLSRotationSolver   —— GNC-TLS 旋转估计
 *   TLSTranslationSolver   —— TLS 平移估计
 *   RobustRegistrationSolver —— 主求解器（整合上述所有组件）
 */

#pragma once

#include <memory>
#include <vector>
#include <limits>
#include <cmath>
#include <iostream>

#include <Eigen/Core>
#include <Eigen/SVD>
#include <Eigen/Geometry>

#include "my_teaser_ros/geometry.h"
#include "my_teaser_ros/graph.h"
#include "my_teaser_ros/utils.h"
#include "my_teaser_ros/macros.h"

namespace my_teaser_ros {

// ==================== 配准结果 ====================

/**
 * @brief 配准结果结构体
 */
struct RegistrationSolution {
  bool valid = true;               // 配准是否成功
  double scale = 1.0;              // 尺度因子
  Eigen::Vector3d translation;     // 平移向量
  Eigen::Matrix3d rotation;        // 旋转矩阵

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  RegistrationSolution()
      : translation(Eigen::Vector3d::Zero()),
        rotation(Eigen::Matrix3d::Identity()) {}
};

// ==================== 抽象求解器接口 ====================

class AbstractScaleSolver {
public:
  virtual ~AbstractScaleSolver() = default;
  virtual void solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                             const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                             double* scale,
                             Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) = 0;
};

class AbstractRotationSolver {
public:
  virtual ~AbstractRotationSolver() = default;
  virtual void solveForRotation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                                const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                                Eigen::Matrix3d* rotation,
                                Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) = 0;
};

class AbstractTranslationSolver {
public:
  virtual ~AbstractTranslationSolver() = default;
  virtual void solveForTranslation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                                   const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                                   Eigen::Vector3d* translation,
                                   Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) = 0;
};

// ==================== 标量 TLS 估计器 ====================

/**
 * @brief 标量截断最小二乘法估计器 —— 自适应投票算法
 *
 * 从含外点的标量测量 {X_i ± α_i} 中鲁棒地估计真实值 x̂。
 *
 * 算法：构建所有区间端点 → 排序 → O(N) 扫描，维护共识集统计量 →
 *       在每个区间中心计算 TLS 代价 → 选最小代价点作为估计值
 */
class ScalarTLSEstimator {
public:
  ScalarTLSEstimator() = default;

  /**
   * @brief TLS 估计（基础版，O(N log N) 区间扫描）
   * @param X 测量值行向量（1×N）
   * @param ranges 容许误差行向量（1×N）
   * @param estimate [out] 最优估计值
   * @param inliers [out] 内点布尔标记
   */
  void estimate(const Eigen::RowVectorXd& X,
                const Eigen::RowVectorXd& ranges,
                double* estimate,
                Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers);

  /**
   * @brief TLS 估计（循环分块优化版，支持 OpenMP 并行）
   * @param X 测量值行向量
   * @param ranges 容许误差行向量
   * @param s 分块大小
   * @param estimate [out] 最优估计值
   * @param inliers [out] 内点布尔标记
   */
  void estimate_tiled(const Eigen::RowVectorXd& X,
                      const Eigen::RowVectorXd& ranges,
                      const int& s,
                      double* estimate,
                      Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers);
};

// ==================== 尺度求解器 ====================

/**
 * @brief TLS 尺度求解器 —— 对原始尺度估计值进行鲁棒估计
 *
 * 假设：dst = s * R * src
 *   1. 计算 s_i = |dst_i| / |src_i|
 *   2. 容许误差 α_i = β / |src_i|，其中 β = 2 * noise_bound * sqrt(cbar2)
 *   3. 对 {s_i} 运行 ScalarTLSEstimator
 */
class TLSScaleSolver : public AbstractScaleSolver {
public:
  TLSScaleSolver(double noise_bound, double cbar2)
      : noise_bound_(noise_bound), cbar2_(cbar2) {}

  void solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                     const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                     double* scale,
                     Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) override;

private:
  double noise_bound_;
  double cbar2_;
  ScalarTLSEstimator estimator_;
};

/**
 * @brief 尺度内点选择器 —— 假设无尺度差异（scale=1），仅筛内点
 *
 * 内点条件：||dst_i| - |src_i|| <= 2 * noise_bound * sqrt(cbar2)
 */
class ScaleInliersSelector : public AbstractScaleSolver {
public:
  ScaleInliersSelector(double noise_bound, double cbar2)
      : noise_bound_(noise_bound), cbar2_(cbar2) {}

  void solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                     const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                     double* scale,
                     Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) override;

private:
  double noise_bound_;
  double cbar2_;
};

// ==================== 旋转求解器 ====================

/**
 * @brief GNC-TLS 旋转求解器 —— 渐进非凸性 + 截断最小二乘法
 *
 * 每次迭代：
 *   1. 固定权重 w → 加权 SVD 求解最优旋转 R
 *   2. 固定 R → 更新权重 w（TLS 三区域分段函数）
 *   3. μ = μ * gnc_factor（增加 μ → TLS 函数变硬）
 *
 * TLS 权重更新（σ² = noise_bound²）：
 *   r² >= (μ+1)/μ * σ²  ⇒  w = 0（外点）
 *   r² <= μ/(μ+1) * σ²  ⇒  w = 1（内点）
 *   else                 ⇒  w = sqrt(σ²μ(μ+1)/r²) - μ（软过渡）
 *
 * 参考：
 *   H. Yang et al., "Graduated Non-Convexity for Robust Spatial Perception," 2019.
 */
class GNCTLSRotationSolver : public AbstractRotationSolver {
public:
  struct Params {
    size_t max_iterations = 100;    // 最大迭代次数
    double cost_threshold = 1e-6;   // 代价收敛阈值
    double gnc_factor = 1.4;        // μ 更新因子
    double noise_bound = 0.01;      // 噪声边界 σ
  };

  GNCTLSRotationSolver() = default;
  explicit GNCTLSRotationSolver(Params params) : params_(params) {}

  void solveForRotation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                        const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                        Eigen::Matrix3d* rotation,
                        Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) override;

  Params getParams() const { return params_; }
  void setParams(const Params& p) { params_ = p; }
  double getCostAtTermination() const { return cost_; }

private:
  Params params_;
  double cost_ = std::numeric_limits<double>::infinity();
};

// ==================== 平移求解器 ====================

/**
 * @brief TLS 平移求解器 —— 对 x、y、z 分量独立进行 TLS 估计
 *
 * 假设：dst = src + t
 * 只有三个分量同时为内点的测量才被标记为最终内点。
 */
class TLSTranslationSolver : public AbstractTranslationSolver {
public:
  TLSTranslationSolver(double noise_bound, double cbar2)
      : noise_bound_(noise_bound), cbar2_(cbar2) {}

  void solveForTranslation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                           const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                           Eigen::Vector3d* translation,
                           Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) override;

private:
  double noise_bound_;
  double cbar2_;
  ScalarTLSEstimator estimator_;
};

// ==================== 主求解器 ====================

/**
 * @brief 鲁棒配准求解器 —— 整合尺度、最大团、旋转、平移估计
 *
 * 使用示例：
 * @code
 *   RobustRegistrationSolver::Params params;
 *   params.noise_bound = 0.01;
 *   RobustRegistrationSolver solver(params);
 *   auto result = solver.solve(src, dst);
 * @endcode
 */
class RobustRegistrationSolver {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  enum class INLIER_SELECTION_MODE {
    GREEDY_CLIQUE = 0,  // k-core + 贪心最大团
    NONE = 1,           // 跳过内点选择
  };

  enum class INLIER_GRAPH_FORMULATION {
    CHAIN = 0,    // 链式图（仅相邻顶点间的 TIM）
    COMPLETE = 1, // 完全图（所有顶点对间的 TIM）
  };

  struct Params {
    double noise_bound = 0.01;           // 噪声边界 σ
    double cbar2 = 1.0;                  // 最大允许残差²/σ² 比
    bool estimate_scaling = true;        // 是否估计尺度
    double rotation_gnc_factor = 1.4;    // GNC μ 更新因子
    size_t rotation_max_iterations = 100; // GNC 最大迭代次数
    double rotation_cost_threshold = 1e-6; // GNC 收敛阈值
    INLIER_GRAPH_FORMULATION rotation_tim_graph = INLIER_GRAPH_FORMULATION::CHAIN;
    INLIER_SELECTION_MODE inlier_selection_mode = INLIER_SELECTION_MODE::GREEDY_CLIQUE;
    double kcore_heuristic_threshold = 0.5; // k-core 启发式阈值
    double max_clique_time_limit = 3600.0;  // 最大团时间上限
  };

  RobustRegistrationSolver() = default;
  explicit RobustRegistrationSolver(const Params& params) { reset(params); }

  /**
   * @brief 计算平移不变测量（TIMs）
   *
   * TIM_{ij} = v_j - v_i（对所有 i < j）
   * 输出：3 × (N*(N-1)/2) 矩阵
   * 并行化：外层循环用 OpenMP
   */
  Eigen::Matrix<double, 3, Eigen::Dynamic>
  computeTIMs(const Eigen::Matrix<double, 3, Eigen::Dynamic>& v,
              Eigen::Matrix<int, 2, Eigen::Dynamic>* map);

  /**
   * @brief 执行完整配准（点云 + 对应关系输入）
   */
  RegistrationSolution solve(const PointCloud& src_cloud,
                             const PointCloud& dst_cloud,
                             const std::vector<std::pair<int, int>>& correspondences);

  /**
   * @brief 执行完整配准（矩阵输入，对应关系已建立）
   */
  RegistrationSolution solve(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                             const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst);

  // ========== 结果访问 ==========
  const RegistrationSolution& getSolution() const { return solution_; }
  const std::vector<int>& getInlierMaxClique() const { return max_clique_; }
  const std::vector<int>& getTranslationInliers() const { return translation_inliers_; }
  const std::vector<int>& getRotationInliers() const { return rotation_inliers_; }
  const Eigen::Matrix<bool, 1, Eigen::Dynamic>& getScaleInliersMask() const { return scale_inliers_mask_; }
  const Eigen::Matrix<bool, 1, Eigen::Dynamic>& getRotationInliersMask() const { return rotation_inliers_mask_; }
  const Eigen::Matrix<bool, 1, Eigen::Dynamic>& getTranslationInliersMask() const { return translation_inliers_mask_; }

  Params getParams() const { return params_; }

private:
  Params params_;
  RegistrationSolution solution_;

  // ========== 内点掩码 ==========
  Eigen::Matrix<bool, 1, Eigen::Dynamic> scale_inliers_mask_;
  Eigen::Matrix<bool, 1, Eigen::Dynamic> rotation_inliers_mask_;
  Eigen::Matrix<bool, 1, Eigen::Dynamic> translation_inliers_mask_;

  // ========== TIMs ==========
  Eigen::Matrix<double, 3, Eigen::Dynamic> src_tims_, dst_tims_;
  Eigen::Matrix<double, 3, Eigen::Dynamic> pruned_src_tims_, pruned_dst_tims_;
  Eigen::Matrix<int, 2, Eigen::Dynamic> src_tims_map_, dst_tims_map_;
  Eigen::Matrix<int, 2, Eigen::Dynamic> src_tims_map_rotation_, dst_tims_map_rotation_;

  // ========== 内点索引 ==========
  std::vector<int> max_clique_;
  std::vector<int> rotation_inliers_;
  std::vector<int> translation_inliers_;

  // ========== 内点图 ==========
  Graph inlier_graph_;

  // ========== 子求解器 ==========
  std::unique_ptr<AbstractScaleSolver> scale_solver_;
  std::unique_ptr<GNCTLSRotationSolver> rotation_solver_;
  std::unique_ptr<AbstractTranslationSolver> translation_solver_;

  // ========== 子求解调用 ==========
  double solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
                       const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2);
  Eigen::Matrix3d solveForRotation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
                                   const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2);
  Eigen::Vector3d solveForTranslation(const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
                                      const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2);

  /**
   * @brief 重置求解器（根据参数初始化所有子求解器）
   */
  void reset(const Params& params) {
    params_ = params;

    if (params_.estimate_scaling) {
      scale_solver_ = std::make_unique<TLSScaleSolver>(params_.noise_bound, params_.cbar2);
    } else {
      scale_solver_ = std::make_unique<ScaleInliersSelector>(params_.noise_bound, params_.cbar2);
    }

    GNCTLSRotationSolver::Params rot_params;
    rot_params.max_iterations = params_.rotation_max_iterations;
    rot_params.cost_threshold = params_.rotation_cost_threshold;
    rot_params.gnc_factor = params_.rotation_gnc_factor;
    rot_params.noise_bound = params_.noise_bound;
    rotation_solver_ = std::make_unique<GNCTLSRotationSolver>(rot_params);

    translation_solver_ = std::make_unique<TLSTranslationSolver>(params_.noise_bound, params_.cbar2);

    max_clique_.clear();
    rotation_inliers_.clear();
    translation_inliers_.clear();
    inlier_graph_.clear();
  }
};

} // namespace my_teaser_ros
