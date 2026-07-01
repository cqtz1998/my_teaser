/**
 * @file registration.cc
 * @brief TEASER++ 鲁棒配准求解器的完整实现
 *
 * 包含：
 *   - ScalarTLSEstimator（标量 TLS 自适应投票）
 *   - TLSScaleSolver / ScaleInliersSelector（尺度估计/内点筛选）
 *   - GNCTLSRotationSolver（GNC-TLS 旋转估计）
 *   - TLSTranslationSolver（TLS 平移估计）
 *   - RobustRegistrationSolver（主 solve() 流程）
 */

#include "my_teaser_ros/registration.h"

#include <algorithm>
#include <omp.h>

namespace my_teaser_ros {

// ==================== ScalarTLSEstimator::estimate ====================

void ScalarTLSEstimator::estimate(const Eigen::RowVectorXd& X,
                                   const Eigen::RowVectorXd& ranges,
                                   double* estimate,
                                   Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {
  int N = static_cast<int>(X.cols());

  // ========== 构建区间端点列表 ==========
  // (X_i - α_i, +(i+1)) → 进入共识集
  // (X_i + α_i, -(i+1)) → 离开共识集
  std::vector<std::pair<double, int>> endpoints;
  endpoints.reserve(2 * N);
  for (int i = 0; i < N; ++i) {
    endpoints.emplace_back(X(i) - ranges(i), i + 1);
    endpoints.emplace_back(X(i) + ranges(i), -i - 1);
  }

  // 按端点值排序
  std::sort(endpoints.begin(), endpoints.end(),
            [](auto& a, auto& b) { return a.first < b.first; });

  // 计算权重：w_i = 1 / α_i²
  Eigen::RowVectorXd weights = ranges.array().square().inverse();

  int nr_centers = 2 * N;
  Eigen::RowVectorXd x_hat(1, nr_centers);
  Eigen::RowVectorXd x_cost(1, nr_centers);

  // 累计统计量
  double sum_ranges = ranges.sum();
  double dot_Xw = 0.0, dot_weights = 0.0;
  double sum_x = 0.0, sum_x2 = 0.0;
  int card = 0;

  // ========== O(N) 扫描 ==========
  for (int i = 0; i < nr_centers; ++i) {
    int idx = std::abs(endpoints[i].second) - 1;
    int eps = (endpoints[i].second > 0) ? 1 : -1; // +1=进入, -1=离开

    card += eps;
    dot_weights += eps * weights(idx);
    dot_Xw += eps * weights(idx) * X(idx);
    sum_ranges -= eps * ranges(idx);
    sum_x += eps * X(idx);
    sum_x2 += eps * X(idx) * X(idx);

    // 当前共识集的最优估计 = 加权均值
    x_hat(i) = dot_Xw / dot_weights;

    // TLS 代价：residual + Σ ranges(非共识)
    double residual = card * x_hat(i) * x_hat(i) + sum_x2 - 2.0 * sum_x * x_hat(i);
    x_cost(i) = residual + sum_ranges;
  }

  // 找最小代价
  size_t min_idx;
  x_cost.minCoeff(&min_idx);
  double best_est = x_hat(min_idx);

  if (estimate) *estimate = best_est;
  if (inliers) {
    *inliers = (X.array() - best_est).abs() <= ranges.array();
  }
}

// ==================== ScalarTLSEstimator::estimate_tiled ====================

void ScalarTLSEstimator::estimate_tiled(const Eigen::RowVectorXd& X,
                                         const Eigen::RowVectorXd& ranges,
                                         const int& s,
                                         double* estimate,
                                         Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {
  int N = static_cast<int>(X.cols());

  // 构建区间端点并排序
  Eigen::RowVectorXd h(2 * N);
  h << X - ranges, X + ranges;
  std::sort(h.data(), h.data() + h.cols(),
            [](double a, double b) { return a < b; });

  // 区间中心（相邻端点的中点）
  Eigen::RowVectorXd centers = (h.head(h.cols() - 1) + h.tail(h.cols() - 1)) / 2.0;
  int nr_centers = static_cast<int>(centers.cols());

  // 权重
  Eigen::RowVectorXd weights = ranges.array().square().inverse();

  Eigen::RowVectorXd x_hat = Eigen::RowVectorXd::Zero(1, nr_centers);
  Eigen::RowVectorXd x_cost = Eigen::RowVectorXd::Zero(1, nr_centers);

  // 分块边界
  size_t ih_bound = (static_cast<size_t>(nr_centers)) & ~(static_cast<size_t>(s - 1));
  size_t jh_bound = (static_cast<size_t>(N)) & ~(static_cast<size_t>(s - 1));

  std::vector<double> sum_ranges_vec(nr_centers, 0.0);
  std::vector<double> dot_Xw_vec(nr_centers, 0.0);
  std::vector<double> dot_w_vec(nr_centers, 0.0);
  std::vector<std::vector<double>> consensus_X(nr_centers);

  // 内层循环 lambda
  auto inner_loop = [&](size_t i, size_t jh, size_t jl_lb, size_t jl_ub) {
    double& sr = sum_ranges_vec[i];
    double& dXw = dot_Xw_vec[i];
    double& dw = dot_w_vec[i];
    auto& cX = consensus_X[i];

    size_t j = 0;
    for (size_t jl = jl_lb; jl < jl_ub; ++jl) {
      j = jh + jl;
      if (std::abs(X(j) - centers(i)) <= ranges(j)) {
        dXw += X(j) * weights(j);
        dw += weights(j);
        cX.push_back(X(j));
      } else {
        sr += ranges(j);
      }
    }

    if (j == static_cast<size_t>(N) - 1) {
      x_hat(i) = dXw / dw;
      double residual = 0.0;
      for (double xj : cX) {
        double d = xj - x_hat(i);
        residual += d * d;
      }
      x_cost(i) = residual + sr;
    }
  };

  // 分块并行主循环
#pragma omp parallel for shared(ih_bound, jh_bound, sum_ranges_vec, dot_Xw_vec, dot_w_vec, \
                                 consensus_X, centers, weights, N, X, x_hat, x_cost, s, ranges, inner_loop)
  for (size_t ih = 0; ih < ih_bound; ih += s) {
    for (size_t jh = 0; jh < jh_bound; jh += s) {
      for (int il = 0; il < s; ++il) {
        inner_loop(ih + il, jh, 0, s);
      }
    }
  }

  // 处理剩余列
#pragma omp parallel for
  for (int i = 0; i < nr_centers; ++i) {
    inner_loop(i, 0, jh_bound, N);
  }

  // 处理剩余行
#pragma omp parallel for
  for (size_t i = ih_bound; i < static_cast<size_t>(nr_centers); ++i) {
    inner_loop(i, 0, 0, N);
  }

  size_t min_idx;
  x_cost.minCoeff(&min_idx);
  double best_est = x_hat(min_idx);

  if (estimate) *estimate = best_est;
  if (inliers) {
    *inliers = (X.array() - best_est).abs() <= ranges.array();
  }
}

// ==================== TLSScaleSolver ====================

void TLSScaleSolver::solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                                    const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                                    double* scale,
                                    Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {
  // 每个点的范数
  Eigen::Matrix<double, 1, Eigen::Dynamic> src_norm =
      src.array().square().colwise().sum().sqrt();
  Eigen::Matrix<double, 1, Eigen::Dynamic> dst_norm =
      dst.array().square().colwise().sum().sqrt();

  // 原始尺度估计：s_i = |dst_i| / |src_i|
  Eigen::Matrix<double, 1, Eigen::Dynamic> raw_scales =
      dst_norm.array() / src_norm.array();

  // 容许误差：α_i = β / |src_i|，β = 2σ * sqrt(c̄²)
  double beta = 2.0 * noise_bound_ * std::sqrt(cbar2_);
  Eigen::Matrix<double, 1, Eigen::Dynamic> alphas =
      beta * src_norm.cwiseInverse();

  estimator_.estimate(raw_scales, alphas, scale, inliers);
}

// ==================== ScaleInliersSelector ====================

void ScaleInliersSelector::solveForScale(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                                          const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
                                          double* scale,
                                          Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {
  *scale = 1.0; // 假设无尺度差异

  Eigen::Matrix<double, 1, Eigen::Dynamic> src_norm =
      src.array().square().colwise().sum().sqrt();
  Eigen::Matrix<double, 1, Eigen::Dynamic> dst_norm =
      dst.array().square().colwise().sum().sqrt();

  double beta = 2.0 * noise_bound_ * std::sqrt(cbar2_);
  *inliers = (src_norm.array() - dst_norm.array()).abs().array() <= beta;
}

// ==================== GNCTLSRotationSolver ====================

void GNCTLSRotationSolver::solveForRotation(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
    Eigen::Matrix3d* rotation,
    Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {

  size_t N = src.cols();
  double sigma_sq = params_.noise_bound * params_.noise_bound;
  if (sigma_sq < 1e-16) sigma_sq = 1e-2; // 防止退化

  *rotation = Eigen::Matrix3d::Identity();

  Eigen::Matrix<double, 1, Eigen::Dynamic> weights(1, N);
  weights.setOnes();

  double mu = 1.0;
  double prev_cost = std::numeric_limits<double>::infinity();
  cost_ = std::numeric_limits<double>::infinity();

  // ========== GNC-TLS 主循环 ==========
  for (size_t iter = 0; iter < params_.max_iterations; ++iter) {

    // ---- 步骤 1：固定权重 → 加权 SVD 求旋转 ----
    *rotation = utils::svdRot(src, dst, weights);

    // ---- 步骤 2：计算残差 ----
    Eigen::Matrix<double, 3, Eigen::Dynamic> diff =
        (dst - (*rotation) * src).array().square();
    Eigen::Matrix<double, 1, Eigen::Dynamic> residuals_sq = diff.colwise().sum();

    // 首次迭代：初始化 μ
    if (iter == 0) {
      double max_r = residuals_sq.maxCoeff();
      mu = 1.0 / (2.0 * max_r / sigma_sq - 1.0);
      if (mu <= 0.0) {
        TEASER_DEBUG_INFO_MSG("GNC-TLS: initial residual very small. Terminating early.");
        break;
      }
    }

    // ---- 步骤 3：固定 R → 更新权重（TLS 规则）----
    double th1 = (mu + 1.0) / mu * sigma_sq;  // 上阈值
    double th2 = mu / (mu + 1.0) * sigma_sq;   // 下阈值

    cost_ = 0.0;
    for (size_t j = 0; j < N; ++j) {
      cost_ += weights(j) * residuals_sq(j);

      if (residuals_sq(j) >= th1) {
        weights(j) = 0.0;
      } else if (residuals_sq(j) <= th2) {
        weights(j) = 1.0;
      } else {
        double w = std::sqrt(sigma_sq * mu * (mu + 1.0) / residuals_sq(j)) - mu;
        weights(j) = std::max(0.0, std::min(1.0, w));
      }
    }

    // ---- 步骤 4：收敛检查 ----
    double cost_diff = std::abs(cost_ - prev_cost);
    mu *= params_.gnc_factor; // 增大 μ → TLS 变硬
    prev_cost = cost_;

    if (cost_diff < params_.cost_threshold) {
      TEASER_DEBUG_INFO_MSG("GNC-TLS converged at iter " << iter
                             << ", cost diff = " << cost_diff);
      break;
    }
  }

  // 输出内点
  if (inliers) {
    for (size_t i = 0; i < N; ++i) {
      (*inliers)(0, i) = (weights(i) >= 0.5);
    }
  }
}

// ==================== TLSTranslationSolver ====================

void TLSTranslationSolver::solveForTranslation(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst,
    Eigen::Vector3d* translation,
    Eigen::Matrix<bool, 1, Eigen::Dynamic>* inliers) {

  // 原始平移 = dst - src
  Eigen::Matrix<double, 3, Eigen::Dynamic> raw_t = dst - src;

  int N = static_cast<int>(src.cols());
  double beta = noise_bound_ * std::sqrt(cbar2_);
  Eigen::Matrix<double, 1, Eigen::Dynamic> alphas(1, N);
  alphas.setOnes();
  alphas *= beta;

  // 初始全部标记为内点
  inliers->setOnes(1, N);
  Eigen::Matrix<bool, 1, Eigen::Dynamic> tmp_inliers(1, N);

  // 对 x、y、z 分量分别 TLS 估计
  for (int i = 0; i < 3; ++i) {
    estimator_.estimate(raw_t.row(i), alphas, &((*translation)(i)), &tmp_inliers);
    // 逐元素 AND：只有三个分量都是内点才是最终内点
    *inliers = (*inliers).cwiseProduct(tmp_inliers);
  }
}

// ==================== RobustRegistrationSolver::computeTIMs ====================

Eigen::Matrix<double, 3, Eigen::Dynamic>
RobustRegistrationSolver::computeTIMs(const Eigen::Matrix<double, 3, Eigen::Dynamic>& v,
                                       Eigen::Matrix<int, 2, Eigen::Dynamic>* map) {
  int N = static_cast<int>(v.cols());
  int M = N * (N - 1) / 2;

  Eigen::Matrix<double, 3, Eigen::Dynamic> tims(3, M);
  map->resize(2, M);

#pragma omp parallel for shared(N, v, tims, map)
  for (int i = 0; i < N - 1; ++i) {
    int seg_start = i * N - i * (i + 1) / 2; // 等差数列求和：起始列偏移
    int seg_cols = N - 1 - i;                 // 当前段长度

    // 以点 i 为参考计算所有差向量
    Eigen::Matrix<double, 3, 1> vi = v.col(i);
    Eigen::Matrix<double, 3, Eigen::Dynamic> temp =
        v - vi * Eigen::MatrixXd::Ones(1, N);

    tims.middleCols(seg_start, seg_cols) = temp.rightCols(seg_cols);

    // 填充索引映射：(被减数, 减数)
    for (int j = 0; j < seg_cols; ++j) {
      (*map)(0, seg_start + j) = i + 1 + j; // 被减数索引
      (*map)(1, seg_start + j) = i;         // 减数索引
    }
  }

  return tims;
}

// ==================== RobustRegistrationSolver::solve ====================

RegistrationSolution
RobustRegistrationSolver::solve(const PointCloud& src_cloud,
                                const PointCloud& dst_cloud,
                                const std::vector<std::pair<int, int>>& correspondences) {
  // 将点云转换为 3×N 矩阵
  const int N = static_cast<int>(correspondences.size());
  if (N < 3) {
    TEASER_INFO_MSG("Too few correspondences (" << N << "). Aborting.");
    solution_.valid = false;
    return solution_;
  }

  Eigen::Matrix<double, 3, Eigen::Dynamic> src(3, N);
  Eigen::Matrix<double, 3, Eigen::Dynamic> dst(3, N);
  for (int i = 0; i < N; ++i) {
    const auto& si = src_cloud[correspondences[i].first];
    const auto& di = dst_cloud[correspondences[i].second];
    src.col(i) << si.x, si.y, si.z;
    dst.col(i) << di.x, di.y, di.z;
  }
  return solve(src, dst);
}

RegistrationSolution
RobustRegistrationSolver::solve(const Eigen::Matrix<double, 3, Eigen::Dynamic>& src,
                                const Eigen::Matrix<double, 3, Eigen::Dynamic>& dst) {
  const int N = static_cast<int>(src.cols());

  // ========== 第一步：计算 TIMs ==========
  src_tims_ = computeTIMs(src, &src_tims_map_);
  dst_tims_ = computeTIMs(dst, &dst_tims_map_);
  TEASER_DEBUG_INFO_MSG("TIMs computed: " << src_tims_.cols() << " measurements.");

  // ========== 第二步：尺度估计 ==========
  solveForScale(src_tims_, dst_tims_);
  TEASER_DEBUG_INFO_MSG("Scale estimated: " << solution_.scale);

  // ========== 第三步：最大团内点选择 ==========
  if (params_.inlier_selection_mode == INLIER_SELECTION_MODE::GREEDY_CLIQUE) {
    // 构建内点图
    inlier_graph_.populateVertices(N);
    for (int i = 0; i < static_cast<int>(scale_inliers_mask_.cols()); ++i) {
      if (scale_inliers_mask_(0, i)) {
        inlier_graph_.addEdge(src_tims_map_(0, i), src_tims_map_(1, i));
      }
    }

    // 贪心最大团求解
    GreedyMaxCliqueSolver::Params clique_params;
    clique_params.kcore_threshold = params_.kcore_heuristic_threshold;
    clique_params.time_limit = params_.max_clique_time_limit;

    GreedyMaxCliqueSolver clique_solver(clique_params);
    max_clique_ = clique_solver.findMaxClique(inlier_graph_);
    std::sort(max_clique_.begin(), max_clique_.end());

    TEASER_DEBUG_INFO_MSG("Max clique size: " << max_clique_.size());

    if (max_clique_.size() <= 1) {
      TEASER_INFO_MSG("Clique too small (" << max_clique_.size() << "). Aborting.");
      solution_.valid = false;
      return solution_;
    }
  } else {
    // 不筛选：所有测量点都是内点
    max_clique_.reserve(N);
    for (int i = 0; i < N; ++i) max_clique_.push_back(i);
  }

  // ========== 第四步：构建旋转估计 TIMs ==========
  const int M = static_cast<int>(max_clique_.size());

  if (params_.rotation_tim_graph == INLIER_GRAPH_FORMULATION::CHAIN) {
    // 链式图
    TEASER_DEBUG_INFO_MSG("Using chain graph for rotation TIMs.");
    pruned_src_tims_.resize(3, M);
    pruned_dst_tims_.resize(3, M);
    src_tims_map_rotation_.resize(2, M);
    dst_tims_map_rotation_.resize(2, M);

    for (int i = 0; i < M; ++i) {
      int root = max_clique_[i];
      int leaf = (i < M - 1) ? max_clique_[i + 1] : max_clique_[0]; // 闭环

      pruned_src_tims_.col(i) = src.col(leaf) - src.col(root);
      pruned_dst_tims_.col(i) = dst.col(leaf) - dst.col(root);

      src_tims_map_rotation_(0, i) = leaf;
      src_tims_map_rotation_(1, i) = root;
      dst_tims_map_rotation_(0, i) = leaf;
      dst_tims_map_rotation_(1, i) = root;
    }
  } else {
    // 完全图
    TEASER_DEBUG_INFO_MSG("Using complete graph for rotation TIMs.");
    Eigen::Matrix<double, 3, Eigen::Dynamic> src_in(3, M);
    Eigen::Matrix<double, 3, Eigen::Dynamic> dst_in(3, M);
    for (int i = 0; i < M; ++i) {
      src_in.col(i) = src.col(max_clique_[i]);
      dst_in.col(i) = dst.col(max_clique_[i]);
    }
    pruned_src_tims_ = computeTIMs(src_in, &src_tims_map_rotation_);
    pruned_dst_tims_ = computeTIMs(dst_in, &dst_tims_map_rotation_);
  }

  // ========== 第五步：去尺度 ==========
  pruned_dst_tims_ *= (1.0 / solution_.scale);

  // ========== 第六步：更新旋转求解器的噪声边界 ==========
  // TIM 噪声 = 原始噪声的 sqrt(2) 倍，去尺度后还需要 / scale
  // 保存原始值，使用完后恢复，避免多次 solve() 调用时噪声边界累积变化
  const double orig_noise_bound = rotation_solver_->getParams().noise_bound;
  auto rot_params = rotation_solver_->getParams();
  rot_params.noise_bound *= (2.0 / solution_.scale);
  rotation_solver_->setParams(rot_params);

  // ========== 第七步：旋转估计 ==========
  solveForRotation(pruned_src_tims_, pruned_dst_tims_);
  // 恢复原始噪声边界，避免影响下次调用
  rot_params.noise_bound = orig_noise_bound;
  rotation_solver_->setParams(rot_params);
  TEASER_DEBUG_INFO_MSG("Rotation estimated.");

  // 收集旋转内点
  rotation_inliers_.clear();
  for (int i = 0; i < static_cast<int>(rotation_inliers_mask_.cols()); ++i) {
    if (rotation_inliers_mask_(i)) {
      rotation_inliers_.push_back(i);
    }
  }

  // 准备平移估计输入
  Eigen::Matrix<double, 3, Eigen::Dynamic> rot_src(3, M);
  Eigen::Matrix<double, 3, Eigen::Dynamic> rot_dst(3, M);
  for (int i = 0; i < M; ++i) {
    rot_src.col(i) = src.col(max_clique_[i]);
    rot_dst.col(i) = dst.col(max_clique_[i]);
  }

  // ========== 第八步：平移估计 ==========
  // 模型：dst = s * R * src + t
  solveForTranslation(solution_.scale * solution_.rotation * rot_src, rot_dst);
  TEASER_DEBUG_INFO_MSG("Translation estimated: "
                         << solution_.translation.transpose());

  // 收集最终内点
  translation_inliers_ = utils::findNonzero<bool>(translation_inliers_mask_);

  solution_.valid = true;
  return solution_;
}

// ==================== RobustRegistrationSolver 子求解接口 ====================

double RobustRegistrationSolver::solveForScale(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2) {
  scale_inliers_mask_.resize(1, v1.cols());
  scale_solver_->solveForScale(v1, v2, &solution_.scale, &scale_inliers_mask_);
  return solution_.scale;
}

Eigen::Matrix3d RobustRegistrationSolver::solveForRotation(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2) {
  rotation_inliers_mask_.resize(1, v1.cols());
  rotation_solver_->solveForRotation(v1, v2, &solution_.rotation, &rotation_inliers_mask_);
  return solution_.rotation;
}

Eigen::Vector3d RobustRegistrationSolver::solveForTranslation(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v1,
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& v2) {
  translation_inliers_mask_.resize(1, v1.cols());
  translation_solver_->solveForTranslation(v1, v2, &solution_.translation,
                                           &translation_inliers_mask_);
  return solution_.translation;
}

} // namespace my_teaser_ros
