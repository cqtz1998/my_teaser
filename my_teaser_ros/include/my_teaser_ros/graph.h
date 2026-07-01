/**
 * @file graph.h
 * @brief 无向图类（邻接表实现）与贪心最大团求解器
 *
 * Graph：简单无向图，顶点编号从 0 开始连续递增
 * GreedyMaxCliqueSolver：基于 k-core 分解 + 贪心构造的最大团求解器
 *   - 替代原版 PMC 库依赖
 *   - 策略：先 k-core 剪枝 → 按度数降序贪心构建团
 */

#pragma once

#include <vector>
#include <algorithm>
#include <unordered_set>

#include <Eigen/Core>

#include "my_teaser_ros/macros.h"

namespace my_teaser_ros {

/**
 * @brief 无向图类 —— 基于邻接表
 *
 * 约定：
 *   - 顶点以整数编号，必须从 0 开始连续
 *   - 边 (v1,v2) 双向存储在邻接表中
 */
class Graph {
public:
  Graph() : num_edges_(0) {}

  /**
   * @brief 用邻接表 map 构造图
   */
  explicit Graph(const std::map<int, std::vector<int>>& adj_list) {
    adj_list_.resize(adj_list.size());
    num_edges_ = 0;
    for (const auto& kv : adj_list) {
      adj_list_[kv.first] = kv.second;
      num_edges_ += kv.second.size();
    }
    num_edges_ /= 2; // 每条边被计数两次
  }

  /**
   * @brief 批量创建无连接的顶点
   */
  void populateVertices(const int& num_vertices) { adj_list_.resize(num_vertices); }

  /**
   * @brief 判断边是否存在
   */
  bool hasEdge(const int& v1, const int& v2) const {
    if (v1 >= static_cast<int>(adj_list_.size()) ||
        v2 >= static_cast<int>(adj_list_.size())) {
      return false;
    }
    const auto& neighbors = adj_list_[v1];
    return std::find(neighbors.begin(), neighbors.end(), v2) != neighbors.end();
  }

  /**
   * @brief 判断顶点是否存在
   */
  bool hasVertex(const int& v) const {
    return v < static_cast<int>(adj_list_.size());
  }

  /**
   * @brief 添加一条边（双向）
   */
  void addEdge(const int& v1, const int& v2) {
    if (hasEdge(v1, v2)) return;
    adj_list_[v1].push_back(v2);
    adj_list_[v2].push_back(v1);
    num_edges_++;
  }

  /**
   * @brief 获取顶点数量
   */
  int numVertices() const { return static_cast<int>(adj_list_.size()); }

  /**
   * @brief 获取边数量
   */
  int numEdges() const { return static_cast<int>(num_edges_); }

  /**
   * @brief 获取某个顶点的所有邻居
   */
  const std::vector<int>& getEdges(int id) const { return adj_list_[id]; }

  /**
   * @brief 获取所有顶点的列表
   */
  std::vector<int> getVertices() const {
    std::vector<int> v;
    v.reserve(adj_list_.size());
    for (size_t i = 0; i < adj_list_.size(); ++i) v.push_back(static_cast<int>(i));
    return v;
  }

  /**
   * @brief 获取邻接表
   */
  const std::vector<std::vector<int>>& getAdjList() const { return adj_list_; }

  /**
   * @brief 清空图
   */
  void clear() {
    adj_list_.clear();
    num_edges_ = 0;
  }

private:
  std::vector<std::vector<int>> adj_list_; // 邻接表
  size_t num_edges_;                        // 边计数
};

/**
 * @brief 贪心最大团求解器
 *
 * 算法分两步：
 *   1. k-core 分解：迭代删除度数小于 k 的顶点，记录每个顶点的 core number
 *   2. 贪心构造：按度数降序遍历顶点，对于能连接到团中所有顶点的顶点，加入团
 *
 * 如果 max_core 足够大（超过 kcore_threshold * num_vertices），
 * 直接返回所有 core number == max_core 的顶点，跳过贪心构造。
 */
class GreedyMaxCliqueSolver {
public:
  struct Params {
    double kcore_threshold = 0.5; // k-core 启发式阈值（比例）
    double time_limit = 3600.0;   // 时间上限（保留接口，贪心方法无需此限制）
  };

  GreedyMaxCliqueSolver() = default;
  explicit GreedyMaxCliqueSolver(Params params) : params_(params) {}

  /**
   * @brief 在给定图中找最大团
   * @param graph 输入的无向图
   * @return 最大团中顶点的索引列表
   */
  std::vector<int> findMaxClique(const Graph& graph);

private:
  Params params_;

  /**
   * @brief k-core 分解：计算每个顶点的 core number
   *
   * 算法：
   *   1. 计算每个顶点的度数
   *   2. 按度数升序排列顶点
   *   3. 对每个顶点 v：core[v] = 当前度数；将 v 从图中移除；更新邻居的度数
   *
   * @param graph 输入图
   * @return 每个顶点对应的 core number
   */
  std::vector<int> kcoreDecomposition(const Graph& graph);

  /**
   * @brief 贪心最大团构造
   *
   * 从种子顶点列表出发，按度数降序尝试将每个顶点加入团：
   *   如果候选顶点与团中所有顶点都有边相连，则加入。
   *
   * @param graph 输入图
   * @param seed_vertices 种子顶点列表（按度数降序排列）
   * @return 找到的团
   */
  std::vector<int> greedyMaxClique(const Graph& graph,
                                   const std::vector<int>& seed_vertices);
};

} // namespace my_teaser_ros
