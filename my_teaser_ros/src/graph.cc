/**
 * @file graph.cc
 * @brief 贪心最大团求解器的实现
 *
 * 用 k-core 分解 + 贪心构造替代原版的 PMC（并行最大团）库，
 * 简化依赖的同时保持了有效的外点过滤能力。
 */

#include "my_teaser_ros/graph.h"

#include <algorithm>
#include <numeric>
#include <map>

namespace my_teaser_ros {

std::vector<int> GreedyMaxCliqueSolver::findMaxClique(const Graph& graph) {
  int num_vertices = graph.numVertices();

  if (num_vertices == 0) {
    return {};
  }
  if (num_vertices == 1) {
    return {0};
  }

  // ========== 第一步：k-core 分解 ==========
  std::vector<int> core_numbers = kcoreDecomposition(graph);

  // 找到最大 core number
  int max_core = *std::max_element(core_numbers.begin(), core_numbers.end());

  TEASER_DEBUG_INFO_MSG("Max core number: " << max_core);
  TEASER_DEBUG_INFO_MSG("Num vertices: " << num_vertices);

  // 如果最大 core number 比例很高，直接取 core number >= max_core 的顶点
  // 这意味着图非常密集，最大团几乎就是这些顶点
  if (max_core > static_cast<int>(params_.kcore_threshold * num_vertices)) {
    TEASER_DEBUG_INFO_MSG("High core number detected. Using k-core filtering only.");
    std::vector<int> clique;
    for (int i = 0; i < num_vertices; ++i) {
      if (core_numbers[i] >= max_core) {
        clique.push_back(i);
      }
    }
    // 验证这些顶点确实构成团（在密集场景下通常是成立的）
    // 如果不完全连通，用贪心进一步过滤
    bool is_clique = true;
    for (size_t i = 0; i < clique.size() && is_clique; ++i) {
      for (size_t j = i + 1; j < clique.size() && is_clique; ++j) {
        if (!graph.hasEdge(clique[i], clique[j])) {
          is_clique = false;
        }
      }
    }
    if (is_clique && !clique.empty()) {
      return clique;
    }
    // 如果不是完全团，继续用贪心方法
    TEASER_DEBUG_INFO_MSG("k-core set is not a full clique. Falling back to greedy.");
  }

  // ========== 第二步：贪心最大团构造 ==========
  // 按度数降序排列种子顶点
  std::vector<int> seeds(num_vertices);
  std::iota(seeds.begin(), seeds.end(), 0);
  std::sort(seeds.begin(), seeds.end(), [&](int a, int b) {
    return graph.getEdges(a).size() > graph.getEdges(b).size();
  });

  std::vector<int> clique = greedyMaxClique(graph, seeds);

  // ========== 安全检查 ==========
  if (clique.size() <= 1) {
    TEASER_DEBUG_INFO_MSG("Max clique size <= 1. This may indicate a low-overlap scenario.");
    // 回退：返回所有度数 >= 1 的顶点
    std::vector<int> fallback;
    for (int i = 0; i < num_vertices; ++i) {
      if (!graph.getEdges(i).empty()) {
        fallback.push_back(i);
      }
    }
    return fallback.empty() ? clique : fallback;
  }

  return clique;
}

std::vector<int> GreedyMaxCliqueSolver::kcoreDecomposition(const Graph& graph) {
  /**
   * k-core 分解算法（O(V+E) 复杂度）：
   *
   * 一个顶点的 core number 是最大的 k 值，使得该顶点属于某个 k-core。
   * k-core 是图中每个顶点度数都至少为 k 的最大子图。
   *
   * 实现：
   *   1. 计算所有顶点的度数
   *   2. 将顶点按度数分桶（bin sort）
   *   3. 从度数最小的顶点开始：记录其 core number = 当前度数，
   *      将它从图中移除，更新其邻居的度数，邻居可能因此落入更低的桶
   */
  int V = graph.numVertices();
  std::vector<int> core(V, 0);
  std::vector<int> degree(V, 0);
  std::vector<bool> removed(V, false);

  // 计算初始度数
  int max_deg = 0;
  for (int i = 0; i < V; ++i) {
    degree[i] = static_cast<int>(graph.getEdges(i).size());
    if (degree[i] > max_deg) max_deg = degree[i];
  }

  // 按度数分桶
  std::vector<std::vector<int>> bins(max_deg + 1);
  for (int i = 0; i < V; ++i) {
    bins[degree[i]].push_back(i);
  }

  // 从低度数向高度数处理
  for (int d = 0; d <= max_deg; ++d) {
    while (!bins[d].empty()) {
      int v = bins[d].back();
      bins[d].pop_back();

      if (removed[v]) continue;
      removed[v] = true;
      core[v] = d; // 当前度数即为此顶点的 core number

      // 对 v 的每个邻居，如果尚未被移除，降低其度数
      for (int neighbor : graph.getEdges(v)) {
        if (removed[neighbor]) continue;

        int old_deg = degree[neighbor];
        degree[neighbor]--;

        // 将邻居从旧度数桶移到新度数桶（swap-pop，O(1)）
        auto& old_bin = bins[old_deg];
        auto it = std::find(old_bin.begin(), old_bin.end(), neighbor);
        if (it != old_bin.end()) {
          *it = old_bin.back();
          old_bin.pop_back();
        }

        int new_deg = degree[neighbor];
        if (new_deg >= 0) {
          bins[new_deg].push_back(neighbor);
        }
      }
    }
  }

  return core;
}

std::vector<int> GreedyMaxCliqueSolver::greedyMaxClique(
    const Graph& graph, const std::vector<int>& seed_vertices) {
  /**
   * 贪心最大团构造：
   *
   * 从空团开始，按度数降序遍历每个候选顶点：
   *   如果候选顶点与当前团中所有顶点都有边相连 → 加入团
   *
   * 复杂度：O(V * C)，其中 C 是最终团的大小
   */
  std::vector<int> clique;

  for (int v : seed_vertices) {
    // 检查 v 是否与团中所有顶点都相邻
    bool is_connected_to_all = true;
    for (int c : clique) {
      if (!graph.hasEdge(v, c)) {
        is_connected_to_all = false;
        break;
      }
    }

    if (is_connected_to_all) {
      clique.push_back(v);
    }
  }

  return clique;
}

} // namespace my_teaser_ros
