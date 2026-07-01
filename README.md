[README.md](https://github.com/user-attachments/files/29532081/README.md)
# my_teaser_ros

基于 TEASER++ 论文的 ROS1 鲁棒点云配准包。

## 算法管线

```
Source Cloud ──┐
               ├──> [FPFH 特征提取]
Target Cloud ──┘         │
                    [FLANN 特征匹配]
                         │
                    [TIM 平移不变测量]
                         │
                    [TLS 尺度估计]
                         │
                    [贪心最大团内点选择]
                         │
                    [GNC-TLS 旋转估计]
                         │
                    [TLS 平移估计]
                         │
                    RegistrationSolution
                    (scale, R, t, inliers)
```

## 依赖

- ROS1 (noetic / melodic)
- PCL >= 1.8
- Eigen3
- FLANN
- OpenMP

## 编译

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## 使用

### 1. 启动节点

```bash
roslaunch my_teaser_ros teaser_ros.launch
```

### 2. 发布点云

```bash
# 源点云（待变换）
rostopic pub /source_cloud sensor_msgs/PointCloud2 ...

# 目标点云（参考点云）
rostopic pub /target_cloud sensor_msgs/PointCloud2 ...
```

### 3. 触发配准

```bash
rosservice call /trigger_registration
```

### 4. 查看结果

```bash
# 变换话题
rostopic echo /teaser_ros/transform

# 服务响应
rosservice call /trigger_registration
# 返回: success, scale, translation[3], rotation[9], num_inliers, duration_sec, message
```

## 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `noise_bound` | double | 0.01 | 噪声边界 |
| `cbar2` | double | 1.0 | 残差/噪声比平方 |
| `estimate_scaling` | bool | true | 是否估计尺度 |
| `rotation_gnc_factor` | double | 1.4 | GNC μ 更新因子 |
| `rotation_max_iterations` | int | 100 | GNC 最大迭代次数 |
| `rotation_cost_threshold` | double | 1e-6 | GNC 收敛阈值 |
| `normal_search_radius` | double | 0.03 | 法线搜索半径 |
| `fpfh_search_radius` | double | 0.05 | FPFH 搜索半径 |
| `use_crosscheck` | bool | true | 交叉检查 |
| `use_tuple_test` | bool | true | 三元组约束 |
| `tuple_scale` | double | 0.95 | 三元组容差 |
| `inlier_selection_mode` | int | 0 | 0=贪心团, 1=不筛选 |

## 与原始 TEASER++ 的差异

- **简化最大团**：用 k-core 分解 + 贪心构造替代 PMC 外部库
- **省略认证**：不包含 DRS 可认证性验证模块
- **仅保留 GNC-TLS**：不含 FGR 和 Quatro 旋转求解器
- **自包含**：无需安装原始 TEASER++ 库

## 参考文献

- H. Yang, J. Shi, and L. Carlone, "TEASER: Fast and Certifiable Point Cloud Registration,"
  arXiv:2001.07715, 2020.
- H. Yang et al., "Graduated Non-Convexity for Robust Spatial Perception," 2019.
