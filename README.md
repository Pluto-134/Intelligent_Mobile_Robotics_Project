# 基于多算法融合的三维移动机器人路径规划与轨迹生成
# 3D Mobile Robot Path Planning and Trajectory Generation Based on RRT/RRT*/RRT-Connect/A* and Cubic Spline Interpolation

## 摘要 (Abstract)
**摘要**：针对复杂三维环境下移动机器人的自主导航问题，本文提出了一种结合全局路径规划与三次样条插值的轨迹生成框架。首先，构建了包含随机分布圆柱体障碍物的三维飞行环境模型。其次，实现了多种主流路径规划算法并进行了对比，包括：**快速扩展随机树 (RRT)**、**渐进最优 RRT (RRT\*)**、**双向快速扩展随机树 (RRT-Connect)** 以及 **A\* 算法**。最后，通过三次样条插值技术对离散路径点进行平滑处理，生成了满足运动学连续性的位置-时间轨迹。仿真实验表明，RRT-Connect 在计算效率上优势显著，RRT* 能够显著优化路径长度，而 A* 保证了分辨率下的最优性。

**关键词**：移动机器人；路径规划；三维环境；RRT算法；RRT-Connect；RRT*；A*算法；三次样条插值；轨迹平滑

**Abstract**: Addressing the problem of autonomous navigation for mobile robots in complex 3D environments, this paper proposes a trajectory generation framework combining global path planning and Cubic Spline Interpolation. First, a 3D flight environment model containing randomly distributed cylindrical obstacles is constructed. Second, multiple path planning algorithms are implemented and compared, including **Rapidly-exploring Random Tree (RRT)**, **Asymptotically Optimal RRT (RRT\*)**, **Bidirectional RRT (RRT-Connect)**, and the **A\* Algorithm**. Finally, Cubic Spline Interpolation is applied to smooth the discrete path points, generating position-time trajectories that satisfy kinematic continuity. Simulation results demonstrate that RRT-Connect offers significant advantages in computational efficiency, RRT* effectively optimizes path length, and A* guarantees optimality within the grid resolution.

**Keywords**: Mobile Robot; Path Planning; 3D Environment; RRT Algorithm; RRT-Connect; RRT*; A* Algorithm; Cubic Spline Interpolation; Trajectory Smoothing

---

## 1. 引言 (Introduction)
随着移动机器人技术的发展，其在无人机巡检、仓储物流及灾难救援等领域的应用日益广泛。在未知的复杂三维环境中，如何快速规划出一条安全且易于跟踪的路径是实现自主导航的关键技术之一。

本文旨在实现一个全面的三维路径规划与轨迹生成系统，集成了多种算法以适应不同的应用需求。在前端，系统支持：
1.  **RRT**: 基础采样算法，适合快速探索。
2.  **RRT\***: 引入重连机制，随着迭代次数增加收敛至最优路径。
3.  **RRT-Connect**: 采用双向贪婪搜索，极大提升了大空间下的搜索速度。
4.  **A\***: 经典的图搜索算法，提供确定性的最优解。

在后端，应用 **三次样条插值 (Cubic Spline Interpolation)** 生成平滑轨迹，以满足底层控制对连续性的要求。

## 2. 系统模型 (System Model)
### 2.1 环境建模
实验环境设定为一个长方体三维空间 $S \subset \mathbb{R}^3$，空间尺寸定义为 $L \times W \times H$。环境中随机分布着 $N$ 个圆柱体障碍物 $O = \{o_1, o_2, ..., o_N\}$。

对于空间中任意一点 $p(x, y, z)$，其是否发生碰撞的判定条件为：
1.  **边界约束**：$p$ 必须位于环境边界内。
2.  **障碍物约束**：$p$ 即使考虑安全距离 $\epsilon$，也不得位于任意障碍物内部。为加速计算，碰撞检测采用了平方距离判断，避免了昂贵的平方根运算。

## 3. 算法详述 (Methodology)

### 3.1 基于采样的方法 (Sampling-based Methods)

#### 3.1.1 RRT (Rapidly-exploring Random Tree)
基础 RRT 算法通过构建一棵以起点为根的随机搜索树，不断向目标点扩展。
*   **特性**：概率完备，但在复杂环境中生成的路径较曲折且非最优。

#### 3.1.2 RRT* (RRT-Star)
RRT* 在 RRT 的基础上引入了两个关键改进：
1.  **优化父节点 (Choose Parent)**：在连接新节点时，在邻域内选择累积代价（Cost）最小的节点作为父节点。
2.  **重连 (Rewire)**：加入新节点后，检查是否可以通过该节点优化邻域内其他节点的路径代价。
本项实现中还加入了**惰性碰撞检测 (Lazy Collision Checking)** 和**动态半径调整**，以平衡计算速度与路径质量。

#### 3.1.3 RRT-Connect
RRT-Connect 同时从起点和终点生长两棵树，并采用贪婪策略尝试连接这两棵树。
*   **优势**：双向搜索显著减少了探索盲区，特别适合“狭窄通道”问题，计算效率通常远高于 RRT 和 RRT*。

### 3.2 基于搜索的方法 (Search-based Methods)
#### 3.2.1 A* 算法 (Branch: `A-`)
A* 算法在离散化的三维栅格地图上进行启发式搜索。
*   **代价函数**：$f(n) = g(n) + h(n)$（$h(n)$ 采用欧氏距离）。
*   **特性**：保证找到分辨率下的最优路径，但计算量随空间分辨率呈立方级增长。

### 3.3 基于三次样条的轨迹生成
为解决前端规划路径（折线）不平滑的问题，采用三次样条插值对路径点序列进行拟合。
对每一段时间区间 $[t_i, t_{i+1}]$，构造三次多项式函数 $S(t)$，使得曲线经过所有路径点，且在连接点处的一阶导数（速度）和二阶导数（加速度）连续。

## 4. 实验结果及分析 (Experimental Results and Analysis)

### 4.1 实验设置
*   **环境**: $20 \times 20 \times 5$ (m)，50 个随机障碍物。
*   **RRT系列**: 步长 0.8 m，最大迭代 5000 次 (RRT-Connect 2000次)。

### 4.2 性能对比

| 算法            | 路径质量 (Cost)         | 计算效率 (Time) | 适用场景               |
| :-------------- | :---------------------- | :-------------- | :--------------------- |
| **RRT**         | 低 (曲折)               | 中              | 简单探索               |
| **RRT\***       | **高 (渐进最优)**       | 低 (需大量迭代) | 对路径长度敏感的场景   |
| **RRT-Connect** | 中 (较平直)             | **极高**        | 实时性要求高、环境复杂 |
| **A\***         | **最优 (受限于分辨率)** | 取决于分辨率    | 低维、离散空间         |

### 4.3 时间复杂度分析 (Time Complexity Analysis)
*   **RRT**: $O(K^2)$ (无空间索引)。
*   **RRT\***: $O(K^2)$，但常数项因子较大（需遍历近邻并进行多次碰撞检测）。
*   **RRT-Connect**: 同样基于最近邻搜索，但由于双向贪婪策略，通常能在更少的迭代次数 $K_{conn} \ll K_{rrt}$ 内找到解。
*   **A\***: $O(V \log V)$，受限于栅格数量 $V$。

## 5. 结论 (Conclusion)
本文实现了一个集成了 RRT、RRT*、RRT-Connect 和 A* 的三维路径规划系统。实验表明，RRT-Connect 是解决复杂三维路径规划问题最高效的方法，而 RRT* 则在时间充裕的情况下提供了更优的路径质量。结合三次样条插值，系统能够生成即平滑又安全的移动机器人轨迹。

## 附录：使用说明 (Appendix: Usage)

### 1. 运行主程序
在项目根目录下运行：
```bash
python main.py
```
默认配置为使用 **RRT-Connect** 算法。

### 2. 切换算法
打开 `main.py`，根据注释修改 `planner` 实例：

```python
# 使用 RRT-Connect (默认)
planner = RRTConnectPlanner(env, step_size=0.8, goal_sample_rate=0.05, max_iter=2000)

# 使用 RRT* (路径更优，但速度较慢)
# planner = RRTPathPlanner(env, step_size=0.8, goal_sample_rate=0.1, max_iter=5000)
```

### 3. 切换到 A* 分支
```bash
git checkout A-
```
