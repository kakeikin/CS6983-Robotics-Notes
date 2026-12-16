---
title: "CS6983 Robotics — Practice Final 逐题详解"
course: CS6983 Robotics
semester: Fall 2026
type: exam-review
source: cs6983-fa26-practice-final-sol.pdf
aliases:
  - Robotics Final Review
  - CS6983 期末模拟考试详解
tags:
  - robotics
  - CS6983
  - exam-review
  - motion-planning
  - control
---

# CS6983 Robotics — Practice Final 逐题详解

> [!abstract] 笔记说明
> 基于 2026 Fall Practice Final（原文件 40 页，参考答案更新于 2026-12-05）及逐题讲解整理。覆盖全部 6 道大题、26 道小题、80 分。保留英文专业术语、原题数据、解题过程、答案、常见错误，并补充必要的理论适用条件。公式采用 Obsidian 支持的 LaTeX，知识点使用 Wiki Links。链接可在自己的 Vault 中与既有课程笔记关联；若对应笔记尚不存在，可按需创建。

## 0. 考试结构与复习地图

| 大题 | 内容 | 分数 | 原 PDF 页码 | 关联知识 |
|---|---|---:|---|---|
| Q1 | Potpourri 综合概念 | 16 | 2–9 | [[Configuration Space]]、[[PRM]]、Control |
| Q2 | Hidden Markov Model | 14 | 10–15 | [[Hidden Markov Model]]、[[State Estimation]] |
| Q3 | Sampling & Collision Checking | 12 | 16–22 | [[Collision Checking]]、[[Halton Sampling]] |
| Q4 | Probabilistic Roadmap | 11 | 23–27 | [[PRM]]、[[Graph Search]] |
| Q5 | LazySP | 14 | 28–33 | [[LazySP]]、[[Lecture 09 - Lazy Motion Planning]] |
| Q6 | Reference Selection & Frenet Frame | 13 | 34–38 | [[Frenet Frame]]、[[Lecture 10 - Control I]] |
| 合计 | 26 道小题 | 80 | | |

- 考试时间：3 小时 20 分钟（200 分钟）。
- Q1 的前 6 小题以及 Q3–Q5 都属于运动规划，共 49 分（61.25%）。
- 题目要求展示推导或计算时，只写正确答案仍可能不得分。特别是 Q2.1、Q2.2。
- 原试卷第 39–40 页为额外答题空间与反馈页，不包含新考题。

```mermaid
flowchart TD
    A[Robotics Final] --> B[Perception 状态估计]
    A --> C[Motion Planning 运动规划]
    A --> D[Control 控制]
    B --> E[HMM / Bayes Filter Q2]
    C --> F[C-Space / Sampling Q1 Q3]
    C --> G[PRM / Dijkstra Q4]
    C --> H[LazySP / Shortcutting Q5]
    D --> I[Lookahead / Backwards Check Q6.1]
    D --> J[Frenet Frame / Feedback Q6.2-6.4]
```

---

# Q1. Potpourri 综合概念题（16 分）

## Q1.1 — Configuration Space 的维度（2 分）

**正确答案：B。**

### 题目

一个 4 关节平面机械臂，在含圆形障碍物的二维工作空间中运动。问 C-Space 的维度，以及基于采样的规划器为何避免显式求解 C-Space Obstacle。

### 核心知识

- Workspace（工作空间）：机器人实际运动的物理空间，此处为二维。
- Configuration Space（配置空间）：描述机器人完整配置所需要的独立变量所构成的空间。
- DOF（Degrees of Freedom，自由度）：确定完整配置所需要的独立变量数。

每个独立转动关节需要一个角度，故：

$$
q=(\theta_1,\theta_2,\theta_3,\theta_4),\qquad \dim(\mathcal C)=4
$$

按课程表示方式，可使用 $\mathbb R^4$ 中的角度坐标。严格来说，若关节角可以无限周期旋转，角度空间还具有圆周拓扑（如 $(S^1)^4$）；不影响本题维度答案。

C-Space 障碍物定义：

$$
\mathcal C_{obs}=\{q\in\mathcal C\mid\mathcal A(q)\cap\mathcal O\neq\varnothing\}
$$

其中 $\mathcal A(q)$ 表示机器人在配置 $q$ 下所占据的几何区域，$\mathcal O$ 表示工作空间中的障碍物。一个简单的圆形障碍物，映射到机械臂的配置空间后也可能产生复杂、非线性、非凸的障碍区域。随着自由度增加，显式建模和搜索会受到 Curse of Dimensionality（维度灾难）的影响。

PRM 改用采样、Collision Checker 和离散图来近似自由配置空间，无需提前构造完整的 $\mathcal C_{obs}$。

### 为什么其他选项错误？

- A：把 Workspace 的 2D 当成 C-Space 的维度。
- C：$SE(2)$ 描述平面移动刚体的平移和旋转，而非四关节机械臂。
- D：C-obstacle 不一定是凸球体；即使原障碍物是圆形，也可能映射成非凸区域。

> [!tip] 考试记忆
> C-Space 维度取决于 DOF，而非 Workspace 的维度。详见 [[Configuration Space]]、[[Lecture 06 - Introduction to Motion Planning]]。

## Q1.2 — Lattice Sampling vs. Uniform Random Sampling（2 分）

**正确答案：C。**

### 题目与解题思路

对比两种 PRM 采样方法，并解释为何碰撞检测是主要计算瓶颈。

| 特征 | Lattice Sampling | Uniform Random Sampling |
|---|---|---|
| 方法 | 固定规则网格 | 从配置空间均匀随机抽样 |
| 优点 | 网格覆盖规则 | 不受固定网格对齐限制 |
| 缺点 | 可能完全错过窄通道 | 有随机聚集、空洞和覆盖不均 |
| 验证要求 | 边界检查 + 碰撞检测 | 边界检查 + 碰撞检测 |

每个候选 configuration 必须先检查 C-Space Extents，再检查是否碰撞。

```python
# 简化示意：先检查范围，再检查几何碰撞
if not (xmin <= x <= xmax and ymin <= y <= ymax):
    return False
return not in_collision(q)
```

边界检查只是数值比较；碰撞检测可能涉及机器人与环境几何体相交（例如 3D mesh-to-mesh intersection），因此计算成本通常远高于边界检查。

### 错误选项

A：固定网格不会自动适应窄通道，边界检查也并非最昂贵。B：均匀随机分布不保证实际样本均匀间隔。D：即使起点终点有效，中间采样点也必须逐个验证。

> [!note] 联系 Lab 7
> [[Halton Sampling]] 是课程中的另一种采样方式，通过低差异序列改善覆盖；本题只要求比较 Lattice 与 Uniform Random。参见 [[Lecture 07 - Roadmap Generation]]。

## Q1.3 — Valid Vertex 不等于 Valid Edge（2 分）

**正确答案：B。**

### 题目

两个通过状态验证的配置 $q_1,q_2$ 满足 $d_{\mathcal C}(q_1,q_2)\leq r$。能否直接认定连接边有效？

不能。端点没有碰撞，不代表中间连续路径没有碰撞。

```text
q1 (Free) ─────── [Obstacle] ─────── q2 (Free)
                    Collision
```

对于课程中的 holonomic system，使用 C-Space 直线 steering：

$$q(s)=q_1+s(q_2-q_1),\quad s\in[0,1]$$

在插值的各个中间配置执行碰撞检测。发现任何一个碰撞点，整条候选边无效。离散检测存在漏检可能，详见 Q3.2。

### 错误选项

- A：两个有效端点之间仍可能有障碍物。
- C：课程中的 holonomic 直线连接具有对称距离；非完整约束系统（如 Dubins car）可能需要有向边和不对称距离。
- D：检查一条边通常比检查一个点更昂贵，因为需要检查多个插值状态。

关联：[[Collision Checking]]、[[Lecture 08 - Steering and Graph Search]]。

## Q1.4 — Connection Radius 的影响（2 分）

**正确答案：C。**

固定 $|V|$，增大连接半径 $r$：

| 指标 | 影响 |
|---|---|
| 顶点数 | 不变 |
| 候选边数 | 增加或保持不变 |
| 有效图连通性 | 改善或不变 |
| 图中最短路径长度 | 缩短或不变（若有可行路径） |
| 前置边碰撞检测 | 通常增加 |
| Dijkstra 搜索开销 | 通常增加 |

使用 binary min-heap 的 Dijkstra 复杂度（课程公式）：

$$O((|V|+|E|)\log|V|)$$

增加有效边不会使最短路径变长：原本的路径仍然存在。k-d tree 只是用于加速邻近点查询，不限制每个点的邻居数为 $\log|V|$。

A 说边数减少且路径变长，错误。B 说前置检查时间不变，错误。D 误解 k-d tree 的功能。

关联：[[PRM]]、[[Graph Search]]、[[CS6983_Lab8_PRM_Dijkstra_Obsidian]]。

## Q1.5 — Standard PRM vs. Lazy PRM vs. LazySP（2 分）

**正确答案：A。**

| 比较 | Standard PRM | Lazy PRM | LazySP |
|---|---|---|---|
| 顶点碰撞检查 | 提前 | 提前 | 提前 |
| 边碰撞检查 | 所有候选边提前检查 | Dijkstra 遇到边时检查 | 只检查乐观候选最短路径上的边 |
| Dijkstra 次数 | 1 | 1 | K，可能多次 |
| Memoization | 不需要重复验证 | 可缓存 | 缓存已验证边，避免重复 |
| 最优路径成本 | 相同 | 相同 | 相同 |

在相同固定路线图、真实边权和正确碰撞检测的前提下，三者都返回最短有效图路径（若有多个同成本路径，具体路径可能不同）。

```mermaid
flowchart LR
    A[Optimistic Graph] --> B[Dijkstra]
    B --> C{候选路径是否存在}
    C -- 否 --> N[返回 None]
    C -- 是 --> D[按 Selector 检查路径边]
    D --> E{发现碰撞}
    E -- 是 --> F[永久删除碰撞边]
    F --> B
    E -- 否 --> G[返回最短有效路径]
```

LazySP 的总搜索开销可能达到 $K\cdot O((|V|+|E|)\log|V|)$，但可以节省昂贵的碰撞检测。

- B 错：LazySP 并非搜索次数更少，至少一次，可能多次。
- C 错：按本课程实现，三种方法都提前验证顶点，lazy 针对边。
- D 错：LazySP 不通过近似边权换取次优解。

> [!warning] 易错点
> LazySP 不一定比 Standard PRM 快。详见 Q5.4。关联 [[LazySP]]、[[Lecture 09 - Lazy Motion Planning]]。

## Q1.6 — Path Shortcutting & Incremental Densification（2 分）

**正确答案：D（选 FALSE）。**

### Path Shortcutting

PRM 路径受到采样点和连接半径约束，可能比连续空间中的可行捷径更长。Shortcutting 随机选择路径上的两个 waypoint，尝试直接连接，替换原来的中间子路径。

接受条件：

$$L_{shortcut}<L_{subpath}$$

并且直接连接通过碰撞检测。Shortcut 可以超过原始连接半径 $r$，因为它属于后处理，而非构建 PRM 邻接边的阶段。

它只是局部随机启发式，不保证在一次试验中得到连续空间全局最优路径。

### Incremental Densification

逐步增加 roadmap 的顶点和边，然后重新搜索。保留已有可行解，可构造 Anytime Planner：先获得可行路径，之后利用更多时间改善质量。并不意味着每次加密都严格改善。

A、B、C 正确，D 的「一次随机试验、无碰撞检测、保证全局最优」全部错误。

关联：[[PRM]]、[[Path Shortcutting]]、[[Lecture 09 - Lazy Motion Planning]]。

## Q1.7 — Sense-Plan-Act 的两个嵌套循环（2 分）

**正确答案：B。**

```mermaid
flowchart TD
    subgraph Slow[慢速外循环]
        P[Planning / PRM] -->|Reference Path| C
        subgraph Fast[快速内循环]
            S[Perception / Particle Filter] -->|Live Pose x y theta| C[Feedback Control]
            C -->|Control Input u| S
        end
    end
    L[Sensor Measurements] --> S
    C --> M[Actuators / Robot]
    M --> L
```

Planning 慢速运行，生成或更新参考路径；Perception 持续提供当前 pose；Control 结合参考路径与实时 pose 计算 tracking error 和控制输入，驱动执行器；控制输入还用于 Perception 的 Motion Model。

A 错：Planning 不是直接驱动电机的快速内循环。C 错：闭环控制需要实时状态估计。D 错：LIDAR 输入 Perception，Frenet error 由 Control 计算。

> [!tip] 记忆
> Planning 决定走哪条路，Control 决定现在怎么走，Perception 判断现在在哪里。

关联：[[Particle Filter]]、[[Motion Model]]、[[Lecture 10 - Control I]]。

## Q1.8 — Lookahead Distance & Backwards Check（2 分）

**正确答案：C。**

| Lookahead $\ell$ | 现象 | 原因 |
|---|---|---|
| 太小 | Oscillation / Zig-zagging | 修正过于频繁、迟且激烈 |
| 适当 | Smooth Tracking | 平衡跟踪精度和平滑性 |
| 太大 | Corner Cutting | 提前瞄准太远的点，切过弯道内侧 |

首先寻找最近 waypoint：

$$\tau_{closest}=\arg\min_\tau d(\tau)$$

然后只在 $\tau\geq\tau_{closest}$ 的候选索引中寻找前视参考点（本题采用最小化距离与前视距离的偏差）：

$$\tau_{ref}=\arg\min_{\tau\geq\tau_{closest}}(d(\tau)-\ell)^2$$

Backwards Check 避免由于路径几何形状而选到进度上落后的参考点。A 交换了两种调参现象；B 搜索的是旧索引；D 错误地认为前视距离无影响且仅用于 timed trajectory。

关联：[[CS6983_Lab10 - Feedback Control Foundations]]、[[Frenet Frame]]。

### Q1 答案速查

| 题号 | Q1.1 | Q1.2 | Q1.3 | Q1.4 | Q1.5 | Q1.6 | Q1.7 | Q1.8 |
|---|---|---|---|---|---|---|---|---|
| 答案 | B | C | B | C | A | D | B | C |

---

# Q2. Hidden Markov Model（14 分）

关联：[[Hidden Markov Model]]、[[State Estimation]]、[[Sensor Model]]、[[Motion Model]]、[[Particle Filter]]。

## 2.0 题目背景：Turbo Bot 的双传感器 HMM

| 变量 | 含义 |
|---|---|
| $x_t$ | 时刻 t 的真实状态（连续、隐藏） |
| $u_t$ | 控制输入 |
| $z_t$ | LIDAR 测量 |
| $y_t$ | 经过 LIDAR 校准的 camera 测量 |
| $z_{1:t},y_{1:t}$ | 两个传感器的历史观测 |
| $u_{1:t}$ | 控制输入历史 |

```mermaid
flowchart LR
    XP["x(t-1)"] --> X["x(t)"] --> XN["x(t+1)"]
    UP["u(t-1)"] --> XP
    U["u(t)"] --> X
    UN["u(t+1)"] --> XN
    XP --> ZP["z(t-1)"] --> YP["y(t-1)"]
    XP --> YP
    X --> Z["z(t)"] --> Y["y(t)"]
    X --> Y
    XN --> ZN["z(t+1)"] --> YN["y(t+1)"]
    XN --> YN
```

关键：$z_t\to y_t$，因此给定 $x_t$ 后，两个观测仍不能直接假设条件独立。正确的 sensor models 是 $P(z_t\mid x_t)$ 与 $P(y_t\mid x_t,z_t)$。

后验置信分布（Posterior Belief）：

$$bel(x_t)=P(x_t\mid z_{1:t},y_{1:t},u_{1:t})$$

预测置信分布（Predicted Belief）：

$$\overline{bel}(x_t)=P(x_t\mid z_{1:t-1},y_{1:t-1},u_{1:t})$$

区别：预测尚未加入本时刻的传感器测量，但已加入本时刻的控制输入。

为了缩短公式，令：

$$H=(z_{1:t-1},y_{1:t-1},u_{1:t})$$

## Q2.1 — Correction Step / Measurement Update（5 分）

### 目标

从 $bel(x_t)=P(x_t\mid z_t,y_t,H)$ 出发，用两个 Sensor Models、归一化因子和预测 belief 表示后验。必须写出每一步使用的规则和为什么成立。

### Step 1：Bayes' Rule

$$P(A\mid B,C)=\frac{P(B\mid A,C)P(A\mid C)}{P(B\mid C)}$$

将 $(z_t,y_t)$ 作为联合观测，H 作为条件：

$$
\begin{aligned}
bel(x_t)&=P(x_t\mid z_t,y_t,H)\\
&=\eta P(z_t,y_t\mid x_t,H)P(x_t\mid H)\\
&=\eta P(z_t,y_t\mid x_t,H)\overline{bel}(x_t)
\end{aligned}
$$

$\eta$ 为 normalizer，使后验概率密度积分为 1。题目允许直接写 $\eta$，无需展开分母。

### Step 2：Chain Rule of Probability

$$P(A,B\mid C)=P(B\mid A,C)P(A\mid C)$$

按照贝叶斯网络的父子关系拆分：

$$P(z_t,y_t\mid x_t,H)=P(y_t\mid z_t,x_t,H)P(z_t\mid x_t,H)$$

为什么拆成这个顺序？因为相机 $y_t$ 同时依赖 $x_t,z_t$，而 LIDAR $z_t$ 仅直接依赖 $x_t$。

另一种 Chain Rule 分解 $P(z_t\mid y_t,x_t,H)P(y_t\mid x_t,H)$ 本身数学上成立，但不能直接删除第一个条件概率中的 $y_t$（它是 $z_t$ 的后代），且第二项缺少直接父节点 $z_t$，不方便按网络进行简化。

### Step 3：Markov Blanket (MB) on $y_t$

题目所称 MB 在此严格对应 Bayesian Network 的 Local Markov Property：给定某节点的所有父节点后，该节点与其非后代节点条件独立。

$$Parents(y_t)=\{x_t,z_t\}$$

父节点均已在条件中；历史观测和控制变量都是非后代。因此：

$$P(y_t\mid z_t,x_t,H)=P(y_t\mid x_t,z_t)$$

### Step 4：MB on $z_t$

$$Parents(z_t)=\{x_t\}$$

注意这里的条件集合没有其后代 $y_t$，剩余历史变量均为非后代。所以：

$$P(z_t\mid x_t,H)=P(z_t\mid x_t)$$

### Step 5：Substitute

$$\boxed{bel(x_t)=\eta P(y_t\mid x_t,z_t)P(z_t\mid x_t)\overline{bel}(x_t)}$$

> [!important] 满分要点
> Bayes' Rule → Chain Rule → MB on y → MB on z → Substitute。每一步写明规则及理由；只写最终公式 0/5 分。不要把 $P(y_t\mid x_t,z_t)$ 错写成 $P(y_t\mid x_t)$。

## Q2.2 — Prediction Step（6 分）

### 目标

将 $\overline{bel}(x_t)$ 写成 Motion Model 与上一时刻的 posterior belief 的积分。

### Step 1：Marginalization / Law of Total Probability

上一时刻状态未知，需要考虑所有可能取值。因为 x 连续，所以使用积分（离散 HMM 则求和）：

$$
\begin{aligned}
\overline{bel}(x_t)&=P(x_t\mid H)\\
&=\int P(x_t,x_{t-1}\mid H)\,dx_{t-1}
\end{aligned}
$$

### Step 2：Chain Rule

$$P(x_t,x_{t-1}\mid H)=P(x_t\mid x_{t-1},H)P(x_{t-1}\mid H)$$

所以：

$$\overline{bel}(x_t)=\int P(x_t\mid x_{t-1},H)P(x_{t-1}\mid H)\,dx_{t-1}$$

### Step 3：MB on $x_t$

当前状态的父节点为 $x_{t-1}$ 和 $u_t$：

$$Parents(x_t)=\{x_{t-1},u_t\}$$

其他历史控制与测量都是非后代，给定父节点后可删除：

$$P(x_t\mid x_{t-1},H)=P(x_t\mid x_{t-1},u_t)$$

这就是 Motion Model。

### Step 4：D-Separation

另一项包含当前输入 $u_t$：

$$P(x_{t-1}\mid z_{1:t-1},y_{1:t-1},u_{1:t-1},u_t)$$

本题 Bayesian Network 中 $x_{t-1}$ 和 $u_t$ 通过共同子节点相连：

$$x_{t-1}\rightarrow x_t\leftarrow u_t$$

$x_t$ 是 Collider（碰撞节点）。未观测 $x_t$ 及其后代（例如 $z_t,y_t$），这条路径被阻断。按照题目给定的控制输入模型，可删掉 $u_t$：

$$
\begin{aligned}
&P(x_{t-1}\mid z_{1:t-1},y_{1:t-1},u_{1:t})\\
&=P(x_{t-1}\mid z_{1:t-1},y_{1:t-1},u_{1:t-1})\\
&=bel(x_{t-1})
\end{aligned}
$$

注意：这是题目特定网络下的 D-Separation 结论，不应无条件推广到所有控制输入与历史状态相关的系统。

### Step 5：Substitute

$$\boxed{\overline{bel}(x_t)=\int P(x_t\mid x_{t-1},u_t)bel(x_{t-1})\,dx_{t-1}}$$

> [!important] 满分要点
> Marginalization → Chain Rule → MB → D-Separation → Substitute。必须说明连续状态为什么使用积分，以及 Collider 为什么阻断路径。只写公式 0/6 分。

## Q2.3 — Full Recursive HMM Update（3 分）

将 Q2.2 的 Prediction 代入 Q2.1 的 Correction：

$$\boxed{\begin{aligned}
bel(x_t)={}&\eta P(y_t\mid x_t,z_t)P(z_t\mid x_t)\\
&\cdot\int P(x_t\mid x_{t-1},u_t)bel(x_{t-1})\,dx_{t-1}
\end{aligned}}$$

### 与 Particle Filter 的联系

```mermaid
flowchart TD
    A[Previous Belief 上一时刻粒子分布] --> B[Prediction 按 Motion Model 传播粒子]
    B --> C[Correction 根据 Sensor Model 更新权重]
    C --> D[Normalize 归一化权重]
    D --> E[Posterior Belief]
    E --> F[按算法需要重采样]
    F --> A
```

HMM 是概率模型，递归 Bayes Filter 是状态估计公式，Particle Filter 则通过有限粒子近似连续 belief，并使用 Motion Model 和 Sensor Model 进行更新。

> [!tip] 区分概念
> Prediction 先用控制输入预测；Correction 再用当前观测修正。测量相关时不能简单相乘两个独立 sensor likelihood。[[Low-Variance Resampling]] 是 Particle Filter 中常用的重采样方法。

---
# Q3. Motion Planning Sampling & Collision Checking（12 分）

## 3.0 题目环境

连续二维空间，合法范围（含边界）：

$$x\in[1,11],\qquad y\in[1,9]$$

障碍物：

$$Obs_A=[5,5.5]\times[3,7]$$
$$Obs_B=[7,10]\times[7,8]$$

Q3.1–Q3.2 中机器人为 Point Robot，因此 Workspace 与 C-Space 一致；Q3.3 改为半径 0.5 m 的圆盘机器人。

## Q3.1 — Configuration Validation（3 分）

先检查范围，再检查障碍物。矩形碰撞成立要求 x 和 y 同时落入对应区间。

| 配置 | 结果 | 原因 |
|---|---|---|
| $q_1=(1,1)$ | Valid | 合法范围的下边界，未碰撞 |
| $q_2=(5.25,5)$ | Invalid | Collision: Obs A；$5.25\in[5,5.5],5\in[3,7]$ |
| $q_3=(8.5,7.5)$ | Invalid | Collision: Obs B；$8.5\in[7,10],7.5\in[7,8]$ |
| $q_4=(6.5,6)$ | Valid | 范围内且避开 A、B |
| $q_5=(0.5,4)$ | Invalid | Out of Extents；$0.5<1$ |
| $q_6=(11.5,3)$ | Invalid | Out of Extents；$11.5>11$ |

### Python 实现逻辑

```python
def is_valid(x, y):
    if not (1 <= x <= 11 and 1 <= y <= 9):
        return False
    if 5 <= x <= 5.5 and 3 <= y <= 7:
        return False
    if 7 <= x <= 10 and 7 <= y <= 8:
        return False
    return True
```

> [!warning] 易错点
> 范围包括边界；障碍物是实体闭矩形。判断矩形内部使用 `and`，不能使用 `or`。题目要求具体指出拒绝原因，而非只写 Invalid。

关联：[[Collision Checking]]、[[Lecture 07 - Roadmap Generation]]。

## Q3.2 — Edge Collision Checking & Discretization Tunneling（3 分）

给定水平候选边：

$$q_A=(4.75,5),\quad q_B=(6.75,5),\quad L=2\text{ m}$$

障碍物 A 的厚度 $w=0.5$ m，直线实际穿过它。沿边距离 $s$ 对应配置：

$$q(s)=(4.75+s,5),\quad 0\le s\le2$$

### (a) 粗步长 $\Delta s=1.0$ m

| s (m) | Configuration | 检查结果 |
|---:|---|---|
| 0 | (4.75,5) | Free |
| 1 | (5.75,5) | Free |
| 2 | (6.75,5) | Free |

三个检查点都不在障碍物 A 的 x 区间 [5,5.5] 内，因此 Edge Validator 错误返回 **Valid (True)**。

```text
x:    4.75    5.00   5.50   5.75       6.75
        o------[ Obs A ]------o-----------o
         <---- 1.0 m ---->      1.0 m
```

这种离散检查越过薄障碍物的现象叫 Discretization Tunneling。尽管每个检查点都有效，真实连续运动仍不安全。

### (b) 细步长 $\Delta s=0.5$ m

| s (m) | Configuration | 检查结果 |
|---:|---|---|
| 0 | (4.75,5) | Free |
| 0.5 | (5.25,5) | Collision: Obs A |
| 1 | (5.75,5) | Free |
| 1.5 | (6.25,5) | Free |
| 2 | (6.75,5) | Free |

$(5.25,5)$ 位于 A 内部，整条边被判为 **Invalid (False)**。实际程序可在首次碰撞后提前结束；考试要求写出所有预定检查点。

### 一般条件和计算权衡

对本题垂直穿过薄墙的情况，$\Delta s\le w$ 可避免完全跳过闭障碍区间；若要求采样到内部，则用 $\Delta s<w$。一般几何中的斜向或擦角穿越不能仅凭名义厚度保证安全，应考虑路径实际穿过障碍物的长度，必要时采用连续碰撞检测。

每条边检查点数约为：

$$N\approx\frac{L}{\Delta s}+1$$

步长越小，检测越细，但计算时间越长。例如步长由 1 m 减半为 0.5 m 时，本题预定检查点由 3 个变成 5 个。

> [!tip] 考试关键
> 写全坐标、碰撞分类、返回值，并解释为什么 True 反而是错误结果。关联 [[Collision Checking]]、[[Lecture 08 - Steering and Graph Search]]。

## Q3.3 — Finite-Radius Disc Robot & C-Space Obstacles（3 分）

机器人变为只平移的圆盘，半径 $R=0.5$ m。配置 $q=(x,y)$ 表示圆心。原始障碍物 A 是工作空间中的矩形。

### (a) 扩张障碍物

将机器人收缩为点、将原始障碍物按圆盘半径膨胀（Minkowski Sum）。

$$\mathcal C_A=\{q\mid d(q,Obs_A)\le R\}$$

四条边向外扩张 0.5 m：

- 左右边界扩展到 $x=4.5$ 和 $x=6.0$，直线部分对应 $y\in[3,7]$。
- 上下边界扩展到 $y=2.5$ 和 $y=7.5$，直线部分对应 $x\in[5,5.5]$。
- 四角是以原矩形四个角为圆心、半径 0.5 的四分之一圆。

因此真正的 C-obstacle 是圆角矩形，不是整个外接矩形 $[4.5,6]\times[2.5,7.5]$。

### (b) 最近点距离判断

找圆心到原矩形的最近点。若 $d^2\le R^2=0.25$ 则碰撞（含接触）。

**$p_1=(4.7,5)$：** 最近点 $(5,5)$。

$$d^2=(5-4.7)^2=0.09<0.25$$

结果：**In Collision**。

**$p_2=(4.6,2.6)$：** 最近点为左下角 $(5,3)$。

$$d^2=(5-4.6)^2+(3-2.6)^2=0.16+0.16=0.32>0.25$$

结果：**Valid**。虽然在外接矩形内，却在左下角圆弧外。

**$p_3=(5.8,2.8)$：** 最近点为右下角 $(5.5,3)$。

$$d^2=(5.8-5.5)^2+(2.8-3)^2=0.09+0.04=0.13<0.25$$

结果：**In Collision**。

| 圆心 | 最近点 | 平方距离 | 结果 |
|---|---|---:|---|
| p1 | (5,5) | 0.09 | Collision |
| p2 | (5,3) | 0.32 | Valid |
| p3 | (5.5,3) | 0.13 | Collision |

通用矩形最近点方法（补充理解）：

```python
def disc_collides(x, y, xmin, xmax, ymin, ymax, radius):
    cx = min(max(x, xmin), xmax)
    cy = min(max(y, ymin), ymax)
    return (x - cx)**2 + (y - cy)**2 <= radius**2
```

> [!warning] 易错点
> 不要直接用扩大后的轴对齐矩形进行精确碰撞判断，否则会把圆角外的 p2 错判为碰撞。本题已说明三个圆心均在 extents 内且远离 Obs B。

关联：[[Configuration Space]]、[[Collision Checking]]。

## Q3.4 — Rejection Sampling Cost & Narrow Corridors（3 分）

### (a) 期望检测次数

总面积 20 m²，障碍物占 16 m²，自由空间 4 m²，目标 N=100 个有效顶点。

$$p_{free}=\frac{4}{20}=0.2$$

均匀独立随机采样，每获得一个成功样本平均需要 $1/p_{free}=5$ 次尝试。

$$E[N_{total}]=\frac{N}{p_{free}}=\frac{100}{0.2}=500$$

$$E[N_{rejected}]=E[N_{total}]-N=500-100=400$$

**答案：总检查 500 次；浪费 400 次。** 两个数字是期望，不是每次运行的固定结果。

### (b) Narrow Corridor 问题

Lattice Sampling：规则、轴对齐的固定网格可能因为间距过大或对齐位置不合适，完全跳过狭窄通道，使两个房间无法连接。

Uniform Random Sampling：命中狭窄通道的概率等于通道面积（或高维体积）占比，通常很低。样本容易集中在大的开放区域，需要大量采样及碰撞检查才能得到足够的通道顶点。

---

# Q4. Probabilistic Roadmap（11 分）

## 4.0 题目环境

Holonomic point robot，Euclidean Distance，直线 steering，连接半径 $r=5$，无向图。8 个已经验证有效的顶点：

| 顶点 | 坐标 | 顶点 | 坐标 |
|---|---|---|---|
| S | (0,0) | A | (4,0) |
| B | (4,3) | C | (0,6) |
| D | (4,6) | E | (0,9) |
| F | (4,9) | G | (0,12) |

障碍物：

$$Obs_1=[3.2,5.0]\times[4.2,5.2]$$
$$Obs_2=[-0.8,2.8]\times[7,8]$$

## Q4.1 — Steering & Upfront Edge Collision Checking（4 分）

### (a) 枚举所有候选边

$$d(u,v)=\sqrt{(x_u-x_v)^2+(y_u-y_v)^2}$$

所有距离 $\le5$ 的点对才需要检查。坐标使用 3-4-5 直角三角形设计，例如 $d(S,B)=\sqrt{4^2+3^2}=5$。

| Edge | Length | 结果及碰撞原因 |
|---|---:|---|
| S–A | 4 | Valid |
| S–B | 5 | Valid |
| A–B | 3 | Valid |
| B–C | 5 | Valid，从 Obs 1 下方经过 |
| B–D | 3 | Collision: Obs 1，x=4 的垂直线穿过障碍物 |
| C–D | 4 | Valid |
| C–E | 3 | Collision: Obs 2，x=0 的垂直线穿过障碍物 |
| C–F | 5 | Collision: Obs 2，中点 (2,7.5) 在障碍物内 |
| D–E | 5 | Collision: Obs 2，中点 (2,7.5) 在障碍物内 |
| D–F | 3 | Valid |
| E–F | 4 | Valid |
| E–G | 3 | Valid |
| F–G | 5 | Valid |

#### 为什么 B–C 不碰撞 Obs 1？

$$B=(4,3),\quad C=(0,6)$$

斜率 $k=(6-3)/(0-4)=-3/4$，直线方程：

$$y=6-\frac34x$$

障碍物最左边 $x=3.2$ 时：

$$y=6-\frac34\times3.2=3.6<4.2$$

两者可能重叠的 x 范围为 [3.2,4]，y 随 x 增大而减小，因此整段始终在 Obs 1 下方。

### (b) 计数答案

- Total Checks = 13
- Valid Edges = 9
- Colliding Edges = 4

Standard PRM 在 Dijkstra 前验证全部 13 条候选边。考试只写计数不给分，必须列出候选边及其长度和状态。

### 有效路线图（删除碰撞边后）

```mermaid
flowchart LR
    S ---|4| A
    S ---|5| B
    A ---|3| B
    B ---|5| C
    C ---|4| D
    D ---|3| F
    F ---|4| E
    E ---|3| G
    F ---|5| G
```

## Q4.2 — Shortest PRM Path & Shortcutting（4 分）

### (a) 找图上的最短路径

S 到 B：直接 5，比 S–A–B 的 7 短。B–D 无效，只能经 B–C 跨过中间带。C–D–F 长 4+3。F–G 直接 5，比 F–E–G 的 7 短。

$$\boxed{S\to B\to C\to D\to F\to G}$$

$$L=5+5+4+3+5=22$$

题目允许不写 Dijkstra 的详细状态表。

### (b) 两轮连续 Shortcutting

**Trial 1：连接 B 和 F。**

原子路径 B–C–D–F 的长度 $5+4+3=12$；直接长度 $d(B,F)=6$。

但 B–F 是 x=4、y 从 3 到 9 的垂直线，会穿过 Obs 1。尽管更短，仍然 **Rejected**。

**Trial 2：连接 S 和 C。**

原子路径 S–B–C 长度 $5+5=10$；直接长度 $d(S,C)=6<10$。

S–C 位于 x=0，y 从 0 到 6，既不会碰到 x≥3.2 的 Obs 1，也不会碰到 y≥7 的 Obs 2。**Accepted**。

最终：

$$\boxed{S\to C\to D\to F\to G}$$

$$L_{new}=6+4+3+5=18$$

节省 4 个单位，缩短约 $4/22\times100\%=18.18\%$。

> [!important] 为什么 S–C 不在原图中却能用于 Shortcut？
> 它长 6，超过 PRM 连接半径 5，所以不属于原图候选边。但 Shortcutting 是路径后处理，只要求直接连接更短且无碰撞。

## Q4.3 — Effect of Connection Radius（3 分）

将半径从 5 改成 4，则长度为 5 的五条候选边被排除：

$$(S,B),(B,C),(C,F),(D,E),(F,G)$$

其中 C–F、D–E 在原图就因碰撞被排除；对于有效图，真正失去的是 S–B、B–C、F–G。

B–C 是跨越 y∈(3,6) 区域的唯一有效连接，B–D 又发生碰撞，所以图分裂为两个连通分量：

```mermaid
flowchart LR
    subgraph Lower[Component 1]
        S ---|4| A ---|3| B
    end
    subgraph Upper[Component 2]
        C ---|4| D ---|3| F ---|4| E ---|3| G
    end
```

$$\{S,A,B\},\qquad\{C,D,E,F,G\}$$

**答案：No valid path exists.**

权衡：r 太小导致路线图稀疏、不连通，或只能走较长的绕路；r 太大增加大量候选边、边碰撞检测和搜索成本，但可能使图路径缩短。

关联：[[PRM]]、[[Graph Search]]、[[CS6983_Lab8_PRM_Dijkstra_Obsidian]]、[[Path Shortcutting]]。

---

# Q5. LazySP（14 分）

## 5.0 题目给定的图

无向加权图 7 个顶点、11 条尚未检查的候选边。开始时全部假设无碰撞（optimistic graph）。真实碰撞边只有 B–G 和 D–G；其余 9 条边有效。找到碰撞边后立即删除并重搜；`edge_status` 保存已检查结果。

```mermaid
flowchart LR
    S ---|2| A
    S ---|3| E
    A ---|2| B
    A ---|1| C
    B ---|4| D
    B ---|2 collision| G
    C ---|2| D
    C ---|6| G
    D ---|2 collision| G
    E ---|2| C
    E ---|10| G
```

- K：Dijkstra 运行次数。
- M：不同边的实际碰撞检测次数；缓存命中不计为新检查。

## Q5.1 — Forward Edge Selector（4 分）

沿候选路径从 S 到 G 检查，已经验证的边直接复用。

| Iteration | Optimistic Shortest Path | Cost | 新检查（按顺序） | 复用 | 操作 |
|---|---|---:|---|---|---|
| 1 | S–A–B–G | 6 | S–A Free；A–B Free；B–G Collision | 无 | 删除 B–G，重搜 |
| 2 | S–A–C–D–G | 7 | A–C Free；C–D Free；D–G Collision | S–A | 删除 D–G，重搜 |
| 3 | S–A–C–G | 9 | C–G Free | S–A、A–C | 返回路径 |

### 每轮解析

第 1 轮：$2+2+2=6$，检查 3 条边才发现 B–G 碰撞，缓存前两条有效边。

第 2 轮：$2+1+2+2=7$，S–A 已验证，新增检查 3 条边，D–G 碰撞。

第 3 轮：$2+1+6=9$。另外两条路径 S–E–C–G=11 和 S–E–G=13 都更长。复用 S–A、A–C，只新增检查 C–G，随后返回。

$$\boxed{K_{fwd}=3,\quad M_{fwd}=3+3+1=7}$$

从未检查的 4 条边是 S–E、E–C、E–G、B–D。

## Q5.2 — Reverse Edge Selector（3 分）

沿每条候选路径由 G 向 S 反向检查。

| Iteration | Optimistic Path | Cost | 新检查 | 操作 |
|---|---|---:|---|---|
| 1 | S–A–B–G | 6 | B–G Collision | 删除，重搜 |
| 2 | S–A–C–D–G | 7 | D–G Collision | 删除，重搜 |
| 3 | S–A–C–G | 9 | C–G、A–C、S–A 全部 Free | 返回 |

$$\boxed{K_{rev}=3,\quad M_{rev}=1+1+3=5}$$

两条碰撞边都位于失败候选路径靠近 G 的末端，因此反向检查立即发现碰撞，避免检查 A–B 和 C–D。两种 Selector 都只删除真正的碰撞边，并且仅返回经过完整验证的最短候选路径，因此返回的最优路径相同。

| 方法 | 边检查 | Dijkstra 次数 | 最终成本 |
|---|---:|---:|---:|
| Standard PRM | 11 | 1 | 9 |
| LazySP Forward | 7 | 3 | 9 |
| LazySP Reverse | 5 | 3 | 9 |

Reverse 并不普遍优于 Forward。如果碰撞集中在起点一端，Forward 反而可能更省检查。

## Q5.3 — Optimality Proof & Effect of Removing Memoization（3 分）

### (a) Termination and Optimality Proof

假设固定有限图、非负边权，B 为真实碰撞边数量，使用正确的 Dijkstra 和碰撞检测，Selector 能够验证候选路径上的全部必要边。

**Termination：** 每一轮要么返回已验证路径，要么在无候选路径时返回 None，要么发现并永久删除一条碰撞边。每次失败使图缩小，且最多 B 条碰撞边可以删除。因此最多执行 B+1 轮。

$$\boxed{K\le B+1}$$

多出的 1 轮用于最后一次搜索、返回有效路径或确认无解。

**Optimality（反证法）：** 假设 LazySP 返回路径 $p^*$，但存在更短的无碰撞路径 $p'$，满足 $cost(p')<cost(p^*)$。因为算法只删除确认碰撞的边，所以 $p'$ 的边不可能被删除，最后一轮 Dijkstra 时仍存在于图中。但 Dijkstra 返回的是该图最短路径，矛盾。因此 $p^*$ 必为图中的最短无碰撞路径。若返回 None，图中不存在任何候选路径；所有无碰撞边仍被保留，因此也不存在无碰撞路径。反过来，无碰撞路径不存在时算法只能返回 None。

> [!warning] 最优性范围
> 这里证明的是固定 roadmap 图上的全局最优，并不是整个连续 C-Space 上的全局最优。

### (b) 无 Memoization 时的影响

错误实现没有记录有效边，但仍会永久删除碰撞边，并在一轮内依次检查完候选路径。仍然能够终止且最优，因为上述证明不依赖跨轮缓存。

有 Memoization 时，每条边最多检查一次：

$$M\le |E|$$

没有 Memoization 时，每个简单最短路径最多包含 $|V|-1$ 条边，每轮都可能重新检查相同的有效边：

$$\boxed{M\le(B+1)(|V|-1)}$$

由于 $B\le |E|$，对通常含边的路线图，该上界可以表示为 $O(|E||V|)$。

| 对比 | 有缓存 | 无缓存 |
|---|---|---|
| 终止 | 是 | 是 |
| 图上最优 | 是 | 是 |
| 最多 Dijkstra 次数 | B+1 | B+1 |
| 检查上界 | $\|E\|$ | $(B+1)(\|V\|-1)$ |

关联：[[LazySP]]、[[Lecture 09 - Lazy Motion Planning]]。这解释了 Lab 9 专门测试 memoization 的意义。

## Q5.4 — Break-Even Runtime & Adversarial Worst Case（4 分）

### (a) LazySP 严格更快的条件

| 符号 | 含义 |
|---|---|
| $\|E\|$ | 所有候选边数量 |
| M | LazySP 实际检查的不同边数量，题目给定 $M<\|E\|$ |
| K | LazySP 的 Dijkstra 次数，$K\ge1$ |
| $T_{check}$ | 单次边碰撞检测成本 |
| $T_{search}$ | 单次 Dijkstra 成本 |

在本题简化模型中，每次检查和搜索采用固定成本，忽略公共顶点采样等成本。

$$T_{PRM}=|E|T_{check}+T_{search}$$

$$T_{LazySP}=MT_{check}+KT_{search}$$

要求严格更快：

$$MT_{check}+KT_{search}<|E|T_{check}+T_{search}$$

移项：

$$(K-1)T_{search}<(|E|-M)T_{check}$$

由于 $|E|-M>0$ 且 $T_{search}>0$，除以相应正数：

$$\boxed{\frac{T_{check}}{T_{search}}>\frac{K-1}{|E|-M}}$$

等号时两者耗时相同；小于则 LazySP 更慢。

**物理意义：** 节省的碰撞检测时间必须超过额外搜索时间。

代入 Q5.1–Q5.2：

- Forward：$T_{check}/T_{search}>(3-1)/(11-7)=1/2$。
- Reverse：$T_{check}/T_{search}>(3-1)/(11-5)=1/3$。

例如单次检测 5 ms、单次搜索 10 ms，则 Standard PRM=65 ms、Forward=65 ms、Reverse=55 ms。

### (b) 构造一个 LazySP 一定更慢的反例

要求 ≤5 顶点、M=|E|、K≥3。构造 S、A、B、C、G 五个顶点，三条平行的两跳路径：

```mermaid
flowchart LR
    S ---|1 Free| A
    A ---|1 Collision| G
    S ---|2 Free| B
    B ---|2 Collision| G
    S ---|3 Free| C
    C ---|3 Free| G
```

| 路径 | 权重 | 成本 | 检查结果 |
|---|---|---:|---|
| S–A–G | 1,1 | 2 | S–A 有效，A–G 碰撞 |
| S–B–G | 2,2 | 4 | S–B 有效，B–G 碰撞 |
| S–C–G | 3,3 | 6 | 两条均有效 |

Forward Selector 第一轮检查两条边后删除 A–G，第二轮检查两条后删除 B–G，第三轮检查两条后返回路径 S–C–G。

$$M=2+2+2=6=|E|,\qquad K=3$$

$$T_{PRM}=6T_{check}+T_{search}$$
$$T_{LazySP}=6T_{check}+3T_{search}$$
$$T_{LazySP}-T_{PRM}=2T_{search}>0$$

因此在此例的固定成本模型下，无论单次碰撞检测成本有多高，LazySP 都更慢。它没节省检测，却多执行了两次 Dijkstra。

> [!important] 关键思想
> LazySP 用更多图搜索换取更少昂贵的边验证，而不是对所有图都能提供严格加速。

---
# Q6. Control — Reference Selection & Frenet Frame（13 分）

关联：[[Frenet Frame]]、[[Lecture 10 - Control I]]、[[CS6983_Lab10 - Feedback Control Foundations]]。

## 6.0 题目背景

机器人跟踪一条无时间参数、以 waypoint 索引为参数的离散路径。当前状态：

$$q=[5,1,\pi/2]^T$$

即位置 (5,1)，朝向 90°（北）。Lookahead Distance $\ell=4$ m。

| Index $\tau$ | Position (x,y) | Heading $\theta$ |
|---:|---|---|
| 0 | (1,1) | 0 |
| 1 | (3,1) | 0 |
| 2 | (5,2) | $\pi/4$ |
| 3 | (6,3) | $\pi/2$ |
| 4 | (2,5) | $3\pi/4$ |
| 5 | (-1,8) | $3\pi/4$ |
| 6 | (-4,11) | $\pi$ |

## Q6.1 — Closest Waypoint & Lookahead Reference Selection（3 分）

### (a) 计算所有距离

只用位置 (x,y)，不把 heading 纳入位置距离。

$$d(\tau)=\sqrt{(x-x(\tau))^2+(y-y(\tau))^2}$$

| Index | 计算 | 距离 |
|---:|---|---|
| 0 | $\sqrt{4^2+0^2}$ | 4 |
| 1 | $\sqrt{2^2+0^2}$ | 2 |
| 2 | $\sqrt{0^2+(-1)^2}$ | 1 |
| 3 | $\sqrt{(-1)^2+(-2)^2}$ | $\sqrt5$ |
| 4 | $\sqrt{3^2+(-4)^2}$ | 5 |
| 5 | $\sqrt{6^2+(-7)^2}$ | $\sqrt{85}$ |
| 6 | $\sqrt{9^2+(-10)^2}$ | $\sqrt{181}$ |

### (b) 使用 Backwards Check 选择参考点

第一步，找到最近 waypoint：

$$\tau_{closest}=\arg\min_\tau d(\tau)=2$$

第二步，排除所有索引小于 2 的点。按照本题距离误差最小的选择方法：

$$\tau_{ref}=\arg\min_{\tau\ge\tau_{closest}}(d(\tau)-\ell)^2$$

| 候选索引 | d | $(d-4)^2$ |
|---:|---:|---:|
| 2 | 1 | 9 |
| 3 | $\sqrt5$ | $21-8\sqrt5\approx3.11$ |
| 4 | 5 | 1 |
| 5 | $\sqrt{85}$ | $101-8\sqrt{85}\approx27.24$ |
| 6 | $\sqrt{181}$ | $197-8\sqrt{181}\approx89.37$ |

最小值在索引 4：

$$\boxed{\tau_{ref}=4}$$

本题中，索引 4 恰好也是向前搜索中第一个距离超过 4 m 的 waypoint；这两种选择方法在一般路径上不一定等价，考试以题目指定的方法为准。

### (c) 不使用 Backwards Check 的结果

在全局所有点中，$d(0)=4=\ell$，所以 $(d(0)-\ell)^2=0$。naive global selector 会选索引 0，而机器人已处于索引 2 附近。目标点在路径进度上落后，可能导致机器人掉头向起点运动。

$$\boxed{\tau_{closest}=2,\quad\tau_{ref}=4,\quad\tau_{naive}=0}$$

### 对应算法（Python 示例）

```python
import numpy as np

points = np.array([[1, 1], [3, 1], [5, 2], [6, 3],
                   [2, 5], [-1, 8], [-4, 11]])
position = np.array([5, 1])
ell = 4

distances = np.linalg.norm(points - position, axis=1)
closest = int(np.argmin(distances))
ref = closest + int(np.argmin((distances[closest:] - ell)**2))
naive = int(np.argmin((distances - ell)**2))
# closest = 2, ref = 4, naive = 0
```

> [!warning] 易错点
> Closest Waypoint 与 Reference Waypoint 不一定是同一个。Backwards Check 按索引限制搜索范围，而不是简单检查世界坐标 x 或 y 的大小。

## Q6.2 — Frenet Frame Error Computation（4 分）

根据 Q6.1，参考点为索引 4：

$$q_{ref}=[2,5,3\pi/4]^T$$

机器人状态为 $q=[5,1,\pi/2]^T$。求完整误差向量 $e(t)=[e_{at},e_{ct},\theta_e]^T$。

| 变量 | 含义 |
|---|---|
| $e_{at}$ | Along-track Error，沿参考朝向的纵向误差 |
| $e_{ct}$ | Cross-track Error，参考朝向左侧为正的横向误差 |
| $\theta_e$ | Heading Error，实际朝向相对参考朝向的偏差 |

### Step 1：Global Difference Vector

先计算世界坐标中的差值（本课程定义 actual minus reference）：

$$\Delta q=q-q_{ref}=\begin{bmatrix}5-2\\1-5\\\pi/2-3\pi/4\end{bmatrix}=\begin{bmatrix}3\\-4\\-\pi/4\end{bmatrix}$$

位置差 (3,-4) 只说明机器人位于参考点的全局右下方，不能直接解释沿参考路径的前后左右关系。

### Step 2：Rotation Matrix

Frenet Frame 的正 x 轴沿参考 heading（tangent），正 y 轴指向左侧（normal）。参考朝向为 135°。要把世界坐标向量表达在参考坐标系中，需要逆旋转 $-\theta_{ref}$：

$$R(-\theta_{ref})=\begin{bmatrix}
\cos\theta_{ref}&\sin\theta_{ref}&0\\
-\sin\theta_{ref}&\cos\theta_{ref}&0\\
0&0&1
\end{bmatrix}$$

位置误差的两行可视作与参考切向、法向单位向量的点积：

$$\hat t=(\cos\theta_{ref},\sin\theta_{ref}),\quad\hat n=(-\sin\theta_{ref},\cos\theta_{ref})$$

$$e_{at}=\hat t\cdot(\Delta x,\Delta y),\qquad e_{ct}=\hat n\cdot(\Delta x,\Delta y)$$

为什么用负角度？这里是被动坐标变换（同一个物理向量换一套坐标轴表示），而非让机器人在世界中旋转。世界到参考坐标的变换是参考到世界旋转的逆矩阵。

### Step 3：计算三角函数

$$\cos(3\pi/4)=-\frac{\sqrt2}{2},\qquad\sin(3\pi/4)=\frac{\sqrt2}{2}$$

### Step 4：矩阵乘法

$$e(t)=\begin{bmatrix}
-\frac{\sqrt2}{2}&\frac{\sqrt2}{2}&0\\
-\frac{\sqrt2}{2}&-\frac{\sqrt2}{2}&0\\
0&0&1
\end{bmatrix}\begin{bmatrix}3\\-4\\-\pi/4\end{bmatrix}$$

第一行：

$$e_{at}=(-\frac{\sqrt2}{2})(3)+(\frac{\sqrt2}{2})(-4)=-\frac{7\sqrt2}{2}$$

第二行：

$$e_{ct}=(-\frac{\sqrt2}{2})(3)+(-\frac{\sqrt2}{2})(-4)=\frac{\sqrt2}{2}$$

第三行：

$$\theta_e=-\frac{\pi}{4}$$

**最终答案：**

$$\boxed{e(t)=\begin{bmatrix}-\frac{7\sqrt2}{2}\\\frac{\sqrt2}{2}\\-\frac{\pi}{4}\end{bmatrix}}$$

### 直观图解（局部坐标轴）

```text
                 +e_ct (left)
                       ↑
          Robot ●      |          前方
                |      |
后方 (−e_at) ───┴──────●───────→ +e_at (forward)
                     Reference
                       |
                       ↓
                 −e_ct (right)
```

机器人虽然在世界坐标中位于参考点右下方，但在参考 Frenet Frame 中位于后方、偏左。

> [!important] 考试完整步骤
> Global Difference → Rotation Matrix → 三角函数 → 矩阵乘法 → 精确答案（根式与 π 的分数）。不能只给结果。使用 reference heading，而不是 robot heading。实际工程中 heading error 通常还需要 angle wrapping（如 [-π,π)），本题已在正常范围内，不影响答案。

## Q6.3 — Norm Invariance & Physical Sign Interpretation（3 分）

### (a) 计算位置误差模长

全局欧氏距离：

$$d_{global}=\sqrt{3^2+(-4)^2}=5$$

Frenet 位置误差模长：

$$\begin{aligned}
d_{Frenet}&=\sqrt{e_{at}^2+e_{ct}^2}\\
&=\sqrt{(-\frac{7\sqrt2}{2})^2+(\frac{\sqrt2}{2})^2}\\
&=\sqrt{\frac{98}{4}+\frac{2}{4}}=\sqrt{25}=5
\end{aligned}$$

**答案：两者均为 5 m。**

为什么任何 $\theta_{ref}$ 都成立？二维旋转矩阵 R 是正交矩阵，$R^TR=I$。对于任意二维位置误差向量 v：

$$\begin{aligned}\|Rv\|^2&=(Rv)^T(Rv)\\&=v^TR^TRv\\&=v^TIv\\&=\|v\|^2\end{aligned}$$

纯旋转保持欧氏长度，只改变向量在各轴上的分量。这里比较的是二维位置误差，不要将角度误差与米直接相加计算距离。

### (b) 解释误差的正负

| Error | 本题数值 | 正负 | 物理意义 |
|---|---|---|---|
| Along-track | $-7\sqrt2/2$ | 负 | 在参考点后方 |
| Cross-track | $\sqrt2/2$ | 正 | 在参考朝向左侧 |
| Heading | $-\pi/4$ | 负 | 相对参考朝向顺时针（CW）45° |

参考朝向 135°，实际朝向 90°，差为 -45°。

符号速查（本课程采用 actual minus reference，角度逆时针为正）：

| 分量 | 正 | 负 |
|---|---|---|
| $e_{at}$ | Ahead 前方 | Behind 后方 |
| $e_{ct}$ | Left 左侧 | Right 右侧 |
| $\theta_e$ | CCW 逆时针 | CW 顺时针 |

## Q6.4 — Control Design Reasoning（3 分）

### (a) 为什么不用 Global Difference 直接控制转向？

世界坐标轴是任意选定的。相同的全局误差 $(\Delta x,\Delta y)=(1,0)$ 在不同参考朝向下有不同的意义：

| 参考朝向 | 相同误差的物理意义 |
|---|---|
| East，0° | 在前方 |
| West，180° | 在后方 |
| North，90° | 在右侧 |

控制器需要的是相对于参考方向的纵向/横向误差，而不是全局 x、y 差。Frenet Frame 将它们分解为：

$$e_{at}=\cos\theta_{ref}\Delta x+\sin\theta_{ref}\Delta y$$

$$e_{ct}=-\sin\theta_{ref}\Delta x+\cos\theta_{ref}\Delta y$$

这样 controller 可以直接根据 cross-track error 等量调整转向，不受全局坐标朝向影响。

### (b) 90° 弯道出现 Corner Cutting

前视距离太大，机器人瞄准太远的路径点而切过弯道内侧，应当 **Decrease Lookahead Distance**，让控制器更紧密地跟随弯道。

但不能过度减小，否则可能出现 **Oscillation / Zig-zagging**：因为参考点太近，控制器反复执行激烈修正。

> [!tip] 与 Lab 的关系
> Q6 考查 reference selection 和 error computation，这些是 Lab 10 的基础。Lab 11 的 P/PD Controller 则进一步利用误差和误差变化率构造反馈控制律；原模拟试卷并未要求推导 PD 增益或 PID 公式。

---

# 7. 考前公式速查 Cheat Sheet

## 7.1 Motion Planning

| 知识点 | 公式 / 规则 |
|---|---|
| DOF | 配置空间维度等于独立自由度数量 |
| Euclidean Distance | $\sqrt{\Delta x^2+\Delta y^2}$ |
| C-Space Obstacle | $\mathcal C_{obs}=\{q\in\mathcal C\mid\mathcal A(q)\cap\mathcal O\ne\varnothing\}$ |
| Edge Interpolation | $q(s)=q_1+s(q_2-q_1),s\in[0,1]$ |
| Candidate Edge | $d(q_1,q_2)\le r$，仍需碰撞检查 |
| Disc Robot Collision | $d(q,Obs)^2\le R^2$ |
| Edge Sample Count | $N\approx L/\Delta s+1$ |
| Rejection Sampling | $E[N_{total}]=N/p_{free}$ |
| Rejected Count | $E[N_{rejected}]=N/p_{free}-N$ |
| Shortcut Acceptance | 更短且无碰撞，可超过原连接半径 |

## 7.2 Graph Search & LazySP

$$T_{Dijkstra}=O((|V|+|E|)\log|V|)$$

$$K\le B+1$$

$$M_{memoized}\le|E|$$

$$M_{no\ memoization}\le(B+1)(|V|-1)$$

$$T_{PRM}=|E|T_{check}+T_{search}$$

$$T_{LazySP}=MT_{check}+KT_{search}$$

$$\boxed{\frac{T_{check}}{T_{search}}>\frac{K-1}{|E|-M}}\quad(M<|E|)$$

## 7.3 HMM / Bayesian State Estimation

**Bayes' Rule**

$$P(A\mid B,C)=\frac{P(B\mid A,C)P(A\mid C)}{P(B\mid C)}$$

**Chain Rule**

$$P(A,B\mid C)=P(B\mid A,C)P(A\mid C)$$

**Marginalization**

$$P(A\mid C)=\int P(A,B\mid C)\,dB$$

**Prediction**

$$\overline{bel}(x_t)=\int P(x_t\mid x_{t-1},u_t)bel(x_{t-1})\,dx_{t-1}$$

**Correction（本题相关双传感器）**

$$bel(x_t)=\eta P(y_t\mid x_t,z_t)P(z_t\mid x_t)\overline{bel}(x_t)$$

**Full Recursive Update**

$$\begin{aligned}bel(x_t)={}&\eta P(y_t\mid x_t,z_t)P(z_t\mid x_t)\\&\cdot\int P(x_t\mid x_{t-1},u_t)bel(x_{t-1})\,dx_{t-1}\end{aligned}$$

## 7.4 Control & Frenet Frame

$$d(\tau)=\sqrt{(x-x(\tau))^2+(y-y(\tau))^2}$$

$$\tau_{closest}=\arg\min_\tau d(\tau)$$

$$\tau_{ref}=\arg\min_{\tau\ge\tau_{closest}}(d(\tau)-\ell)^2$$

$$\begin{bmatrix}e_{at}\\e_{ct}\\\theta_e\end{bmatrix}=\begin{bmatrix}\cos\theta_{ref}&\sin\theta_{ref}&0\\-\sin\theta_{ref}&\cos\theta_{ref}&0\\0&0&1\end{bmatrix}\begin{bmatrix}x-x_{ref}\\y-y_{ref}\\\theta-\theta_{ref}\end{bmatrix}$$

$$e_{at}^2+e_{ct}^2=\Delta x^2+\Delta y^2$$

前视距离过小 → 振荡；过大 → 切弯。正纵向误差 → 前方；正横向误差 → 左侧；正角度误差 → 逆时针。

---

# 8. 全部答案速查（自测后使用）

> [!summary]- 点击展开答案
> - Q1.1–Q1.8：B、C、B、C、A、D、B、C。
> - Q2.1：$bel(x_t)=\eta P(y_t\mid x_t,z_t)P(z_t\mid x_t)\overline{bel}(x_t)$。
> - Q2.2：$\overline{bel}(x_t)=\int P(x_t\mid x_{t-1},u_t)bel(x_{t-1})dx_{t-1}$。
> - Q2.3：将 Q2.2 的积分代入 Q2.1。
> - Q3.1：Valid、Collision A、Collision B、Valid、Out of Extents、Out of Extents。
> - Q3.2：1.0 m → True（漏检）；0.5 m → False（在 (5.25,5) 捕获碰撞）。
> - Q3.3：圆角矩形；Collision、Valid、Collision；平方距离 0.09、0.32、0.13。
> - Q3.4：期望 500 次检查、400 次浪费；网格错过窄通道，随机命中率低。
> - Q4.1：13 次检查、9 条有效边、4 条碰撞边。
> - Q4.2：原路径 S–B–C–D–F–G，22；Trial 1 拒绝，Trial 2 接受；新路径 S–C–D–F–G，18。
> - Q4.3：r=4 时图断开，无可行路径。
> - Q5.1：Forward K=3、M=7，最终 S–A–C–G，成本 9。
> - Q5.2：Reverse K=3、M=5，最终路径相同。
> - Q5.3：最多 B+1 次搜索；固定图上最优；无缓存仍终止且最优，但检测上界增至 $(B+1)(|V|-1)$。
> - Q5.4：$T_{check}/T_{search}>(K-1)/(|E|-M)$；三条两跳路径的反例 M=6、K=3。
> - Q6.1：距离 4、2、1、$\sqrt5$、5、$\sqrt{85}$、$\sqrt{181}$；closest=2、ref=4、naive=0。
> - Q6.2：$e_{at}=-7\sqrt2/2, e_{ct}=\sqrt2/2,\theta_e=-\pi/4$。
> - Q6.3：两种坐标系位置距离均为 5；后方、左侧、顺时针 45°。
> - Q6.4：用参考坐标轴消除全局方向依赖；出现切弯应减小前视距离，过小会振荡。

# 9. Obsidian 复习清单

## Q1 — 基础概念

- [ ] 理解 Workspace、C-Space 与 DOF 的区别。
- [ ] 解释 C-obstacle 复杂性与维度灾难。
- [ ] 区分 Lattice 和 Uniform Random Sampling，说明各自窄通道失败原因。
- [ ] 理解 Vertex 与 Edge Collision Checking 的区别。
- [ ] 解释 r 增大/减小对图连通性、路径长度和运行时间的影响。
- [ ] 区分 Standard PRM、Lazy PRM、LazySP。
- [ ] 解释 Shortcutting 与 Incremental Densification。
- [ ] 理解 Sense-Plan-Act 的快慢双循环和 Lookahead 调参。

## Q2 — HMM

- [ ] 能从头画出双传感器 Bayesian Network。
- [ ] 区分 posterior belief 与 predicted belief。
- [ ] 不看答案推导 Correction（Bayes → Chain Rule → MB）。
- [ ] 不看答案推导 Prediction（Marginalization → Chain Rule → MB → D-Separation）。
- [ ] 解释为何两个传感器似然不能错误地当成条件独立。
- [ ] 写出完整递归更新公式。

## Q3/Q4 — Motion Planning

- [ ] 判断 Point Robot 配置是否有效并说明具体原因。
- [ ] 列出所有插值采样点、判断 tunneling。
- [ ] 精确求圆盘机器人的圆角 C-obstacle 与最近点距离。
- [ ] 计算 Rejection Sampling 的期望检查次数。
- [ ] 枚举 PRM 候选边、长度与碰撞状态。
- [ ] 手工搜索最短路径，执行 Shortcutting 并解释半径限制。

## Q5 — LazySP

- [ ] 独立执行 Forward Selector 的每轮 Dijkstra。
- [ ] 独立执行 Reverse Selector，比较边检查数。
- [ ] 解释 cache hit 为什么不算新检查。
- [ ] 证明 Termination、Optimality 和无解返回条件。
- [ ] 写出有/无 Memoization 时的检测上界。
- [ ] 推导 Strict Speedup Condition。
- [ ] 独立构造 LazySP 更慢的反例并验证 K、M。

## Q6 — Control

- [ ] 计算所有 waypoint 的欧氏距离。
- [ ] 正确执行 Backwards Check 和 reference selection。
- [ ] 先计算 global difference，再使用 reference heading 做逆旋转。
- [ ] 不使用计算器，精确求 Frenet Frame 三个误差。
- [ ] 解释三个误差的正负物理意义。
- [ ] 证明正交旋转保持位置误差模长。
- [ ] 判断何时增加或减小 lookahead。

---

# 10. 推荐复习顺序

结合已完成的课程 Labs：

| 优先级 | 内容 | 理由 |
|---:|---|---|
| 1 | Q2 HMM | 前半学期概率推导，容易忘记条件独立规则 |
| 2 | Q5 LazySP | 兼顾手工模拟、理论证明、复杂度推导 |
| 3 | Q6 Control | Frenet 矩阵和前视点选择适合独立计算练习 |
| 4 | Q4 PRM | 枚举边、几何判断、最短路径与 shortcut |
| 5 | Q3 Sampling | 检测步长、圆盘距离、拒绝采样 |
| 6 | Q1 综合概念 | 利用前面各题复习后快速巩固 |

优先独立完成 Q2.1、Q2.2、Q5.3、Q5.4、Q6.2（共 22 分），因为这些题必须展示推导、计算或证明，不能仅记忆最后答案。

## 关联笔记索引

- Perception：[[Hidden Markov Model]] · [[State Estimation]] · [[Particle Filter]] · [[Sensor Model]] · [[Motion Model]] · [[Low-Variance Resampling]]
- Planning：[[Configuration Space]] · [[Collision Checking]] · [[Halton Sampling]] · [[PRM]] · [[Graph Search]] · [[LazySP]] · [[Path Shortcutting]]
- Lectures：[[Lecture 06 - Introduction to Motion Planning]] · [[Lecture 07 - Roadmap Generation]] · [[Lecture 08 - Steering and Graph Search]] · [[Lecture 09 - Lazy Motion Planning]] · [[Lecture 10 - Control I]] · [[Lecture 11 - Control II + Farewell]]
- Labs：[[CS6983_Lab8_PRM_Dijkstra_Obsidian]] · [[CS6983_Lab10 - Feedback Control Foundations]]
- Control：[[Frenet Frame]]

> [!note] 来源与范围
> 原题、数值、解答依据 `cs6983-fa26-practice-final-sol.pdf` 及此前的中文逐题讲解；本笔记不是逐字翻译，重点是解释和复习。Mermaid、文本示意图、Python 示例与公式速查用于辅助学习，代替聊天中的交互式图表。个别理论适用条件（角度拓扑、局部马尔可夫性质、离散碰撞检测局限、图上最优性、角度 wrapping 等）已标明为解释或补充，不改变原题答案。
