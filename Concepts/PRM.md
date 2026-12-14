---
title: PRM
aliases:
  - Probabilistic Roadmap
  - 概率路线图
tags:
  - robotics
  - motion-planning
  - sampling-based-planning
  - prm
course: CS6983 Computational Robotics
related:
  - "[[Configuration Space]]"
  - "[[Halton Sampling]]"
  - "[[Collision Checking]]"
  - "[[Graph Search]]"
---

# PRM

> [!abstract] 一句话理解
> **PRM 先采样一批合法机器人配置，再尝试用合法的局部运动连接附近配置，形成一张 roadmap，最后在图上搜索路径。**

PRM 全称 **Probabilistic Roadmap**。本篇以 [[Lecture 07 - Roadmap Generation]] 的 roadmap 构建思想为基础；查询阶段、完备性、PRM* 和算法伪代码是补充说明。

## 1. PRM 解决哪个问题？

机器人要从起点 $q_s$ 移动到终点 $q_g$，同时避免障碍物。困难在于 [[Configuration Space]] 通常连续且维度较高，无法列出所有配置再逐个搜索。

PRM 用有限图近似连续空间的可通行结构：

$$
G=(V,E).
$$

| 图中的对象 | 运动规划中的含义 |
| --- | --- |
| 顶点 $q_i\in V$ | 一个合法机器人配置 |
| 边 $(q_i,q_j)\in E$ | 一段经过验证的局部连接运动 |
| 边权 $w_{ij}$ | 连接运动的长度、时间或其他非负成本 |
| 图中的路径 | 一系列可以顺次连接的局部运动 |

每个顶点都是完整配置。对于 MuSHR，它通常是 $(x,y,\theta)$，而不只是地图上的 $(x,y)$。

## 2. 两个阶段：先建图，再查询

经典 PRM 适合 **multi-query planning**：环境与机器人模型固定，后续需要回答很多不同起终点的规划请求。[1]

**构建阶段（construction / preprocessing）**：花时间采样配置、验证节点、寻找邻居、检查局部连接，形成可复用的图。

**查询阶段（query）**：检查本次起终点，将它们接入已有图，再用 Dijkstra 或 A* 等算法搜索路径。

因此，PRM 是完整规划框架；A* 是其中可以采用的图搜索组件。

## 3. 构建阶段的整体流程

```mermaid
flowchart TD
    A[采样候选配置] --> B{配置有效？}
    B -- 否 --> A
    B -- 是 --> C[加入顶点并选择邻居]
    C --> D[生成局部连接运动]
    D --> E{整段运动有效？}
    E -- 是 --> F[加入带权边]
    E -- 否 --> G[跳过该连接]
    F --> H{达到构建预算？}
    G --> H
    H -- 否 --> A
    H -- 是 --> I[得到 roadmap]
```

同一个新顶点通常要对多个邻居分别尝试连接。图中的“运动有效”包括碰撞与具体机器人模型要求的其他约束。

## 4. 第一步：采样候选配置

假设允许的二维位置范围为：

$$
x\in[0,10],\qquad y\in[0,8].
$$

采样器可以输出 $q=(3.2,6.1)$。它只是一个候选点，还没有资格直接加入图。

常见方法包括：

| 方法 | 特点 | 需要注意 |
| --- | --- | --- |
| 固定网格 | 规则、方便理解 | 粗网格可能错过窄通道；高维格点数增长快 |
| 独立均匀随机 | 容易实现 | 有限样本可能聚集，也可能留下空洞 |
| [[Halton Sampling]] | 确定性的低差异序列 | 改善覆盖，但不自动保证配置或边有效 |

使用 Halton 时，几何 roadmap 框架仍然适用。不过，确定性采样的理论保证不能直接照搬随机采样的概率论表述。

## 5. 第二步：验证节点

一个候选配置至少要满足：

$$
\operatorname{valid}(q)
=\operatorname{withinLimits}(q)
\land\operatorname{collisionFree}(q).
$$

机械臂还可能需要自碰撞、姿态约束等检查。越界检查一般较便宜，可以先做；昂贵的几何检查放在后面。

无效配置被丢弃，有效配置加入 $V$。如果目标是得到 500 个**有效节点**，可能需要尝试超过 500 次采样。

> [!warning] 采样索引与有效节点数不同
> Halton 中即使一个点被拒绝，也应继续生成下一个索引。一直重试同一个无效点，会卡住整个构建过程。

## 6. 第三步：选择“附近”的配置

如果将所有点两两连接，需要考虑约 $N(N-1)/2$ 对候选边，而且很多连接很长、容易穿过障碍物。

通常只连接附近点：

### k-nearest

为 $q_i$ 选择距离最近的 $k$ 个其他顶点。

### Radius-based

选择所有满足：

$$
d_{\mathcal C}(q_i,q_j)\le r
$$

的顶点。

| 参数选择 | 可能后果 |
| --- | --- |
| $k$ 或 $r$ 太小 | 图容易断开，即使连续自由空间存在通路 |
| $k$ 或 $r$ 太大 | 候选边和碰撞检查增多，建图可能很慢 |
| 距离度量不适合机器人 | “最近”不一定代表最容易连接 |

带角度的配置要处理周期差；不同关节的尺度也可能需要加权，见 [[Configuration Space]]。

## 7. 第四步：局部规划与边验证

Local planner／steering 尝试生成连接 $q_i$ 与 $q_j$ 的局部运动：

$$
\tau_{ij}:[0,1]\rightarrow\mathcal C.
$$

对于只平移的点／圆盘模型，可以尝试直线：

$$
\tau_{ij}(t)=(1-t)q_i+tq_j.
$$

但对于车，这条插值未必满足转弯半径和运动学约束；需要适合车模型的 steering。

生成候选运动后，还要验证：

$$
\forall t\in[0,1],\quad\tau_{ij}(t)\in\mathcal C_{\mathrm{free}}.
$$

端点都合法不代表中间合法。[[Collision Checking]] 专门解释如何检查整段路径，以及离散检查的限制。

若运动允许双向执行且成本对称，可以用无向边。若只能单向运动或连接不对称，就应使用有向边。

## 8. 一个完整的小例子

假设二维机器人要从 $S=(1,1)$ 到 $G=(9,1)$，中间障碍物为：

$$
\mathcal O=[4,6]\times[0,4].
$$

以下坐标按**点机器人或已做障碍物膨胀的地图**解释。为避免碰撞，不能直接连接 $S$ 与 $G$。

采样中恰好保留了：

$$
A=(3,5),\qquad B=(7,5).
$$

如果邻居规则允许尝试这些连接，且边检查都通过，就得到：

$$
S\rightarrow A\rightarrow B\rightarrow G.
$$

以欧氏线段长度作边权：

$$
J=\sqrt{20}+4+\sqrt{20}\approx12.944.
$$

这个例子说明 PRM 用若干局部连接拼出绕障路线。它不表示只要采样 2 个点就一定成功；关键点能否出现、能否互连，都与采样预算和连接策略有关。

## 9. 查询阶段需要做什么？

1. 检查 $q_s$ 与 $q_g$ 是否有效。
2. 把二者临时加入 roadmap，寻找附近顶点。
3. 用 local planner 和边验证连接它们；必要时也尝试直接连接起终点。
4. 在得到的图上运行 [[Graph Search]]。
5. 根据搜索返回的顶点序列，拼接边对应的局部运动。

只找到起点附近的顶点还不够：必须真正存在一段从起点到该顶点的合法运动。

## 10. 算法伪代码

下面展示“先采足节点，再连边”的清晰版本。也可以每加入一个节点就增量连接。

```text
BUILD_ROADMAP(target_nodes, max_attempts):
    V = empty vertex set
    E = empty edge set
    sample_index = 1

    while size(V) < target_nodes and sample_index <= max_attempts:
        q = SAMPLE(sample_index)
        sample_index = sample_index + 1
        if STATE_VALID(q):
            add q to V

    for each q in V:
        for each v in NEIGHBORS(q, V):
            if this edge has already been processed:
                continue
            motion = STEER(q, v)
            if motion exists and MOTION_VALID(motion):
                add edge with its motion and cost

    return G = (V, E)

QUERY(G, start, goal):
    if start or goal is invalid:
        return failure
    H = graph with start and goal attached by validated edges
    return DIJKSTRA_OR_A_STAR(H, start, goal)
```

`max_attempts` 避免在可行区域极小或不存在时无限采样。达到预算时可以返回较小的图及状态，而不是假装已经得到目标节点数。

## 11. 为什么“搜索失败”不能证明没有路？

在有限 roadmap 上搜索失败，只表示**当前图中**没有找到连接，可能因为：

- 连续空间本身确实不连通。
- 通路存在，但窄通道里没有采到足够节点。
- 节点够了，但连接半径太小。
- 起终点没有成功接入图。
- 局部规划器太受限，无法构造所需连接。

搜索算法可能已经穷尽整张图，但图仍然只是连续空间的近似。

## 12. 概率完备性与最优性要分开

在存在具有适当余量的可行路径、采样覆盖所需区域、连接规则和局部规划器满足对应假设等条件下，合适的随机 PRM 具有**概率完备性**：

$$
\lim_{N\to\infty}\Pr(\text{找到可行路径})=1.
$$

这不承诺某个有限 $N$ 必定成功，也不意味着任意固定参数实现都有该保证。对于零宽通路等退化情况，常用条件可能不成立。

另一种保证是**渐近最优性**：样本增长时，路径成本趋近连续问题的最优成本。PRM* 专门设计连接规则以在相应假设下取得这类保证。[2]

| 说法 | 含义 |
| --- | --- |
| 图搜索最优 | 找到当前 roadmap 中成本最小的路径 |
| 概率完备 | 有路且满足条件时，随机规划成功概率趋于 1 |
| 渐近最优 | 在相应条件下，规划成本趋近连续空间最优值 |

用 Dijkstra 搜索一个普通 PRM，并不会自动把它变成 PRM*。

## 13. 性能瓶颈与 Lazy 思想

若有 $M$ 条候选边，每条平均需要检查 $L$ 个中间配置，单次配置碰撞检查成本为 $C$，则边验证成本可以粗略理解为：

$$
T_{\mathrm{edge}}\approx O(MLC).
$$

这还不包括邻居检索、节点检查和图搜索。复杂几何下，碰撞检查经常占据大量运行时间，正是 Lecture 7 最后强调的瓶颈。

Lazy planning 的思路是先保留部分尚未验证的候选连接，在搜索选中某条候选路径后，再验证需要的节点与边；发现无效连接就删除或标记，然后重新搜索。

> [!warning] Lazy 仍然需要最终验证
> 延后检查不等于把未知边当作已验证边执行。返回可执行路径前，所采用的所有局部运动都必须完成所需验证。

## 14. 自测

> [!question]- Halton 采样能替代 PRM 吗？
> 不能。Halton 只生成候选配置；PRM 还要验证配置、选择邻居、构造和验证运动、接入查询点并搜索。

> [!question]- 图里所有节点无碰撞，为什么路径仍可能撞墙？
> 如果边未经验证，2 个合法端点之间的连接仍可能穿过障碍物。

> [!question]- 用 A* 得到最优图路径，是否得到连续空间的全局最短路？
> 不一定。A* 的保证针对给定图；roadmap 可能没有包含更短的连续路线。

> [!summary] 复习抓手
> PRM = 采样合法配置 + 连接附近配置 + 验证局部运动 + 在 roadmap 上搜索。

## 参考与继续阅读

1. LaValle, *Planning Algorithms*, [5.6.1 The Basic Method](https://lavalle.pl/planning/node240.html)。用于经典 PRM 的构建与查询阶段。
2. Karaman & Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1105.1186)。用于 PRM* 与渐近最优性的区别。
3. 课程来源：[[Lecture 07 - Roadmap Generation]]，尤其第 15–24 页的构图框架、第 45–63 页的配置验证与碰撞瓶颈。算例、参数讨论和伪代码为补充讲解。
