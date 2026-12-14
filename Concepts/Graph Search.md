---
title: Graph Search
aliases:
  - 图搜索
  - Roadmap Search
tags:
  - robotics
  - graph-search
  - shortest-path
  - motion-planning
course: CS6983 Computational Robotics
related:
  - "[[Configuration Space]]"
  - "[[PRM]]"
  - "[[Halton Sampling]]"
  - "[[Collision Checking]]"
---

# Graph Search

> [!abstract] 一句话理解
> **图搜索在已经定义好的顶点与边上，寻找从起点到终点的路线；BFS、Dijkstra 和 A* 的核心区别，是按什么顺序选择下一个要扩展的顶点。**

[[Lecture 07 - Roadmap Generation]] 重点讲“如何构造 roadmap”，并将 PRM 分成 CREATE 与 SEARCH。本篇补充 SEARCH 部分的常用算法、手算过程和代码，不表示这些算法细节都在 Lecture 7 中展开。

## 1. 为什么机器人规划会变成图搜索？

[[Configuration Space]] 是连续空间。[[PRM]] 用一批有效配置与局部连接构造有限图：

$$
G=(V,E).
$$

[[Halton Sampling]] 可以提供候选配置，[[Collision Checking]] 负责验证配置与局部运动。图构造好以后，搜索算法只需考虑哪些边能够拼出路线。

| 图论概念 | 机器人规划中的对应 |
| --- | --- |
| 顶点 $v$ | 一个机器人配置 $q$ |
| 边 $(u,v)$ | 一段局部运动 |
| 权重 $w(u,v)$ | 该运动的成本 |
| 起点 $s$ | 当前机器人配置 |
| 目标 $g$ | 希望到达的目标配置 |

图搜索本身通常不重新判断车身几何。如果图中有未经验证的边，需要由 Lazy planning 等外层机制完成验证。

## 2. 搜索的目标：可达，还是最小成本？

**可达性问题**只要求找到某条路线。

**最短路径问题**要求最小化边权之和：

$$
P^*=\arg\min_{P:s\leadsto g}\sum_{(u,v)\in P}w(u,v).
$$

“最短”取决于权重：权重是长度，就求长度最小；权重是时间，就求时间最小。边数最少只是所有边成本相等时的特殊情况。

## 3. 几个反复出现的变量

| 变量 | 含义 |
| --- | --- |
| Frontier / Open | 已发现、等待进一步处理的候选项 |
| $g(v)$ | 当前已知从起点到 $v$ 的最小成本 |
| $h(v)$ | 对从 $v$ 到目标剩余最优成本的估计 |
| $f(v)=g(v)+h(v)$ | A* 的优先级 |
| `parent[v]` | 当前最佳路线中，$v$ 的前一个顶点 |

这里的 $g(v)$ 是 cost-to-come，不要和目标顶点的符号 $g$ 混淆。实际代码可以用 `dist`、`goal` 避免歧义。

“发现一个节点”与“确认它的最短距离”也不总是同一件事，带权搜索尤其需要区分。

## 4. BFS：先处理离起点边数最少的节点

Breadth-First Search 使用 FIFO 队列，按层扩展。第一层走 1 条边，第二层走 2 条边，以此类推。

在有限图中配合去重，BFS 可以判断可达性，并返回**边数最少**的路线。如果所有边成本相同，它也就是最小成本路线。[1]

实现时一般在入队时标记已发现，避免同一个节点被重复加入队列。

但 PRM 中不同连接长度通常不同，所以不能默认用 BFS 最小化实际路程。

## 5. DFS：沿一条路线尽可能深入

Depth-First Search 使用栈或递归，先不断沿当前分支深入，走不通再回退。

有限图配合 visited 去重时，DFS 可以找一条可达路径，但一般不保证边数最少，也不保证总成本最小。

它适合探索、连通性分析等任务。若目标是 PRM 上的加权最短路，通常考虑 Dijkstra 或 A*。

## 6. Dijkstra：先扩展当前成本最低的节点

Dijkstra 使用按 $g(v)$ 排序的最小优先队列，要求边权非负。

假设从 $u$ 走到邻居 $v$ 的新成本为：

$$
g_{\mathrm{new}}(v)=g(u)+w(u,v).
$$

若这个值比已知的 $g(v)$ 更小，就更新：

$$
g(v)\leftarrow g(u)+w(u,v),\qquad
\operatorname{parent}(v)\leftarrow u.
$$

这个更新叫 **relaxation（松弛）**。节点第一次被发现时可能有较贵路线，后面仍允许被更便宜的路线更新。[2]

> [!warning] 什么时候可以停止？
> 在非负边权条件下，当目标作为当前最小有效项被弹出时，可以结束。仅仅第一次遇见目标、或把目标加入堆时，还不能确认它的最优成本。

## 7. 一个带权图：为什么 BFS 不一定合适？

下面是一个**有向教学图**，边权是抽象成本，不预设来自平面欧氏距离。

```mermaid
flowchart TD
    S[Start] -->|2| A[A]
    S -->|1| B[B]
    B -->|0.5| A
    A -->|2| G[Goal]
    B -->|10| G
```

| 路线 | 边数 | 总成本 |
| --- | --- | --- |
| $S\to A\to G$ | 2 | $2+2=4$ |
| $S\to B\to G$ | 2 | $1+10=11$ |
| $S\to B\to A\to G$ | 3 | $1+0.5+2=3.5$ |

BFS 会找到一条 2 边路线，具体是哪条受邻居顺序影响。真正成本最低的路线却有 3 条边。

### Dijkstra 手算

初始化 $g(S)=0$，其余为 $\infty$。

| 弹出的有效节点 | 本步操作 | 更新后的重要距离 |
| --- | --- | --- |
| $S$，成本 0 | 松弛 $S\to A$、$S\to B$ | $g(A)=2,\ g(B)=1$ |
| $B$，成本 1 | 松弛 $B\to A$、$B\to G$ | $g(A)=1.5,\ g(G)=11$ |
| $A$，成本 1.5 | 松弛 $A\to G$ | $g(G)=3.5$ |
| $G$，成本 3.5 | 目标以当前最小有效成本弹出 | 返回成本 3.5 |

如果采用“每次更新都向堆中新增一项”的实现，堆里还会留着旧的 $(2,A)$，它会在 $G$ 之前弹出并被跳过；表中只列有效扩展。

## 8. A*：同时考虑已走成本与剩余估计

A* 按以下优先级扩展：

$$
f(v)=g(v)+h(v).
$$

- $g(v)$：已经找到的起点到当前点的路线成本。
- $h(v)$：对当前点到目标剩余成本的估计。
- $f(v)$：经过当前点到目标的总成本估计。

相比只看 $g$ 的 Dijkstra，A* 利用目标方向信息，可能减少无关节点的扩展。

如果所有节点都取 $h(v)=0$，A* 的优先级就与 Dijkstra 相同。

如果只看 $h(v)$，忽略 $g(v)$，则是 Greedy Best-First Search，通常不具有 A* 的最优性保证。

## 9. 启发函数的两个关键条件

### Admissible：不高估剩余最优成本

$$
0\le h(v)\le h^*(v),\qquad h(\mathrm{goal})=0.
$$

$h^*(v)$ 是真实的最小剩余成本。直觉上，启发函数可以乐观，但不能把一条其实很便宜的剩余路线估得过贵。

### Consistent：沿每条边满足三角式约束

$$
h(u)\le w(u,v)+h(v),\qquad h(\mathrm{goal})=0.
$$

一致性可以理解为：沿一条边前进后，剩余估计的下降不能超过这条边的成本。一致启发函数具有可采纳性，并使标准 A* 图搜索可以安全地关闭已扩展节点。[3]

如果启发函数可采纳但不一致，获得更小 $g$ 值的节点可能需要**重新打开并扩展**。实现若把节点永久标记为 visited，就可能丢失正确路线。

## 10. 机器人规划中怎么设计 $h$？

如果边权是空间中的实际平移路径长度，可用到目标位置的直线距离作为下界：

$$
h(q)=\|p(q)-p(q_g)\|_2.
$$

理由是任何连接路线的平移总长度都至少等于端点间的直线距离。障碍物可能使真实路线更长，但不会使这条直线下界变大。

> [!warning] 启发函数要匹配成本的单位和含义
> 若边权是秒，直接使用米作为 $h$ 没有充分依据。若已知速度上界 $v_{\max}>0$，可在相应运动模型下考虑 $h=\text{直线距离}/v_{\max}$ 作为时间下界。

对于 C-space 距离，也要证明所选 metric 是边成本的下界；不能仅因为“看起来像距离”就默认可采纳。无法构造可信下界时，$h=0$ 是安全基线。

## 11. Dijkstra / A* 共用的 Python 示例

下面输入邻接表，返回 `(path, cost)`。默认 $h=0$ 即 Dijkstra；传入启发函数则运行 A*。

假设图有限、边权为有限非负数。A* 的最优性还要求启发函数可采纳、目标启发值为 0；本实现允许节点在成本改善后重新扩展。

```python
import heapq
from itertools import count
from math import inf, isfinite

def shortest_path(graph, start, goal, heuristic=None):
    if any(not isfinite(w) or w < 0
           for edges in graph.values() for _, w in edges):
        raise ValueError("edge weights must be finite and nonnegative")

    h = heuristic if heuristic is not None else (lambda node: 0)
    serial = count()  # 同优先级时，避免直接比较节点对象。
    dist = {start: 0.0}
    parent = {start: None}
    heap = [(h(start), next(serial), 0.0, start)]

    while heap:
        _, _, current_g, node = heapq.heappop(heap)
        if current_g != dist.get(node, inf):
            continue  # 跳过已被更好路线替代的旧条目。

        if node == goal:
            path = []
            cursor = goal
            while cursor is not None:
                path.append(cursor)
                cursor = parent[cursor]
            path.reverse()
            return path, current_g

        for neighbor, weight in graph.get(node, []):
            candidate = current_g + weight
            if candidate < dist.get(neighbor, inf):
                dist[neighbor] = candidate
                parent[neighbor] = node
                priority = candidate + h(neighbor)
                heapq.heappush(
                    heap, (priority, next(serial), candidate, neighbor)
                )

    return [], inf

graph = {
    "S": [("A", 2.0), ("B", 1.0)],
    "B": [("A", 0.5), ("G", 10.0)],
    "A": [("G", 2.0)],
    "G": [],
}

print(shortest_path(graph, "S", "G"))
# (['S', 'B', 'A', 'G'], 3.5)

# 仅用于小图演示的可采纳、一致下界；通常不能预先知道精确余量。
estimates = {"S": 3.0, "B": 2.0, "A": 1.5, "G": 0.0}
print(shortest_path(graph, "S", "G", estimates.__getitem__))
# (['S', 'B', 'A', 'G'], 3.5)
```

代码没有永久 `closed` 集合：只要发现更小的 `dist`，就允许将节点重新入堆。`serial` 用来解决相同优先级下任意节点对象可能不能排序的问题。

示例约定 `None` 是父链结束标记，不用它作为实际顶点标识。生产接口还应按需要检查启发函数返回值等输入条件。

## 12. 为什么需要 parent？

最优成本本身不能告诉机器人具体经过哪些顶点。每次松弛成功时，把 predecessor 存入 `parent`，最后从目标沿父链返回起点，再反转。

本例最终得到：

$$
\operatorname{parent}(G)=A,\quad
\operatorname{parent}(A)=B,\quad
\operatorname{parent}(B)=S.
$$

在 [[PRM]] 中，还应根据相邻顶点取出边保存的局部运动，再将这些运动拼起来。只返回节点坐标并不总能还原车或机械臂的具体连接轨迹。

## 13. 算法对比与复杂度

以下针对有限图、邻接表表示；$V$、$E$ 分别表示顶点与边的数量。

| 算法 | Frontier 的顺序 | 最短路保证 | 常见时间界 |
| --- | --- | --- | --- |
| DFS | 后进先出 | 通常没有 | $O(V+E)$ |
| BFS | 先进先出 | 最少边数；等权时最小成本 | $O(V+E)$ |
| Dijkstra | 最小 $g$ | 非负边权下最小成本 | 可 decrease-key 的二叉堆版本为 $O((V+E)\log V)$ |
| A* | 最小 $g+h$ | 取决于启发函数和重开策略 | 受启发函数质量与是否重开影响 |

上面代码用重复入堆代替 decrease-key。Dijkstra 模式可按 $O((V+E)\log(V+E))$ 理解时间界；堆中可能有 $O(E)$ 个条目。对于简单图，常见简写与 $\log V$ 的表达同阶。

A* 不保证总比 Dijkstra 快。若 $h=0$，搜索顺序相同；若启发函数计算很贵，减少扩展也可能被计算开销抵消。不一致启发函数还可能导致重复扩展。

## 14. 放回整个运动规划系统

搜索结果的含义要同时看 3 层：

| 层次 | 成功说明什么 | 尚不能单独说明什么 |
| --- | --- | --- |
| 图搜索 | 在当前图上找到一条路线，可能达到图上最优 | roadmap 已覆盖连续空间的最佳路线 |
| 几何验证 | 采用的运动通过当前模型的碰撞等检查 | 所有未建模因素都已解决 |
| 运动模型与执行 | 路线满足对应运动约束并能被跟踪 | 仅凭节点序列就自动实现这些条件 |

若在有限 roadmap 中没有路，只能说明当前图不连通；可能需要增加采样、调整连接策略或重新接入起终点。

若找到了图上最短路，也不代表连续自由空间中不存在更短路径。这个区别与 [[PRM]] 的概率完备性、PRM* 的渐近最优性直接相关。

## 15. 自测

> [!question]- PRM 的边长不同，为什么 BFS 不一定返回最短路？
> BFS 最小化边数。少数几条长边的总长度，可能比更多条短边还大。

> [!question]- Dijkstra 第一次发现目标就可以停止吗？
> 不可以。应等目标作为当前最小有效成本条目弹出。

> [!question]- A* 中 $g$、$h$、$f$ 分别是什么？
> $g$ 是已知起点到当前点的成本，$h$ 是剩余最优成本估计，$f=g+h$ 是扩展优先级。

> [!question]- 可采纳但不一致的启发函数，需要注意什么？
> 节点成本改善时可能需要重新打开。永久 visited 的实现未必保持最优性。

> [!summary] 复习抓手
> BFS 看层数；Dijkstra 看已走成本；A* 看已走成本加剩余下界。三者处理的是给定图，几何与运动有效性由规划系统的其他部分保证。

## 参考与继续阅读

1. LaValle, *Planning Algorithms*, [Breadth first](https://lavalle.pl/planning/node42.html)。用于 BFS 的层次与最少步数性质。
2. LaValle, *Planning Algorithms*, [2.3.3 Dijkstra Revisited](https://lavalle.pl/planning/node57.html)。用于带权最短路背景。
3. Stanford CS221 教学笔记：[States-based Models — A* search](https://web.stanford.edu/~shervine/teaching/cs-221/cheatsheet-states-models/)。用于启发函数、可采纳性与一致性。
4. 课程衔接：[[Lecture 07 - Roadmap Generation]] 的 CREATE / SEARCH 划分。本篇图例、算法实现、手算和复杂度讨论为补充教学内容。
