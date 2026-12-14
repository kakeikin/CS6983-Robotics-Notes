---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 8
topic: Steering and Graph Search
tags:
  - robotics
  - motion-planning
  - PRM
  - steering
  - graph-search
  - dijkstra
  - collision-checking
  - configuration-space
status: reviewing
---

# Lecture 08 - Steering and Graph Search

## 1. Big Picture

Lecture 7 重点解决：

> 如何在 [[Configuration Space]] 中采样 valid、collision-free configurations，作为 PRM roadmap 的 nodes。

Lecture 8 接着补上两部分：

1. **如何给这些 nodes 加 edges？**
2. **Roadmap 建好以后，如何搜索 shortest path？**

整节课可以先记成：

```text
Valid Sampled Nodes
        ↓
Determine Neighbors
        ↓
Steering
        ↓
Collision Check Edges
        ↓
Final Roadmap
        ↓
Connect Start + Goal
        ↓
Weighted Graph Search
        ↓
Dijkstra
        ↓
Shortest Motion Plan
```

---

# 2. PRM Recap

[[PRM]] = **Probabilistic Roadmap**

PRM 分成两个阶段：

```text
CREATE
→
SEARCH
```

Lecture 7 主要讲 CREATE 阶段里的：

- node sampling
- Halton Sampling
- node validity
- node collision checking

Lecture 8 继续完成 CREATE：

- determine neighbors
- steer edges
- collision check edges

然后进入 SEARCH：

- shortest path
- Dijkstra

---

# 3. Motion Planning Objective

Motion Planner 产生：

$$
p
$$

即 robot C-space 中的一条 path。

课程继续使用：

$$
\boxed{
\min_{p}
\sum_{(q_i,q_{i+1})\in p}
d_{\mathcal C}(q_i,q_{i+1})
}
$$

subject to：

$$
q_0=q_s
$$

以及：

$$
q_n\in Q_g
$$

其中：

- $q_s$：start configuration
- $Q_g$：goal configuration set
- $d_{\mathcal C}$：C-space distance metric

所以 roadmap search 的目标不是：

> 最少经过几个 nodes

而是：

> **最小化所有 edge 的 C-space distance 总和。**

---

# Part I - Determining Neighbors in PRM

## 4. 为什么只有 Nodes 还不够？

Lecture 7 已经给我们：

$$
q_1,q_2,\dots,q_N
$$

这些都是 valid、collision-free configurations。

但只有 nodes：

> 还不是一张完整 graph。

Graph 还需要：

$$
E
$$

也就是 edges。

---

## 5. Big Question

Lecture 8 的问题：

> How do we decide which nodes in the roadmap should be connected to each other?

答案：

> 使用一个 **connection radius**：

$$
\boxed{r}
$$

---

## 6. Connection Radius Rule

对于 node：

$$
q_i
$$

如果：

$$
\boxed{
d_{\mathcal C}(q_i,q_j)\le r
}
$$

那么：

$$
q_j
$$

可以作为：

$$
q_i
$$

的 neighbor candidate。

所以：

```text
distance <= r
→ candidate neighbor

distance > r
→ ignore
```

---

## 7. 为什么只连接附近 Nodes？

如果所有 nodes 两两连接：

- edge 数量非常大
- 很多远距离 connection 没必要
- edge validation 很 expensive

所以 PRM 使用：

> local connectivity

也就是只考虑：

> close-by configurations。

---

## 8. Nearest-Neighbor Search

如果 brute force：

> 对每个 node 检查所有其他 nodes

会比较慢。

Lecture 8 提到：

> 实际 Motion Planning 工程中常用 **k-d Tree** 来快速找 nearest neighbors / radius neighbors。

对应概念：

[[k-d Tree]]

> [!note]
> Slides 只把 k-d Tree 当 implementation detail 提到，没有进一步讲其算法。

---

# Part II - Steering

## 9. Neighbor ≠ Edge

即使：

$$
q_1
$$

和：

$$
q_2
$$

满足：

$$
d_{\mathcal C}(q_1,q_2)\le r
$$

也只是说明：

> 它们值得尝试连接。

还没有真正得到 edge。

真正构造 local motion 的步骤叫：

$$
\boxed{\text{Steering}}
$$

---

## 10. Steering 是什么？

Steering 可以理解为：

> **寻找一段从 configuration $q_1$ 到 configuration $q_2$ 的 local robot motion。**

Lecture 8 特别强调：

> **An edge between two configurations represents a motion of the robot.**

所以 roadmap edge 不是一条纯数学线。

它代表：

> robot 实际执行的一段 motion。

---

## 11. Steering 的目标

课程的 wording：

> 找到 $q_1$ 和 $q_2$ 之间 shortest edge / motion，同时 respect the hardware of the robot。

也就是说 local connection 需要：

- short
- physically feasible
- respect robot constraints

---

# Part III - Holonomic Systems

## 12. Straight-Line Steering

对于很多 robots：

> 两个 configurations 间的 shortest motion 是 C-space 中的 straight line。

因此可以使用 interpolation：

$$
\boxed{
q(\alpha)
=
(1-\alpha)q_1+\alpha q_2
}
$$

其中：

$$
0\le\alpha\le1
$$

---

## 13. Intermediate Configurations

这条 straight-line edge 实际上包含很多 intermediate configurations：

```text
q1 •---•---•---•---• q2
```

这些中间 points 表示：

> robot 沿 edge 运动时依次经过的 states。

---

## 14. Holonomic Systems

Lecture 8 把这种：

> shortest motion between two configurations can be represented as a straight line in C-space

的 robot 称为：

$$
\boxed{\text{Holonomic Systems}}
$$

Slides 提到：

> many armed manipulators fall into this category。

---

# Part IV - Non-Holonomic Systems

## 15. Non-Holonomic Systems

对于：

[[MuSHR]]

这样的 car-like robot，

straight-line C-space interpolation 不一定 physically feasible。

原因：

- steering constraints
- heading constraints
- cannot move arbitrarily sideways

所以：

> roadmap edges 会更复杂。

对应：

[[Non-Holonomic System]]

---

## 16. Holonomic vs Non-Holonomic

| | Holonomic | Non-Holonomic |
| --- | --- | --- |
| Local steering | often straight line in C-space | constrained motion |
| Typical example in slides | armed manipulator | MuSHR / car-like robot |
| Roadmap edges | simpler | more complex |

---

# Part V - Collision Checking Roadmap Edges

## 17. Valid Endpoints 不代表 Valid Edge

即使：

$$
q_1\in\mathcal C_{free}
$$

并且：

$$
q_2\in\mathcal C_{free}
$$

也不能推出：

> edge 一定 collision-free。

因为中间 motion 可能穿过：

$$
\mathcal C_{obs}
$$

---

## 18. 为什么会这样？

例如：

```text
q1 •──── obstacle ────• q2
```

两个 endpoints 都安全，

但是：

> robot 从 q1 到 q2 的中间 configurations 会撞 obstacle。

所以：

$$
\boxed{
\text{Valid Nodes}
\not\Rightarrow
\text{Valid Edge}
}
$$

---

## 19. Edge Collision Checking

解决方法：

> 对 edge 上的 intermediate / interpolated configurations 进行 collision checking。

如果有：

$$
q(\alpha)
$$

那么要沿 edge 采样多个：

$$
\alpha
$$

并检查这些 intermediate configurations。

---

## 20. Edge Validity Rule

Lecture 8 明确：

> If any intermediate configuration is in collision, the entire edge is invalid.

因此：

$$
\boxed{
\exists q\in edge,\ q\in\mathcal C_{obs}
\Rightarrow
edge\ invalid
}
$$

---

# Part VI - Full Roadmap Construction

## 21. Step 1：Start with Valid Nodes

先从 Lecture 7 得到：

> valid, collision-free sampled configurations。

构成：

$$
V
$$

---

## 22. Step 2：Find Neighbors

对于每个：

$$
q_i
$$

找：

$$
d_{\mathcal C}(q_i,q_j)\le r
$$

的 nodes。

---

## 23. Step 3：Steer Candidate Edges

对 candidate neighbor pairs：

> 尝试构造 local motion。

---

## 24. Step 4：Collision Check Edges

检查：

> edge 上 intermediate configurations。

Collision 的 edge：

> 删除。

---

## 25. Step 5：Final Roadmap

最后得到：

$$
\boxed{
G=(V,E)
}
$$

其中：

- $V$：valid configurations
- $E$：valid collision-free motions

这就是最终 roadmap。

---

# Part VII - Connect Start and Goal

## 26. Start Configuration

$$
q_s
$$

来自前面的：

[[State Estimation]]

和：

[[Localization]]

---

## 27. Goal Configuration

Slides 使用：

$$
q_g
$$

表示 goal configuration。

---

## 28. Start / Goal 怎么加入 Roadmap？

Slides 说明：

> start 和 goal 也按“usual way”连接到 neighbors。

也就是：

```text
Find neighbors
→ Steering
→ Collision checking
```

所以 start / goal 也必须有合法 edges 才能进入 roadmap。

---

# Part VIII - Search

## 29. CREATE 完成以后

此时：

- nodes valid
- edges valid
- start connected
- goal connected

于是：

> roadmap 可以被 search。

---

## 30. Search 时为什么不再担心 Collision？

因为 CREATE 阶段已经把 invalid edges 移除了。

所以：

> graph 中留下的 edges 都是 collision-free。

SEARCH 阶段主要处理：

> optimization。

---

# Part IX - Roadmap Is a Weighted Graph

## 31. Edge Weight

对于：

$$
(q_i,q_{i+1})
$$

课程把：

$$
d_{\mathcal C}(q_i,q_{i+1})
$$

当作 graph edge weight。

所以：

$$
\boxed{
w(q_i,q_{i+1})
=
d_{\mathcal C}(q_i,q_{i+1})
}
$$

---

## 32. 为什么 BFS 不够？

[[BFS]] 在 unweighted graph 中找：

> minimum number of edges。

但这里不同 edges 的 cost 不一样。

例如：

```text
A --10--> B
```

和：

```text
A --2--> C --1--> D --1--> B
```

第二条 path 虽然 edges 更多，

但 total cost：

$$
2+1+1=4
$$

比：

$$
10
$$

更小。

所以：

> 最少 edge 数 ≠ 最短 C-space path。

---

# Part X - Dijkstra's Algorithm

## 33. 为什么用 Dijkstra？

我们需要：

> 在 weighted graph 中找 minimum total cost path。

Slides 选择：

$$
\boxed{\text{Dijkstra's Algorithm}}
$$

---

## 34. Dijkstra 适用于什么 Graph？

Lecture 8 明确：

> Pathfinding on a **non-negatively weighted graph**。

而 PRM edge weight：

$$
d_{\mathcal C}\ge0
$$

因此非常适合。

---

# 35. Dijkstra 的 Main Idea

Dijkstra 维护：

> start 到每个 node 的 current best-known distance。

每轮选择：

> 当前距离 start 最近、尚未 processed 的 node。

然后用这个 node：

> 更新它的 adjacent nodes。

---

# Part XI - 三个核心数据结构

## 36. distTo[]

$$
\boxed{distTo[v]}
$$

表示：

> start 到 node $v$ 当前已知的最短距离。

初始化：

$$
distTo[source]=0
$$

其他：

$$
distTo[v]=\infty
$$

---

## 37. edgeTo[]

$$
\boxed{edgeTo[v]}
$$

也叫：

- predecessor
- backpointer

表示：

> 当前 shortest path 中，进入 $v$ 的前一个 node。

作用：

> 最后 reconstruct path。

---

## 38. Priority Queue

Dijkstra 使用：

$$
\boxed{PQ}
$$

通常实现为：

> min-heap。

priority：

$$
distTo[v]
$$

所以每轮取：

> current smallest-distance node。

---

# Part XII - Relaxation

## 39. 最重要的判断

对于 edge：

$$
(u,v)
$$

如果：

$$
\boxed{
distTo[u]+w(u,v)<distTo[v]
}
$$

说明：

> 通过 $u$ 到 $v$ 找到了更短路线。

于是更新：

$$
distTo[v]
=
distTo[u]+w(u,v)
$$

并且：

$$
edgeTo[v]=u
$$

同时更新：

> PQ 中 $v$ 的 priority。

---

## 40. Relaxation 的直觉

已有：

```text
start → ... → u
```

cost：

$$
distTo[u]
$$

再走：

$$
(u,v)
$$

总成本：

$$
distTo[u]+w(u,v)
$$

如果比旧：

$$
distTo[v]
$$

更小，

就替换旧答案。

---

# Part XIII - Important Dijkstra Property

## 41. Processing Order

Lecture 8 强调：

> Dijkstra always processes vertices in order of total distance from source.

也就是：

```text
closest
→ next closest
→ farther
→ ...
```

---

## 42. Growing Region

Slides 把它描述成：

> algorithm “grows” a region of processed nodes。

可以想象：

```text
start
 ↓
○○
○○○○
○○○○○○
```

processed region 不断向外扩大。

---

## 43. Node 被 Processed 后

最关键 property：

> Once a node is pulled off the PQ and processed, its distance is correct.

也就是：

$$
\boxed{
processed
\Rightarrow
distTo[v]\text{ finalized}
}
$$

---

# Part XIV - Recovering the Motion Plan

## 44. 如何得到真正的 Path？

找到 goal 后，

沿：

$$
edgeTo[]
$$

从 goal 往回：

```text
goal
← predecessor
← predecessor
← ...
← start
```

再 reverse。

于是得到：

$$
q_s
\rightarrow
q_1
\rightarrow
\dots
\rightarrow
q_g
$$

也就是 motion plan：

$$
p
$$

---

# Part XV - Runtime

## 45. BFS / DFS Recap

Lecture 8 回顾：

$$
O(V+E)
$$

---

## 46. Dijkstra 为什么多一个 log V？

Dijkstra 仍需：

- touch nodes
- touch edges

但还要操作：

> heap-based Priority Queue。

Heap operation：

$$
O(\log V)
$$

---

## 47. Runtime

Lecture 8 给出：

$$
\boxed{
O((V+E)\log V)
}
$$

等价地：

$$
\boxed{
O(V\log V+E\log V)
}
$$

---

# Part XVI - Lecture 7 + 8 完整 PRM

## 48. Full Pipeline

```text
Continuous C-Space
        ↓
Halton / Other Sampling
        ↓
Validate Sampled Nodes
        ↓
Collision-Free Nodes V
        ↓
Find Neighbors Within Radius r
        ↓
Steer Candidate Edges
        ↓
Collision Check Edge Intermediates
        ↓
Valid Edges E
        ↓
Roadmap G = (V,E)
        ↓
Connect q_s and q_g
        ↓
Set Edge Weights = d_C
        ↓
Run Dijkstra
        ↓
Recover Path via edgeTo[]
        ↓
Motion Plan p
```

---

# Part XVII - Lecture 7 vs Lecture 8

## 49. Lecture 7

重点：

> **Nodes**

包括：

- Sampling-Based Planning
- PRM
- Halton Sampling
- configuration validation
- node collision checking

---

## 50. Lecture 8

重点：

> **Edges + Search**

包括：

- connection radius
- neighbor lookup
- k-d Tree
- steering
- holonomic / non-holonomic systems
- edge collision checking
- start/goal connection
- weighted graph
- Dijkstra

---

# Part XVIII - 最容易混淆的点

## 51. Neighbor ≠ Valid Edge

满足：

$$
d_{\mathcal C}(q_i,q_j)\le r
$$

只意味着：

> candidate connection。

还要：

- steer
- collision check

成功后才得到 valid edge。

---

## 52. Valid Nodes ≠ Valid Motion

两个 endpoints 都安全，

中间 motion 仍可能 collision。

---

## 53. Steering ≠ Search

Steering：

> 构造局部 edge。

Search：

> 从整张 graph 中选择全局 path。

---

## 54. BFS ≠ Dijkstra

BFS：

> unweighted / equal edge cost。

Dijkstra：

> non-negative weighted graph。

PRM 使用：

$$
d_{\mathcal C}
$$

作为 edge cost，所以要用 Dijkstra。

---

## 55. Priority Queue 的 Priority

是：

$$
\boxed{distTo[v]}
$$

不是 heuristic，也不是 node id。

---

# Key Takeaways

> [!summary]
> 1. Lecture 8 的主题是 **Steering and Graph Search**。
> 2. Lecture 7 建 nodes；Lecture 8 建 edges 并 search。
> 3. 使用 connection radius $r$ 决定 candidate neighbors。
> 4. Neighbor condition：
>
> $$
> d_{\mathcal C}(q_i,q_j)\le r
> $$
>
> 5. k-d Tree 可以加速 neighbor search。
> 6. Steering = 在两个 configurations 之间构造 local motion。
> 7. Roadmap edge 代表 robot motion。
> 8. 对 holonomic systems，常用 C-space straight-line interpolation。
> 9. Non-holonomic systems（如 MuSHR）需要更受约束的 steering。
> 10. Valid endpoints 不保证 edge collision-free。
> 11. 必须 collision check intermediate configurations。
> 12. 任一 intermediate configuration collision，则整条 edge invalid。
> 13. Final roadmap：
>
> $$
> G=(V,E)
> $$
>
> 14. Start / goal 也通过 neighbor + steering + collision checking 接入 roadmap。
> 15. Edge weight 使用：
>
> $$
> d_{\mathcal C}(q_i,q_j)
> $$
>
> 16. BFS 不适合 unequal edge weights。
> 17. Dijkstra 适用于 non-negatively weighted graphs。
> 18. Dijkstra 核心：
>     - distTo[]
>     - edgeTo[]
>     - min-heap Priority Queue
> 19. Relaxation：
>
> $$
> distTo[u]+w(u,v)<distTo[v]
> $$
>
> 20. Node 被 PQ pop 并 processed 后，distance finalized。
> 21. Runtime：
>
> $$
> O((V+E)\log V)
> $$

---

# Review Questions

### Q1. How do we decide PRM neighbors?

$$
d_{\mathcal C}(q_i,q_j)\le r
$$

### Q2. What data structure can speed up neighbor lookup?

**k-d Tree**

### Q3. What is steering?

在两个 configurations 之间构造 local robot motion。

### Q4. What does a roadmap edge represent?

一段 robot motion。

### Q5. What is common steering for holonomic systems?

C-space straight-line interpolation。

### Q6. Why is MuSHR more complicated?

因为它是 non-holonomic car-like robot。

### Q7. Are collision-free endpoints enough?

No. Intermediate configurations may collide。

### Q8. How do we validate an edge?

Collision check intermediate / interpolated configurations。

### Q9. Why isn't BFS enough?

因为 roadmap edges 有不同 costs。

### Q10. What algorithm does Lecture 8 use?

**Dijkstra's Algorithm**

### Q11. What does distTo[v] store?

start 到 $v$ 的 current best-known distance。

### Q12. What does edgeTo[v] store?

$v$ 的 predecessor / backpointer。

### Q13. What is the PQ ordered by?

$$
distTo[v]
$$

### Q14. What is relaxation?

如果：

$$
distTo[u]+w(u,v)<distTo[v]
$$

就更新 $v$。

### Q15. When is a Dijkstra distance finalized?

当 node 被从 PQ 取出并 processed 时。

### Q16. What runtime does the lecture give?

$$
O((V+E)\log V)
$$

---

# One-Line Memory

> **Lecture 8 = 给 Lecture 7 采样出的 PRM nodes 用 connection radius 找 neighbors，通过 steering 构造 local motions，再 collision-check intermediate states 得到 valid edges；最后把 roadmap 当成 weighted graph，用 Dijkstra 按 C-space edge length 找 shortest motion plan。**

---

# Connections

- [[Motion Planning]]
- [[Configuration Space]]
- [[PRM]]
- [[Roadmap]]
- [[Steering]]
- [[Collision Checking]]
- [[Graph Search]]
- [[BFS]]
- [[Dijkstra]]
- [[k-d Tree]]
- [[Holonomic System]]
- [[Non-Holonomic System]]
- [[MuSHR]]
- [[Lecture 07 - Roadmap Generation]]
