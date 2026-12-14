---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 9
topic: Lazy Motion Planning
tags:
  - robotics
  - motion-planning
  - lazy-prm
  - lazysp
  - PRM
  - collision-checking
  - dijkstra
  - incremental-densification
  - anytime-planning
status: reviewing
---

# Lecture 09 - Lazy Motion Planning

## 1. Big Picture

Lecture 7 和 Lecture 8 已经完成了标准 PRM 的完整流程：

```text
CREATE
→
SEARCH
```

其中：

- CREATE：sample configurations、collision-check nodes、connect neighbors、steer edges、collision-check edges
- SEARCH：run Dijkstra，从 start 到 goal 找 shortest path

Lecture 9 的核心问题是：

> **既然 collision checking 很贵，为什么要把所有 edge 都提前检查？**

这节课的核心思想：

$$
\boxed{
\text{Do more search if it lets us do fewer collision checks}
}
$$

这就是：

[[Lazy Motion Planning]]

---

# 2. Standard PRM Recap

标准 PRM：

```text
1. Sample configurations
2. Validate / collision-check nodes
3. Connect nearby configurations
4. Collision-check every candidate edge
5. Build fully validated roadmap
6. Run Dijkstra
7. Return shortest collision-free path
```

问题：

> 很多提前检查过的 edges 最终根本不会出现在 shortest path 上。

---

# Part I - Why Be Lazy?

## 3. PRM 的 Runtime Bottleneck

Slides 明确指出：

> **Collision checking dominates runtime.**

尤其是：

> **edge collision checking**

---

## 4. 为什么单个 Collision Check 很贵？

对于 configuration：

$$
q
$$

需要根据 robot 在 $q$ 下的 shape，做：

> robot model 和 map model 之间的 mesh-to-mesh collision checking。

也就是：

```text
Robot Mesh
vs
Environment Mesh
```

Slides 直接指出：

> mesh-to-mesh collision checking algorithms are really slow。

---

## 5. 为什么 Edge Collision Checking 更贵？

Roadmap edge 代表一段 robot motion。

所以检查一条 edge 不能只检查 endpoints，而要检查很多：

> interpolated configurations。

例如：

```text
q1
 ↓
q(0.1)
 ↓
q(0.2)
 ↓
...
 ↓
q2
```

因此：

$$
\boxed{
\text{1 edge check}
=
\text{many configuration collision checks}
}
$$

而且 slides 提醒：

> graphs 通常 edges 比 nodes 多很多。

所以 edge checks 很容易成为 planning runtime 的大头。

---

# Part II - The Lazy Philosophy

## 6. Lazy Motion Planning 的 3 个核心观点

Lecture 9 给出：

1. Edge collision checks dominate runtime.
2. Search, by contrast, is cheap.
3. Prefer more search if it means fewer edge checks.

所以：

$$
\boxed{
\text{More Search}
\leftrightarrow
\text{Fewer Collision Checks}
}
$$

关键是：

> collision check 的 cost 通常远大于 graph search。

---

# Part III - Lazy PRM

## 7. LazyPRM 和普通 PRM 的区别

第一种 lazy method：

$$
\boxed{\text{Lazy PRM}}
$$

最大区别：

> **Steering 时不提前 collision-check edges。**

---

## 8. LazyPRM 的 CREATE 阶段

仍然：

- sample configurations
- collision-check nodes
- connect nearby nodes

但是：

> 不 collision-check candidate edges。

因此 roadmap 中可能包含：

- valid edges
- colliding edges
- unchecked edges

---

## 9. Search 阶段才检查 Edge

Lecture 9 说明：

> Dijkstra 在 search 时，当它 query / encounter edge 时，才做 collision checking。

如果 edge collision：

> treat it like it doesn't exist。

也可以理解成：

$$
w(e)=\infty
$$

---

## 10. Standard PRM vs LazyPRM

普通 PRM：

```text
CREATE:
check all edges

SEARCH:
just search
```

LazyPRM：

```text
CREATE:
do not check edges

SEARCH:
check edges when encountered
```

所以 LazyPRM 的核心：

> **defer collision checking until necessary。**

---

## 11. LazyPRM 的 Benefit

普通 PRM：

> check every edge in graph。

LazyPRM：

> only check edges encountered during search。

所以：

$$
\text{LazyPRM edge checks}
<
\text{PRM edge checks}
$$

---

## 12. LazyPRM 的 Trade-Off

代价：

> Dijkstra 现在会遇到更多尚未过滤的 edges。

Dijkstra runtime：

$$
O((V+E)\log V)
$$

因为 $E$ 更大，search 会更慢一点。

但 Lecture 9 的核心结论：

> **This is worth it.**

因为 collision checking 的 savings 往往更大。

---

# Part IV - Why LazyPRM Is Still Not Lazy Enough

## 13. LazyPRM 仍然会 Waste Checks

LazyPRM 在 Dijkstra 中会检查 processed node 的 outgoing edges。

但很多这些 edges：

> 最终根本不在 shortest path 上。

所以：

```text
edge encountered by search
≠
edge belongs to final path
```

还能更 lazy。

---

## 14. 更进一步的问题

> 能不能只检查那些“可能在 shortest path 上”的 edges？

答案：

$$
\boxed{\text{LazySP}}
$$

---

# Part V - LazySP

## 15. LazySP 是什么？

LazySP = **Lazy Shortest Path**

目标：

> restrict edge collision checks to edges that could be on the shortest path.

基本策略：

```text
1. 先找 candidate shortest path
2. 只检查这条 path 上的 edges
3. 遇到 invalid edge 就删掉
4. 再 search
```

---

# Part VI - LazySP Loop

## 16. Step 1: Optimistic Search

先运行 Dijkstra：

> optimisticly assuming every unchecked edge is collision-free。

即：

```text
unchecked edge
→ temporarily assume valid
```

得到当前：

> candidate shortest path。

---

## 17. Step 2: Evaluate Candidate Path

只检查：

> 当前 shortest path 上的 edges。

Slides 的例子使用：

$$
\boxed{\text{Forward Selector}}
$$

也就是：

> 从 start 朝 goal 顺序检查。

---

## 18. Edge Selector

Lecture 9 说明：

> 可以有不同 edge selectors。

它们决定：

> shortest path 上的 edges 按什么顺序被 collision-check。

这节 slides 重点使用：

> Forward Selector。

---

## 19. Step 3: Hit a Collision

如果某条 edge collision：

1. delete that edge from graph
2. immediately return to Step 1
3. rerun Dijkstra
4. 不继续检查旧 path 后面的 edges

为什么？

> 这条 candidate path 已经 invalid 了，继续检查剩余 edges 没有意义。

---

## 20. Step 4: All Clear

如果 candidate shortest path 上：

> every edge collision-free

那么：

$$
\boxed{\text{return path}}
$$

---

## 21. LazySP 完整循环

```text
while True:

    1. Run Dijkstra
       assuming unchecked edges are valid

    2. Get candidate shortest path

    3. Check path edges
       using edge selector

    4. If an edge collides:
           delete it
           restart search immediately

    5. If all edges are valid:
           return path
```

---

# Part VII - Multiple Dijkstra Calls

## 22. LazySP 为什么会反复 Search？

每当发现 invalid edge：

```text
candidate path invalid
      ↓
remove edge
      ↓
run Dijkstra again
      ↓
new candidate path
```

可能：

```text
Search 1 → collision
Search 2 → collision
Search 3 → valid
```

---

## 23. Search Runtime

单次 Dijkstra：

$$
O((V+E)\log V)
$$

如果运行：

$$
K
$$

次，则大致：

$$
\boxed{
K\cdot O((V+E)\log V)
}
$$

所以 LazySP 的 search workload 更多。

---

## 24. 为什么仍然值得？

Lecture 9 的观点：

> collision checking 比 graph search 贵得多。

因此：

```text
More Dijkstra
+
Much fewer collision checks
```

通常仍然更快。

---

# Part VIII - Remember Checked Edge Results

## 25. 不要重复 Collision-Check 同一条 Edge

同一 edge 可能出现在多个 candidate paths。

因此 LazySP 必须缓存：

```text
UNKNOWN
VALID
INVALID
```

一旦 edge 已检查：

> never collision-check the same edge twice。

---

# Part IX - PRM vs LazyPRM vs LazySP

## 26. 三者最核心的区别

### PRM

> Check all edges upfront.

### LazyPRM

> Check edges encountered during search.

### LazySP

> Check only edges on candidate shortest paths.

---

## 27. Collision Checks vs Search

可以记成：

```text
PRM
More collision checks
Less search

LazyPRM
Fewer collision checks
More search

LazySP
Fewest collision checks
Most search
```

因此：

$$
\boxed{
\text{More Laziness}
=
\text{Less Collision Checking}
+
\text{More Search}
}
$$

---

## 28. Comparison Table

| Method | Edge Checks | Search |
| --- | --- | --- |
| PRM | all upfront | least |
| LazyPRM | encountered edges | more |
| LazySP | candidate-path edges only | most |

Slides 的核心判断：

> 因为 collision checking 比 search 贵很多，所以这个 trade-off 通常值得。

---

# Part X - Why Fast Planning Matters

## 29. Fast Planning 的意义

Lecture 9 提到：

> safety-critical systems must be responsive。

例如 autonomous driving：

> environment 在不断变化，planner 必须及时产生可执行 plan。

如果 planning latency 太大：

```text
world changes
   ↓
planner still computing
   ↓
path may become stale
```

所以 fast planning 是实际 robotics 的系统要求。

---

# Part XI - Post-Processing Planned Paths

## 30. Sampling-Based Path 可能比较 Jerky

Slides 说明：

> sampling-based planner 抽出的 path 有时比较 jerky。

原因是：

> path 沿 sampled roadmap vertices 前进。

所以可以做 post-processing。

---

## 31. Shortcutting

[[Shortcutting]] 的做法：

> 沿 path 随机选择两个 waypoints，尝试直接连接它们，跳过中间 vertices。

例如原 path：

```text
A → B → C → D → E
```

如果：

```text
A → D
```

可以安全直连，

则 path 可变成：

```text
A → D → E
```

目标：

- shorter
- smoother
- less jerky

---

# Part XII - Incremental Densification

## 32. Sampling-Based Planning 的 “Secret Third Step”

除了：

```text
CREATE
→
SEARCH
```

Lecture 9 加入：

$$
\boxed{\text{INCREMENTAL DENSIFICATION}}
$$

---

## 33. Incremental Densification 是什么？

如果当前 plan 不够好：

- add more nodes
- add more neighbors

让 roadmap 更 dense。

然后重新 search。

---

## 34. Sparse vs Dense Roadmap

Slides 的例子显示：

### Sparse Roadmap

- 20 vertices
- 40 edges
- cost ≈ 15.29

### Dense Roadmap

- 80 vertices
- 663 edges
- cost ≈ 11.86

说明：

> roadmap 更 dense 后，可能找到更好的 / 更短的 path。

---

## 35. Big Idea

Slides 的总结：

> keep densifying the solution until you're happy with it.

也就是：

```text
Create
→ Search
→ Not good enough?
→ Add nodes / neighbors
→ Search again
→ Better plan
```

---

# Part XIII - Anytime Planner

## 36. 什么是 Anytime Planner？

Incremental densification 带来：

[[Anytime Algorithm]]

Slides 的定义直觉：

> algorithm 运行越久，plan 越好。

所以：

$$
\boxed{
\text{More Time}
\Rightarrow
\text{Potentially Better Plan}
}
$$

---

## 37. 为什么 Anytime Algorithms 有用？

Slides 说明：

> 对 safety-critical systems 很有用。

因为可以：

> 在 fixed time budget 内返回当前 best solution。

如果还允许更多时间：

> 继续改善。

---

## 38. Adaptive Time Budget

Lecture 9 举例：

> robot moving slowly 时，可以允许更长 planning time。

所以 planning budget 可以根据系统状态调整：

```text
fast motion
→ need quick response

slow motion
→ can spend more time improving plan
```

---

# Part XIV - ML Planning: The Next Frontier?

## 39. 最后的讨论

Lecture 9 最后讨论：

> ML Planning: The Next Frontier?

Slides 的观点：

- ML 很擅长 scaling
- 但 explicit safety guarantees 较难
- traditional planning 可能会长期存在并与 ML-based approaches 共存

> [!note]
> Slides 明确说明这部分是 lecturer 的个人观点，并指出很多人可能不同意。

---

# Part XV - Lecture 7 → 8 → 9

## 40. Lecture 7

[[Lecture 07 - Roadmap Generation]]

重点：

> Nodes

包括：

- PRM
- Halton Sampling
- node collision checking

---

## 41. Lecture 8

[[Lecture 08 - Steering and Graph Search]]

重点：

> Edges + Search

包括：

- connection radius
- steering
- edge collision checking
- Dijkstra

---

## 42. Lecture 9

重点：

> **Avoid unnecessary collision checks to make planning faster.**

包括：

- LazyPRM
- LazySP
- more search / fewer edge checks
- shortcutting
- incremental densification
- anytime planning

---

# Part XVI - Full Motion Planning Story

## 43. 完整 Pipeline

```text
Configuration Space
        ↓
Sample Nodes
        ↓
Validate Nodes
        ↓
Connect Neighbors
        ↓
Steer Edges
        ↓
Roadmap
        ↓
Lazy Collision Evaluation
        ↓
Graph Search
        ↓
Candidate Path
        ↓
Validate Necessary Edges
        ↓
Shortest Valid Path
        ↓
Shortcut / Post-Process
        ↓
Optional Densification
        ↓
Better Motion Plan
```

---

# Part XVII - 最容易混淆的概念

## 44. Lazy ≠ Skip Safety

Lazy Motion Planning 不是：

> 不检查 collision。

而是：

> **只在必要的时候检查 collision。**

最终返回 path：

> 必须全部 validated collision-free。

---

## 45. LazyPRM ≠ LazySP

### LazyPRM

Dijkstra encounter edge 时检查。

### LazySP

只检查 candidate shortest path 上的 edges。

---

## 46. LazySP ≠ One Dijkstra Run

LazySP 可能：

> 反复运行 Dijkstra。

所以它是：

```text
fewer collision checks
+
more graph search
```

---

## 47. Shortcutting ≠ Densification

### Shortcutting

改善：

> 已有 path。

### Incremental Densification

改善：

> roadmap representation。

---

# Part XVIII - Exam Focus

## 48. Lazy Philosophy

一定记：

```text
1. Edge collision checks dominate runtime.
2. Search is cheap.
3. Prefer more search if it reduces edge checks.
```

---

## 49. LazyPRM

普通 PRM：

> edge checks during CREATE。

LazyPRM：

> defer edge checks to SEARCH。

---

## 50. Invalid Edge Handling

发现 collision edge：

$$
\boxed{
\text{remove edge}
}
$$

或：

$$
\boxed{
w(e)=\infty
}
$$

---

## 51. LazySP Loop

```text
1. Search optimistically
2. Evaluate candidate shortest path
3. Collision?
   → remove edge
   → rerun Dijkstra
4. All clear?
   → return path
```

---

## 52. LazySP Cache

同一 edge：

> 不应该 collision-check 两次。

---

## 53. Search Trade-Off

单次 Dijkstra：

$$
O((V+E)\log V)
$$

LazySP 跑 $K$ 次：

$$
K\cdot O((V+E)\log V)
$$

但是：

> edge-check savings 通常 outweigh extra search cost。

---

# Key Takeaways

> [!summary]
> 1. Lecture 9 主题是 **Lazy Motion Planning**。
> 2. 标准 PRM 在 search 前检查大量 roadmap edges。
> 3. Edge collision checking 是主要 runtime bottleneck。
> 4. Edge check 比 node check 更贵，因为一条 edge 要检查多个 intermediate configurations。
> 5. Lazy philosophy：
>    - edge checks expensive
>    - search cheap
>    - prefer more search for fewer edge checks
> 6. LazyPRM 在 CREATE 时不 collision-check edges。
> 7. LazyPRM 在 search encounter edge 时才检查。
> 8. Colliding edge 被视为不存在或 infinite weight。
> 9. LazyPRM 比普通 PRM edge checks 少，但 search 更多。
> 10. LazySP 更进一步，只检查 candidate shortest paths 上的 edges。
> 11. LazySP：
>     - optimistic search
>     - evaluate current shortest path
>     - collision → remove edge → rerun Dijkstra
>     - all clear → return path
> 12. LazySP 必须 cache edge-check results。
> 13. LazySP 可能多次运行 Dijkstra。
> 14. PRM → LazyPRM → LazySP：
>     - collision checks 越来越少
>     - graph search 越来越多
> 15. Slides 的结论是通常值得，因为 collision checking 比 search 贵得多。
> 16. Shortcutting 用于 post-process jerky sampled paths。
> 17. Incremental Densification 通过增加 nodes / neighbors 改善 solution quality。
> 18. Incremental densification 可以形成 Anytime Planner。
> 19. Anytime algorithm 运行越久，通常能给出更好的 plan。
> 20. Slides 最后讨论 ML planning，但明确表示相关观点属于 lecturer opinion。

---

# Review Questions

### Q1. Why is standard PRM expensive?

因为它在 search 前 collision-check 大量 edges。

### Q2. Why is edge checking expensive?

因为 edge 代表 motion，需要检查很多 interpolated configurations。

### Q3. What are the three Lazy Motion Planning principles?

1. Edge checks dominate runtime.
2. Search is cheap.
3. Prefer more search if it reduces edge checks.

### Q4. How is LazyPRM different from PRM?

LazyPRM 不在 CREATE 时检查 edges，而在 search 时按需检查。

### Q5. What happens if LazyPRM encounters a colliding edge?

把 edge 当成不存在或 infinite weight。

### Q6. Why is LazyPRM still wasteful?

因为它会检查一些最终不在 shortest path 上的 outgoing edges。

### Q7. What does LazySP check?

只检查 candidate shortest paths 上的 edges。

### Q8. What is LazySP's first step?

Optimistically run shortest-path search assuming unchecked edges are valid.

### Q9. What happens when LazySP finds a collision?

删除该 edge，并立即 rerun Dijkstra。

### Q10. When does LazySP return?

当 current candidate shortest path 上所有 edges 都 verified collision-free。

### Q11. Why cache edge results?

避免重复 expensive collision checks。

### Q12. What is Shortcutting?

随机选 path 上两个 waypoints，尝试直接连接并跳过中间 vertices。

### Q13. What is Incremental Densification?

增加 roadmap nodes 和 neighbors，不断改善 solution。

### Q14. What is an Anytime Planner?

运行时间越长，能够持续改善 solution 的 planner。

---

# One-Line Memory

> **Lecture 9 = collision checking 比 graph search 贵得多，所以不要提前检查所有 edges：LazyPRM 把 edge checks 推迟到 search，LazySP 更进一步只检查 candidate shortest paths；用更多 search 换更少 collision checks，再通过 shortcutting 和 incremental densification 改善最终 motion plan。**

---

# Connections

- [[Motion Planning]]
- [[PRM]]
- [[Lazy PRM]]
- [[LazySP]]
- [[Collision Checking]]
- [[Dijkstra]]
- [[Graph Search]]
- [[Shortcutting]]
- [[Incremental Densification]]
- [[Anytime Algorithm]]
- [[Configuration Space]]
- [[Lecture 07 - Roadmap Generation]]
- [[Lecture 08 - Steering and Graph Search]]
