---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 7
topic: Roadmap Generation
tags:
  - robotics
  - motion-planning
  - roadmap
  - PRM
  - sampling-based-planning
  - halton-sampling
  - configuration-space
  - collision-checking
status: reviewing
---

# Lecture 07 - Roadmap Generation

## 1. Big Picture

Lecture 6 已经建立了 Motion Planning 的基本问题：

> 在 [[Configuration Space]] 中，从 start configuration 出发，找到一条到达 goal、优化某种 cost、并且 collision-free 的 path。

Lecture 7 开始回答更具体的问题：

> **我们怎么在 continuous、可能 high-dimensional 的 C-space 中构造一张可以搜索的 roadmap / graph？**

这节课的核心答案是：

$$
\boxed{\text{Sampling-Based Motion Planning}}
$$

课程重点介绍：

$$
\boxed{\text{PRM = Probabilistic Roadmap}}
$$

Roadmap 本质上就是：

> **为了 Motion Planning 构建的一张 graph。**

整节课可以先记成：

```text
Continuous / High-Dimensional C-Space
                ↓
      Exact planning is hard
                ↓
      Sample configurations
                ↓
   Reject invalid configurations
                ↓
       Keep valid nodes
                ↓
 Connect nearby nodes with edges
                ↓
           Roadmap / Graph
                ↓
        Search for a path
```

---

# Part I - Review: Motion Planning

## 2. Motion Planner 输出什么？

Lecture 7 先复习：

Motion Planner 产生：

$$
p
$$

也就是：

> robot Configuration Space 中的一条 motion plan / path。

路径必须：

1. optimize some objective / utility
2. collision-free

---

## 3. 课程使用的 Objective：C-Space Distance

路径：

$$
p
$$

由：

$$
q_0,q_1,\dots,q_n
$$

组成。

课程的 optimization objective：

$$
\boxed{
\min_{p\in\mathcal C}
\sum_{(q_i,q_{i+1})\in p}
d_{\mathcal C}(q_i,q_{i+1})
}
$$

约束：

$$
q_0=q_s
$$

并且：

$$
q_n\in Q_g
$$

其中：

- $q_s$：start configuration
- $Q_g$：goal configuration set
- $d_{\mathcal C}$：C-space 中的 distance metric

> [!note]
> Slides 特别提醒：这里假设已经定义了某种 C-space distance metric。

---

# Part II - Curse of Dimensionality

## 4. Analytical Solutions

对于比较简单的 motion planning problem，例如：

- 2D
- convex obstacles

slides 说明：

> 有时可以得到 analytical / closed-form solution。

但是：

> 这种 approach 在 higher dimensions 中会失效。

---

## 5. The Curse of Dimensionality

Lecture 7 强调两个特别困难的问题：

### Computing configuration-space obstacles

**HARD**

### Planning in continuous high-dimensional space

**HARD**

所以我们面临：

```text
1. C-space obstacles 很难完整求出来
2. Continuous high-dimensional C-space 很难直接搜索
```

---

## 6. Most Robot C-Spaces Are High-Dimensional

简单 planar robot：

$$
\mathcal C=\mathbb R^2
$$

还比较容易。

但 [[MuSHR]]：

$$
q=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

已经需要更多 configuration dimensions。

Robot 的 DOFs 越多：

> C-space dimension 越高。

因此现实中的 C-space 往往：

- continuous
- high-dimensional
- difficult to represent exactly
- difficult to search exactly

---

## 7. 我们怎么应对？

Lecture 7 的答案：

> **We give up on an analytical solution!**

这里不是放弃 planning，而是：

> 不再要求完整 continuous C-space 的 exact analytical solution。

取而代之：

> **sampling paths / configurations inside the C-space is more tractable。**

于是进入：

$$
\boxed{\text{Sampling-Based Motion Planning}}
$$

---

# Part III - Sampling-Based Motion Planning

## 8. 两个 Hard Problems，对应两个解决思路

### Problem 1

完整计算：

> configuration-space obstacles

很难。

### Solution

> **Use a collision checker instead.**

也就是：

不要先完整构造：

$$
\mathcal C_{obs}
$$

而是给一个具体 configuration：

$$
q
$$

直接检查：

> 这个 $q$ 会不会 collision？

---

### Problem 2

Planning in continuous high-dimensional space 很难。

### Solution

> **Construct a discrete graph approximation of the continuous space.**

也就是：

```text
continuous C-space
      ↓ sample
finite configurations
      ↓ connect
discrete graph
```

---

## 9. 核心思想

Sampling-Based Motion Planning 可以记成：

$$
\boxed{
\text{Sample the space instead of representing all of it}
}
$$

我们不用保存所有 possible configurations，

而是选择有限数量：

$$
q_1,q_2,\dots,q_N
$$

来 approximate：

$$
\mathcal C_{free}
$$

---

# Part IV - PRM

## 10. Probabilistic Roadmap

Lecture 7 重点介绍：

$$
\boxed{\text{PRM}}
$$

全称：

**Probabilistic Roadmap**

---

## 11. Roadmap 是什么？

Slides 直接说明：

> **A Roadmap is just a graph we build for motion planning.**

因此：

```text
Roadmap
=
Graph for Motion Planning
```

其中：

- vertices / nodes = sampled configurations
- edges = simple movements between configurations

---

## 12. PRM 的两个阶段

PRM 被分成：

```text
CREATE
   ↓
SEARCH
```

### CREATE

创建 roadmap graph。

### SEARCH

在 roadmap 中寻找：

> start → goal

的 path。

Lecture 7 主要关注：

$$
\boxed{\text{CREATE}}
$$

也就是：

> Roadmap Generation。

---

# Part V - Creating a Roadmap

## 13. Roadmap Generation 的两步

Slides 给出：

### Step 1

> Sample collision-free configurations as vertices.

### Step 2

> Connect "close-by" vertices with simple movements as edges ("steering").

所以：

```text
Sample Nodes
     ↓
Connect Nearby Nodes
     ↓
Roadmap
```

---

## 14. Node 的含义

每一个 roadmap node：

$$
q_i
$$

都是：

> C-space 中的一个 robot configuration。

对于 MuSHR：

$$
q_i=
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix}
$$

所以 roadmap node 不是单纯的 workspace pixel，

而是：

> **一个 possible robot state。**

---

## 15. Edge 的含义

如果两个 configurations：

$$
q_i,\ q_j
$$

足够 close-by，

PRM 会尝试用：

> simple movement / steering

连接它们。

因此 edge 表示：

> robot 从一个 sampled configuration 到另一个 sampled configuration 的局部 motion connection。

> [!note]
> Lecture 7 这里只给出 “connect close-by vertices with simple movements as edges” 的原则；更详细的 search / steering 方法没有在这节展开。

---

# Part VI - How Do We Sample Nodes Well?

## 16. Sampling 的目标

理想 sampling strategy 应该：

- coverage 好
- 能 explore 整个 space
- 不要大量 samples 聚在同一小区域
- 不要轻易错过 narrow corridors / hard-to-reach regions

Lecture 7 比较：

1. Lattice Sampling
2. Uniform Random Sampling
3. Halton Sampling

---

# Part VII - Strategy 1: Lattice Sampling

## 17. Lattice Sampling

核心 idea：

> create a grid, and connect neighboring points.

例如：

- 4-connected
- 8-connected

2D 中：

```text
o---o---o---o
|   |   |   |
o---o---o---o
|   |   |   |
o---o---o---o
```

---

## 18. Lattice Sampling 的优点

优点：

> coverage 很规则。

因为 sample points 按 grid 排列：

- spacing predictable
- coverage fairly uniform

---

## 19. Lattice Sampling 的问题

Lecture 7 指出：

> “Marching” in this way can miss narrow corridors.

如果 narrow passage 刚好落在 lattice nodes 之间：

```text
grid point    narrow corridor    grid point
    o               |                o
```

可能：

> 没有任何 sampled node 进入 corridor。

因此：

> 我们需要 randomness / irregularity 来 explore whole space。

---

# Part VIII - Strategy 2: Uniform Random Sampling

## 20. Uniform Random Sampling

核心 idea：

> sample uniformly between each dimension's lower / upper bounds。

例如：

$$
q=
\begin{bmatrix}
x\\
y
\end{bmatrix}
$$

分别在：

- x bounds
- y bounds

中 uniform sampling。

---

## 21. Random Sampling 的优点

相比 rigid lattice：

> random samples 更容易探索 irregular regions。

它不会被固定 grid 结构完全限制。

---

## 22. Uniform Random Sampling 的问题

Slides 指出：

> Coverage of the space is not good: samples can cluster together.

例如：

```text
•••••
 •••

                 •

        •
```

random sampling 可能产生：

- dense clusters
- large empty regions

所以 coverage 不稳定。

---

# Part IX - What Do We Want?

## 23. 理想 Sampling

Lecture 7 总结：

> Ideally: combine the coverage of lattice sampling with the exploration of uniform random sampling.

即：

### 想保留 Lattice

- good coverage

### 又想保留 Random

- exploration
- irregularity / jitter

课程的答案：

$$
\boxed{\text{Halton Sampling}}
$$

---

# Part X - Halton Sampling

## 24. Halton Sampling 的核心

Slides 描述：

> Halton sequence uniformly densifies the space.

也就是：

> samples 增加时，空间会被越来越均匀地填充。

---

## 25. Halton 其实不是 Random

Lecture 7 特别强调：

> **Halton sampling actually is not random!**

它只是：

> looks random。

所以 Halton 和 Uniform Random Sampling 是不同的。

---

## 26. 为什么 Halton 适合 Roadmap？

Slides 的总结：

> It provides good coverage of the space, while being “jittery” enough to explore hard-to-reach regions.

所以它想同时获得：

```text
Lattice:
good coverage

+

Random:
exploration / jitter
```

---

## 27. Random vs Halton

### Uniform Random

容易出现：

```text
clusters
+
empty regions
```

### Halton

希望得到：

```text
more even coverage
+
irregular-looking distribution
```

所以在相同 sample budget 下：

> Halton 的目标是让 samples 更均匀地覆盖 domain。

---

# Part XI - How to Halton Sample

## 28. MuSHR Configuration

Lecture 7 使用 MuSHR 举例：

$$
q_i=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

分别代表：

- x-coordinate
- y-coordinate
- heading

---

## 29. 每一个 Coordinate 单独采样

Slides 明确：

> **We sample each coordinate of the configuration separately.**

所以：

```text
x     → one Halton sequence
y     → another Halton sequence
theta → another Halton sequence
```

然后组合成：

$$
q_i
$$

---

## 30. 每个 Coordinate 有自己的 Base

每一个 coordinate 有自己的：

> Halton base

对于 MuSHR：

$$
b_x,\ b_y,\ b_\theta
$$

于是：

```text
x sequence     → base b_x
y sequence     → base b_y
theta sequence → base b_theta
```

---

## 31. Bases 必须 Co-Prime

Lecture 7 特别提醒：

> Every unique Halton Sequence has a corresponding base.

并且：

> **Our bases need to be co-prime.**

所以：

$$
b_x,\ b_y,\ b_\theta
$$

不能随便选成有共同因子的 bases。

---

## 32. 第 i 个 Configuration

Slides 说：

> To sample the i-th configuration, sample the i-th number from the Halton Sequence defined by each coordinate's base.

数学上：

$$
\boxed{
x=H(i,b_x)
}
$$

$$
\boxed{
y=H(i,b_y)
}
$$

$$
\boxed{
\theta=H(i,b_\theta)
}
$$

然后：

$$
\boxed{
q_i=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
}
$$

---

## 33. Halton Numbers 在 [0,1]

Lecture 7 随后提醒：

> Halton Numbers are on $[0,1]$.

但实际 robot C-space dimensions 有自己的：

- lower limits
- upper limits

因此：

> Halton values 需要 rescale 到每个 dimension 的 extents。

---

## 34. Slides 对具体 Halton 实现讲到哪里？

Lecture 7 的 abstraction：

```text
coordinate
→ choose base
→ get i-th Halton number
→ rescale to coordinate limits
```

Slides 明确说：

> 在 Lab 中会进一步学习如何具体生成给定 base 的第 i 个 Halton number。

所以这节课最重要的是理解：

> **为什么使用 Halton，以及多个 Halton coordinates 如何组成一个 robot configuration。**

---

# Part XII - Configuration Validation

## 35. Sampled Node 不一定 Valid

即使已经 sample 出：

$$
q_i
$$

也不代表它一定能进入 roadmap。

Slides 明确：

> Not all configurations (nodes) you sample to include in a Roadmap may be valid!

所以：

$$
\boxed{
\text{Sampled}
\neq
\text{Valid}
}
$$

---

## 36. 两类 Invalid Configuration

Lecture 7 给出两个主要 danger：

### Danger 1

> Outside the extents / limits of the C-space

### Danger 2

> In collision with the environment

---

# Part XIII - Danger 1: C-Space Extents

## 37. 什么是 C-Space Extents？

每一个 DOF / configuration dimension 都可能有：

> hard upper and lower limits。

Slides 举例：

> joint limits on a multi-link robot。

---

## 38. Extent Checking

对于：

$$
q=
(q_1,q_2,\dots,q_n)
$$

检查：

```text
lower_i <= q_i <= upper_i
```

Lecture 7 对这个问题的评价：

> **Easy!**

因为通常：

> simple if statements 就可以处理。

---

# Part XIV - Danger 2: Collisions

## 39. Within Bounds 仍可能 Collision

一个 configuration 即使完全满足 coordinate limits，

也可能：

> 让 robot 和 environment obstacle 相撞。

所以：

```text
within limits
≠
collision-free
```

---

## 40. PRM 的 Validation Rule

Lecture 7 总结：

building roadmap 时要 reject：

### 1.

outside C-space extents 的 configurations

### 2.

in collision with environment 的 configurations

所以最终加入 vertices 的必须是：

> valid collision-free configurations。

---

# Part XV - Collision Checking

## 41. 为什么不先完整计算 Collision Space？

因为：

> Computing configuration-space obstacles is hard.

Sampling-based planning 的策略：

> 不需要先把整个 $\mathcal C_{obs}$ 精确画出来。

只对具体 configuration：

$$
q
$$

问：

> “这个 $q$ 会不会和 environment collision？”

这就是：

[[Collision Checking]]

---

## 42. Collision Checker 的 Inputs

Lecture 7 使用：

- configuration：

$$
q
$$

- obstacle map：

$$
m
$$

来判断：

> robot under configuration $q$ 是否会碰撞 map $m$ 中的 obstacles。

---

## 43. CS6983 中 Map 是已知的

Slides 提醒：

> In CS6983 the map $m$ is given to you.

也就是说：

> planning 时 environment map 已经知道。

Slides 也说：

> 有些现实任务 map 不知道，这时可能需要 [[SLAM]]。

但这节课不展开 SLAM。

---

## 44. 如何做 Collision Checking？

Lecture 7 的做法：

> 已经有 robot 和 world 的 3D models，因此直接使用它们。

给定 configuration：

$$
q
$$

先确定：

> robot under $q$ 的 geometry / pose。

然后做：

**mesh-to-mesh collision checking**

也就是：

```text
Robot Mesh
vs
World / Obstacle Mesh
```

检查两者是否相交。

Slides 还指出：

> 这和 video games 中的 collision checking 有相似之处。

---

# Part XVI - Collision Checking Is the Bottleneck

## 45. Collision Checking 很 Expensive

Lecture 7 强调：

$$
\boxed{
\text{Collision checking is computationally expensive}
}
$$

因此它不是一个次要实现细节。

它会成为整个 motion planner 的重要 runtime bottleneck。

---

## 46. 为什么 PRM 特别受影响？

每个 sampled node：

$$
q_i
$$

想进入 roadmap，

都必须先进行 collision checking。

如果 sample 很多 nodes：

> 就要做很多 expensive checks。

---

## 47. 而这还没有算 Edges

Lecture 7 特别提醒：

> 这还只是 node validation，甚至还没有考虑 adding edges to the roadmap。

所以：

```text
Node checks
已经很贵

+

Edge-related checks
还会增加工作
```

因此 collision checking 很容易：

> dominate the runtime of PRM。

---

# Part XVII - Preview: Lazy Motion Planning

## 48. 一个新问题

既然 collision checking 很贵，

Lecture 7 最后提出：

> What if we could defer collision checking until it was absolutely necessary?

也就是：

> 能不能只在真的需要时才做 collision checking？

---

## 49. Lazy Motion Planning

Slides 说：

> This is the idea behind Lazy Motion Planning.

但同时明确：

> 后续课程才会详细讲。

所以 Lecture 7 这里只负责：

> **提出 motivation。**

> [!important]
> Lecture 7 的主要重点仍然是：
>
> **Roadmap Generation + Sampling + Validation + Collision Checking。**

---

# Part XVIII - Full Roadmap Generation Pipeline

## 50. 整节课可以写成一个 Pipeline

```text
INPUT:
Continuous Configuration Space C

        ↓

1. Choose sampling strategy
   - Lattice
   - Uniform Random
   - Halton

        ↓

2. Generate candidate q_i

        ↓

3. Check C-space extents
   reject if invalid

        ↓

4. Collision check q_i
   reject if in collision

        ↓

5. Add valid q_i as vertex

        ↓

6. Connect close-by vertices
   with simple movements / steering

        ↓

OUTPUT:
Roadmap Graph
```

之后才进入：

```text
SEARCH
```

阶段。

---

## 51. Halton-Based Version

Lecture 7 的 Halton roadmap sampling 可以概括成：

```text
For i = 1, 2, ..., N:

    x     = H(i, b_x)
    y     = H(i, b_y)
    theta = H(i, b_theta)

    rescale each value
    to the coordinate limits

    q_i = [x, y, theta]

    if q_i is outside limits:
        reject

    if q_i is in collision:
        reject

    otherwise:
        add q_i as a roadmap node
```

> [!note]
> Slides 没有在 Lecture 7 详细展开 $H(i,b)$ 的内部计算，而是把具体 Halton-number generation 留给 Lab。

---

# Part XIX - Sampling Strategies Comparison

## 52. 三种 Sampling 方法比较

| Strategy | Main Idea | Strength | Problem |
| --- | --- | --- | --- |
| Lattice | regular grid | regular coverage | may miss narrow corridors |
| Uniform Random | random within dimension bounds | exploration | samples may cluster |
| Halton | structured non-random sequence | coverage + jitter/exploration | still requires validation |

Lecture 7 的核心选择：

$$
\boxed{\text{Halton Sampling}}
$$

---

# Part XX - Lecture 6 → Lecture 7

## 53. Lecture 6 做了什么？

[[Lecture 06 - Introduction to Motion Planning]]

定义了：

- [[Configuration Space]]
- start configuration
- goal set
- collision space
- path cost

并提出：

> Motion Planning 往往会变成在 C-space 中 build + search graph。

---

## 54. Lecture 7 做了什么？

Lecture 7 回答：

> **这个 graph 怎么 build？**

答案：

```text
Sample configurations
→ validate configurations
→ connect configurations
→ create roadmap
```

所以：

```text
Lecture 6:
What is the planning problem?

Lecture 7:
How do we generate a roadmap approximation of that problem?
```

---

# Part XXI - 前七节课的知识链

## 55. 整体课程进度

```text
Lecture 1
Robot System Architecture
      ↓
Lecture 2
State Estimation / HMM
      ↓
Lecture 3
Motion Model
      ↓
Lecture 4
Sensor Model
      ↓
Lecture 5
Particle Filter
      ↓
Lecture 6
Motion Planning / C-Space
      ↓
Lecture 7
Roadmap Generation / PRM
```

---

## 56. 从 Perception 到 Roadmap

```text
Sensors
   ↓
State Estimation
   ↓
Particle Filter
   ↓
Single Start State
   ↓
Configuration Space
   ↓
Sampling
   ↓
Valid Configurations
   ↓
Roadmap Graph
   ↓
Search
   ↓
Motion Plan
```

---

# Part XXII - 最容易混淆的概念

## 57. Sampling ≠ Search

Sampling：

> create roadmap。

Search：

> 在 roadmap 上找 path。

PRM 的顺序：

```text
CREATE
→
SEARCH
```

---

## 58. Roadmap Node ≠ Arbitrary Workspace Point

Roadmap node：

$$
q_i
$$

代表：

> robot configuration。

不是单纯一个地图 pixel。

---

## 59. Sampled Node ≠ Valid Node

Sample 后仍需检查：

- C-space bounds
- collisions

只有 valid configuration 才加入 graph。

---

## 60. Halton ≠ Random

Slides 明确强调：

> Halton sampling is not random.

它只是：

> looks random。

---

## 61. Collision Space ≠ 必须完整显式构造

Lecture 6 引入 collision space。

Lecture 7 说明：

> 完整计算 C-space obstacles 很难。

所以 PRM 采用：

> sample + collision checker

的思路。

---

## 62. Collision Check 的输出简单，但计算不简单

逻辑输出可能只是：

```text
valid
or
collision
```

但实际 mesh-to-mesh checking：

> computationally expensive。

所以这是 motion planning 的 bottleneck。

---

# Part XXIII - Exam / Lab Focus

## 63. PRM Definition

$$
\boxed{
\text{PRM = Probabilistic Roadmap}
}
$$

Roadmap：

> graph built for motion planning。

---

## 64. Roadmap Creation Steps

```text
1. Sample collision-free configurations as vertices.
2. Connect close-by vertices with simple movements as edges.
```

---

## 65. Sampling Comparison

### Lattice

good coverage  
but may miss narrow corridors.

### Uniform Random

exploration  
but samples may cluster.

### Halton

good coverage  
+ sufficiently jittery exploration  
+ not actually random.

---

## 66. Halton Structure

MuSHR：

$$
q_i=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

各 coordinate 使用：

$$
b_x,\ b_y,\ b_\theta
$$

bases 要：

> co-prime。

第 $i$ 个 sample：

$$
x=H(i,b_x)
$$

$$
y=H(i,b_y)
$$

$$
\theta=H(i,b_\theta)
$$

然后根据 dimension extents rescale。

---

## 67. Validation Rule

Reject：

1. outside C-space limits
2. collision with environment

---

## 68. Collision Checking

输入：

$$
(q,m)
$$

使用：

> robot/world geometry models

进行：

> mesh-to-mesh collision checking。

问题：

$$
\boxed{
\text{expensive}
}
$$

因此：

> often dominates planner runtime。

---

# Key Takeaways

> [!summary]
> 1. Lecture 7 的主题是 **Roadmap Generation**。
> 2. Continuous high-dimensional C-space 很难直接 exact planning。
> 3. Sampling-based planning 用有限 samples approximate continuous space。
> 4. 完整构造 C-space obstacles 很难，所以使用 collision checker。
> 5. PRM = **Probabilistic Roadmap**。
> 6. Roadmap 就是 motion-planning graph。
> 7. Roadmap generation：
>    - sample collision-free configurations as vertices
>    - connect close-by vertices with simple movements as edges
> 8. Lattice sampling coverage 规则，但可能 miss narrow corridors。
> 9. Uniform random sampling 能 explore，但 samples 可能 cluster。
> 10. Halton Sampling 想结合 coverage 和 exploration。
> 11. Halton sampling **不是 random**，只是 looks random。
> 12. Halton sequence progressively densifies the space。
> 13. 每个 coordinate 使用自己的 Halton base。
> 14. 各 bases 要 co-prime。
> 15. Halton numbers 在 $[0,1]$，需要 rescale 到各 dimension limits。
> 16. Sampled configuration 不一定 valid。
> 17. 必须 reject：
>     - outside C-space extents
>     - collision configurations
> 18. Extent checking 很简单。
> 19. Collision checking 很 expensive。
> 20. 课程使用 robot/world 3D models 做 mesh-to-mesh collision checking。
> 21. Collision checking 会成为 PRM runtime bottleneck。
> 22. Lecture 最后用这个 bottleneck 引出未来的 Lazy Motion Planning。

---

# Review Questions

### Q1. What is a roadmap?

为了 Motion Planning 构建的一张 graph。

### Q2. What does PRM stand for?

**Probabilistic Roadmap**

### Q3. What are the two roadmap creation steps?

1. Sample collision-free configurations as vertices.
2. Connect close-by vertices with simple movements as edges.

### Q4. Why use sampling-based planning?

因为 continuous high-dimensional C-space 和 C-space obstacle computation 很难直接处理。

### Q5. What is wrong with lattice sampling?

可能错过 narrow corridors。

### Q6. What is wrong with uniform random sampling?

Samples 可能 cluster，coverage 不均匀。

### Q7. Why Halton sampling?

为了获得 good coverage，同时保持足够的 irregularity / exploration。

### Q8. Is Halton sampling random?

No. It only looks random.

### Q9. How is a MuSHR Halton configuration built?

$$
x=H(i,b_x),\quad
y=H(i,b_y),\quad
\theta=H(i,b_\theta)
$$

然后组合为：

$$
q_i=[x,y,\theta]^T
$$

### Q10. What property should the coordinate bases have?

**Co-prime**

### Q11. Why rescale Halton values?

因为 Halton numbers 在 $[0,1]$，但 robot C-space dimensions 有自己的 actual limits。

### Q12. What makes a sampled configuration invalid?

- outside C-space extents
- collision with environment

### Q13. Is extent checking hard?

No. 通常只是 coordinate bounds checks。

### Q14. Why is collision checking expensive?

因为需要判断 robot geometry 在 configuration $q$ 下是否与 environment geometry 相交，课程示例使用 mesh-to-mesh checking。

### Q15. Why is collision checking a bottleneck?

因为大量 sampled nodes 都需要 validation，而且后面还有 edge-related work。

### Q16. What future idea does Lecture 7 preview?

**Lazy Motion Planning**

即：

> defer collision checking until absolutely necessary.

---

# One-Line Memory

> **Lecture 7 = 因为 continuous high-dimensional C-space 太难直接规划，所以用 PRM 在 C-space 中采样 valid configurations 构成 graph；Halton Sampling 改善 coverage，而每个 sample 还必须经过 bounds 和 expensive collision checking，最终生成可供后续 search 的 roadmap。**

---

# Connections

- [[Motion Planning]]
- [[Configuration Space]]
- [[Roadmap]]
- [[Probabilistic Roadmap]]
- [[PRM]]
- [[Sampling-Based Motion Planning]]
- [[Halton Sampling]]
- [[Collision Checking]]
- [[Graph Search]]
- [[MuSHR]]
- [[SLAM]]
- [[Lecture 06 - Introduction to Motion Planning]]
