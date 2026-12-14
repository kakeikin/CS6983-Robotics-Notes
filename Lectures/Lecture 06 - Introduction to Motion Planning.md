---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 6
topic: Introduction to Motion Planning
tags:
  - robotics
  - motion-planning
  - configuration-space
  - task-space
  - collision-space
  - graph-search
  - mushr
status: reviewing
---

# Lecture 06 - Introduction to Motion Planning

## 1. Big Picture

Lecture 6 正式从前几节的 **Perception / State Estimation** 转向：

[[Motion Planning]]

前面的核心问题是：

> **Where is the robot?**

Lecture 6 开始问：

> **Given where the robot is and where the obstacles are, what path should the robot take?**

课程整体 pipeline：

```text
Sensors
   ↓
Perception
   ↓
Planning
   ↓
Control
   ↓
Actuators
```

前几节重点解决：

```text
Perception
→ build a world model
→ estimate robot state
```

Lecture 6 开始进入：

```text
Planning
→ find a path through that world
```

---

# Part I - From Perception to Motion Planning

## 2. Perception 已经给了我们什么？

前面的 [[Particle Filter]] 用：

$$
N
$$

个 particles 表示 robot belief。

也就是说，Perception 输出的并不一定是：

```text
一个绝对确定的位置
```

而可能是：

```text
N 个可能的 robot states
```

例如：

$$
x^{(1)},x^{(2)},\dots,x^{(N)}
$$

这些 samples 共同表示：

$$
Bel(x)
$$

---

## 3. Motion Planning 需要什么？

Lecture 6 强调：

> Motion planning algorithm 需要一个 **single start state**。

记作：

$$
x_{start}
$$

而且这个 start state 必须：

- single
- valid
- collision-free

所以 Perception 和 Planning 之间出现了一个 handoff 问题：

> Particle Filter 有 $N$ 个 samples，Motion Planner 却需要一个 $x_{start}$，怎么转换？

---

# Part II - Extracting a Start State from Particles

## 4. Option 1：直接平均所有 Particles

一个最直观的方法：

$$
\bar{x}
=
\frac{1}{N}
\sum_i x_i
$$

也就是：

> 对所有 particle states 求 mean。

看起来很合理，但 Lecture 6 强调：

> **这可能产生一个根本不存在的 fictitious state。**

---

## 5. “In-The-Wall Trap”

假设 belief 是 multi-modal 的：

```text
Room A: 50%
Room B: 50%
```

Particles 分成两群：

```text
xxxxx          xxxxx
Room A   WALL  Room B
```

如果直接 average：

```text
left cluster + right cluster
        ↓
      average
        ↓
       WALL
```

那么平均位置可能正好落在：

> dividing wall 里面。

于是：

$$
\bar{x}
$$

虽然数学上是平均值，却是：

**invalid state**

所以：

> Average of valid states is not guaranteed to be a valid state.

---

# 6. Option 2：Cluster + Select Medoid

Slides 推荐：

```text
1. Cluster particles
2. Select medoid
```

首先把 particles 分组。

Slides 举例可以使用：

- DBSCAN
- k-means

然后选择：

> dominant cluster

再从该 cluster 中选择：

**medoid**

---

## 7. 什么是 Medoid？

在 Lecture 6 的语境中：

> Medoid 是从 cluster 中选出的一个 **actual particle**。

这点非常重要。

它不像 mean 那样生成一个新的 fictitious point。

而是：

```text
已有 particle 之一
```

因此课程的 rule of thumb 是：

> **Never synthesize fictitious states by averaging samples. Cluster and select an actual sample medoid.**

---

## 8. Mean vs Medoid

### Mean

$$
\bar{x}
=
\frac1N\sum_i x_i
$$

可能：

- 不对应任何真实 sample
- 落入 obstacle
- 在 multi-modal belief 中非常危险

### Medoid

来自：

```text
actual particle set
```

所以它至少是：

> belief 中已经存在的一个 state hypothesis。

---

# Part III - Localization Gating

## 9. “Don't Plan When Lost”

即使选出了一个 start state，也还有另一个 safety problem：

> 如果 localization 本身非常不确定，还应该开始 planning 吗？

Lecture 6 的回答：

> **No — don't plan when lost.**

---

## 10. Low-Uncertainty Belief

如果 particles 很集中：

```text
   •••
  •••••
   •••
```

说明 belief 比较 confident。

此时可以：

> proceed to planning。

---

## 11. High-Uncertainty Belief

如果 particles 分布整个 map：

```text
•       •       •
    •        •
  •    •  •
       •
```

说明 robot localization 不可靠。

此时：

> refuse to plan and gather more localization information first。

Slides 中举例：

> scan landmarks first。

---

## 12. Entropy Gating

Lecture 6 使用：

$$
H(bel)
$$

作为 uncertainty indicator。

Gating rule：

```text
Compute entropy H(bel)

If low:
    proceed to plan

If high:
    refuse to plan
    gather localization information
```

> [!note]
> Slides 使用 entropy $H(bel)$ 作为 gating signal，但这一节没有展开 entropy 的数学公式。

---

# 13. Perception → Planning Pipeline

Lecture 6 给出的完整 handoff：

```text
1. PERCEPTION
Particle Filter
N Samples
        ↓

2. EXTRACTION
Cluster particles
Select Medoid
x_start
        ↓

3. SAFETY
Localization Gating
Check H(bel)
        ↓

4. PLANNING
Motion Planning
Plan path to goal
```

课程同时说明：

> 这个 handoff 在 CS6983 中不会实际实现，但需要理解它在 system architecture 中的位置。

---

# 14. Planning 开始前的课程假设

CS6983 做出一个重要 assumption：

> We localized the robot in a map $m$.

因此开始 planning 时：

- robot location 已经估计出来
- map 已经存在
- obstacles 的位置已经知道

所以 Lecture 6 的 planning problem 不是：

> “先建地图。”

而是：

> **在已知地图中，从 start 找到一条到 goal 的安全路径。**

---

# Part IV - Motion Planning 到底是什么？

## 15. 核心问题

Lecture 6 的问题：

> What path should the robot take in the world we just perceived?

Motion Planning 就是：

> 在 robot 的可行状态空间中，找到从 start 到 goal 的 motion/path。

---

## 16. Motion Planner 的输出

Motion Planner 输出：

$$
p
$$

slides 称为：

> **motion plan**

也就是：

> robot configuration space 中的一条 path。

---

# Part V - Task Space

## 17. Task Space

Lecture 6 给出的 informal definition：

> **The space describing all poses of the robot's end effector.**

记作：

$$
W
$$

slides 也提醒：

> 有些人把它叫 **work space**。

---

## 18. 如何直觉理解 Task Space？

可以把它理解为：

> “我们肉眼看到机器人在现实世界中的几何位置空间。”

Lecture 6 的机械臂例子中：

```text
robot arm
     ↓
end-effector 在现实空间中的位置 / pose
```

这些 possible poses 构成 Task Space。

---

## 19. 但是我们不在 Task Space 里 Planning

Lecture 6 连续强调：

> **The robot doesn't move in this space.**

然后进一步：

> **So we don't plan motions in this space either.**

这句话的核心意思是：

> Motion planning 真正需要考虑的是 robot 自己的 internal configuration/state，而不只是 end-effector 在现实空间的位置。

---

# Part VI - Configuration Space

## 20. Configuration Space（C-Space）

机器人真正用于 motion planning 的空间是：

[[Configuration Space]]

简称：

**C-space**

记作：

$$
\mathcal C
$$

Lecture 6 的一句核心定义：

> **In short: the state space of the robot.**

对于 multi-link robot：

> Configuration Space 就是它的 joint space。

---

# 21. Configuration 是什么？

C-space 中每一个 unique point：

$$
q\in\mathcal C
$$

代表：

> 一个 unique robot state / configuration。

也就是说：

```text
one point q
↔
one complete robot configuration
```

---

## 22. 为什么 Planning 里使用 q，而不是 x？

Lecture 6 特别说明：

$$
q
$$

和前面 Perception 中的：

$$
x
$$

代表的是：

> **same state concept**

只是变量符号不同。

所以：

```text
Perception:
x = robot state

Planning:
q = robot configuration/state
```

---

# 23. Degrees of Freedom 决定 C-Space Dimension

如果 robot 有：

$$
n
$$

个 degrees of freedom：

> Configuration Space 通常就需要相应数量的 coordinates 来描述 configuration。

Lecture 6 的机械臂例子中：

- 2 DOF robot
- 2-dimensional C-space

---

# 24. Task Space 和 C-Space 的关系

Slides 第 23 页在 Task Space 和 Configuration Space 之间画出了：

- FK
- IK

两个方向的映射。

> [!note]
> Lecture 6 这里只展示 FK / IK 作为两个空间之间的 mapping，并没有在这一节详细展开它们的定义或推导。

这节课真正需要掌握的是：

> **Motion planning happens in Configuration Space.**

---

# Part VII - Motion Planning 的目标

## 25. Planner 要找到什么？

Motion Planner 产生：

$$
p
$$

也就是：

> 一条 C-space path。

并要求：

1. 优化某个 objective / utility
2. collision-free

因此不是：

> “找到任意 path 就结束。”

而是：

> 找到一条合法、安全，并且在某个 cost 下尽可能好的 path。

---

# 26. Utility / Cost

Lecture 6 提出两个问题：

### Question 1

> What utility/cost do we use to evaluate a series of motions?

### Question 2

> What motion planner do we use to optimize that utility/cost?

机器人规划中可能有很多不同的 utility。

这门课选择重点关注一个：

> **Point-to-Point Time**

---

# Part VIII - Point-to-Point Time

## 27. 常见目标：尽快从 Start 到 Goal

Lecture 6 的直觉：

> 让机器人尽可能快地从 start configuration 到 goal configuration。

例如 bin picking：

```text
Bin A
 ↓
robot picks item
 ↓
Bin B
```

如果每次移动执行时间更短：

> throughput 会更高。

---

# 28. 用 C-Space Path Length 近似 Execution Time

Lecture 6 用：

$$
d_{\mathcal C}(q_i,q_{i+1})
$$

描述相邻 configurations 之间在 C-space 的 distance/cost。

一条 path：

$$
p
$$

包含：

$$
q_0,q_1,\dots,q_n
$$

课程把目标写成对 path segment cost 求和：

$$
\boxed{
\min_{p}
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

- $q_s$：single start configuration
- $Q_g$：goal configuration set

---

# 29. Start 是一个 State，Goal 可以是一个 Set

Lecture 6 特别提醒：

> We have a single start configuration/state, but a goal set with one or more members.

所以：

$$
q_s
$$

是单个 configuration。

而：

$$
Q_g
$$

可能包含多个 acceptable goal configurations。

最终只需要：

$$
q_n\in Q_g
$$

---

# 30. $q_s$ 从哪里来？

Slides 在公式旁特别提醒：

> **Remember: this came from perception.**

也就是说：

$$
q_s
$$

不是凭空给 planner 的。

它来自之前：

```text
Particle Filter
→ cluster
→ medoid
→ localization gating
```

之后得到的：

$$
x_{start}/q_s
$$

这就是 Perception 和 Planning 真正连接起来的地方。

---

# Part IX - Collision Constraints

## 31. 最短路径还不够

假设有一条数学意义上非常短的 path：

```text
start ───────── goal
```

但中间穿过 obstacle：

```text
start ─── ███ ─── goal
```

那它不能用。

因此：

> Motion planner 不仅需要 minimize path cost，还必须 avoid collisions。

---

# 32. C-Space 被分成两部分

Lecture 6 将 Configuration Space partition 成：

### Free Space

robot 可以安全存在的 configurations。

### Collision Space

robot 会和 obstacle collision 的 configurations。

可以写成直觉形式：

```text
C-space
├── C_free
└── C_obs / collision space
```

---

# 33. 为什么 Obstacle 也要转换进 C-Space？

现实中的 obstacle 存在于：

- 2D workspace
- 或 3D workspace

但 collision 是否发生不仅取决于 obstacle 的位置，

还取决于：

> robot 当前 configuration。

因此：

> Workspace obstacle 必须转换成 C-space 中“不允许出现的 configurations”。

---

# 34. 关键思想：Robot Geometry 被编码进 C-Space Obstacle

Lecture 6 的 planar translating robot 图展示了一个非常重要的直觉。

在 Workspace：

```text
robot 本身有大小
obstacle 也有大小
```

转换到 C-space 后：

```text
robot → 一个 point
obstacle → 根据 robot geometry 扩大
```

因此 planning 可以变成：

> **让一个 point 避开扩大后的 C-space obstacle。**

这个 transformation 使 collision checking 更容易用 state-space / graph 的方式处理。

---

# 35. Motion Planner 的 Job

Lecture 6 总结：

> We need to minimize path length while also avoiding the collision space.

在本课程中，这通常意味着：

$$
\boxed{
\text{Build and search a graph in C-space}
}
$$

所以 Lecture 6 是从概率 State Estimation 进入后续 graph-search planning 的桥梁。

---

# Part X - Configuration Space Examples

## 36. Big Idea

Lecture 6 特别强调：

> **Different robots have different configuration spaces.**

因为不同 robot：

- DOF 不同
- state representation 不同
- geometry 不同

所以它们的 C-space 也不同。

---

# 37. Example 1：Planar Translating Robot

例如：

> Roomba-like planar translating robot。

只允许：

- translation along x
- translation along y

所以有：

$$
2\text{ DOF}
$$

configuration：

$$
q=
\begin{bmatrix}
x\\
y
\end{bmatrix}
$$

Configuration Space：

$$
\boxed{
\mathcal C=\mathbb R^2
}
$$

---

# 38. 为什么 Lab 使用这个 C-Space？

Lecture 6 明确写：

> **We use this C-space in Lab since it's easy to visualize.**

因为：

$$
\mathbb R^2
$$

可以直接画在平面上。

非常适合直观看：

- start
- goal
- obstacle
- graph
- path

---

# 39. Example 2：Car Robot / MuSHR

对于 [[MuSHR]]：

state 不只有 position。

还需要 heading：

$$
\boxed{
q=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
}
$$

因为：

> A car's state accounts for its position and rotation about its origin.

---

# 40. MuSHR 的 C-Space

Lecture 6 的 summary table 给出：

$$
\boxed{
\mathcal C=
\mathbb R^2\times S^1
\rightarrow SE(2)
}
$$

对应：

- $x$
- $y$
- heading $\theta$

因此 MuSHR 的 C-space 是：

> 三维 configuration representation。

Slides 的图也把 workspace 中的 2D obstacle 变成了 C-space 中随 $\theta$ 变化的 3D collision volume。

---

# 41. 为什么 MuSHR 比 Translating Robot 更难 Planning？

Planar translating robot：

$$
q=(x,y)
$$

只有 2D。

MuSHR：

$$
q=(x,y,\theta)
$$

不仅要决定：

> 在哪里

还要决定：

> 朝哪个方向。

所以两个在 workspace 中位置相同的 cars：

```text
same x,y
different heading
```

在 C-space 中是：

> 两个不同 configurations。

---

# 42. Example 3：N-Joint Robot Arm

对于 n-joint robot arm：

Lecture 6 summary table 写：

$$
\boxed{
\mathcal C=\mathbb R^n
}
$$

每一个 joint variable 都贡献 configuration coordinate。

slides 用：

$$
n=2
$$

来画二维例子，因为更容易理解。

---

# 43. 2-Joint Arm 的例子

对于：

$$
q=(\theta_1,\theta_2)
$$

一个 C-space point：

```text
(theta_1, theta_2)
```

对应：

> 一个 unique arm pose。

workspace 中一个看似简单的 obstacle，

映射进 joint-space 后可能形成：

> 非常复杂的 non-linear collision region。

这正是 Configuration Space 强大的地方：

> 它把 robot geometry collision 问题变成 state-space obstacle 问题。

---

# 44. Lecture 6 的 C-Space Summary

| Robot | Configuration Space |
| --- | --- |
| Mobile robot translating in plane | $\mathbb R^2$ |
| Mobile robot translating + rotating in plane, e.g. MuSHR | $\mathbb R^2\times S^1 \rightarrow SE(2)$ |
| n-joint robot arm | $\mathbb R^n$ |

---

# Part XI - What Makes Motion Planning Difficult?

## 45. 与 Classic AI Planning 的区别

Lecture 6 对比：

### Classic AI Planning

例如：

- Rubik's cube
- sliding-tile puzzle
- chess

常见特点：

- discrete state space
- strictly-defined rules
- humans often have strong intuition

这些问题发展出了很多今天 robotics planning 仍使用的工具。

---

# 46. Robotics Motion Planning 的额外挑战

Slides 列出：

- continuous state space
- expensive action simulation
- robot model uncertainty

所以 robotics planning 比单纯 discrete graph search 更难。

---

# 47. 两个特别困难的问题

Lecture 6 直接标记：

### Computing configuration-space obstacles

**HARD**

### Planning in continuous high-dimensional space

**HARD**

---

# 48. 课程想要什么样的解决方案？

Slides 给出的目标：

> **tractable approximations with provable guarantees**

也就是说：

> 真实 motion planning 往往太复杂，所以需要计算上可行的近似方法，同时希望这些方法仍有某种理论保证。

---

# 49. High-Dimensional Motion Planning

Lecture 6 展示：

- Honda H7 humanoid robot
- NASA R2 humanoid robot

强调：

> 当机器人拥有大量 DOF 时，C-space dimension 会迅速变高。

例如：

```text
2-DOF robot → easy to draw

many-DOF humanoid
→ high-dimensional C-space
→ much harder planning
```

---

# 50. Real-Time Motion Planning

Slides 还强调：

> 实际系统经常需要 real-time motion planning。

也就是说 planner 不只要：

```text
最终找到 solution
```

还要：

```text
足够快地找到 solution
```

否则机器人无法及时行动。

---

# 51. Algorithms That Generalize

Lecture 6 最后一页强调：

> 希望 motion-planning algorithms 能 generalize 到不同机器人和环境。

因为现实 robotics 可能包括：

- mobile robots
- manipulators
- autonomous cars
- humanoids

所以后续算法的价值之一就是：

> 尽量使用统一的 state/configuration-space planning ideas。

---

# Part XII - Lecture 6 的完整逻辑

## 52. 从 Perception 到 Planning

整节课可以压缩成：

```text
Particle Filter Belief
        ↓
Extract Single Start State
        ↓
Localization Gating
        ↓
Known Map + Obstacles
        ↓
Configuration Space
        ↓
Start q_s + Goal Set Q_g
        ↓
Construct Collision-Free Search Space
        ↓
Minimize Path Cost
        ↓
Motion Plan p
```

---

# 53. 前六节课现在怎么连起来？

## Lecture 1

整体机器人架构：

```text
Perception → Planning → Control
```

---

## Lecture 2

[[State Estimation]] + [[Hidden Markov Model]]

回答：

> Where is the robot?

---

## Lecture 3

[[Motion Model]]

回答：

> Robot executes action 后可能去哪？

---

## Lecture 4

[[Sensor Model]]

回答：

> 某个 state 能否解释 sensor observation？

---

## Lecture 5

[[Particle Filter]]

用 samples approximate continuous belief。

---

## Lecture 6

[[Motion Planning]]

利用：

- start state
- goal
- known obstacles
- configuration space

寻找：

> collision-free、low-cost path。

---

# 54. Perception 和 Planning 的变量变化

这是一个很值得记的衔接：

### Perception

使用：

$$
x
$$

表示 state。

输出：

$$
Bel(x)
$$

### Planning

使用：

$$
q
$$

表示 configuration/state。

输入：

$$
q_s
$$

作为 single start state。

课程明确说：

> $q$ 和 Perception 中的 $x$ 是同一个 state concept，只是变量名字不同。

---

# 55. Lecture 6 最核心的 5 个概念

如果只复习最关键内容：

### 1. Perception → Planning Handoff

```text
Particle belief
→ cluster
→ medoid
→ gating
→ start state
```

### 2. Configuration Space

$$
q\in\mathcal C
$$

一个 point 代表一个完整 robot configuration。

### 3. Motion Plan

$$
p
$$

是 C-space 中的一条 path。

### 4. Optimization

最小化：

$$
\sum d_{\mathcal C}(q_i,q_{i+1})
$$

### 5. Collision Avoidance

path 必须位于：

> free space

并避开：

> collision space。

---

# 56. 考试容易考的区别

## Task Space vs Configuration Space

### Task Space

描述：

> end-effector poses / 我们看到的 workspace。

### Configuration Space

描述：

> robot state/configuration。

Motion Planning：

> 在 C-space 中进行。

---

## Mean vs Medoid

### Mean

可能产生 fictitious invalid state。

### Medoid

选择 actual particle。

slides 推荐：

> cluster + medoid。

---

## Free Space vs Collision Space

### Free Space

robot configuration 是安全的。

### Collision Space

robot configuration 会发生 collision。

---

## Start State vs Goal Set

### Start

$$
q_s
$$

一个 single state。

### Goal

$$
Q_g
$$

可以是一组 acceptable configurations。

---

# 57. One Complete Mental Model

可以把 Lecture 6 想成：

> **前五节课终于告诉机器人“我在哪里”，第六节开始告诉机器人“那我接下来应该怎么走”。**

但是 planner 不能直接在现实图片上画一条线。

它需要：

```text
robot state
→ configuration
→ point in C-space
```

再把现实 obstacle 转换成：

```text
forbidden regions in C-space
```

最后问题变成：

> **在 C-space 的 free region 中，从 $q_s$ 找到 $Q_g$ 的低成本 path。**

这就是 Lecture 6 的核心。

---

# Key Takeaways

> [!summary]
> 1. Lecture 6 从 Perception 转入 Motion Planning。
> 2. Particle Filter 输出 $N$ samples，但 planner 需要 single start state。
> 3. 不应该直接 average multi-modal particles，因为可能生成 invalid fictitious state。
> 4. Slides 推荐 cluster particles，再从 dominant cluster 选择 medoid。
> 5. Localization uncertainty 高时不要开始 planning。
> 6. CS6983 假设 planning 前 robot 已在 known map $m$ 中完成 localization。
> 7. Task Space 描述 robot end-effector poses，也可称 workspace。
> 8. Motion planning 真正发生在 Configuration Space：
>
> $$
> \mathcal C
> $$
>
> 9. 一个：
>
> $$
> q\in\mathcal C
> $$
>
> 代表一个 unique robot configuration。
> 10. Planning 中的 $q$ 与 Perception 中的 state $x$ 是同一个概念的不同 notation。
> 11. Motion Planner 输出 C-space path：
>
> $$
> p
> $$
>
> 12. path 要优化某种 utility/cost，并且必须 collision-free。
> 13. CS6983 重点使用 C-space path length 来 capture point-to-point execution time。
> 14. Configuration Space 分为 free space 和 collision space。
> 15. Motion Planner 的工作是 minimize path length while avoiding collision space。
> 16. 课程中这通常转化为 build + search a graph in C-space。
> 17. 不同 robots 有不同 C-spaces。
> 18. Translating planar robot：
>
> $$
> \mathcal C=\mathbb R^2
> $$
>
> 19. MuSHR：
>
> $$
> \mathcal C=\mathbb R^2\times S^1\rightarrow SE(2)
> $$
>
> 20. n-joint arm：
>
> $$
> \mathcal C=\mathbb R^n
> $$
>
> 21. Motion planning 的主要困难包括 continuous/high-dimensional state spaces、C-space obstacle computation、expensive simulation 和 model uncertainty。

---

# Review Questions

### Q1. What is Motion Planning?

在 robot Configuration Space 中，从 start configuration 到 goal set 寻找一条优化某种 cost 且 collision-free 的 path。

---

### Q2. Why can't we directly feed all Particle Filter samples to a planner?

因为 motion planner 需要 single start state。

---

### Q3. Why is averaging particles dangerous?

在 multi-modal belief 中，average 可能落到 obstacle 内，产生不存在的 fictitious state。

---

### Q4. What does Lecture 6 recommend instead?

Cluster particles and select an actual sample medoid from the dominant cluster.

---

### Q5. What is localization gating?

根据 belief uncertainty 判断是否安全开始 planning；uncertainty 高时拒绝 planning。

---

### Q6. What is Task Space?

描述 robot end-effector 所有 possible poses 的空间；slides 也称其为 workspace。

---

### Q7. What is Configuration Space?

Robot 的 state/configuration space。

---

### Q8. What does a point $q\in\mathcal C$ represent?

一个 unique robot configuration。

---

### Q9. Where does Motion Planning happen?

在 Configuration Space 中。

---

### Q10. What does a Motion Planner output?

一个 motion plan/path：

$$
p
$$

---

### Q11. What properties must the path have?

- optimize an objective / utility
- collision-free

---

### Q12. What cost does CS6983 focus on in this lecture?

Point-to-point time，用 C-space path length 来 capture execution time。

---

### Q13. What is the start-state constraint?

$$
q_0=q_s
$$

---

### Q14. What is the goal constraint?

$$
q_n\in Q_g
$$

---

### Q15. What are free space and collision space?

Free space 是安全 robot configurations；collision space 是会造成 collision 的 configurations。

---

### Q16. What does planning often become in this course?

Building and searching a graph in C-space.

---

### Q17. What is the C-space for a planar translating robot?

$$
\mathbb R^2
$$

---

### Q18. What is the MuSHR state?

$$
q=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

---

### Q19. What C-space representation does the slide list for MuSHR?

$$
\mathbb R^2\times S^1\rightarrow SE(2)
$$

---

### Q20. What makes robotics motion planning hard?

- continuous state spaces
- high dimensionality
- C-space obstacle computation
- expensive action simulation
- robot model uncertainty

---

# One-Line Memory

> **Lecture 6 = 把 Perception 得到的 belief 转成一个可靠 start state，然后把机器人表示成 C-space 中的 point，把 collisions 表示成 forbidden regions，最后在 free C-space 中搜索一条从 start 到 goal 的低成本 collision-free path。**

---

# Connections

- [[Motion Planning]]
- [[Configuration Space]]
- [[Task Space]]
- [[Collision Space]]
- [[Graph Search]]
- [[State Estimation]]
- [[Localization]]
- [[Particle Filter]]
- [[MuSHR]]
- [[Perception]]
- [[Lecture 05 - HMMs and Particle Filters]]
