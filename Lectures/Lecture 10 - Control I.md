---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 10
topic: Control I
tags:
  - robotics
  - control
  - feedback-control
  - trajectory-tracking
  - frenet-frame
  - reference-selection
  - lookahead
  - PID
  - mushr
status: reviewing
source: comp-robo-lecture-10.pdf
---

# Lecture 10 - Control I

## 1. Big Picture

前几节课已经完成：

```text
PERCEPTION
→ Where is the robot?

PLANNING
→ What path should the robot take?
```

Lecture 10 开始进入第三块：

$$
\boxed{\text{CONTROL}}
$$

核心问题：

> **现在已经知道机器人应该走哪条 path，接下来到底应该给 actuators 什么 commands，才能让机器人真的沿着这条 path 走？**

整个课程 pipeline：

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

Lecture 10 正式从 “Plan!” 进入 **“Act!”**。

---

# Part I - What Is Control?

## 2. Control 的输入和输出

Lecture 10 的核心结构：

```text
Motion Plan
     ↓
   Control
     ↓
Actuator Commands
```

所以 Control 的任务是：

> 把 Motion Planner 给出的 path / trajectory 转换成真正发送给 actuators 的 commands。

对于 self-driving car，这意味着决定：

- steering wheel 怎么打
- gas pedal 怎么踩
- brake 怎么控制

对于 [[MuSHR]]，对应的是 speed / throttle 和 steering commands。

---

## 3. 为什么有 Plan 还不够？

Planner 可能已经给出：

```text
q0 → q1 → q2 → q3 → ... → qn
```

但 robot 不会自动完美沿 path 运动。原因包括：

- model errors
- actuation errors
- disturbances
- imperfect state estimates
- real-world uncertainty

所以 robot 会 **go off the path**。

Controller 的作用：

> continuously correct errors and bring the robot back on track。

---

## 4. Control 为什么 Safety-Critical？

Slides 强调：

> Control is what actually makes the robot move.

因此它直接影响：

- safety
- stability
- responsiveness
- autonomous vehicle 的 comfort

一个 controller 即使最终能到 goal，如果 steering / acceleration 非常 jerky，也不是好的 controller。

---

# Part II - Motion Plan as a Reference

## 5. Tracking a Reference Trajectory

Lecture 10 把 control problem 表述为：

> **tracking a reference trajectory**

对于 MuSHR，可以写成：

$$
\boxed{x(t),\ y(t),\ \theta(t)}
$$

也就是随时间变化的 desired state。

Reference configuration：

$$
q_{ref}=
\begin{bmatrix}
x_{ref}\\
y_{ref}\\
\theta_{ref}
\end{bmatrix}
$$

Actual state：

$$
q=
\begin{bmatrix}
x\\y\\\theta
\end{bmatrix}
$$

Control 的核心就是：

> 根据 actual state 与 reference state 的 error 决定 actuator command。

---

# Part III - Two Reference Parameterizations

## 6. Option 1：Time-Parameterized Trajectory

Reference 写成：

$$
q(t)
$$

优点：

> Useful if we want the robot to respect time constraints.

例如：

```text
t = 1 s → 应该到这里
t = 2 s → 应该到那里
```

所以它同时规定：

- where
- when

缺点：

> Not all motion plans have a timing component.

例如 PRM 通常只给 geometric path。

---

## 7. Option 2：Index-Parameterized Geometric Path

另一种表示：

$$
q(\tau)
$$

其中 $\tau$ 是 path index / path parameter，而不是 physical time。

例如：

```text
τ = 0
τ = 1
τ = 2
...
τ = n
```

优点：

> Works with purely geometric / untimed motion plans.

特别适合 [[PRM]] 输出。

缺点：

> Can't control exactly when the robot will reach a point.

---

# Part IV - Feedback Control

## 8. Feedback Control 是什么？

Lecture 10 给出的核心定义：

### Step 1

> Measure error between reference and current state.

### Step 2

> Take actions to minimize this error.

所以：

$$
\boxed{\text{Feedback Control}}
$$

就是不断：

```text
Current State
     ↓
Compute Error
     ↓
Controller
     ↓
Actuator Command
     ↓
Robot Moves
     ↓
New State
     ↓
repeat
```

---

## 9. 为什么 Open-Loop 不够？

如果只根据 kinematic model 预先生成 controls，然后一路执行：

> **Open-loop control leads to accumulating errors.**

每一步 model / actuator error 都可能累积，最终 robot 越来越偏离 planned path。

Feedback controller 通过持续测量 current state 并重新计算 error 来修正。

---

# Part V - The Main Control Loop

## 10. 四步 Main Control Loop

Lecture 10 最重要的流程之一：

```text
1. Get a reference path / trajectory to track
2. Pick a reference state from that path / trajectory
3. Compute error to the reference state
4. Compute a control law to minimize error
```

然后不断 repeat，直到到达 goal state。

---

# Part VI - Frenet Frame

## 11. 为什么需要 Frenet Frame？

为了定义 robot 与 reference configuration 之间的 tracking error，Lecture 10 引入：

[[Frenet Frame]]

Slides 说明它常用于：

> wheeled robots / cars。

核心思想：

> 不在 global x-y axes 中直接定义 error，而是在 reference path 当前点建立一个局部坐标系。

Reference configuration 的 tangent direction 成为 local longitudinal axis。

---

## 12. Frenet Frame 的三个 Error Components

对于 MuSHR：

### Longitudinal / Along-Track Error

$$
e_{at}
$$

表示沿 path tangent direction 的差异。

### Lateral / Cross-Track Error

$$
e_{ct}
$$

表示垂直于 path 的横向偏差。

### Heading Error

$$
\theta_e
$$

表示 actual heading 与 reference heading 的差异。

所以：

$$
\boxed{
e(t)=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
}
$$

---

## 13. Global Error → Frenet Error

Lecture 10 给出的公式：

$$
\boxed{
e(t)=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta_{ref} & \sin\theta_{ref} & 0\\
-\sin\theta_{ref} & \cos\theta_{ref} & 0\\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
}
$$

这个 rotation matrix 本质上把 global position difference 转换成：

```text
along path
+
across path
```

这比单纯看 $\Delta x,\Delta y$ 更适合 path tracking。

---

# Part VII - Control Law

## 14. Control Law 是什么？

有了 error：

$$
e(t)
$$

controller 使用：

$$
\boxed{u=K(e)}
$$

把 error 映射到 actuator commands。

例如：

- steering
- throttle
- brake

Lecture 10 列出：

- PID
- Pure Pursuit
- MPC
- LQR
- many more

Slides 明确说：

> **PID is by far the most common controller.**

所以 CS6983 后续重点学习：

[[PID Control]]

---

# Part VIII - Selecting a Reference Configuration

## 15. 为什么 Reference Selection 很重要？

Control Loop Step 2 是：

> Pick a reference state.

问题是：

> Path 上这么多 states，robot 当前应该追哪一个？

如果 trajectory 是 timed，很简单；如果是 PRM 那种 discrete / untimed path，就需要额外策略。

---

## 16. Timed Trajectory

如果 reference 是：

$$
q(t)
$$

则 current time 是 natural reference：

$$
q_{ref}=q(t_{current})
$$

---

# Part IX - Closest Configuration

## 17. Closest Config Strategy

对 untimed discrete path，最直接方法：

> 找 path 上离 robot 当前 position 最近的 state。

Lecture 10 给出：

$$
\boxed{
\tau_{ref}
=
\arg\min_{\tau}
\left\|
\begin{bmatrix}
x\\y
\end{bmatrix}
-
\begin{bmatrix}
x(\tau)\\y(\tau)
\end{bmatrix}
\right\|
}
$$

然后：

$$
q_{ref}=q(\tau_{ref})
$$

---

## 18. Closest Point 的问题

Slides 的对比图指出：

- no anticipation of turns
- late steering
- jerky steering
- can overshoot

所以只追最近 point 往往在 curve / corner 附近表现不够好。

---

# Part X - Lookahead

## 19. Lookahead 核心思想

不要追最近 point，而是追：

> **path 前方一段距离的 point。**

定义：

$$
\boxed{\ell}
$$

为 lookahead distance。

---

## 20. Lookahead Reference Formula

Lecture 10 给出：

$$
\boxed{
\tau_{ref}
=
\arg\min_{\tau}
\left(
\left\|
\begin{bmatrix}
x\\y
\end{bmatrix}
-
\begin{bmatrix}
x(\tau)\\y(\tau)
\end{bmatrix}
\right\|
-\ell
\right)^2
}
$$

也就是选择一个 path state，使 robot 到它的 distance 尽量接近 $\ell$。

---

## 21. 为什么 Lookahead 更好？

Slides 对比：

### Closest Point

- no anticipation of turns
- overshoots
- late / jerky steering

### Lookahead

- anticipates upcoming turn
- smoother steering
- more stable tracking

所以 lookahead 是更 practical 的 reference-selection strategy。

---

# Part XI - Lookahead Caveat 1: Backwards Check

## 22. 问题

单纯找距 robot 大约 $\ell$ 的 path state，可能找到：

> robot 后方的 point。

因为一个 radius-$\ell$ circle 可能与 path 有多个 intersections。

Slides 明确要求：

> **Make sure the reference configuration you pick moves the robot forward!**

---

## 23. Easy Fix

Slides 给出的 fix：

1. 先找 closest state
2. Lookahead search 只考虑 closest state 之后的 states

所以：

```text
closest state
    ↓
search only forward part of path
```

这样避免 reference 跳回 robot 后方。

---

# Part XII - Lookahead Caveat 2: Tuning

## 24. $\ell$ 太小

Lecture 10：

> $\ell$ Too Small → Oscillation / Zig-Zagging

因为 controller 对非常局部的 error 反应太敏感。

结果：

```text
left
right
left
right
```

---

## 25. $\ell$ 太大

Lecture 10：

> $\ell$ Too Large → Corner Cutting

robot 会追很远的 reference，可能提前跨过 curve 内侧。

---

## 26. Tuning Trade-Off

```text
small l
→ responsive
→ but oscillatory / zig-zag

large l
→ smoother
→ but may cut corners
```

所以：

$$
\boxed{\ell\text{ needs tuning}}
$$

---

# Part XIII - Sense–Plan–Act: One More Trick

## 27. Control 怎么知道 Robot 在哪里？

Control 要计算 error：

$$
e(t)
$$

就需要 current pose：

$$
(x,y,\theta)
$$

这个 current pose 来自：

[[State Estimation]] / [[Perception]]

例如 [[Particle Filter]]。

所以 Perception 不只是 Planning 前运行一次，而是要不断给 Control 提供 live pose。

---

# Part XIV - Actually TWO Loops

## 28. Perception → Control Loop

Perception 输出：

$$
(x,y,\theta)
$$

也就是 live pose，发送给 Control。

```text
Perception
   ↓ live pose
Control
```

---

## 29. Control → Perception Loop

Controller 输出：

$$
u_t
$$

这个 control input 还要反馈给 Perception。

因为 [[Motion Model]] 需要：

$$
u_t
$$

进行 Prediction。

所以：

```text
Control
   ↓ control input u
Perception
```

---

## 30. Two Nested Loops

Lecture 10 最后一页强调：

> **Fast Control, Slow Planning**

### Fast Loop

约：

$$
\boxed{50\text{–}100\ Hz}
$$

主要包含：

```text
Perception
→ live pose
→ Control
→ actuator command
→ motion
→ Perception
```

### Slow Loop

Planning 大约：

$$
\boxed{\text{once / }\sim1\ Hz}
$$

或者某些情况只 plan once。

因此：

$$
\boxed{
\text{Control Frequency}
\gg
\text{Planning Frequency}
}
$$

---

# Part XV - Lecture 1–10 Knowledge Chain

## 31. Perception

Lecture 2–5：

> Where is the robot?

使用：

- HMM
- Motion Model
- Sensor Model
- Particle Filter

---

## 32. Planning

Lecture 6–9：

> What path should the robot take?

使用：

- Configuration Space
- PRM
- Halton Sampling
- Steering
- Dijkstra
- Lazy Motion Planning

---

## 33. Control

Lecture 10：

> How do we actually follow that path?

核心：

```text
Reference
→ Error
→ Control Law
→ Actuator Commands
→ Repeat
```

---

# Part XVI - 最容易混淆的概念

## 34. Planning ≠ Control

### Planning

回答：

> 应该走哪条 path？

### Control

回答：

> 怎么实际跟着这条 path 走？

---

## 35. Path ≠ Trajectory

### Geometric Path

主要描述 states / geometry，可能没有 timing。

### Time-Parameterized Trajectory

描述：

> robot 在什么时间应该到什么 state。

---

## 36. Open Loop ≠ Feedback Control

### Open Loop

不根据 current error 修正。

### Feedback

不断测量 current state，重新计算 error 和 action。

---

## 37. Global Error ≠ Frenet Error

Global：

```text
Δx
Δy
Δθ
```

Frenet：

```text
along-track
cross-track
heading
```

Frenet 更符合 path tracking。

---

## 38. Closest Point ≠ Lookahead

### Closest Point

追最近 path point。

### Lookahead

追前方距离约 $\ell$ 的 point。

Lookahead 能提前 anticipate turn。

---

# Exam / Lab Focus

## 39. Control Definition

> Control maps a motion plan/reference and current tracking error to actuator commands.

---

## 40. Main Feedback Loop

```text
1. Get reference path / trajectory
2. Pick reference state
3. Compute tracking error
4. Compute control law
5. Repeat
```

---

## 41. Frenet Error

$$
\boxed{
e=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
}
$$

分别是：

- along-track / longitudinal
- cross-track / lateral
- heading error

---

## 42. Control Law

$$
\boxed{u=K(e)}
$$

CS6983 重点：

> PID。

---

## 43. Closest Reference

$$
\boxed{
\tau_{ref}
=
\arg\min_{\tau}
\left\|
\begin{bmatrix}
x\\y
\end{bmatrix}
-
\begin{bmatrix}
x(\tau)\\y(\tau)
\end{bmatrix}
\right\|
}
$$

---

## 44. Lookahead Reference

$$
\boxed{
\tau_{ref}
=
\arg\min_{\tau}
\left(
\left\|
\begin{bmatrix}
x\\y
\end{bmatrix}
-
\begin{bmatrix}
x(\tau)\\y(\tau)
\end{bmatrix}
\right\|
-\ell
\right)^2
}
$$

---

## 45. Lookahead Caveats

```text
Backwards Check:
only search path states after closest state

l too small:
oscillation / zig-zagging

l too large:
corner cutting
```

---

# Key Takeaways

> [!summary]
> 1. Lecture 10 主题是 **Control I**。
> 2. Control 把 Motion Plan 转换成 actuator commands。
> 3. Planner 决定“走哪条 path”；Controller 决定“怎么实际沿这条 path 走”。
> 4. Robot 会因为 model / actuation errors 偏离 path，所以需要 Feedback Control。
> 5. Feedback Control = measure error + act to reduce error。
> 6. Control problem 可以表述为 tracking a reference trajectory。
> 7. Reference 可以是 time-parameterized 或 index-parameterized。
> 8. Main control loop：reference → reference state → error → control law → repeat。
> 9. MuSHR 使用 Frenet Frame 表示 tracking error。
> 10. Frenet error 包含 longitudinal、lateral、heading 三部分。
> 11. Control law 写成 $u=K(e)$。
> 12. Lecture 10 列出 PID、Pure Pursuit、MPC、LQR，CS6983 重点使用 PID。
> 13. Timed trajectory 可以用 current time 选择 reference。
> 14. Discrete PRM path 需要额外 reference-selection strategy。
> 15. Closest point 简单，但可能 overshoot / late steering。
> 16. Lookahead 能 anticipate turns，通常更 smooth。
> 17. Lookahead 必须避免选到 robot 后方的 reference。
> 18. $\ell$ 太小会 zig-zag；太大会 corner-cut。
> 19. Control 需要 live robot pose，所以依赖 Perception。
> 20. Control input $u$ 又会反馈给 Perception 的 Motion Model。
> 21. 实际系统是 nested closed loops，而不是一次性的 Sense–Plan–Act。
> 22. Fast control loop 约 50–100 Hz；planning loop 慢得多。

---

# Review Questions

### Q1. What is Control?

把 motion plan 和 current tracking error 转成 actuator commands，使 robot 实际跟随 planned path。

### Q2. Why is Planning alone not enough?

因为 robot 会因 model errors、actuation errors 等偏离 path。

### Q3. What is Feedback Control?

不断测量 current state 与 reference 的 error，并采取 action 减小 error。

### Q4. Why is open-loop control problematic?

因为 errors accumulate。

### Q5. What are the four control-loop steps?

1. Get reference path / trajectory
2. Pick reference state
3. Compute error
4. Compute control law

### Q6. What is a time-parameterized trajectory?

Reference state 由 physical time $t$ 决定。

### Q7. What is an index-parameterized path?

用 path parameter/index $\tau$ 表示 state，没有 timing information。

### Q8. What are the three Frenet-frame errors?

- longitudinal / along-track
- lateral / cross-track
- heading error

### Q9. What does $u=K(e)$ mean?

Control law 把 tracking error 映射为 actuator command。

### Q10. What controller will CS6983 focus on?

**PID**

### Q11. Why can closest-point tracking be bad around turns?

因为它不会提前 anticipate upcoming turns，容易 late steering / overshoot。

### Q12. What is Lookahead?

选择 path 上 robot 前方、距离大约 $\ell$ 的 reference configuration。

### Q13. Why is a backwards check necessary?

因为单纯根据 distance 可能选到 robot 后方的 path point。

### Q14. What happens if $\ell$ is too small?

Oscillation / zig-zagging。

### Q15. What happens if $\ell$ is too large?

Corner cutting。

### Q16. Where does Control get the current pose?

From Perception / State Estimation。

### Q17. Why does Perception need the Control input?

Motion Model 需要 $u_t$ 做 state prediction。

### Q18. What are the two nested loops?

- fast Perception–Control loop
- slower Planning loop

### Q19. What frequencies does the final slide show?

Fast loop：约 50–100 Hz。

Slow planning loop：once / roughly 1 Hz。

---

# One-Line Memory

> **Lecture 10 = Planning 告诉 robot“应该走哪条 path”，Control 则不断从 Perception 获取 live pose，选择 path 上的 reference，在 Frenet Frame 中计算 tracking error，再通过 control law $u=K(e)$ 产生 actuator commands；整个过程形成高频 feedback loop，而 Planning 运行在更慢的外层 loop。**

---

# Connections

- [[Control]]
- [[Feedback Control]]
- [[Trajectory Tracking]]
- [[Frenet Frame]]
- [[Reference Configuration]]
- [[Lookahead]]
- [[PID Control]]
- [[Motion Planning]]
- [[State Estimation]]
- [[Particle Filter]]
- [[MuSHR]]
- [[PRM]]
- [[Lecture 09 - Lazy Motion Planning]]
