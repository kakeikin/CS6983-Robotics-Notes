---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 11
topic: Control II + Farewell
tags:
  - robotics
  - control
  - PID
  - PD-control
  - cross-track-error
  - frenet-frame
  - tuning
  - mushr
status: reviewing
source: comp-robo-lecture-11.pdf
---

# Lecture 11 - Control II + Farewell!

## 1. Big Picture

Lecture 10 已经完成了 Control 的前三步：

```text
1. Get a reference path / trajectory to track
2. Pick a reference state
3. Compute error to reference state
4. Compute control law to minimize error
```

Lecture 11 就从第 4 步继续：

> **如何把 tracking error 变成真正的 steering command？**

这节课的主线：

```text
Frenet Cross-Track Error
        ↓
PID Control
        ↓
P / I / D Intuition
        ↓
Why Lab 11 uses PD
        ↓
Compute e_ct dot analytically
        ↓
Complete PD Law
        ↓
Tune Kp and Kd
        ↓
Beyond PID
        ↓
Course Wrap-Up
```

---

# Part I - Quick Recap from Lecture 10

## 2. Frenet Frame Error

Lecture 11 先复习 [[Frenet Frame]]。

对于 MuSHR：

$$
e(t)=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
$$

其中：

- $e_{at}$：longitudinal / along-track error
- $e_{ct}$：lateral / cross-track error
- $\theta_e$：heading error

Lecture 11 重点关注：

$$
\boxed{e_{ct}}
$$

---

# 3. MuSHR 的 Control Input

Slides 写：

$$
\boxed{
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
}
$$

其中：

### Speed

$$
v
$$

已经由 reference trajectory / `reference_xytv` 提供。

### Steering Angle

$$
\delta
$$

需要通过：

> PID / PD control law

从：

$$
e_{ct}
$$

计算出来。

所以这节课的目标：

> **Turn cross-track error into the right steering angle $\delta$.**

---

# 4. 为什么把问题简化成 1D？

Slides 明确说明：

> 为了更容易理解，这里把问题从 2D 简化成 1D。

也就是：

- speed 直接沿用 reference
- 重点只控制 steering angle
- 只用 cross-track error 做控制解释

因此这节课不试图同时控制：

- longitudinal error
- lateral error
- heading error

而是聚焦：

$$
e_{ct}
\rightarrow
\delta
$$

---

# Part II - PID Control

## 5. PID Controller

Lecture 11 的核心控制律：

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_i\int e_{ct}\,dt
+
K_d\dot e_{ct}
\right)
}
$$

其中：

$$
K_p,\ K_i,\ K_d\ge0
$$

---

# 6. PID 三个部分

## Proportional

$$
K_p e_{ct}
$$

代表：

> **Present**

也就是：

> 当前 error 有多大。

## Integral

$$
K_i\int e_{ct}\,dt
$$

代表：

> **Past**

因为积分累积的是过去一段时间的 error。

## Derivative

$$
K_d\dot e_{ct}
$$

代表：

> **Future tendency**

也就是 error 当前变化趋势，帮助判断是否要 overshoot。

---

# 7. PID Intuition

Slides 的一句话总结：

### P

> minimize the current error!

### I

> if I'm accumulating error, try harder!

### D

> if I'm going to overshoot, slow down!

可以记成：

```text
P = Present
I = Past
D = Future tendency
```

---

# Part III - Why the Minus Sign?

## 8. Steering Sign Convention

为什么控制律前面是：

$$
-
$$

而不是：

$$
+
$$

### Robot 在 path 左侧

$$
e_{ct}>0
$$

为了回到 path：

> steer RIGHT

因此：

$$
\delta<0
$$

### Robot 在 path 右侧

$$
e_{ct}<0
$$

为了回到 path：

> steer LEFT

因此：

$$
\delta>0
$$

所以需要：

$$
\boxed{
\delta=-K_p e_{ct}
}
$$

---

# 9. 为什么负号很重要？

如果写成：

$$
\delta=+K_p e_{ct}
$$

那么 robot 会朝错误方向转，离 path 越来越远。

---

# Part IV - Proportional Control

## 10. P Control

最简单：

$$
\boxed{
\delta=-K_p e_{ct}
}
$$

含义：

> 偏得越远，就 steer 得越狠。

---

# 11. P Control 的 Problem 1: Overshoot and Oscillation

P 只知道：

$$
e_{ct}
$$

但不知道：

$$
\dot e_{ct}
$$

所以它不知道 robot 正以多快速度接近 path。

当 robot 快接近 path 时：

$$
e_{ct}\approx0
$$

P term 也接近 0，但 robot 仍可能凭当前 heading 穿过 path。

然后 error 变号，controller 又反向修正，造成：

- overshoot
- oscillation

---

# 12. P Control 的 Problem 2: Constant Disturbance

Lecture 11 用 WIND 举例。

如果存在持续 disturbance：

> P controller 可能稳定在一个非零 cross-track error。

原因是：

如果 robot 真正到达：

$$
e_{ct}=0
$$

那么：

$$
\delta=-K_p(0)=0
$$

steering correction 消失，但 wind 还在。

所以 P-only controller 为了产生抵抗 disturbance 的 steering：

> 必须保留一个 non-zero steady-state error。

---

# Part V - Integral Control

## 13. PI Controller

加入 Integral：

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_i\int e_{ct}\,dt
\right)
}
$$

Integral term：

> 记住过去累积的 error。

即使当前：

$$
e_{ct}=0
$$

仍可能：

$$
\int e_{ct}dt\ne0
$$

所以 controller 还能继续产生 steering correction 来抵抗 persistent disturbance。

Slides 的结论：

> **Solves Problem 2!**

---

# Part VI - Derivative Control

## 14. PD Controller

加入 Derivative：

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_d\dot e_{ct}
\right)
}
$$

Derivative term 看：

> error 正在以多快速度变化。

如果 robot 还在 path 一侧，但已经快速靠近 path，D term 会抑制 P 的继续猛打方向，从而减少：

- overshoot
- oscillation

Slides 的结论：

> **Solves Problem 1!**

---

# 15. PID 三项的作用

### P

$$
K_p e_{ct}
$$

Fix current error.

### I

$$
K_i\int e_{ct}dt
$$

Compensate accumulated / persistent error.

### D

$$
K_d\dot e_{ct}
$$

Damp overshoot and respond to error trend.

---

# Part VII - Why Lab 11 Uses PD Instead of PID

## 16. Integral Windup

如果 error 长时间累积：

$$
\int e_{ct}dt
$$

会变得很大。

即使 robot 已经回到 path：

$$
e_{ct}=0
$$

I term 仍可能持续施加强 steering，造成：

> huge overshoot

这就是：

[[Integral Windup]]

---

# 17. 为什么 Lab 11 把 $K_i=0$？

Slides 给的原因：

- Integral adds another gain to tune
- can destabilize fast loops
- simulation 中没有 constant wind / bias

所以 Lab 11 使用：

$$
\boxed{
K_i=0
}
$$

也就是：

$$
\boxed{	ext{PD Control}}
$$

---

# Part VIII - PD Control for MuSHR

## 18. PD Law

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_d\dot e_{ct}
\right)
}
$$

已知：

- $e_{ct}$ 来自 Lab 10 / Frenet Frame
- 还缺 $\dot e_{ct}$

---

# Part IX - Why Not Finite Differences?

## 19. Naive Approximation

最直接可以写：

$$
\dot e_{ct}
\approx
\frac{
e_{ct}(t)-e_{ct}(t-\Delta t)
}{
\Delta t
}
$$

但 slides 指出：

> **This is jerky and discontinuous!**

尤其 waypoint switch 时 derivative 会出现 spike。

所以 Lecture 11 改用：

> analytical derivative。

---

# Part X - Derivative of Cross-Track Error

## 20. 从 Frenet Cross-Track Error 开始

$$
\boxed{
e_{ct}
=
-(x-x_{ref})\sin\theta_{ref}
+
(y-y_{ref})\cos\theta_{ref}
}
$$

---

## 21. 对时间求导

Slides 中此时把 current reference pose：

$$
x_{ref},y_{ref},\theta_{ref}
$$

视为当前瞬间固定。

于是：

$$
\boxed{
\dot e_{ct}
=
-\dot x\sin\theta_{ref}
+
\dot y\cos\theta_{ref}
}
$$

---

## 22. Car Velocity Components

$$
\boxed{
\dot x=v\cos\theta
}
$$

$$
\boxed{
\dot y=v\sin\theta
}
$$

代入：

$$
\dot e_{ct}
=
-v\cos\theta\sin\theta_{ref}
+
v\sin\theta\cos\theta_{ref}
$$

提取 $v$：

$$
\dot e_{ct}
=
v
\left(
\sin\theta\cos\theta_{ref}
-
\cos\theta\sin\theta_{ref}
\right)
$$

---

## 23. 使用 Trigonometric Identity

利用：

$$
\sin(A-B)
=
\sin A\cos B
-
\cos A\sin B
$$

得到：

$$
\boxed{
\dot e_{ct}
=
v\sin(\theta-\theta_{ref})
}
$$

由于：

$$
\theta_e
=
\theta-\theta_{ref}
$$

也可以写：

$$
\boxed{
\dot e_{ct}
=
v\sin\theta_e
}
$$

---

# 24. 物理意义

这个式子表示：

> cross-track error 的变化速度，就是 robot velocity 在 path lateral direction 上的分量。

如果：

$$
\theta=\theta_{ref}
$$

则：

$$
\dot e_{ct}=0
$$

说明 robot heading 和 path 平行时，不会继续横向靠近或远离 path。

---

# Part XI - Complete PD Control Law

## 25. 最终公式

把 analytical derivative 代回 PD：

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_d v\sin(\theta-\theta_{ref})
\right)
}
$$

这是 Lecture 11 最重要的最终控制律。

---

# 26. P 和 D 各自做什么？

Slides 的总结：

### P

> fixes position error $e_{ct}$

### D

> fixes heading error $(\theta-\theta_{ref})$, scaled by speed $v$

可以记成：

```text
P:
How far am I from the path?

D:
How am I moving / oriented relative to the path?
```

---

# Part XII - Tuning the PD Controller

## 27. $K_p$ Too Small

表现：

- sluggish steering
- slow to reach path
- falls behind on curves
- large tracking error

---

# 28. $K_p$ Too Large

表现：

- aggressive steering
- big overshoot
- sustained oscillations
- potentially unstable

这体现：

> responsiveness vs. stability

---

# 29. $K_d$：The Shock Absorber

Slides 把 $K_d$ 称作：

> **The Shock Absorber**

### $K_d$ too small

Underdamped：

- overshoot
- ringing

### $K_d$ just right

Critically damped：

- fast
- smooth lock-on

### $K_d$ too large

Overdamped：

- sluggish
- fights P term

---

# Part XIII - Manual PD Tuning Recipe

## 30. Slides 给的 3 Steps

### Step 1

Set：

$$
K_d=0
$$

and start with small $K_p$.

### Step 2

Increase $K_p$ until：

> car reacts briskly and just begins to oscillate.

### Step 3

Increase $K_d$ until：

> overshoot is damped and tracking becomes smooth.

一句话：

```text
Use Kp for responsiveness,
then Kd for damping.
```

---

# Part XIV - Visualizing the Controller

## 31. RViz

用于比较：

- Reference path
- Actual path

看 robot 是否 track reference。

---

## 32. PlotJuggler

用于看：

- error over time
- steering over time

帮助观察：

- oscillation
- overshoot
- damping
- stability

---

# Part XV - Beyond PID

## 33. PID 的 Limit

Slides 指出：

> PID only reacts to your error right now.

它不知道：

- robot physics
- constraints
- obstacles
- future moves

所以它是：

> reactive controller。

---

## 34. Pure Pursuit

分类：

> **Geometric**

核心：

> Pick a point ahead and steer toward it.

和 Lecture 10 的 lookahead 思想有关。

---

## 35. LQR

分类：

> **Optimal**

Slides 的解释：

> Give it your robot's physics — math picks the best gains for you.

---

## 36. MPC

分类：

> **Predictive**

Slides 的解释：

> Try many possible future moves, pick the best safe one, repeat.

---

# 37. 为什么 PID 仍然重要？

Slides 最后的观点：

> PID 仍然运行在大量 real-world robots 上。

原因：

- simple
- fast
- interpretable
- zero model required

---

# Part XVI - Course Wrap-Up

## 38. Perception

课程内容：

- Motion & Sensor Models
- Particle Filter
- Labs 2–5

核心问题：

> Where is the robot?

---

## 39. Planning

课程内容：

- C-Space
- PRM
- Dijkstra
- LazySP
- Labs 7–9

核心问题：

> What path should the robot take?

---

## 40. Control

课程内容：

- Lookahead
- Frenet Frame
- PD Control
- Labs 10–11

核心问题：

> How do we actually follow the path?

---

# 41. 整门课程的闭环

```text
SENSORS
   ↓
PERCEPTION
   ↓
PLANNING
   ↓
CONTROL
   ↓
ACTUATORS
```

同时还有 feedback：

```text
Control input u
→ Perception

Perception live pose
→ Control
```

所以这是：

> closed-loop robotics system。

---

# Part XVII - Lecture 10 → 11

## 42. Lecture 10

主要讲：

- reference path
- reference selection
- lookahead
- Frenet Frame
- tracking error

---

## 43. Lecture 11

继续讲：

> **如何从 tracking error 得到 steering command？**

答案：

- PID intuition
- why PD for MuSHR
- analytical $\dot e_{ct}$
- PD tuning

---

# Part XVIII - 最容易混淆的概念

## 44. P ≠ PD

P：

$$
e_{ct}
$$

PD：

$$
e_{ct}
+
\dot e_{ct}
$$

所以 PD 可以 damping overshoot。

---

## 45. I ≠ D

I：

> accumulated past error

D：

> current error rate / trend

---

## 46. Integral 不是越多越好

Integral 可以解决 constant bias，

但也可能产生：

> integral windup。

所以 simulation 中可以不用。

---

## 47. $\dot e_{ct}$ 不等于 noisy finite difference

Lecture 11 最终使用：

$$
\boxed{
\dot e_{ct}
=
v\sin(\theta-\theta_{ref})
}
$$

而不是 finite difference。

---

# Part XIX - Exam / Lab Focus

## 48. PID Formula

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_i\int e_{ct}dt
+
K_d\dot e_{ct}
\right)
}
$$

---

## 49. P 的两个问题

1. overshoot / oscillation
2. constant disturbance 下 steady-state error

---

## 50. Integral

作用：

> eliminate persistent bias / steady-state error

风险：

> integral windup

---

## 51. Derivative

作用：

> damp overshoot / oscillation

---

## 52. Lab 11

使用：

$$
\boxed{
K_i=0
}
$$

所以是：

> PD controller。

---

## 53. Cross-Track Derivative

$$
\boxed{
\dot e_{ct}
=
v\sin(\theta-\theta_{ref})
}
$$

---

## 54. Complete PD Law

$$
\boxed{
\delta
=
-
\left(
K_p e_{ct}
+
K_d v\sin(\theta-\theta_{ref})
\right)
}
$$

---

## 55. Tuning

### $K_p$ too small

sluggish

### $K_p$ too large

overshoot / oscillation

### $K_d$ too small

underdamped

### $K_d$ just right

critically damped

### $K_d$ too large

overdamped / sluggish

---

# Key Takeaways

> [!summary]
> 1. Lecture 11 的主题是 **Control II + Farewell**。
> 2. 这节完成 Control Loop 的第 4 步：compute control law。
> 3. MuSHR control：
>
> $$
> u=[v,\delta]^T
> $$
>
> 其中 speed 来自 reference，steering 由 PID / PD 算。
> 4. Lecture 11 重点把 $e_{ct}$ 转成 steering angle。
> 5. PID：
>
> $$
> \delta
> =
> -
> \left(
> K_p e_{ct}
> +
> K_i\int e_{ct}dt
> +
> K_d\dot e_{ct}
> \right)
> $$
>
> 6. P = current error。
> 7. I = accumulated past error。
> 8. D = error-rate damping。
> 9. Minus sign 保证 steering correction 朝 error 的反方向。
> 10. P alone 会 overshoot / oscillate。
> 11. P alone 无法完全抵消 constant disturbance。
> 12. I 可以消除 persistent bias，但可能 integral windup。
> 13. D 可以减少 overshoot 和 oscillation。
> 14. Lab 11 使用 PD，而不是 full PID。
> 15. 不推荐 noisy finite-difference derivative。
> 16. Analytical derivative：
>
> $$
> \dot e_{ct}
> =
> v\sin(\theta-\theta_{ref})
> $$
>
> 17. Complete PD：
>
> $$
> \delta
> =
> -
> \left(
> K_p e_{ct}
> +
> K_d v\sin(\theta-\theta_{ref})
> \right)
> $$
>
> 18. $K_p$ 控制 responsiveness。
> 19. $K_d$ 像 shock absorber，控制 damping。
> 20. Manual tuning：先调 $K_p$，再加 $K_d$ 抑制 overshoot。
> 21. Beyond PID，slides 简介了 Pure Pursuit、LQR、MPC。
> 22. 最后一页课程总结把 Perception、Planning、Control、Sensors、Actuators 连成完整闭环。

---

# Review Questions

### Q1. What is the control input for MuSHR?

$$
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

### Q2. What does Lecture 11 control directly?

Steering angle：

$$
\delta
$$

from cross-track error。

### Q3. What is the PID law?

$$
\delta
=
-
\left(
K_p e_{ct}
+
K_i\int e_{ct}dt
+
K_d\dot e_{ct}
\right)
$$

### Q4. Why is there a minus sign?

因为 steering 要把 robot 拉向 path，而不是继续远离 path。

### Q5. What are the two P-only problems?

- overshoot / oscillation
- steady-state error under constant disturbance

### Q6. What does Integral solve?

Persistent disturbance / steady-state error。

### Q7. What is Integral Windup?

过去 error 累积过大，即使当前 error 已变小，I term 仍持续产生过大 correction。

### Q8. What does Derivative solve?

Overshoot / oscillation。

### Q9. Why does Lab 11 use PD?

因为 simulation 没有 constant wind/bias，而且 I term 会增加 tuning difficulty 和 windup risk。

### Q10. What is the analytical cross-track derivative?

$$
\dot e_{ct}
=
v\sin(\theta-\theta_{ref})
$$

### Q11. What is the complete PD law?

$$
\delta
=
-
\left(
K_p e_{ct}
+
K_d v\sin(\theta-\theta_{ref})
\right)
$$

### Q12. What happens when $K_p$ is too small?

Sluggish response。

### Q13. What happens when $K_p$ is too large?

Overshoot / oscillation，甚至可能 unstable。

### Q14. What does $K_d$ act like?

A shock absorber / damping term。

### Q15. What is the tuning recipe?

1. Set $K_d=0$
2. Increase $K_p$ until brisk response and just beginning to oscillate
3. Increase $K_d$ until tracking becomes smooth

### Q16. What controllers beyond PID does the lecture mention?

- Pure Pursuit
- LQR
- MPC

---

# One-Line Memory

> **Lecture 11 = 用 PID/PD 把 Frenet cross-track error 转成 steering command：P 根据当前位置误差纠偏，I 记住长期 bias，D 根据误差变化趋势抑制 overshoot；Lab 11 最终使用 $\delta=-(K_p e_{ct}+K_d v\sin(\theta-\theta_{ref}))$，再通过调 $K_p$ 和 $K_d$ 获得快速又稳定的 path tracking。**

---

# Connections

- [[Control]]
- [[Feedback Control]]
- [[PID Control]]
- [[PD Control]]
- [[Frenet Frame]]
- [[Cross-Track Error]]
- [[Trajectory Tracking]]
- [[MuSHR]]
- [[Pure Pursuit]]
- [[LQR]]
- [[MPC]]
- [[Lecture 10 - Control I]]
