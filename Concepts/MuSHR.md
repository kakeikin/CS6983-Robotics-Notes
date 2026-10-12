---
topic: MuSHR
course: CS6983 Computational Robotics
tags:
  - robotics
  - mushr
  - non-holonomic
  - kinematics
  - motion-model
  - localization
  - particle-filter
status: reviewing
---

# MuSHR

## 1. 一句话理解

**MuSHR** 是 CS6983 中使用的机器人平台。

课程 slides 将它展开为：

**Multi-Agent System for Non-Holonomic Racing**

它是一种四轮、小型赛车式机器人平台，用来学习和实现：

- [[State Estimation]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Particle Filter]]
- localization
- planning
- control

在这门课里，重点不是硬件本身，而是：

> **如何用计算方法描述机器人怎么动、机器人在哪里、机器人如何根据 sensor data 更新自己的状态估计。**

---

# 2. MuSHR 在这门课里的角色

Lecture 1 先建立机器人总体结构：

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

MuSHR 就是课程里承载这些 robotics concepts 的具体平台。

CS6983 是：

**Computational Robotics**

所以课程强调：

> 不要求学生必须实际操作实体 MuSHR 硬件。

主要实验工作通过课程提供的计算环境 / simulation 完成。

因此你可以把 MuSHR 理解成：

> **把机器人学概率模型、运动学、localization 和 planning 算法落地的统一载体。**

---

# 3. 为什么使用一个 Car-Like Robot？

MuSHR 不是可以向任意方向移动的点机器人。

它更像一辆小车：

- 有 forward/backward motion
- 有 steering
- 不能随意横向平移
- 转弯受到车辆几何结构约束

这正适合用来学习：

- vehicle kinematics
- steering geometry
- uncertainty
- localization
- non-holonomic motion

---

# 4. 什么是 Non-Holonomic？

> [!note]
> “MuSHR = Multi-Agent System for Non-Holonomic Racing” 是课程 slides 明确给出的名称。
> 下面对 non-holonomic 的解释是一般机器人学背景，用来帮助理解这个词。

**Non-holonomic** 可以直觉理解成：

> 机器人虽然有多个 position / orientation 变量，但并不能瞬间沿任意方向移动。

例如一辆普通汽车：

```text
可以向前
可以向后
可以转弯

但不能直接横着平移
```

也就是说：

```text
      ↑ forward
      │
      🚗 → 不能直接瞬移到右边
```

要想去右边，必须：

```text
forward
→ steer
→ follow an arc
→ change position + heading
```

所以 MuSHR 的运动受到：

**motion constraints**

限制。

---

# 5. MuSHR 的 State

在课程 Motion Model 中，MuSHR 的 planar state 可以写成：

$$
\boxed{
\mathbf{x}_t=
\begin{bmatrix}
x_t\\
y_t\\
\theta_t
\end{bmatrix}
}
$$

其中：

### $x_t$

robot 在世界坐标系中的 x-coordinate。

### $y_t$

robot 在世界坐标系中的 y-coordinate。

### $\theta_t$

robot heading / orientation。

所以一个 MuSHR state 可以理解成：

```text
我在哪里？
+
我朝哪个方向？
```

---

# 6. 为什么 Heading 很重要？

对于普通 point：

```text
(x, y)
```

也许足够描述位置。

但对于 car-like robot：

$$
(x,y,\theta)
$$

中的：

$$
\theta
$$

非常重要。

因为同样在：

$$
(x,y)
$$

如果朝向不同：

```text
→
↑
←
↓
```

下一步能到达的位置完全不同。

所以：

> MuSHR 的 future motion 强烈依赖 heading。

---

# 7. MuSHR 的 Control Input

Lecture 3 中 control input 写成：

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

### $v$

speed。

表示机器人前进 / 后退有多快。

### $\delta$

steering angle。

表示前轮 steering 程度。

所以：

```text
v      → 决定走多快
delta  → 决定往哪个方向弯
```

---

# 8. 一个最简单的直觉

如果：

$$
\delta=0
$$

意味着：

> steering wheel 基本是直的。

机器人近似：

```text
────────────→
```

直线运动。

如果：

$$
\delta>0
$$

或者：

$$
\delta<0
$$

机器人会沿弧线转弯。

所以：

> MuSHR 不是“直接指定 x、y 去哪里”，而是通过 speed + steering 产生轨迹。

---

# 9. Kinematic Model vs Dynamic Model

Lecture 3 区分两个模型。

## Kinematic Model

描述：

> wheel speed / steering 如何产生 robot velocity 和 pose change。

关注：

```text
怎么运动
```

而不是导致运动的 force。

## Dynamic Model

描述：

> wheel torque 如何产生 acceleration。

会进一步涉及：

- force
- torque
- mass
- inertia
- tire dynamics
- friction

---

# 10. 为什么 MuSHR 使用 Kinematic Model？

课程明确选择：

$$
\boxed{\text{Kinematic Model}}
$$

而忽略更复杂 dynamics。

Lecture 3 给出的理由是：

> 假设 wheel actuators 可以直接设置 speed。

这样可以避免建模大量复杂物理过程。

---

# 11. 课程对 MuSHR 做出的重要假设

Lecture 3 进一步假设：

- wheels roll on hard ground
- ground is flat
- ground is horizontal
- wheels do not slip

也就是：

```text
硬地面
+
平地
+
水平
+
无打滑
```

这些 assumption 使 vehicle model 简化很多。

---

# 12. 为什么要做这些 Assumptions？

真实世界中的 car motion 非常复杂。

可能受到：

- tire deformation
- friction variation
- surface roughness
- actuator imperfections
- wheel slip
- communication delay

影响。

如果全部精确建模：

> computational cost 会很高。

课程的核心设计理念是：

$$
\boxed{
\text{simple model + stochasticity}
}
$$

也就是：

> 使用简单 kinematic model 描述主要 motion，再用 probability/noise 表示现实世界的不完美。

---

# 13. MuSHR 的几何参数

车辆运动模型中一个重要参数是：

$$
L
$$

表示：

> robot length / wheelbase-related vehicle length parameter

Lecture 3 的 Equations of Motion 明确依赖 $L$。

直觉：

> 车辆长度会影响转弯能力。

相同 steering angle 下：

```text
短车 → 更容易急转
长车 → turning radius 更大
```

---

# 14. Turning Radius

对于课程使用的 car-like geometry，可以理解：

$$
R=
\frac{L}{\tan\delta}
$$

其中：

- $R$：turning radius
- $L$：vehicle length / wheelbase parameter
- $\delta$：steering angle

当 $\delta\to0$ 时：

$$
R\to\infty
$$

也就是：

> turning radius 无限大，运动近似直线。

当 $|\delta|$ 增大时：

> turning radius 变小，转弯更急。

当 $L$ 增大时：

> turning radius 增大，长车更难急转。

---

# 15. MuSHR 的 Equations of Motion

课程将 motion 写成：

$$
\boxed{
x_t=f(x_{t-1},u)
}
$$

其中 state：

$$
(x,y,\theta)
$$

control：

$$
(v,\delta)
$$

---

# 16. Step 1：更新 Heading

Lecture 3 给出的 heading update：

$$
\boxed{
\theta_t
=
\theta_{t-1}
+
\frac{v}{L}
\tan(\delta)
\Delta t
}
$$

Lecture 3 特别强调：

> **必须先计算新的 $\theta_t$。**

因为新的 $x_t$ 和 $y_t$ 都依赖它。

---

# 17. Step 2：更新 x

$$
\boxed{
x_t
=
x_{t-1}
+
\frac{L}{\tan\delta}
\left(
\sin\theta_t
-
\sin\theta_{t-1}
\right)
}
$$

---

# 18. Step 3：更新 y

$$
\boxed{
y_t
=
y_{t-1}
+
\frac{L}{\tan\delta}
\left(
\cos\theta_{t-1}
-
\cos\theta_t
\right)
}
$$

这些公式描述：

> MuSHR 在恒定 speed / steering 的短时间段内沿圆弧运动。

---

# 19. Deterministic MuSHR Model 还不够

如果只使用：

$$
x_t=f(x_{t-1},u_t)
$$

那么：

> 同一个 state + 同一个 control 永远得到同一个结果。

这与真实机器人不符。

现实中，即使 control command 一样，机器人最终 pose 也会略有不同。

因此 Motion Model 必须变成：

$$
\boxed{
P(x_t|x_{t-1},u_t)
}
$$

---

# 20. MuSHR 为什么需要 Probabilistic Motion Model？

课程列出两类误差。

## Control Error

例如：

- voltage discretization
- communication lag

即：

$$
u_{\text{commanded}}
\neq
u_{\text{actual}}
$$

## Model Error

例如：

- tire deformation
- actuator imperfections

即使 control 正确，mathematical model 本身仍然不能完美表示真实车辆。

---

# 21. Full Noisy Motion Model

完整流程：

```text
Control u
    ↓
Sample Control Error
    ↓
Noisy Control u'
    ↓
Apply Equations of Motion
    ↓
Predicted State x'_t
    ↓
Sample Model Error
    ↓
Final Noisy State x''_t
```

---

# 22. Control Noise

原 control：

$$
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

加入 noise：

$$
v'
\sim
\mathcal N(v,\sigma_v^2)
$$

$$
\delta'
\sim
\mathcal N(\delta,\sigma_\delta^2)
$$

得到：

$$
u'=
\begin{bmatrix}
v'\\
\delta'
\end{bmatrix}
$$

---

# 23. Apply EOM

然后：

$$
x'_t
=
f(x_{t-1},u')
$$

也就是：

> 用 noisy controls 通过 MuSHR kinematics 得到 predicted pose。

---

# 24. Model Noise

最后：

$$
\boxed{
x''_t
\sim
\mathcal N
\left(
x'_t,
\operatorname{diag}
(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
)
\right)
}
$$

最终 $x''_t$ 就是一次：

$$
P(x_t|u_t,x_{t-1})
$$

的 sample。

---

# 25. MuSHR Motion Model 的 Noise Parameters

### Control Noise

$$
\sigma_v
$$

speed uncertainty。

$$
\sigma_\delta
$$

steering uncertainty。

### Model Noise

$$
\sigma_x
$$

x-position uncertainty。

$$
\sigma_y
$$

y-position uncertainty。

$$
\sigma_\theta
$$

heading uncertainty。

课程指出这些就是 lab 中需要 tune 的 model parameters。

---

# 26. MuSHR 和 Localization

MuSHR 的核心课程问题之一：

> **机器人现在在哪里？**

这叫：

[[Localization]]

或：

[[State Estimation]]

机器人维护：

$$
Bel(x_t)
$$

也就是：

> 对 MuSHR 当前 pose 的 probability distribution。

---

# 27. HMM 中的 MuSHR

HMM update：

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

其中：

### MuSHR Motion Model

$$
P(x_t|x_{t-1},u_t)
$$

利用车辆 kinematics + noise。

### Sensor Model

$$
P(z_t|x_t)
$$

利用 sensor observation 判断 state hypothesis 是否合理。

---

# 28. MuSHR 和 LIDAR

课程后续使用 [[LIDAR]] 构建 Sensor Model。

所以 localization 的逻辑是：

```text
MuSHR executes control
        ↓
Motion Model predicts pose
        ↓
LIDAR obtains scan
        ↓
Sensor Model evaluates pose
        ↓
Belief corrected
```

也就是：

$$
\boxed{
\text{Move}
+
\text{Sense}
=
\text{Estimate State}
}
$$

---

# 29. MuSHR 和 Particle Filter

由于 MuSHR state：

$$
(x,y,\theta)
$$

是 continuous 的，完整 belief 很难精确表示。

因此课程用：

[[Particle Filter]]

用许多 particles 表示：

> MuSHR 可能处于哪些 pose。

每个 particle：

$$
x_t^{(i)}
=
(x^{(i)},y^{(i)},\theta^{(i)})
$$

就是一个 MuSHR pose hypothesis。

---

# 30. Particle Filter 中 MuSHR 怎么更新？

## Step 1：Motion Update

每个 MuSHR particle：

$$
x_{t-1}^{(i)}
$$

通过 Motion Model 传播：

$$
x_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
$$

## Step 2：Sensor Update

利用 LIDAR：

$$
P(z_t|x_t^{(i)})
$$

为每个 particle 打分。

## Step 3：Resampling

使用：

[[Low-Variance Resampling]]

保留更合理的 MuSHR poses。

---

# 31. MuSHR 把前五节课串起来

## Lecture 1

MuSHR 是 robotics platform。

## Lecture 2

问题：

> MuSHR 到底在哪里？

建立 [[Hidden Markov Model]] 和 [[State Estimation]]。

## Lecture 3

问题：

> MuSHR 执行 speed + steering 后会怎么移动？

建立 [[Motion Model]]。

## Lecture 4

问题：

> 如果 MuSHR 在某个 pose，它应该看到什么 LIDAR scan？

建立 [[Sensor Model]]。

## Lecture 5

问题：

> Continuous MuSHR belief 怎么在计算机中表示？

建立 [[Particle Filter]] 和 [[Low-Variance Resampling]]。

---

# 32. 一条完整知识链

```text
MuSHR
  ↓
State = (x, y, theta)
  ↓
Control = (v, delta)
  ↓
Kinematic Model
  ↓
Noisy Motion Model
  ↓
HMM Prediction
  ↓
LIDAR Sensor Model
  ↓
HMM Correction
  ↓
Particle Filter
  ↓
Localization
```

---

# 33. MuSHR 和 Sense–Plan–Act

对于 MuSHR：

## Sense

利用 sensor data 构建对 robot/world 的理解。

## Plan

根据 robot pose、map 和 goal 选择 path / motion。

## Act

将 path 转换成 speed 和 steering control commands。

---

# 34. 为什么 MuSHR 很适合学习 Robotics？

从课程内容看，它能把很多抽象理论变成同一个机器人问题：

### Probability

$$
Bel(x_t)
$$

### Geometry

车辆沿 curved path 转弯。

### Kinematics

$$
x_t=f(x_{t-1},u)
$$

### Bayesian Estimation

Prediction + Correction。

### Sampling

Particle Filter。

### Sensors

LIDAR measurement likelihood。

因此 MuSHR 的价值不只是“一个小车”，而是：

> **整门 Computational Robotics 中各种数学和算法概念的统一实验对象。**

---

# 35. 最容易混淆的几个地方

## 误区 1：MuSHR state 只有 x、y

不对。

课程中的 planar pose 是：

$$
(x,y,\theta)
$$

heading 不能忽略。

## 误区 2：Control 是直接指定 next x、y

不对。

control 是：

$$
(v,\delta)
$$

next state 由 vehicle kinematics 产生。

## 误区 3：EOM 就是完整 Motion Model

不对。

EOM：

$$
x_t=f(x_{t-1},u_t)
$$

只是 deterministic model。

真正 localization 需要：

$$
P(x_t|x_{t-1},u_t)
$$

所以需要加入 uncertainty。

## 误区 4：MuSHR 可以直接横移

作为 car-like / non-holonomic racing platform，它的运动受到 steering geometry 限制。

## 误区 5：Particle 是不同的 MuSHR 实体

不是。

Particle 是：

> 同一个 MuSHR 当前 pose 的一个 hypothesis。

---

# 36. 考试 / Lab 最需要记的内容

### State

$$
\boxed{
x_t=(x,y,\theta)
}
$$

### Control

$$
\boxed{
u=(v,\delta)
}
$$

### Deterministic Motion

$$
\boxed{
x_t=f(x_{t-1},u)
}
$$

### Probabilistic Motion

$$
\boxed{
P(x_t|x_{t-1},u_t)
}
$$

### Sensor Likelihood

$$
\boxed{
P(z_t|x_t)
}
$$

### HMM

$$
\boxed{
Bel(x_t)
=
\eta P(z_t|x_t)
\sum
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

### Particle Filter

```text
Move
→ Weight
→ Resample
```

---

# Key Takeaways

> [!summary]
> 1. MuSHR = **Multi-Agent System for Non-Holonomic Racing**。
> 2. 它是 CS6983 使用的 robotics platform。
> 3. 课程是 Computational Robotics，因此不要求必须操作实体 hardware。
> 4. MuSHR 是 car-like robot，运动受 steering geometry 约束。
> 5. 课程 planar state：
>
> $$
> (x,y,\theta)
> $$
>
> 6. Control：
>
> $$
> (v,\delta)
> $$
>
> 7. 课程忽略复杂 dynamics，主要使用 kinematic model。
> 8. 假设 wheels 在 hard、flat、horizontal ground 上无滑动滚动。
> 9. Equations of Motion 先更新 $\theta$，再更新 $x,y$。
> 10. Deterministic kinematics 还不够，需要 control noise + model noise。
> 11. MuSHR Motion Model 是：
>
> $$
> P(x_t|x_{t-1},u_t)
> $$
>
> 12. LIDAR Sensor Model 是：
>
> $$
> P(z_t|x_t)
> $$
>
> 13. HMM 使用两者实现 Prediction + Correction。
> 14. Particle Filter 用 particles approximate MuSHR continuous pose belief。
> 15. MuSHR 是前五节课 Motion Model、Sensor Model、HMM、Particle Filter 的统一应用对象。

---

# Review Questions

### Q1. What does MuSHR stand for?

**Multi-Agent System for Non-Holonomic Racing**

### Q2. What is the MuSHR state used in the course?

$$
(x,y,\theta)
$$

### Q3. What is the control input?

$$
(v,\delta)
$$

### Q4. Why is $\theta$ necessary?

Because a car-like robot's future motion depends on its heading.

### Q5. Why does the course use a kinematic model?

Because it simplifies the robot motion by mapping speed/steering to pose change while ignoring detailed dynamics.

### Q6. What assumptions does the course make?

Wheels roll:

- on hard ground
- on flat ground
- on horizontal ground
- without slipping

### Q7. Why is deterministic kinematics not enough?

Because real motion contains control error and model error.

### Q8. What does the Motion Model represent?

$$
P(x_t|x_{t-1},u_t)
$$

### Q9. What does the Sensor Model represent?

$$
P(z_t|x_t)
$$

### Q10. How does Particle Filter apply to MuSHR?

Each particle is a possible MuSHR pose; Motion Model moves particles, Sensor Model weights them, and resampling keeps likely poses.

---

# One-Line Memory

> **MuSHR 是一个 car-like non-holonomic robotics platform；课程用 $(x,y,\theta)$ 表示它的 pose，用 $(v,\delta)$ 控制它，再通过 noisy kinematics、LIDAR、HMM 和 Particle Filter 完成 localization。**

---

# Connections

- [[Computational Robotics]]
- [[Sense, Plan, Act]]
- [[State Estimation]]
- [[Localization]]
- [[Hidden Markov Model]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Particle Filter]]
- [[Low-Variance Resampling]]
- [[LIDAR]]
- [[Robot Kinematics]]
- [[Lecture 01 - Welcome + Intro to Computational Robotics]]
- [[Lecture 03 - Motion Models]]
- [[Lecture 04 - Sensor Models]]
- [[Lecture 05 - HMMs and Particle Filters]]
