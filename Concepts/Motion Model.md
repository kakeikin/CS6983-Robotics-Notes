---
topic: Motion Model
course: CS6983 Computational Robotics
tags:
  - robotics
  - motion-model
  - state-estimation
  - HMM
  - kinematics
  - probability
status: reviewing
---

# Motion Model

## 1. 一句话理解

**Motion Model（运动模型）**描述：

> 如果机器人上一时刻在 $x_{t-1}$，并执行了控制输入 $u_t$，那么下一时刻可能在哪里？

概率形式：

$$
\boxed{
P(x_t\mid u_t,x_{t-1})
}
$$

它也可以叫：

- State Transition Probability
- Dynamics Model

在 [[Hidden Markov Model]] / [[State Estimation]] 中，它负责 **Prediction / Control Update**。

---

# 2. Motion Model 在 HMM 里的位置

HMM belief update：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
\,dx_{t-1}
$$

其中：

$$
P(x_t|x_{t-1},u_t)
$$

就是 Motion Model。

它负责：

> 根据机器人执行的 action，把上一时刻的 belief 向前传播。

因此可以记成：

```text
Previous Belief
Bel(x_(t-1))
      ↓
Control u_t
      ↓
Motion Model
      ↓
Predicted Belief
Bel_bar(x_t)
```

---

# 3. 为什么 Motion Model 必须是 Probabilistic？

如果物理规律已知，看起来似乎可以直接写：

$$
x_t=f(x_{t-1},u_t)
$$

但现实世界不是完美的。

Lecture 3 强调：

> Stochasticity 用来吸收 model error、actuation error 等真实世界的不确定性。

例如：

- voltage discretization
- communication lag
- actuator imperfections
- tire deformation
- simplified physics

因此：

$$
u_{\text{commanded}}
\neq
u_{\text{actual}}
$$

而且即使实际 control 已知，我们使用的 physical model 也仍然只是现实的近似。

---

# 4. 一个好的 Motion Model

课程里的核心思想：

> **simple model + stochasticity**

原因有两个：

### 1. 要能容纳 unknown unknowns

模型不应该过度自信。

### 2. 要 computationally cheap

HMM / Particle Filter 会反复调用 Motion Model。

如果有很多 particles：

```text
particle 1 → motion model
particle 2 → motion model
particle 3 → motion model
...
```

Motion Model 会被执行大量次数。

所以课程选择：

> 一个简单、快速、带随机性的模型。

---

# 5. Kinematic Model vs Dynamic Model

Lecture 3 区分：

## Kinematic Model

描述：

> wheel speeds 如何映射到 robot velocity / motion。

## Dynamic Model

描述：

> wheel torques 如何映射到 robot acceleration。

对于 MuSHR，课程采用：

$$
\boxed{\text{Kinematic Model}}
$$

并做出简化假设：

- wheel actuators 可以直接设置 speed
- wheels 在 hard, flat, horizontal ground 上滚动
- 不考虑 slipping

---

# 6. Robot State

MuSHR 的 planar state：

$$
\mathbf{x}_t=
\begin{bmatrix}
x_t\\
y_t\\
\theta_t
\end{bmatrix}
$$

其中：

- $x_t$：x-coordinate
- $y_t$：y-coordinate
- $\theta_t$：heading

> [!warning]
> $\mathbf{x}_t$ 表示整个 state；
> 单独的 $x_t$ 也可能表示 x-coordinate。
> 课程 slides 特别提醒不要混淆。

---

# 7. Control Input

课程中的 control：

$$
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

其中：

- $v$：speed
- $\delta$：steering angle

另外还有：

- $L$：robot length / wheelbase
- $\Delta t$：time step

---

# 8. Deterministic Equations of Motion

在加入 noise 前，先建立：

$$
x_t=f(x_{t-1},u)
$$

对于课程使用的车辆模型：

## Step 1：先更新 heading

$$
\boxed{
\theta_t
=
\theta_{t-1}
+
\frac{v}{L}\tan(\delta)\Delta t
}
$$

Slides 特别强调：

> **必须先计算新的 $\theta_t$。**

因为新的 $x_t$ 和 $y_t$ 都依赖它。

---

## Step 2：更新 x-coordinate

$$
\boxed{
x_t
=
x_{t-1}
+
\frac{L}{\tan\delta}
\left(
\sin\theta_t-\sin\theta_{t-1}
\right)
}
$$

---

## Step 3：更新 y-coordinate

$$
\boxed{
y_t
=
y_{t-1}
+
\frac{L}{\tan\delta}
\left(
\cos\theta_{t-1}-\cos\theta_t
\right)
}
$$

---

# 9. 为什么 EOM 还不是完整 Motion Model？

Equations of Motion 是：

$$
x_t=f(x_{t-1},u_t)
$$

这是 **deterministic** 的。

也就是说，同样的：

- previous state
- control input

永远得到同一个 next state。

但真正的 Motion Model 要描述：

$$
P(x_t|u_t,x_{t-1})
$$

也就是：

> **一个 probability distribution，而不是单一位置。**

所以必须加入 noise。

---

# 10. 两类误差

课程把主要随机性分为：

## 1. Control Error

例如：

- voltage discretization
- communication lag

特点：

> control 本身没有被精确执行。

所以 noise 加在 EOM **之前**。

---

## 2. Model Error

例如：

- tire deformation
- actuator imperfections

特点：

> 即使输入 control 正确，我们的 mathematical model 仍然不能完美描述真实世界。

所以 noise 加在 EOM **之后**。

---

# 11. Full Noisy Motion Model

完整流程非常重要：

```text
Original Control u
        ↓
Add Control Noise
        ↓
Noisy Control u'
        ↓
Equations of Motion
        ↓
Predicted State x'_t
        ↓
Add Model Noise
        ↓
Final Noisy State x''_t
```

---

# 12. Step 1：Sample Control Error

原始 control：

$$
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

生成 noisy control：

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

因此：

$$
u'=
\begin{bmatrix}
v'\\
\delta'
\end{bmatrix}
$$

---

# 13. Step 2：Apply EOM to Noisy Controls

使用：

$$
u'
$$

代替原始：

$$
u
$$

计算：

$$
\boxed{
x'_t=f(x_{t-1},u')
}
$$

此时得到的是：

> 已考虑 control error 的 predicted state。

---

# 14. Step 3：Sample Model Error

然后再对 predicted state 加 model noise：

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

最终：

$$
x''_t
$$

就是 Motion Model 的一次随机 sample。

---

# 15. Motion Model 的 5 个主要 Noise Parameters

## Control Noise

### $\sigma_v$

speed uncertainty。

### $\sigma_\delta$

steering uncertainty。

---

## Model / State Noise

### $\sigma_x$

x-position uncertainty。

### $\sigma_y$

y-position uncertainty。

### $\sigma_\theta$

heading uncertainty。

Lecture 3 说明这些就是模型中需要 tune 的参数。

---

# 16. 每个参数的直觉

### $\sigma_v$ 增大

particles 沿前后方向 spread 更明显。

### $\sigma_\delta$ 增大

转向差异更大，轨迹更容易形成扇形 spread。

### $\sigma_x,\sigma_y$ 增大

position uncertainty 增加。

### $\sigma_\theta$ 增大

heading uncertainty 增加。

heading 很重要，因为角度误差经过运动后可以进一步放大 position error。

---

# 17. Motion Model 和 Particle Filter

在 [[Particle Filter]] 中，每个 particle：

$$
x_{t-1}^{(i)}
$$

都通过 Motion Model 更新：

$$
\boxed{
x_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
}
$$

也就是说：

> 每一个 particle 都代表一个 state hypothesis，然后根据 control 和 motion uncertainty 向前传播。

所以 Motion Model 可以记成：

> **Move the hypotheses.**

---

# 18. 最重要的流程

```text
x_(t-1)
   +
u_t
   ↓
Control Noise
   ↓
u'_t
   ↓
Equations of Motion
   ↓
x'_t
   ↓
Model Noise
   ↓
x''_t
```

其中：

$$
x''_t
\sim
P(x_t|u_t,x_{t-1})
$$

---

# 19. Motion Model vs Sensor Model

| | Motion Model | Sensor Model |
| --- | --- | --- |
| Probability | $P(x_t|x_{t-1},u_t)$ | $P(z_t|x_t)$ |
| Input | previous state + action | state + measurement |
| Question | 动完以后可能在哪里？ | 在这里看到这个 measurement 合理吗？ |
| HMM Role | Prediction | Correction |
| Particle Filter | Move particles | Weight particles |

---

# Key Takeaways

> [!summary]
> 1. Motion Model：
>
> $$
> P(x_t|u_t,x_{t-1})
> $$
>
> 2. 它描述机器人执行 control 后 next state 的 probability distribution。
> 3. MuSHR 使用 simplified kinematic model。
> 4. Deterministic EOM 本身不够，因为现实世界有 uncertainty。
> 5. Control noise 在 EOM 之前加入。
> 6. Model noise 在 EOM 之后加入。
> 7. 完整流程：
>
> `Control Noise → EOM → Model Noise`
>
> 8. Motion Model 是 HMM 的 Prediction component。
> 9. 在 Particle Filter 中，它负责移动每个 particle。
> 10. 课程中的核心设计思想是：
>
> **simple model + stochasticity**

---

# Review Questions

### Q1. What is a Motion Model?

$$
P(x_t|u_t,x_{t-1})
$$

给定 previous state 和 control 后，对 next state 的概率分布。

### Q2. Why is it probabilistic?

因为有 control error、model error 和真实世界无法完全建模的不确定性。

### Q3. Why not use only Equations of Motion?

因为 EOM 是 deterministic，而 Motion Model 需要产生 distribution。

### Q4. Where is control noise added?

在 EOM **之前**。

### Q5. Where is model noise added?

在 EOM **之后**。

### Q6. What does the Motion Model do in a Particle Filter?

把每个 previous particle propagate 到新的 possible state。

---

# One-Line Memory

> **Motion Model = 根据上一状态和控制命令，加入控制误差与模型误差，预测机器人下一时刻可能出现在哪里。**

---

# Connections

- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Particle Filter]]
- [[Sensor Model]]
- [[Gaussian Distribution]]
- [[Robot Kinematics]]
- [[Lecture 03 - Motion Models]]
