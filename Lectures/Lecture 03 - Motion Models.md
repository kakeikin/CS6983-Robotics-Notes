---
course: CS6983
semester: Fall 2026
lecture: 3
topic: Motion Models
tags:
  - robotics
  - motion-model
---
---
course: CS6983 Computational Robotics
lecture: 3
topic: Motion Models
tags:
  - robotics
  - motion-model
  - state-estimation
  - HMM
status: reviewing
---

# Lecture 03 - Motion Models

## 1. Big Picture

这节课的核心问题：

> 给定上一时刻状态 $x_{t-1}$ 和控制输入 $u_t$，
> 如何描述机器人下一时刻可能出现在哪里？

目标是构建：

$$
P(x_t \mid u_t, x_{t-1})
$$

这个概率分布就是 **Motion Model**。

---

## 2. Connection to State Estimation

机器人不能准确知道自己的真实状态，因此维护：

$$
Bel(x_t)
$$

也就是对当前状态的概率分布。

HMM state estimation:

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

其中有两个关键模型：

- **Motion Model**

$$
P(x_t|x_{t-1},u_t)
$$

- **Sensor Model**

$$
P(z_t|x_t)
$$

> [!important]
> State estimation = Prediction + Correction

### Prediction

$$
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

根据 control input 推测机器人去了哪里。

### Correction

$$
Bel(x_t)
=
\eta P(z_t|x_t)\overline{Bel}(x_t)
$$

根据 sensor measurement 修正 prediction。

---

## 3. Why Do We Need a Probabilistic Motion Model?

如果物理规律是确定的，为什么不用：

$$
x_t=f(x_{t-1},u_t)
$$

直接计算？

因为现实中存在大量误差：

### Control Error
- voltage discretization 电压离散化
- communication lag
- actuator error 致动器错误

即：

$$
u_{\text{commanded}} \neq u_{\text{actual}}
$$

### Model Error
- tire deformation 轮胎变形
- wheel imperfections 车轮缺陷
- surface differences
- simplified physics

> [!quote]
> All models are wrong, but some are useful.

因此好的 motion model 通常采用：

**simple model + stochasticity** 随机性

同时还应该：
- computationally cheap
- 能处理 unknown unknowns
- 通常宁可稍微 overestimate uncertainty

---

## 4. MuSHR Motion Model

### Kinematic vs Dynamic Model

**Kinematic model** 运动学模型

描述：

wheel speed → robot velocity

**Dynamic model** 动态模型

描述：

wheel torque 力矩 → robot acceleration

MuSHR 使用 **kinematic model**。

假设：
- hard ground
- flat ground
- horizontal ground
- wheels do not slip
- actuator can approximately set speed directly

---

## 5. Robot State and Control

### State

$$
\mathbf{x}_t =
\begin{bmatrix}
x_t\\
y_t\\
\theta_t
\end{bmatrix}
$$

其中：

- $x$: x-coordinate
- $y$: y-coordinate
- $\theta$: heading

> [!warning]
> $\mathbf{x}_t$ 表示整个 state，
> 而其中的 $x_t$ 只是 x-coordinate。

### Control

$$
u =
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

其中：

- $v$: speed
- $\delta$: steering angle

其他重要参数：

- $L$: wheelbase / robot length
- $R$: turning radius
- $\Delta t$: timestep

---

## 6. Bicycle / Ackermann Geometry

转弯半径：

$$
R=\frac{L}{\tan\delta}
$$

直觉：

- $\delta \to 0$ → $R \to \infty$ → 直线行驶
- $\delta$ 增大 → $R$ 减小 → 转弯更急
- $L$ 增大 → $R$ 增大 → 长车更难急转

角速度：

$$
\omega = \frac{v}{R}
$$

代入 $R$：

$$
\omega = \frac{v}{L}\tan\delta
$$

因此：

$$
\Delta\theta
=
\frac{v}{L}\tan\delta\Delta t
$$

---

## 7. Equations of Motion

### Step 1: Update Heading

$$
\theta_t
=
\theta_{t-1}
+
\frac{v}{L}\tan(\delta)\Delta t
$$

> [!important]
> 需要先计算新的 $\theta_t$，
> 因为新的 $x_t$ 和 $y_t$ 都依赖它。

### Step 2: Update X

$$
x_t
=
x_{t-1}
+
\frac{L}{\tan\delta}
(\sin\theta_t-\sin\theta_{t-1})
$$

### Step 3: Update Y

$$
y_t
=
y_{t-1}
+
\frac{L}{\tan\delta}
(\cos\theta_{t-1}-\cos\theta_t)
$$

---

## 8. Why EOM Is Not Enough

Equations of Motion 是 deterministic：

$$
x_t=f(x_{t-1},u_t)
$$

同一个：

$$
x_{t-1},u_t
$$

永远得到同一个 $x_t$。

但真正的 motion model 应该是：

$$
P(x_t|x_{t-1},u_t)
$$

即一个 **distribution**。

所以需要加入 noise。

---

## 9. Full Noisy Motion Model

### Step 1: Add Control Noise

原始 control：

$$
u=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

采样 noisy control：

$$
v' \sim \mathcal N(v,\sigma_v^2)
$$

$$
\delta' \sim \mathcal N(\delta,\sigma_\delta^2)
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

### Step 2: Apply Equations of Motion

$$
x'_t=f(x_{t-1},u')
$$

---

### Step 3: Add Model Error

$$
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
$$

最终的：

$$
x''_t
$$

就是从：

$$
P(x_t|u_t,x_{t-1})
$$

中采样出来的一个 state。

---

## 10. Noise Parameters

### Control Noise

- $\sigma_v^2$: speed uncertainty
- $\sigma_\delta^2$: steering uncertainty

### Model Noise

- $\sigma_x^2$: x-position uncertainty
- $\sigma_y^2$: y-position uncertainty
- $\sigma_\theta^2$: heading uncertainty

这些参数需要在 Lab 中进行 tuning。

---

## 11. Motion Model as Particles

如果从相同：

$$
x_{t-1}
$$

和相同 control：

$$
u_t
$$

重复运行 motion model：

$$
x_t^{[1]},x_t^{[2]},...,x_t^{[N]}
$$

因为每次采样的 noise 不同，所以结果不同。

这些 sample 共同 approximates：

$$
P(x_t|u_t,x_{t-1})
$$

每一个 sample state 称为：

**particle**

这为之后的 [[Particle Filter]] 做准备。

---

# Key Takeaways

> [!summary]
> 1. Motion model 描述 $P(x_t|u_t,x_{t-1})$。
> 2. State estimation 分为 Prediction 和 Correction。
> 3. MuSHR 使用 simplified kinematic model。
> 4. Deterministic EOM 本身不能表示现实世界的不确定性。
> 5. Control noise 在 EOM 之前加入。
> 6. Model noise 在 EOM 之后加入。
> 7. 重复运行 noisy motion model 会生成 particles。
> 8. 整体思想：**simple model + stochasticity**。

---

# Exam / Review Questions

### Q1. What is a motion model?

$$
P(x_t|u_t,x_{t-1})
$$

它描述给定 previous state 和 control 后，next state 的概率分布。

### Q2. Why does the motion model need to be probabilistic?

因为存在 control error、model error 和无法完全建模的现实世界因素。

### Q3. What is the difference between control noise and model noise?

Control noise 在 EOM 之前加到 control input。

Model noise 在 EOM 之后加到 predicted state。

### Q4. Why does MuSHR use a kinematic model?

因为课程假设 actuator 可以直接设置速度，并忽略复杂 dynamics。

### Q5. What is a particle?

一次 probabilistic motion model 得到的 sample state。

---

# Connections

- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Sensor Model]]
- [[Bayes Rule]]
- [[Particle Filter]]
- [[Gaussian Distribution]]
- [[Robot Kinematics]]