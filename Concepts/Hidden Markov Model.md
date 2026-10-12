---
topic: Hidden Markov Model
course: CS6983 Computational Robotics
tags:
  - robotics
  - HMM
  - hidden-markov-model
  - state-estimation
  - localization
  - bayesian-network
  - belief
  - probability
status: reviewing
---

# Hidden Markov Model

## 1. 一句话理解

**Hidden Markov Model（HMM，隐马尔可夫模型）**是一种递归概率模型，用来处理：

> **系统真实状态看不见，但我们可以根据动作和观测，持续推断它当前可能处于什么状态。**

在 CS6983 中，它主要用于 [[State Estimation]] / [[Localization]]。

机器人真正的状态：

$$
x_t
$$

是 hidden 的；机器人直接得到的是：

- action / control：

$$
u_t
$$

- sensor measurement：

$$
z_t
$$

所以机器人真正维护的是：

$$
Bel(x_t)
$$

即当前 state 的 probability distribution。

---

# 2. 为什么叫 Hidden Markov Model？

## Hidden

机器人不能直接观察真实 state：

$$
x_t
$$

它只能观察：

$$
z_t
$$

并知道自己执行了：

$$
u_t
$$

因此 state 是 hidden / latent。

---

## Markov

课程中的 dependency 是：

$$
x_t
\text{ depends on }
x_{t-1}
\text{ and }
u_t
$$

也就是：

$$
\boxed{
P(x_t|x_{t-1},u_t)
}
$$

一旦 previous state 和 current action 已知，更早的 history 不需要直接进入当前 state transition。

---

## Model

HMM 用概率关系描述：

- state 如何随时间变化
- state 如何产生 measurement
- belief 如何根据 action 和 measurement 更新

---

# 3. 为什么机器人需要 HMM？

Lecture 2 的 fundamental problem：

> **Robot never observes the state directly.**

例如机器人真实 pose：

$$
x_t=
\begin{bmatrix}
x\
y\
\theta
\end{bmatrix}
$$

机器人不会直接得到一个绝对精确的 pose，而只能得到：

- LIDAR
- GPS
- camera
- encoder
- IMU

等 sensor measurements。

这些 measurement 只提供关于 state 的信息，所以机器人只能维护：

$$
\boxed{
Bel(x_t)
}
$$

---

# 4. Belief 是什么？

Lecture 2 中：

> Belief assigns a probability to each possible state, given the history.

因此：

$$
Bel(x_t)
$$

就是当前 state 的 posterior distribution。

它也可以叫：

- posterior distribution
- information state
- state of knowledge

---

# 5. 一个简单例子

假设机器人只可能在三个位置：

```text
A
B
C
```

机器人认为：

$$
P(x_t=A)=0.1
$$

$$
P(x_t=B)=0.7
$$

$$
P(x_t=C)=0.2
$$

那么：

```text
A → 10%
B → 70%
C → 20%
```

这一整套 distribution 就是：

$$
Bel(x_t)
$$

机器人不是说：

> “我一定在 B。”

而是在说：

> “我目前最可能在 B。”

---

# 6. HMM 的三个核心变量

## State

$$
x_t
$$

机器人在 timestamp $t$ 的真实 state。

---

## Action / Control

$$
u_t
$$

机器人在当前时间执行的 control input。

---

## Measurement

$$
z_t
$$

机器人当前获得的 sensor observation。

---

# 7. HMM 的 Bayesian Network

课程使用 [[Bayesian Network]] 表示 dependency：

```text
        u_(t-1)          u_t           u_(t+1)
           ↓              ↓               ↓
... → x_(t-1) ───────→  x_t  ───────→ x_(t+1) → ...
       ↓                 ↓                ↓
     z_(t-1)            z_t            z_(t+1)
```

两个最重要的 dependency：

### Current state

$$
x_t
$$

依赖：

- $x_{t-1}$
- $u_t$

### Current measurement

$$
z_t
$$

依赖：

- $x_t$

这个结构在每个 timestamp 重复，因此形成 HMM。

---

# 8. HMM 的两个核心 Probability Models

## Motion Model

$$
\boxed{
P(x_t|x_{t-1},u_t)
}
$$

回答：

> 如果上一时刻在 $x_{t-1}$，执行 $u_t$，那么现在处于 $x_t$ 的 probability 是多少？

对应：

[[Motion Model]]

---

## Sensor Model

$$
\boxed{
P(z_t|x_t)
}
$$

回答：

> 如果机器人真的在 $x_t$，那么产生 measurement $z_t$ 的 probability 是多少？

对应：

[[Sensor Model]]

---

# 9. Motion Model vs Sensor Model

| | Motion Model | Sensor Model |
| --- | --- | --- |
| Formula | $P(x_t|x_{t-1},u_t)$ | $P(z_t|x_t)$ |
| Question | 动完以后可能在哪里？ | 在这里看到这个 measurement 合理吗？ |
| HMM Role | Prediction | Correction |
| Particle Filter | Move particles | Weight particles |

---

# 10. HMM 的真正目标

假设已经有：

$$
Bel(x_{t-1})
$$

现在又得到：

$$
u_t
$$

和：

$$
z_t
$$

目标是：

$$
\boxed{
Bel(x_{t-1})

ightarrow
Bel(x_t)
}
$$

课程把这描述为：

> Bayesian Process — use belief from the past to predict the new one.

---

# 11. Recursive Update

HMM 的关键是递归更新：

```text
Previous Belief
      ↓
New Action
      ↓
Prediction
      ↓
New Measurement
      ↓
Correction
      ↓
New Belief
```

上一时刻的：

$$
Bel(x_{t-1})
$$

已经总结了 relevant history，所以每次不需要从头处理所有过去信息。

---

# 12. Prediction + Correction

HMM update 最重要的结构：

$$
\boxed{
\text{Prediction}

ightarrow
\text{Correction}
}
$$

### Prediction

根据 action 和 Motion Model，预测机器人现在可能在哪里。

### Correction

根据 measurement 和 Sensor Model，修正 prediction。

---

# 13. Prediction Phase

定义：

$$
\overline{Bel}(x_t)
$$

表示：

> 已考虑 current action，但还没有考虑 current measurement 的 predicted belief。

离散形式：

$$
\boxed{
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

---

# 14. Prediction 的直觉

假设上一时刻：

```text
A → 0.1
B → 0.7
C → 0.2
```

机器人执行：

```text
move forward
```

Motion Model 会对每一个 previous state 问：

```text
如果在 A，move forward 后可能去哪？
如果在 B，move forward 后可能去哪？
如果在 C，move forward 后可能去哪？
```

然后把所有能到达当前 state 的来源加权求和。

---

# 15. 为什么 Prediction 里有求和？

因为某个当前 state：

$$
x_t
$$

可能从多个 previous states 转移而来。

例如：

```text
previous A → current C
previous B → current C
previous C → current C
```

因此要对所有 previous state 做：

**Marginalization**

---

# 16. Correction Phase

获得 measurement：

$$
z_t
$$

之后：

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
}
$$

其中：

$$
P(z_t|x_t)
$$

就是 Sensor Model。

---

# 17. Correction 的直觉

Prediction 后，我们只是根据运动猜位置。

现在 sensor measurement 到来，Sensor Model 会对每个 candidate state 问：

> 如果机器人真的在这里，现在看到这个 measurement 合理吗？

例如：

```text
State A:
Prediction = 0.30
Sensor likelihood = 0.01

State B:
Prediction = 0.40
Sensor likelihood = 0.80

State C:
Prediction = 0.30
Sensor likelihood = 0.10
```

sensor evidence 会明显支持 B。

---

# 18. $\eta$ 是什么？

在：

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
$$

中：

$$
\eta
$$

是 normalization constant。

它的作用是让更新后的 belief 满足：

$$
\sum_{x_t}Bel(x_t)=1
$$

---

# 19. HMM 最终核心公式

把 Prediction 代入 Correction：

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

这是 Lecture 2 最重要的公式。

---

# 20. 如何“读懂”这个公式？

不要把它当成一串符号。

可以理解为：

$$
\boxed{
\text{New Belief}
=
\text{Sensor Evidence}
\times
\text{Motion Prediction}
}
$$

更完整地说：

> 当前 state 的可信度  
> =  
> 这个 state 能多好地解释当前 measurement  
> ×  
> 根据 previous belief 和 action，这个 state 本来有多可能出现  
> ×  
> normalization。

---

# 21. 为什么 HMM 可以只依赖这些变量？

关键是：

[[Conditional Independence]]

课程用：

- [[D-Separation]]
- [[Conditional Independence]]
- [[Markov Blanket]]

来说明为什么大量 history 可以从 conditional probability 中消掉。

---

# 22. Conditional Independence

如果：

$$
X\perp Y|Z
$$

表示：

> 给定 $Z$ 后，$X$ 和 $Y$ conditionally independent。

所以：

$$
P(X|Y,Z)
=
P(X|Z)
$$

含义：

> 一旦已经知道真正 relevant 的 variable，其他变量不再额外提供信息。

---

# 23. Measurement 的 Conditional Independence

HMM 中：

$$
z_t
$$

直接依赖：

$$
x_t
$$

所以一旦知道当前 state：

$$
\boxed{
P(z_t|x_t,z_{1:t-1},u_{1:t})
=
P(z_t|x_t)
}
$$

这就是为什么 Sensor Model 可以写成：

$$
P(z_t|x_t)
$$

---

# 24. State Transition 的 Conditional Independence

当前 state：

$$
x_t
$$

直接依赖：

- $x_{t-1}$
- $u_t$

所以：

$$
\boxed{
P(x_t|x_{t-1},z_{1:t-1},u_{1:t})
=
P(x_t|x_{t-1},u_t)
}
$$

这就是 Motion Model。

---

# 25. Markov Blanket 的作用

Lecture 2 使用 [[Markov Blanket]] 来说明：

> 给定一个 node 的直接相关 dependency 后，很多其他 non-descendent variables 都可以视为 irrelevant。

因此复杂的 history 最终可以被简化为：

```text
Previous Belief
Motion Model
Sensor Model
```

---

# 26. D-Separation 的作用

课程还利用 [[D-Separation]] 判断 Bayes Net 中哪些变量在给定 conditioning 后 independent。

这让 HMM 不需要把：

$$
z_1,\dots,z_{t-1}
$$

和：

$$
u_1,\dots,u_{t-1}
$$

全部显式塞进每一个 probability model。

---

# 27. Correction Phase 推导

目标：

$$
Bel(x_t)
=
P(x_t|z_{1:t},u_{1:t})
$$

把最新 measurement 和 action 单独写出来：

$$
=
P(x_t|z_{1:t-1},u_{1:t-1},z_t,u_t)
$$

使用 Bayes' Rule：

$$
P(A|B)
=
\eta P(B|A)P(A)
$$

得到：

$$
Bel(x_t)
=
\eta
P(z_t|x_t,z_{1:t-1},u_{1:t})
P(x_t|z_{1:t-1},u_{1:t})
$$

利用 HMM dependency：

$$
P(z_t|x_t,z_{1:t-1},u_{1:t})
=
P(z_t|x_t)
$$

所以：

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
P(x_t|z_{1:t-1},u_{1:t})
$$

定义：

$$
\overline{Bel}(x_t)
=
P(x_t|z_{1:t-1},u_{1:t})
$$

得到：

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
}
$$

---

# 28. Prediction Phase 推导

我们需要：

$$
\overline{Bel}(x_t)
=
P(x_t|z_{1:t-1},u_{1:t})
$$

对 previous state marginalize：

$$
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t,x_{t-1}|z_{1:t-1},u_{1:t})
$$

使用 Chain Rule：

$$
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},z_{1:t-1},u_{1:t})
P(x_{t-1}|z_{1:t-1},u_{1:t})
$$

利用 HMM conditional independence：

$$
P(x_t|x_{t-1},z_{1:t-1},u_{1:t})
=
P(x_t|x_{t-1},u_t)
$$

课程进一步利用 D-Separation，把 previous-state term 化成：

$$
P(x_{t-1}|z_{1:t-1},u_{1:t-1})
$$

而这就是：

$$
Bel(x_{t-1})
$$

因此：

$$
\boxed{
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

---

# 29. 完整推导结果

## Prediction

$$
\boxed{
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

## Correction

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
}
$$

## Combined

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

---

# 30. 一个完整机器人例子

假设机器人在一个走廊中。

上一时刻 belief：

```text
Left   → 20%
Middle → 60%
Right  → 20%
```

机器人执行：

```text
move forward
```

## Prediction

Motion Model 将 probability 向前传播，并加入 motion uncertainty。

得到：

```text
A → 15%
B → 50%
C → 35%
```

## Measurement

LIDAR 看到：

> 前方大约 1 m 有墙。

Sensor Model 对每个 state 判断：

```text
A: scan 很不合理
B: scan 比较合理
C: scan 非常合理
```

## Correction

于是：

```text
A probability ↓
B moderate
C probability ↑
```

得到新的：

$$
Bel(x_t)
$$

下一时刻继续重复。

---

# 31. 为什么 HMM 是 Recursive？

因为每一个 timestamp 只需要：

- previous belief：

$$
Bel(x_{t-1})
$$

- current action：

$$
u_t
$$

- current measurement：

$$
z_t
$$

产生：

$$
Bel(x_t)
$$

所以：

```text
Bel(x0)
   ↓
u1, z1
   ↓
Bel(x1)
   ↓
u2, z2
   ↓
Bel(x2)
   ↓
u3, z3
   ↓
Bel(x3)
```

---

# 32. HMM 和 Localization

在本课程里：

[[Localization]]

就是：

> Where is the robot in the world?

HMM 提供了一个 probability framework：

```text
Unknown Robot Pose
        ↓
Motion Information
+
Sensor Information
        ↓
HMM Belief Update
        ↓
Probability Distribution Over Pose
```

---

# 33. Discrete HMM vs Continuous Robot State

Lecture 2 的公式使用：

$$
\sum_{x_{t-1}}
$$

适合 discrete state representation。

Lecture 5 指出真实机器人 pose 通常是 continuous：

$$
x_t=(x,y,\theta)
$$

于是课程把更新写成：

$$
\boxed{
Bel(x_t)
=
\eta
P(z_t|x_t)
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
}
$$

即：

> summation 变成 integral。

---

# 34. Continuous Belief 的实际问题

continuous belief 很难在计算机中精确表示。

因此 Lecture 5 引出：

[[Particle Filter]]

核心思想：

> 不精确保存整个 belief distribution，而是保存它的 sampled approximation。

---

# 35. HMM 和 Particle Filter 的关系

理论上：

$$
Bel(x_t)
$$

是完整 probability distribution。

实际 Particle Filter：

$$
Bel(x_t)
\approx
\{
x_t^{(1)},
x_t^{(2)},
\dots,
x_t^{(M)}
\}
$$

每个 particle 是一个 state hypothesis。

---

# 36. HMM 两阶段如何对应 Particle Filter？

## HMM Prediction

$$
\overline{Bel}(x_t)
=
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
$$

Particle Filter：

> 用 Motion Model move / sample particles。

---

## HMM Correction

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
$$

Particle Filter：

> 用 Sensor Model 给 particles 重新计算 weights。

然后使用：

[[Low-Variance Resampling]]

把 particle population 集中到高概率区域。

---

# 37. HMM → Particle Filter

```text
HMM THEORY

Bel(x_(t-1))
      ↓
Motion Model
      ↓
Prediction
      ↓
Sensor Model
      ↓
Correction
      ↓
Bel(x_t)


PARTICLE FILTER APPROXIMATION

Particles at t-1
      ↓
Move particles
      ↓
Weight particles
      ↓
Resample particles
      ↓
Particles at t
```

---

# 38. 最容易混淆的概念

## State ≠ Measurement

State：

$$
x_t
$$

是真实系统状态。

Measurement：

$$
z_t
$$

只是关于 state 的 observation。

---

## Belief ≠ State

真实 state 只有一个，但机器人不知道。

所以机器人维护：

$$
Bel(x_t)
$$

作为对 possible states 的 probability distribution。

---

## Motion Model ≠ Sensor Model

Motion Model：

$$
P(x_t|x_{t-1},u_t)
$$

描述 state transition。

Sensor Model：

$$
P(z_t|x_t)
$$

描述 measurement likelihood。

---

## Prediction ≠ Correction

Prediction：

> 根据 action 推测。

Correction：

> 根据 measurement 修正。

---

# 39. 考试最需要记住的四个东西

## 1. Belief

$$
Bel(x_t)
$$

## 2. Motion Model

$$
P(x_t|x_{t-1},u_t)
$$

## 3. Sensor Model

$$
P(z_t|x_t)
$$

## 4. Recursive Update

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

---

# 40. 一张流程图记住 HMM

```text
Bel(x_(t-1))
     │
     │ + u_t
     ▼
┌───────────────┐
│ Motion Model  │
└───────────────┘
     │
     ▼
Bel_bar(x_t)
     │
     │ + z_t
     ▼
┌───────────────┐
│ Sensor Model  │
└───────────────┘
     │
     ▼
  Bel(x_t)
```

---

# Key Takeaways

> [!summary]
> 1. HMM 用于从 actions 和 measurements 推断 hidden state。
> 2. robot 不能直接观察真实 $x_t$。
> 3. 所以维护：
>
> $$
> Bel(x_t)
> $$
>
> 4. Current state 依赖 previous state 和 current action。
> 5. Current measurement 依赖 current state。
> 6. 两个核心 models：
>
> $$
> P(x_t|x_{t-1},u_t)
> $$
>
> 和：
>
> $$
> P(z_t|x_t)
> $$
>
> 7. HMM update = Prediction + Correction。
> 8. Prediction 使用 [[Motion Model]]。
> 9. Correction 使用 [[Sensor Model]]。
> 10. Conditional Independence、Markov Blanket 和 D-Separation 让复杂 history 可以被简化。
> 11. 连续 state 下，summation 变成 integral。
> 12. [[Particle Filter]] 用 sampling approximate continuous belief。

---

# Review Questions

### Q1. Why is the state hidden?

因为 robot cannot observe the true state directly.

### Q2. What is belief?

对 possible states 的 probability distribution。

### Q3. What are the three main variables?

- $x_t$: state
- $u_t$: action
- $z_t$: measurement

### Q4. What is the Motion Model?

$$
P(x_t|x_{t-1},u_t)
$$

### Q5. What is the Sensor Model?

$$
P(z_t|x_t)
$$

### Q6. What are the two HMM update phases?

1. Prediction
2. Correction

### Q7. Prediction equation?

$$
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

### Q8. Correction equation?

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
$$

### Q9. What does $\eta$ do?

Normalize probabilities so the updated belief sums to 1.

### Q10. Why is Conditional Independence important?

因为它允许删除不必要的历史 dependency，让 belief update 可以递归计算。

### Q11. Why does the continuous form use an integral?

因为 continuous state space 不能对有限 discrete states 求和。

### Q12. How does Particle Filter relate to HMM?

Particle Filter 用有限 particles approximate continuous HMM belief update。

---

# One-Line Memory

> **HMM = 看不到真实 state，所以维护 belief；先用 Motion Model 根据 action 做 Prediction，再用 Sensor Model 根据 measurement 做 Correction，递归更新机器人状态的 probability distribution。**

---

# Connections

- [[State Estimation]]
- [[Localization]]
- [[Bayesian Network]]
- [[Conditional Independence]]
- [[D-Separation]]
- [[Markov Blanket]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Particle Filter]]
- [[Low-Variance Resampling]]
- [[Lecture 02 - Sense, Plan, Act + Intro to Perception]]
- [[Lecture 03 - Motion Models]]
- [[Lecture 04 - Sensor Models]]
- [[Lecture 05 - HMMs and Particle Filters]]
