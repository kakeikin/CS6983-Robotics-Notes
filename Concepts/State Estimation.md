---
topic: State Estimation
course: CS6983 Computational Robotics
tags:
  - robotics
  - state-estimation
  - localization
  - HMM
  - belief
  - perception
  - particle-filter
status: reviewing
---

# State Estimation

## 1. 一句话理解

**State Estimation（状态估计）**就是：

> **根据机器人的历史动作和传感器观测，推断机器人当前最可能处于什么状态。**

在 CS6983 中，它最核心的问题是：

> **Where is the robot in the world?**

课程也把这个问题叫：

[[Localization]]

它属于 [[Perception]] 的核心部分。

---

# 2. State Estimation 在 Perception 中的位置

Lecture 2 先把机器人系统分成：

```text
Sense
  ↓
Plan
  ↓
Act
```

其中：

- Sense = Perception
- Plan = Motion Planning
- Act = Control

Perception 的目标是：

> **Build a world model for the robot.**

这个 world model 至少包含：

1. Where is the robot?
2. Where are the obstacles?

而课程最重点关注的是：

> **Where is the robot?**

也就是：

$$
\boxed{\text{State Estimation}}
$$

---

# 3. 什么是 State？

课程对 state 的定义是：

> **A collection of variables sufficient to predict the future that we care about.**

也就是说：

> State 是一组足够描述系统当前情况、并支持未来预测的变量。

---

## 4. Robot State 的例子

### Planar Robot Pose

对于平面机器人，常见 state：

$$
x_t=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

其中：

- $x$：x-coordinate
- $y$：y-coordinate
- $\theta$：heading

这也是课程中 MuSHR 常用的表示。

---

### General Robot Pose

更一般的机器人 pose 通常有：

- 3 position
- 3 orientation

也就是 6 DOF。

---

### Robot Manipulator

对于机械臂，可以使用：

- joint angles

作为 state。

---

# 5. 什么是 Measurement？

Measurement 通常写成：

$$
z_t
$$

它表示：

> Sensor values that provide information about the current state.

也就是说：

> measurement 不是 state 本身，而是关于 state 的证据。

---

## 6. Measurement 的例子

### GPS

提供：

> robot position 的 absolute information。

### Laser Scan / LIDAR

提供：

> robot pose 和 environment 之间的 relative geometric information。

### Camera

提供：

- color
- texture

等 observation。

课程指出：

> camera information 通常更难建模。

---

# 7. 什么是 Action？

Action / control 写成：

$$
u_t
$$

它表示：

> Controls that affect how the state changes over time.

例如：

- motor command
- steering
- applied force
- wheel motion

课程还提醒：

> Doing nothing is often also a valid action.

也就是说：

$$
u_t=0
$$

也可以是合法 action。

---

# 8. 为什么 State Estimation 是必要的？

最根本的问题：

> **The robot never observes the state directly.**

机器人只能观察：

- 一串 actions
- 一串 measurements

但是：

$$
x_t
$$

真实 state 本身是 hidden 的。

因此机器人不能说：

> “我绝对确定自己现在就在这里。”

它最多只能说：

> “根据目前所有信息，我最可能在这里。”

---

# 9. State is Hidden

可以把问题画成：

```text
True State x_t
     ↓
  Sensor
     ↓
Measurement z_t
```

但机器人真正看到的只有：

$$
z_t
$$

看不到：

$$
x_t
$$

所以 state estimation 本质上就是：

> **从可观察的信息推断不可直接观察的 state。**

---

# 10. 为什么不能只看当前 Sensor？

假设你只看当前 LIDAR scan。

很多不同位置可能产生：

> 相似的 scan。

特别是在：

- symmetric hallway
- repeating walls
- similar rooms

里。

所以单独一个：

$$
z_t
$$

通常不足以唯一确定：

$$
x_t
$$

机器人还应该使用：

> 自己刚刚做了什么。

也就是：

$$
u_t
$$

因此 state estimation 同时依赖：

- motion information
- sensor information

---

# 11. Belief

因为真实 state 看不见，所以课程真正想计算的是：

$$
\boxed{
Bel(x_t)
}
$$

Lecture 2 对 belief 的定义：

> Belief assigns a probability to each possible state, given the history.

也就是说：

> 对所有 possible states 分配 probability。

---

## 12. Belief 的其他名字

课程中还称它为：

- posterior distribution
- information state
- state of knowledge

所以：

$$
Bel(x_t)
$$

可以理解为：

> 机器人当前“知道什么”的概率表示。

---

# 13. 一个简单 Belief 例子

假设机器人只可能在：

```text
A
B
C
```

三个位置。

当前 belief：

$$
P(A)=0.1
$$

$$
P(B)=0.7
$$

$$
P(C)=0.2
$$

那么：

```text
A → 10%
B → 70%
C → 20%
```

这整个 distribution 就是：

$$
Bel(x_t)
$$

State Estimation 的目标：

> 不是强行挑一个位置，而是维护整个 probability distribution。

---

# 14. State Estimation 是一个 Bayesian Process

Lecture 2 的 short answer：

> **Bayesian Process**

也就是：

> use belief from the past to predict the new one.

所以 State Estimation 是递归的：

```text
Bel(x_(t-1))
      ↓
new action u_t
      ↓
prediction
      ↓
new measurement z_t
      ↓
correction
      ↓
Bel(x_t)
```

---

# 15. Hidden Markov Model

课程用：

[[Bayesian Network]]

来表示 state、action 和 measurement 的 dependency。

核心结构：

```text
        u_t
         ↓
x_(t-1) → x_t
           ↓
          z_t
```

并且这个 pattern 会在每一个 timestamp 重复。

这种 recursive Bayes Net 叫：

[[Hidden Markov Model]]

简称：

**HMM**

---

# 16. HMM 为什么适合 State Estimation？

因为 HMM 正好描述：

- hidden state
- state transition
- observation generation
- recursive belief update

对于机器人：

### Hidden state

$$
x_t
$$

### Action

$$
u_t
$$

### Measurement

$$
z_t
$$

---

# 17. State Estimation 需要两个核心模型

整个 estimator 最核心的是两个 probability model。

---

## Motion Model

$$
\boxed{
P(x_t|x_{t-1},u_t)
}
$$

表示：

> 如果上一时刻在 $x_{t-1}$，并执行了 action $u_t$，当前位于 $x_t$ 的概率是多少？

对应：

[[Motion Model]]

---

## Sensor Model

$$
\boxed{
P(z_t|x_t)
}
$$

表示：

> 如果机器人真的在 $x_t$，当前 measurement $z_t$ 出现的概率是多少？

对应：

[[Sensor Model]]

---

# 18. Motion Model 和 Sensor Model 分工

| Component | Question | State Estimation Role |
| --- | --- | --- |
| Motion Model | 动完以后可能在哪里？ | Prediction |
| Sensor Model | 在这里看到这个 measurement 合理吗？ | Correction |

所以：

```text
Motion Model
→ predict

Sensor Model
→ correct
```

---

# 19. Prediction Phase

根据 action：

$$
u_t
$$

将 previous belief：

$$
Bel(x_{t-1})
$$

通过 dynamics 向前传播。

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

这里：

$$
\overline{Bel}(x_t)
$$

表示：

> predicted belief，还没有融合当前 measurement。

---

# 20. Prediction 的直觉

假设上一时刻你认为：

```text
A → 20%
B → 60%
C → 20%
```

然后机器人执行：

```text
move forward
```

Motion Model 会问：

```text
如果之前在 A，现在可能去哪？
如果之前在 B，现在可能去哪？
如果之前在 C，现在可能去哪？
```

最后把这些可能性组合起来。

这就是：

> propagate belief through dynamics。

---

# 21. 为什么 Prediction 会增加 Uncertainty？

机器人执行动作时：

- actuator 不完美
- control 有误差
- model 有误差

所以运动后：

> belief 通常会 spread。

直觉：

```text
Before motion:

      ****
      ****

After motion:

    ********
  ************
```

也就是：

> action 本身常常会让我们对位置更不确定。

---

# 22. Correction Phase

获得新的 sensor measurement：

$$
z_t
$$

后：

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

# 23. Correction 的直觉

Prediction 告诉我们：

> “根据刚才怎么动，我可能在这些位置。”

Sensor Model 再问：

> “如果真的在这些位置，当前 sensor reading 合理吗？”

与 measurement 更匹配的位置：

$$
probability\uparrow
$$

不匹配的位置：

$$
probability\downarrow
$$

所以：

> measurement 会收缩、调整、甚至重新塑造 belief。

---

# 24. $\eta$ 是什么？

公式中的：

$$
\eta
$$

是 normalization constant。

它的作用：

> 让最终所有 state probabilities sum to 1。

因此：

$$
\sum_{x_t}Bel(x_t)=1
$$

---

# 25. 完整 State Estimator 公式

把 Prediction 和 Correction 合并：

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

这是课程 State Estimation 最核心的公式。

---

# 26. 这条公式到底在说什么？

可以直接翻译为：

> **当前 state 的可信度**
>
> =
>
> **这个 state 能多好地解释当前 measurement**
>
> ×
>
> **根据 previous belief 和 action，这个 state 原本有多可能出现**
>
> ×
>
> **normalization**

也就是：

$$
\boxed{
\text{Belief Update}
=
\text{Sensor Evidence}
\times
\text{Motion Prediction}
}
$$

---

# 27. 一个完整机器人例子

假设机器人在走廊里。

上一时刻：

```text
Left   → 20%
Middle → 60%
Right  → 20%
```

机器人向前运动。

---

## Prediction

根据 Motion Model：

```text
A → 15%
B → 50%
C → 35%
```

这是：

$$
\overline{Bel}(x_t)
$$

---

## Measurement

LIDAR 看到：

> 前方约 1 m 有墙。

Sensor Model 判断：

```text
A → 很不合理
B → 比较合理
C → 很合理
```

---

## Correction

最终可能变成：

```text
A → 5%
B → 30%
C → 65%
```

于是新的：

$$
Bel(x_t)
$$

完成。

---

# 28. 为什么 State Estimation 是 Recursive？

每个 timestamp：

$$
t
$$

都重复同一个过程：

```text
Bel(x_(t-1))
   ↓
u_t
   ↓
Prediction
   ↓
z_t
   ↓
Correction
   ↓
Bel(x_t)
```

然后新的：

$$
Bel(x_t)
$$

成为下一轮的：

$$
Bel(x_{t-1})
$$

---

# 29. Previous Belief 的重要性

State Estimation 不需要每次把所有历史数据重新算一遍。

因为：

$$
Bel(x_{t-1})
$$

已经总结了：

- previous measurements
- previous actions
- previous uncertainty

所以它相当于：

> 到上一时刻为止的 compressed knowledge。

---

# 30. Conditional Independence

HMM 能够高效更新的重要原因是：

[[Conditional Independence]]

例如：

当前 measurement：

$$
z_t
$$

在给定当前 state：

$$
x_t
$$

后，不需要直接依赖整个过去。

所以：

$$
P(z_t|x_t,\text{history})
=
P(z_t|x_t)
$$

同理：

$$
x_t
$$

在给定：

- $x_{t-1}$
- $u_t$

后，不需要直接依赖更早 history。

因此：

$$
P(x_t|\text{history},x_{t-1},u_t)
=
P(x_t|x_{t-1},u_t)
$$

---

# 31. Markov Blanket 和 D-Separation

Lecture 2 使用：

[[Markov Blanket]]

和：

[[D-Separation]]

来证明：

> 很多过去变量在给定关键 dependency 后可以被忽略。

这些工具让复杂的 Bayes Net 最后可以简化成：

```text
Previous Belief
+
Motion Model
+
Sensor Model
```

---

# 32. State Estimation 和 Localization

Lecture 5 总结：

> Where is the robot in the world?

这叫：

**State Estimation**

也有人叫：

**Localization**

在本课程语境中，这两个词高度相关。

可以理解成：

```text
State Estimation
    ↓
estimate robot state

Localization
    ↓
estimate robot location / pose
```

---

# 33. MuSHR 的 State Estimation

对于 [[MuSHR]]：

state 通常是：

$$
x_t=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

因此 State Estimation 的任务就是：

> 估计 MuSHR 当前的 x、y 和 heading。

---

# 34. MuSHR 中的 Action

control：

$$
u_t=
\begin{bmatrix}
v\\
\delta
\end{bmatrix}
$$

其中：

- $v$：speed
- $\delta$：steering angle

Motion Model 根据它预测：

> MuSHR 从 previous pose 可能移动到哪里。

---

# 35. MuSHR 中的 Measurement

课程使用 [[LIDAR]] 作为主要 sensor example。

LIDAR measurement：

$$
z_t
$$

用于判断：

> 某个 pose hypothesis 是否与当前环境 observation 匹配。

所以 MuSHR localization：

```text
speed + steering
      ↓
Motion Model
      ↓
predicted pose belief
      ↓
LIDAR
      ↓
Sensor Model
      ↓
corrected pose belief
```

---

# 36. Continuous State 的问题

真实 robot state：

$$
(x,y,\theta)
$$

是 continuous 的。

因此：

$$
Bel(x_t)
$$

也是 continuous distribution。

离散 HMM 的：

$$
\sum_{x_{t-1}}
$$

在 continuous case 中变成：

$$
\int
$$

所以：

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

---

# 37. 为什么需要 Particle Filter？

Lecture 5 指出：

> continuous belief 很难在真实计算机中精确表示。

因此课程使用：

[[Particle Filter]]

不用保存完整 distribution，而保存：

$$
M
$$

个 particles。

每个 particle：

> 是一个可能的 robot state。

---

# 38. State Estimation 和 Particle Filter 的关系

HMM 理论：

```text
Prediction
→ Correction
```

Particle Filter 实现：

```text
Move particles
→ Weight particles
→ Resample particles
```

对应关系：

| State Estimation / HMM | Particle Filter |
| --- | --- |
| Prediction | Motion Update |
| Correction | Sensor Weighting |
| Focus probability mass | Resampling |

---

# 39. Particle Filter 中的 State Estimation

每个 particle：

$$
x_t^{(i)}
$$

是一个 robot state hypothesis。

Particle set 整体：

> approximates the belief。

所以：

$$
Bel(x_t)
\approx
\{x_t^{(1)},x_t^{(2)},\dots,x_t^{(M)}\}
$$

并通过：

[[Low-Variance Resampling]]

将 particle population 集中在更 plausible 的 state regions。

---

# 40. State Estimation 的核心循环

你可以直接记成：

```text
1. Where did I think I was?
      ↓
Bel(x_(t-1))

2. What did I do?
      ↓
u_t

3. Where should that have moved me?
      ↓
Motion Model

4. What do I see now?
      ↓
z_t

5. Which predicted states explain that observation?
      ↓
Sensor Model

6. What do I believe now?
      ↓
Bel(x_t)
```

---

# 41. 为什么不能只使用 Motion Model？

如果只用 Motion Model：

```text
move
→ predict
→ move
→ predict
→ move
→ predict
```

由于每次 motion 都有 uncertainty：

> belief 会越来越 spread。

这就是 dead reckoning 类型问题的直觉来源。

所以必须不断使用 sensor measurement correction。

---

# 42. 为什么不能只使用 Sensor Model？

如果只看 measurement：

> 某些环境中不同位置可能产生相似 sensor reading。

因此 sensor alone 可能 ambiguous。

Motion history 可以帮助判断：

> 哪些位置从 previous state 来看是 reachable / plausible。

所以真正可靠的方法是：

$$
\boxed{
\text{Motion}
+
\text{Measurement}
}
$$

---

# 43. State Estimation 的核心不是“找一个点”

这是很重要的理解。

State Estimation 真正维护的是：

$$
Bel(x_t)
$$

而不是：

$$
\hat{x}_t
$$

一个绝对单点。

即使最后为了使用方便，可以从 belief 中提取一个 best estimate，

课程的概率框架本质仍然是：

> **维护 uncertainty。**

---

# 44. 为什么 Uncertainty 很重要？

因为机器人永远面对：

- imperfect actuation
- imperfect sensors
- imperfect models

所以一个 estimator 如果表现得：

> “我百分之百确定”

反而可能非常危险。

课程在 Motion Model 和 Sensor Model 中都强调：

> 不要过度自信。

---

# 45. State Estimation 和 World Model

Perception 的目标：

> Build a world model.

State Estimation 解决：

> robot 在 world model 中哪里？

而另一个问题：

> obstacles 在哪里？

课程中主要使用已知 map。

Lecture 5 提到：

> 同时估计 robot pose 和 unknown map 的问题叫 [[SLAM]]。

---

# 46. State Estimation 和 SLAM

普通 Localization：

```text
Map known
Robot pose unknown
```

目标：

> estimate robot pose。

SLAM：

```text
Map unknown
Robot pose unknown
```

目标：

> 同时 estimate map 和 robot pose。

Lecture 5 指出：

> SLAM 的底层原则与这里学的 HMM / Particle Filter state estimation 有联系，只是更复杂。

---

# 47. Lecture 2–5 的完整知识链

## Lecture 2

建立：

- State
- Measurement
- Action
- Belief
- HMM
- State Estimation

---

## Lecture 3

建立：

[[Motion Model]]

$$
P(x_t|x_{t-1},u_t)
$$

---

## Lecture 4

建立：

[[Sensor Model]]

$$
P(z_t|x_t)
$$

---

## Lecture 5

解决 continuous belief 的 computational problem：

[[Particle Filter]]

---

# 48. 一张图串起全部内容

```text
                 STATE ESTIMATION

Previous Belief Bel(x_(t-1))
            │
            │ + Action u_t
            ▼
      ┌──────────────┐
      │ Motion Model │
      └──────────────┘
            │
            ▼
   Predicted Belief
      Bel_bar(x_t)
            │
            │ + Measurement z_t
            ▼
      ┌──────────────┐
      │ Sensor Model │
      └──────────────┘
            │
            ▼
       New Belief
         Bel(x_t)
            │
            └────────────→ repeat
```

---

# 49. 最容易混淆的概念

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

## State ≠ Belief

State 是：

> 实际真实值。

Belief 是：

> 我们对所有 possible state 的 probability distribution。

---

## Prediction ≠ Correction

Prediction：

> 根据 action + Motion Model 更新。

Correction：

> 根据 measurement + Sensor Model 更新。

---

## Localization ≈ State Estimation

在这门课中，两者常常用来描述：

> 估计机器人在世界中的 pose。

---

# 50. 考试最值得记住的 5 个式子

## 1. State

$$
x_t
$$

## 2. Action

$$
u_t
$$

## 3. Measurement

$$
z_t
$$

## 4. Motion Model

$$
P(x_t|x_{t-1},u_t)
$$

## 5. Sensor Model

$$
P(z_t|x_t)
$$

以及最终：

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

# Key Takeaways

> [!summary]
> 1. State Estimation 是 Perception 的核心问题之一。
> 2. 在课程中，它主要回答：
>
> **Where is the robot in the world?**
>
> 3. robot cannot observe the true state directly。
> 4. robot 只能观察 actions 和 measurements。
> 5. 因此真正维护的是：
>
> $$
> Bel(x_t)
> $$
>
> 6. Belief 是 possible states 的 probability distribution。
> 7. State Estimation 使用 recursive Bayesian process。
> 8. HMM 是课程中描述这一过程的 probability framework。
> 9. Prediction 使用 [[Motion Model]]：
>
> $$
> P(x_t|x_{t-1},u_t)
> $$
>
> 10. Correction 使用 [[Sensor Model]]：
>
> $$
> P(z_t|x_t)
> $$
>
> 11. 完整 update：
>
> $$
> Bel(x_t)
> =
> \eta
> P(z_t|x_t)
> \sum_{x_{t-1}}
> P(x_t|x_{t-1},u_t)
> Bel(x_{t-1})
> $$
>
> 12. 对 continuous robot state，summation 变成 integral。
> 13. [[Particle Filter]] 用 samples approximate continuous belief。
> 14. State Estimation / Localization 是前几节 Motion Model、Sensor Model、HMM、Particle Filter 的共同目标。

---

# Review Questions

### Q1. What is State Estimation?

根据 actions 和 measurements 推断 robot current state 的概率过程。

---

### Q2. Why is State Estimation necessary?

因为 robot cannot observe its true state directly。

---

### Q3. What is state?

一组足够用于预测我们关心的 future 的变量。

---

### Q4. What is measurement?

提供关于 current state 信息的 sensor value。

---

### Q5. What is action?

影响 state 随时间变化的 control。

---

### Q6. What is belief?

$$
Bel(x_t)
$$

对 possible states 的 posterior probability distribution。

---

### Q7. What are the two phases?

1. Prediction
2. Correction

---

### Q8. What model is used in Prediction?

[[Motion Model]]

$$
P(x_t|x_{t-1},u_t)
$$

---

### Q9. What model is used in Correction?

[[Sensor Model]]

$$
P(z_t|x_t)
$$

---

### Q10. Why does State Estimation use probability?

因为动作、传感器和模型都存在 uncertainty。

---

### Q11. Why is Particle Filter needed?

因为 continuous belief 很难精确表示，所以用 particles approximate belief。

---

### Q12. What is the relationship between State Estimation and Localization?

在本课程中，Localization 是 State Estimation 的核心应用：估计机器人在世界中的 pose。

---

# One-Line Memory

> **State Estimation = 机器人看不到真实 state，所以用 previous belief + action 做 Prediction，再用 sensor measurement 做 Correction，持续维护自己当前位置的 probability distribution。**

---

# Connections

- [[Perception]]
- [[Localization]]
- [[Hidden Markov Model]]
- [[Bayesian Network]]
- [[Belief]]
- [[Conditional Independence]]
- [[D-Separation]]
- [[Markov Blanket]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Particle Filter]]
- [[Low-Variance Resampling]]
- [[MuSHR]]
- [[LIDAR]]
- [[SLAM]]
- [[Lecture 02 - Sense, Plan, Act + Intro to Perception]]
- [[Lecture 03 - Motion Models]]
- [[Lecture 04 - Sensor Models]]
- [[Lecture 05 - HMMs and Particle Filters]]
