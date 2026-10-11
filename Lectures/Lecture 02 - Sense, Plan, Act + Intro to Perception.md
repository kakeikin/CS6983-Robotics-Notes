---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 2
topic: Sense, Plan, Act + Intro to Perception
tags:
  - robotics
  - perception
  - state-estimation
  - HMM
  - bayesian-network
status: reviewing
---

# Lecture 02 - Sense, Plan, Act + Intro to Perception

## 1. Big Picture

这节课主要做两件事：

1. 介绍机器人中经典的 **Sense → Plan → Act** paradigm。
2. 从 **Perception** 进一步进入 **State Estimation**，并用 [[Hidden Markov Model]] 描述机器人如何根据过去的 belief、当前 action 和 measurement 更新当前 belief。

整节课最重要的逻辑链：

```text
Sensors
  ↓
Perception / Sense
  ↓
World Model
  ↓
Motion Planning / Plan
  ↓
Control / Act
  ↓
Actuators
```

之后再把 Perception 细化为：

```text
Measurements + Actions + Previous Belief
                 ↓
          State Estimation
                 ↓
             New Belief
```

最终得到 HMM state estimator：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

---

## 2. Sense, Plan, Act

机器人系统可以分成两层：

### Hardware Layer

- **Sensors**
- **Actuators**

### Computational Layer

- **Perception**
- **Planning**
- **Control**

它们对应经典的：

$$
\boxed{Sense \rightarrow Plan \rightarrow Act}
$$

---

## 3. Sense = Perception

Perception 解决的问题：

> **What does the world look like?**

例如：

- Where is the robot?
- Where are the obstacles?
- What other agents are present?
- What environmental conditions matter?

Perception 的目标是：

> **Build a world model for the robot.**

可以把它写成：

$$
P(\text{world model} \mid \text{data})
$$

也就是说：

> 给定原始 sensor data，估计这个世界现在是什么状态。

### World Model 可以包括

- 机器人在哪里
- 障碍物在哪里
- 环境因素
  - road conditions
  - wind
  - temperature
- 其他 agents
  - cars
  - buses
  - cyclists
  - pedestrians
  - road workers

> [!important]
> 在 CS6983 中，课程主要关注 world model 里的：
>
> **Where is the robot in the world?**
>
> 这就是 [[State Estimation]] / Localization。

---

## 4. Plan = Motion Planning

当 Perception 已经告诉机器人：

> “世界现在长什么样？”

Planning 需要回答：

> “机器人应该通过什么路径完成任务？”

课程里：

**Planning ≈ Motion Planning**

Planning 通常可以看成一个 **optimization problem**：

1. 定义 objective function
2. 搜索一系列 actions / path
3. 优化 objective
4. 同时满足 constraints

例如 objective 可以是：

- time
- money
- comfort

constraint 可能是：

- safety
- collision avoidance
- vehicle limits

很多时候 planning 最后可以转化为：

> **searching a graph**

这会和之后的 graph search / path planning 联系起来。

---

## 5. Act = Control

Planning 告诉我们：

> 机器人应该走哪条 path。

Control 要回答：

> **How do we command the actuators so the robot actually follows the path?**

例如自动驾驶车辆：

- steering wheel
- gas pedal
- brake pedal

都属于 actuator commands。

### 为什么需要 Controller？

现实机器人不会完美按照 plan 走。

原因包括：

- model errors
- actuation errors
- disturbances

所以机器人可能偏离 path。

Controller 的作用：

> 根据当前误差调整 actuator commands，让机器人回到计划轨迹上。

```text
Planned Path
     ↓
Robot deviates
     ↓
Controller measures error
     ↓
Corrective action
     ↓
Robot returns toward path
```

---

## 6. Sense-Plan-Act Summary

可以把整套流程记成：

### Sense
Build a world model.

### Plan
Find a path through that world.

### Act
Control the robot to follow the path.

> [!summary]
> Sense → Plan → Act 是 Computational Robotics 的核心结构。
>
> - Perception：世界是什么样？
> - Planning：应该怎么走？
> - Control：怎么真的走出来？

---

# Part II - Intro to Perception

## 7. What Is State Estimation?

课程重点关注 Perception 中的：

> **Where is the robot in the world?**

State estimation 可能估计：

- position
- heading
- speed
- other state variables

而且这是随时间进行的：

$$
t = 1,2,3,\dots
$$

每一个 timestamp 都会更新一次状态估计。

---

## 8. State

Slides 对 state 的核心定义：

> A collection of variables sufficient to predict the future that we care about.

也就是说 state 不是“所有信息”，而是：

> 对未来预测而言足够的一组变量。

### State 可以是

- static / dynamic
- discrete / continuous
- hybrid

### Examples

#### Planar Robot Pose

$$
x_t =
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

3 degrees of freedom：

- x position
- y position
- heading

#### General Robot Pose

通常 6 DOF：

- 3 position
- 3 orientation

#### Robot Manipulator

可以使用：

- joint angles

作为 state。

---

## 9. Measurement

Measurement 是：

> Sensor values that provide information about the current state.

通常写成：

$$
z_t
$$

### Examples

#### GPS
提供 robot position 的 absolute information。

#### Laser Scan
提供 robot pose 和 environment 之间的 relative geometric information。

#### Camera Image
提供：

- color
- texture

等信息，但通常更加难建模。

> [!note]
> Measurement 不等于 state。
>
> Sensor 只提供关于 state 的信息，我们仍然需要从 measurement 推断 state。

---

## 10. Action

Action 是：

> Controls that affect how the state changes over time.

通常写成：

$$
u_t
$$

例如：

- motor commands
- forces
- actuator inputs

Slides 还特别提醒：

> Doing nothing is often also a valid action.

因此：

$$
u_t = 0
$$

也可以是一个有效 action。

---

## 11. A View of Each Timestamp

在 timestamp $t$：

- sensor 给出 measurement：

$$
z_t
$$

- control / actuator 对机器人施加 action：

$$
u_t
$$

而 Perception 不能只看 sensor。

实际上它还需要知道机器人自己刚刚执行了什么 action。

因此更准确的流程是：

```text
Measurement z_t
      ↓
  Perception
      ↑
Action u_t
```

也就是说：

> State estimation 同时依赖 measurements 和 actions。

---

# Part III - Hidden State and Belief

## 12. Fundamental Problem: State Is Hidden

机器人实际上：

> **never observes the state directly.**

它只能看到：

- a stream of actions
- a stream of measurements

也就是说：

```text
True State x_t
   ↓ hidden
Sensor Measurement z_t
```

因此机器人永远不能 100% 确定：

$$
x_t = ?
$$

最多只能：

> 做一个带 confidence 的 guess。

---

## 13. Belief

既然无法直接得到 true state，那么我们真正维护的是：

$$
Bel(x_t)
$$

Belief：

> assigns a probability to each possible state, given the history.

它也叫：

- posterior distribution
- information state
- state of knowledge

例如机器人可能认为：

$$
P(x=A)=0.1
$$

$$
P(x=B)=0.7
$$

$$
P(x=C)=0.2
$$

这整个概率分布就是：

$$
Bel(x_t)
$$

> [!important]
> State estimation 的目标通常不是求一个绝对确定的 state，
> 而是维护关于 state 的 probability distribution。

---

## 14. Bayesian Update

Slides 的核心思想：

> use belief from the past to predict the new one.

也就是：

$$
Bel(x_{t-1})
\rightarrow
Bel(x_t)
$$

新的 belief 会综合：

- previous belief
- current action
- current measurement

因此这是一个 recursive Bayesian process。

---

# Part IV - Bayesian Network and HMM

## 15. Bayesian Network

课程用 [[Bayesian Network]] 来表示 state、action 和 measurement 的依赖关系。

每个时间点：

```text
x_(t-1) ───→ x_t ───→ x_(t+1)
   ↑           ↑
 u_(t-1)      u_t

   ↓           ↓
 z_(t-1)      z_t
```

更准确地说：

- current state depends on:
  - previous state
  - current action

即：

$$
P(x_t|x_{t-1},u_t)
$$

- current measurement depends on:
  - current state

即：

$$
P(z_t|x_t)
$$

这种 dependency structure 会在每一个 timestamp 重复。

这类 recursive Bayes Net 叫：

[[Hidden Markov Model]]

简称：

**HMM**

---

## 16. Why Is It Called Hidden Markov Model?

### Hidden

因为：

$$
x_t
$$

不能被直接观测。

我们只能观测：

$$
z_t
$$

### Markov

当前 state 的变化只需要上一时刻 state 和当前 action：

$$
x_t
\sim
P(x_t|x_{t-1},u_t)
$$

而不用直接依赖整个过去历史。

这种结构使 state estimation 可以递归计算，而不需要每次保存全部历史。

---

# Part V - Conditional Independence Tools

## 17. Why Conditional Independence Matters

如果我们直接计算：

$$
P(x_t|z_{1:t},u_{1:t})
$$

条件里包含整个 history。

会非常复杂。

HMM 的关键优势是：

> 利用 conditional independence，把很多不相关的历史信息消掉。

Slides 复习了：

- [[D-Separation]]
- Conditional Independence
- [[Markov Blanket]]

---

## 18. D-Separation

Slides 给出的 common-effect / collider 结构：

```text
X → Y ← Z
```

如果没有 conditioning on $Y$：

$$
X \perp Z
$$

即：

> X 和 Z independent。

在 HMM 中，这个性质会帮助我们删除某些不必要的 dependency。

---

## 19. Conditional Independence

如果：

$$
X \perp Y | Z
$$

表示：

> 给定 Z 以后，X 和 Y 条件独立。

因此：

$$
P(X|Y,Z)=P(X|Z)
$$

这对于简化 HMM 中很长的 probability expression 非常重要。

---

## 20. Markov Blanket / Local Dependency

Slides 通过 Bayes Net 说明：

> 给定一个 node 的直接相关 dependency 后，很多其他历史变量都会变得 irrelevant。

在 HMM 中最重要的两个简化是：

### Measurement Model

$$
P(z_t|x_t,z_{1:t-1},u_{1:t})
=
P(z_t|x_t)
$$

也就是说：

> 一旦知道当前 state $x_t$，过去 measurements 和 actions 对当前 measurement $z_t$ 就不再重要。

---

### State Transition Model

$$
P(x_t|x_{t-1},z_{1:t-1},u_{1:t})
=
P(x_t|x_{t-1},u_t)
$$

也就是说：

> 一旦知道 previous state $x_{t-1}$ 和 current action $u_t$，
> 更早的 history 对 $x_t$ 不再直接重要。

---

## 21. Important Conditional Independence From D-Separation

Slides 还得到：

$$
P(x_{t-1}|z_{1:t-1},u_{1:t})
=
P(x_{t-1}|z_{1:t-1},u_{1:t-1})
$$

直觉：

> 当前 action $u_t$ 还没有通过 $x_t$ 影响 previous state $x_{t-1}$。

因此当前 action 不会改变我们对过去 state 的 belief。

右边就是：

$$
Bel(x_{t-1})
$$

---

# Part VI - HMM State Estimator Derivation

## 22. What We Want to Compute

目标：

$$
Bel(x_t)
=
P(x_t|z_{1:t},u_{1:t})
$$

我们希望：

> 已知 $Bel(x_{t-1})$、新的 action $u_t$ 和 measurement $z_t$，
> 递归计算 $Bel(x_t)$。

最终会分成两个阶段：

1. Prediction
2. Correction

---

## 23. Correction Phase

从：

$$
Bel(x_t)
=
P(x_t|z_{1:t},u_{1:t})
$$

把最新 measurement $z_t$ 单独拿出来：

$$
P(x_t|z_{1:t-1},u_{1:t},z_t)
$$

利用 Bayes' Rule：

$$
P(A|B)=\eta P(B|A)P(A)
$$

得到：

$$
Bel(x_t)
=
\eta
P(z_t|x_t,z_{1:t-1},u_{1:t})
P(x_t|z_{1:t-1},u_{1:t})
$$

利用 conditional independence：

$$
P(z_t|x_t,z_{1:t-1},u_{1:t})
=
P(z_t|x_t)
$$

因此：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
P(x_t|z_{1:t-1},u_{1:t})
$$

定义：

$$
\overline{Bel}(x_t)
=
P(x_t|z_{1:t-1},u_{1:t})
$$

于是：

$$
\boxed{
Bel(x_t)
=
\eta P(z_t|x_t)
\overline{Bel}(x_t)
}
$$

这就是：

**Correction / Measurement Update**

---

## 24. Prediction Phase

现在需要计算：

$$
\overline{Bel}(x_t)
=
P(x_t|z_{1:t-1},u_{1:t})
$$

对 previous state $x_{t-1}$ 做 marginalization：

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

并且：

$$
P(x_{t-1}|z_{1:t-1},u_{1:t})
=
P(x_{t-1}|z_{1:t-1},u_{1:t-1})
$$

后者就是：

$$
Bel(x_{t-1})
$$

所以：

$$
\boxed{
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

这就是：

**Prediction / Control Update**

---

## 25. HMM State Estimator - Putting It All Together

### Step 1: Prediction

$$
\boxed{
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

含义：

> 根据 previous belief 和 current action，预测当前 state distribution。

其中：

$$
P(x_t|x_{t-1},u_t)
$$

就是之后 Lecture 3 会重点学习的：

[[Motion Model]]

---

### Step 2: Correction

$$
\boxed{
Bel(x_t)
=
\eta P(z_t|x_t)
\overline{Bel}(x_t)
}
$$

含义：

> 利用新的 sensor measurement 修正 prediction。

其中：

$$
P(z_t|x_t)
$$

就是：

[[Sensor Model]]

---

### Combined Form

把两式合并：

$$
\boxed{
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
}
$$

这就是 Lecture 2 最重要的公式。

---

# 26. Intuition: Predict → Measure → Correct

可以把 HMM state estimation 想成一个循环：

```text
Previous Belief
Bel(x_(t-1))
      ↓
Action u_t
      ↓
Prediction
      ↓
Predicted Belief
\bar{Bel}(x_t)
      ↓
Measurement z_t
      ↓
Correction
      ↓
New Belief
Bel(x_t)
      ↓
Repeat
```

直觉：

> 我先根据“我刚刚怎么动了”猜我现在在哪里，
> 然后再根据“传感器现在看到了什么”修正这个猜测。

---

# 27. Connection to Lecture 3

Lecture 2 得到了：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

其中有两个最核心的 probability models：

### Motion Model

$$
P(x_t|x_{t-1},u_t)
$$

回答：

> 如果之前在 $x_{t-1}$，执行 $u_t$，现在可能在哪里？

### Sensor Model

$$
P(z_t|x_t)
$$

回答：

> 如果真的在 $x_t$，当前 measurement $z_t$ 出现的概率是多少？

Lecture 3 会首先重点建立：

[[Motion Model]]

---

# Key Takeaways

> [!summary]
> 1. Robotics 的经典 computational pipeline 是 **Sense → Plan → Act**。
> 2. Perception 的目标是建立 world model。
> 3. CS6983 主要关注 Perception 中的 [[State Estimation]] / Localization。
> 4. Robot state 是 hidden 的，机器人只能观察 measurements 和 actions。
> 5. 因此我们真正维护的是 probability distribution：$Bel(x_t)$。
> 6. State estimation 可以建模成 [[Hidden Markov Model]]。
> 7. HMM 利用 conditional independence，使 belief 可以递归计算。
> 8. State estimation 分成：
>    - Prediction
>    - Correction
> 9. Prediction 使用 [[Motion Model]]。
> 10. Correction 使用 [[Sensor Model]]。
> 11. 最终核心公式：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

---

# Review Questions

### Q1. What are Sense, Plan, and Act?

- Sense = Perception
- Plan = Motion Planning
- Act = Control

---

### Q2. What is the goal of Perception?

Build a world model from sensor data.

---

### Q3. What is State Estimation?

Estimate the robot's current state, such as position, heading, or speed, at each timestamp.

---

### Q4. What is the difference between state and measurement?

State 是我们想知道的真实系统变量。

Measurement 是 sensor 提供的、关于 state 的信息。

---

### Q5. Why is state called hidden?

Because the robot never observes the true state directly.

---

### Q6. What is belief?

A probability distribution over possible states given the available history.

---

### Q7. Why do we use an HMM?

Because state changes recursively over time, and the HMM dependency structure lets us exploit conditional independence to compute belief efficiently.

---

### Q8. What is the Prediction equation?

$$
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

---

### Q9. What is the Correction equation?

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\overline{Bel}(x_t)
$$

---

### Q10. What do the two key probability models represent?

Motion Model:

$$
P(x_t|x_{t-1},u_t)
$$

Sensor Model:

$$
P(z_t|x_t)
$$

---

# Connections

- [[Perception]]
- [[Motion Planning]]
- [[Control]]
- [[State Estimation]]
- [[Localization]]
- [[Bayesian Network]]
- [[Hidden Markov Model]]
- [[D-Separation]]
- [[Markov Blanket]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Lecture 03 - Motion Models]]
