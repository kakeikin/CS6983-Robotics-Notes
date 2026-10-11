---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 5
topic: HMMs and Particle Filters
tags:
  - robotics
  - state-estimation
  - HMM
  - particle-filter
  - sampling
  - resampling
  - localization
  - SLAM
status: reviewing
---

# Lecture 05 - HMMs and Particle Filters

## 1. Big Picture

前几节课已经完成了 HMM state estimator 所需的两个核心 probability models：

### Motion Model

$$
P(x_t|x_{t-1},u_t)
$$

来自 [[Lecture 03 - Motion Models]]。

### Sensor Model

$$
P(z_t|x_t)
$$

来自 [[Lecture 04 - Sensor Models]]。

因此完整的 HMM belief update 为：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

但是对于真实机器人：

$$
x_t=(x,y,\theta)
$$

通常是 **continuous state**。

因此这节课的核心问题变成：

> 连续的 belief distribution 无法在计算机中被精确存储和更新，我们应该怎么办？

答案：

$$
\boxed{\text{Sampling}}
$$

也就是用：

[[Particle Filter]]

用有限数量的 particles 近似整个 belief distribution。

---

# Part I - From HMM to Continuous State Estimation

## 2. Review: HMM State Estimation

目标没有改变。

给定：

- previous belief $Bel(x_{t-1})$
- new control $u_t$
- new measurement $z_t$

计算：

$$
Bel(x_t)
$$

离散形式：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

其中：

- $P(x_t|x_{t-1},u_t)$ = [[Motion Model]]
- $P(z_t|x_t)$ = [[Sensor Model]]

---

## 3. Why the Sum Is a Problem

Slides 指出：

> 对真实机器人 pose 来说，state 是 continuous 的。

例如：

$$
x_t=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

这些变量不是有限的 discrete values。

因此原来的：

$$
\sum_{x_{t-1}}
$$

需要变成：

$$
\int
$$

continuous belief update：

$$
\boxed{
Bel(x_t)
=
\eta P(z_t|x_t)
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
}
$$

---

## 4. Continuous HMM Problem

离散 HMM 中：

> 可以 exact represent belief distribution。

但是在 continuous state space 中：

> 计算机无法完美表示整个 continuous distribution。

所以不能真的存：

```text
probability for every possible x
probability for every possible y
probability for every possible theta
```

因为 possible states 是连续且无限多的。

> [!important]
> Lecture 5 的关键转折：
>
> **不要精确表示 belief，而是近似它。**

---

## 5. Course Terminology Note

Slides 仍然会把 continuous version 称为 HMM，并在课程 framing 中提到：

**Kalman Filter**

但这节课实际采用的 computational solution 是：

**sampling-based approximation**

也就是：

[[Particle Filter]]

---

# Part II - Sampling

## 6. Main Solution

Slides 的解决方案：

> We can't represent this belief distribution on a computer, so we aren't going to.

取而代之：

> store an approximate / sampled version of the belief distribution.

也就是说，我们不存完整：

$$
Bel(x_t)
$$

而存有限个 samples。

---

## 7. What Is a Particle?

每一个 particle：

$$
x_t^{(i)}
$$

就是：

> 对 robot state 的一个 guess / hypothesis。

例如对于 planar robot：

$$
x_t^{(i)}
=
\begin{bmatrix}
x^{(i)}\\
y^{(i)}\\
\theta^{(i)}
\end{bmatrix}
$$

如果有：

$$
M
$$

个 particles：

$$
x_t^{(1)},
x_t^{(2)},
\dots,
x_t^{(M)}
$$

它们整体近似 belief distribution。

---

## 8. Particle Weights

不仅要存 particle state，还要存：

$$
w_t^{(i)}
$$

表示：

> 我们认为第 $i$ 个 particle / state hypothesis 有多可能。

因此 sampled belief 可以写成：

$$
Bel(x_t)
\approx
\left\{
(x_t^{(1)},w_t^{(1)}),
(x_t^{(2)},w_t^{(2)}),
\dots,
(x_t^{(M)},w_t^{(M)})
\right\}
$$

通常：

$$
\sum_{i=1}^{M}w_t^{(i)}=1
$$

---

# Part III - Particle Filter Initialization

## 9. Initial Belief

初始化：

$$
Bel(x_0)
$$

通常直接从某个 initial distribution 中采样：

$$
x_0^{(i)}\sim Bel(x_0)
$$

然后产生：

$$
M
$$

个 particles。

Slides 提到：

> 这也是 Lab 中会做的事情。

---

## 10. Number of Particles

$$
M
$$

是 Particle Filter 的一个参数。

例如 slides 的简单例子：

$$
M=3
$$

initial weights：

$$
w_{t-1}^{(1)}=0.50
$$

$$
w_{t-1}^{(2)}=0.25
$$

$$
w_{t-1}^{(3)}=0.25
$$

表示：

- particle 1 最可信
- particle 2 和 3 各有一半那么可信

---

# Part IV - HMM Update Revisited

## 11. Continuous HMM Has Two Main Updates

### Step 1 - Control / Motion Update

$$
\overline{Bel}(x_t)
=
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
$$

含义：

> Given action $u_t$, propagate belief through dynamics.

### Step 2 - Measurement / Sensor Update

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
$$

含义：

> Given measurement $z_t$, apply Bayes' rule.

Particle Filter 的目标：

> 用 particles 模拟这两个 mathematical updates。

---

# Part V - Particle Filter Update Step 1: Motion Model

## 12. Propagate Every Particle

对每一个 previous particle：

$$
x_{t-1}^{(i)}
$$

使用 Motion Model：

$$
P(x_t|u_t,x_{t-1}^{(i)})
$$

采样新的 state：

$$
\boxed{
\bar{x}_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
}
$$

---

## 13. Intuition

每一个 particle 原本代表：

> “机器人可能在这里。”

执行 action $u_t$ 后，我们问：

> “如果机器人真的在这个 particle 对应的位置，它执行了 $u_t$ 后可能去哪里？”

所以每个 particle 都通过 probabilistic motion model 向前传播。

```text
old particle
     ↓
motion model + u_t
     ↓
sample new particle
```

---

## 14. Weights Do Not Change Here

Slides 特别强调：

> Motion Model step 中 particle weights 不变化。

也就是：

$$
\bar{w}_t^{(i)}
=
w_{t-1}^{(i)}
$$

因为此时只是根据 control：

$$
u_t
$$

传播 state hypothesis。

还没有利用新的 measurement。

> [!note]
> Slides 提醒：这一部分已经在 Lab 3 的 Motion Model 中实现过。

---

# Part VI - Particle Filter Update Step 2: Sensor Model

## 15. Use the New Observation

接下来获得 sensor measurement：

$$
z_t
$$

对于每一个 propagated particle：

$$
\bar{x}_t^{(i)}
$$

使用 Sensor Model 计算：

$$
P(z_t|\bar{x}_t^{(i)})
$$

---

## 16. Reweight Every Particle

新的 unnormalized weight：

$$
\boxed{
\tilde{w}_t^{(i)}
=
w_{t-1}^{(i)}
P(z_t|\bar{x}_t^{(i)})
}
$$

意思：

> previous weight × 当前 measurement 在该 state 下的 likelihood。

---

## 17. Example From Slides

previous weights：

$$
[0.50,\ 0.25,\ 0.25]
$$

Sensor Model likelihoods：

$$
[0.02,\ 0.20,\ 0.08]
$$

因此 unnormalized weights：

$$
0.50\times0.02=0.01
$$

$$
0.25\times0.20=0.05
$$

$$
0.25\times0.08=0.02
$$

所以：

$$
\tilde{w}
=
[0.01,\ 0.05,\ 0.02]
$$

---

## 18. Normalize Weights

总和：

$$
0.01+0.05+0.02=0.08
$$

normalize：

$$
w_t^{(1)}
=
\frac{0.01}{0.08}
=
0.125
$$

$$
w_t^{(2)}
=
\frac{0.05}{0.08}
=
0.625
$$

$$
w_t^{(3)}
=
\frac{0.02}{0.08}
=
0.250
$$

最终：

$$
\boxed{
w_t=
[0.125,\ 0.625,\ 0.250]
}
$$

并且：

$$
0.125+0.625+0.250=1
$$

---

## 19. Interpretation

Sensor measurement 告诉我们：

- particle 1 不太符合 observation
- particle 2 最符合 observation
- particle 3 次之

所以 measurement update 后：

$$
w_2=0.625
$$

成为最大。

> [!note]
> Slides 提醒：Sensor Model 的核心部分已经在 Lab 4 中实现过。

---

# Part VII - Why We Still Need Resampling

## 20. Basic Particle Filter Problem

做到：

1. Motion update
2. Sensor update

以后，看起来已经可以 approximate HMM 了。

但 slides 指出还缺一个重要：

$$
\boxed{\text{Step 3: Resampling}}
$$

没有 resampling 的版本称为：

**SIS Filter / Basic Particle Filter**

---

## 21. Why Can Particles Get Stuck?

关键原因：

> Particles only move according to the Motion Model.

假设某个 particle 跑到了：

> true belief 中 probability 很低的区域。

Sensor Model 会不断告诉我们：

> “这个 particle 很不可能。”

于是它的 weight 变得很小。

但如果不 resample：

> 这个 particle 仍然存在，并继续占用一个 particle slot。

---

## 22. Particle Waste

假设：

$$
M=1000
$$

如果其中很多 particles：

- weights 接近 0
- 位于 low-probability regions

那么虽然名义上有 1000 particles：

> 真正有用的 particles 可能只有很少一部分。

这会让 belief approximation 变差。

---

## 23. Big Idea of Resampling

Slides 的核心：

> Get rid of bad particles and focus on more promising ones.

也就是：

- high-weight particles 更容易被保留 / duplicated
- low-weight particles 更容易被删除

这样有限的 particle budget 会重新集中到：

> high-probability regions

---

# Part VIII - Particle Filter Update Step 3: Resampling

## 24. Turn Weights Into Intervals

假设 normalized weights：

$$
[0.125,\ 0.625,\ 0.250]
$$

也就是：

$$
\left[
\frac18,
\frac58,
\frac28
\right]
$$

把它们排在：

$$
[0,1]
$$

区间上。

对应 cumulative intervals：

### Particle 1

$$
[0,\ 0.125)
$$

### Particle 2

$$
[0.125,\ 0.750)
$$

### Particle 3

$$
[0.750,\ 1]
$$

区间越长：

> particle 被 sample 到的概率越大。

---

## 25. Naive Resampling

最直接的方法：

> Sample $M$ random numbers independently from $[0,1]$.

Slides example：

$$
[0.97,\ 0.26,\ 0.72]
$$

然后看每个 random number 落入哪个 particle interval。

例如：

- $0.26$ → Particle 2
- $0.72$ → Particle 2
- $0.97$ → Particle 3

所以新的 particle population 会包含：

```text
Particle 2
Particle 2
Particle 3
```

原来的 Particle 1 消失。

这正体现了：

> high probability particles get copied more often。

---

## 26. What Happens to Weights After Resampling?

Slides 给出的规则：

> Give all resampled particles equal weight.

也就是：

$$
\boxed{
w_t^{(i)}=\frac1M
}
$$

对于：

$$
M=3
$$

每个 particle：

$$
w_t^{(i)}=\frac13
$$

---

## 27. Why Equal Weights?

Slides 给出的 intuition：

> These particles all "survived" resampling, so they're all about as likely.

resampling 过程本身已经通过：

- duplication
- removal

把原来的 weight information 编码到了 particle population 中。

因此重新开始时可以赋予 equal weight。

---

# Part IX - Full Advanced Particle Filter

## 28. Three-Step Update

完整 Particle Filter 每一个 timestamp 执行：

### Step 1 - Motion Update

对每一个 particle：

$$
\bar{x}_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
$$

### Step 2 - Sensor Update

更新 weight：

$$
\tilde{w}_t^{(i)}
=
w_{t-1}^{(i)}
P(z_t|\bar{x}_t^{(i)})
$$

然后 normalize：

$$
w_t^{(i)}
=
\frac{\tilde{w}_t^{(i)}}
{\sum_j\tilde{w}_t^{(j)}}
$$

### Step 3 - Resample

根据：

$$
w_t^{(i)}
$$

重新 sample $M$ particles。

之后：

$$
w_t^{(i)}=\frac1M
$$

---

## 29. Full Loop

```text
Bel(x_(t-1))
 represented by particles
        ↓
     control u_t
        ↓
[1] Motion Model
        ↓
propagated particles
        ↓
 measurement z_t
        ↓
[2] Sensor Model
        ↓
updated weights
        ↓
normalize weights
        ↓
[3] Resample
        ↓
new equally-weighted particle set
        ↓
Bel(x_t)
```

然后下一时刻继续重复。

---

# Part X - Generating Better Random Samples

## 30. Problem With Naive Resampling

Naive approach：

> sample $M$ completely independent random numbers.

问题：

> 没有 guarantee 能很好地覆盖整个 $[0,1]$ interval。

例如 random numbers 可能偶然全挤在某一部分。

这会增加：

**sampling variance**

---

## 31. Low-Variance Resampling

Slides 给出的解决方法：

[[Low-Variance Resampling]]

核心：

> 只 sample 一个 random number，然后系统地覆盖 sampling space。

相比 independent random sampling：

- coverage 更 systematic
- 更 efficient
- variance 更低

Slides 明确指出：

> This is what people use IRL.

同时：

> 这也是 Lab 5 会实现的 resampling 方法。

---

## 32. Intuition

普通 resampling：

```text
random
random
random
random
random
```

每个 sample 都完全 independent。

Low-variance resampling：

```text
pick one random starting offset
          ↓
step through intervals systematically
          ↓
cover [0,1] more evenly
```

这样不会因为纯随机性而严重漏掉某些区间。

---

# Part XI - Why Particle Filters Work

## 33. Approximate Instead of Exact

Particle Filter 不尝试：

$$
\text{store exact } Bel(x_t)
$$

而是：

$$
Bel(x_t)
\approx
\text{weighted set of particles}
$$

当：

$$
M
$$

增加时，particle distribution 可以更好地近似 true belief。

---

## 34. Motion Model Handles Prediction

Motion Model：

$$
P(x_t|x_{t-1},u_t)
$$

负责：

> particles 应该如何随着机器人 action 移动。

---

## 35. Sensor Model Handles Correction

Sensor Model：

$$
P(z_t|x_t)
$$

负责：

> 哪些 particles 更符合当前 observation。

---

## 36. Resampling Focuses Computation

Resampling 负责：

> 把有限 computational resources 集中到更 probable 的 state regions。

因此三者分别解决：

```text
Motion Model → move hypotheses
Sensor Model → score hypotheses
Resampling   → focus hypotheses
```

这三个动作就是 Particle Filter 的核心。

---

# Part XII - Relationship to Previous Labs

## 37. Lab 3

Lecture 5 指出：

Motion Update：

$$
x_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
$$

实际上已经在：

[[Lab 3 - Motion Model]]

实现过。

---

## 38. Lab 4

Sensor Update：

$$
P(z_t|x_t^{(i)})
$$

核心已经在：

[[Lab 4 - Sensor Model]]

实现过。

---

## 39. Lab 5

现在 Lab 5 需要把前面的 pieces 组合：

```text
Motion Model
     +
Sensor Model
     +
Resampling
     ↓
Particle Filter
```

并使用：

[[Low-Variance Resampling]]

---

# Part XIII - Farewell to Perception

## 40. Goal of Perception

Slides 回顾：

[[Perception]]

也就是：

**Sense**

它的目标：

> Build a world model for the robot.

World Model 至少包括：

1. Where is the robot?
2. Where are the obstacles?

---

## 41. Where Is the Robot?

这个问题叫：

[[State Estimation]]

或者：

[[Localization]]

课程目前已经完整学习了：

- HMM
- Motion Model
- Sensor Model
- Particle Filter

用来解决 robot localization。

---

## 42. Where Are the Obstacles?

在本课程中：

> obstacle map 是提前给定的。

也就是说课程假设已经知道：

- walls
- map geometry
- obstacle layout

但是现实中：

> map 本身也可以由算法估计。

Slides 指出这也是 Perception 中非常重要的问题。

---

# Part XIV - SLAM

## 43. What Is SLAM?

[[SLAM]]

全称：

**Simultaneous Localization and Mapping**

意思：

> 同时估计 robot location 和 unknown environment map。

---

## 44. SLAM Belief

在 SLAM 中，belief 不只包含：

### 1. Map

未知 environment / obstacles 的 representation。

### 2. Robot Position

机器人在 map 中的位置。

所以 state estimation 从：

```text
Where am I?
```

升级成：

```text
Where am I?
+
What does the world look like?
```

---

## 45. Connection to Particle Filters

Slides 指出：

SLAM 同样可以使用：

- HMM-style state estimation
- Particle Filter sampling

核心思想和课程中学的 localization 相同。

只是：

> SLAM 更 complicated，因为 map 本身也是 unknown state 的一部分。

---

# Part XV - Lecture 1–5 Knowledge Chain

## 46. The Whole Story So Far

### Lecture 1

[[Lecture 01 - Welcome + Intro to Computational Robotics]]

建立机器人 pipeline：

```text
Perception → Planning → Control
```

### Lecture 2

[[Lecture 02 - Sense, Plan, Act + Intro to Perception]]

建立：

- State Estimation
- Belief
- HMM

得到：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

### Lecture 3

[[Lecture 03 - Motion Models]]

建立：

$$
P(x_t|x_{t-1},u_t)
$$

### Lecture 4

[[Lecture 04 - Sensor Models]]

建立：

$$
P(z_t|x_t)
$$

### Lecture 5

将全部内容组合：

```text
HMM
+
Motion Model
+
Sensor Model
+
Sampling
+
Resampling
=
Particle Filter Localization
```

---

# Key Takeaways

> [!summary]
> 1. Real robot state is continuous, so exact HMM belief representation is impractical.
> 2. Particle Filter 使用有限数量 particles 来近似 continuous belief。
> 3. 每个 particle 是一个 robot state hypothesis。
> 4. 每个 particle 有一个 weight 表示其 probability / likelihood。
> 5. Particle Filter 的完整 update 有 3 步：
>    - Motion Model
>    - Sensor Model
>    - Resampling
> 6. Motion step：
>
> $$
> \bar{x}_t^{(i)}
> \sim
> P(x_t|u_t,x_{t-1}^{(i)})
> $$
>
> 7. Sensor step：
>
> $$
> \tilde{w}_t^{(i)}
> =
> w_{t-1}^{(i)}
> P(z_t|\bar{x}_t^{(i)})
> $$
>
> 8. Sensor update 后需要 normalize weights。
> 9. 没有 resampling 的版本称为 SIS / Basic Particle Filter。
> 10. Resampling 会删除 low-weight particles，并复制 high-weight particles。
> 11. Resampling 后所有 particles 通常重新赋：
>
> $$
> w=\frac1M
> $$
>
> 12. Naive independent resampling coverage 不稳定。
> 13. Lab 5 使用 [[Low-Variance Resampling]]。
> 14. Particle Filter 是对 HMM belief update 的 sampling approximation。
> 15. State Estimation / Localization 是 Perception 的核心问题。
> 16. [[SLAM]] 同时估计 robot location 和 environment map，并沿用类似思想。

---

# Review Questions

### Q1. Why can't we exactly store a continuous belief distribution?

因为 continuous state space 有无限多个 possible states，计算机无法为每个 state 精确存一个 probability。

### Q2. What is a particle?

一个 robot state hypothesis：

$$
x_t^{(i)}
$$

### Q3. What does particle weight mean?

$$
w_t^{(i)}
$$

表示我们认为该 state hypothesis 有多 likely。

### Q4. What is the first Particle Filter update step?

Motion Model：

$$
\bar{x}_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
$$

### Q5. Do weights change during the motion update?

No.

Motion step 只传播 state hypothesis。

### Q6. What is the second update step?

Sensor Model。

根据：

$$
P(z_t|\bar{x}_t^{(i)})
$$

重新 scale particle weights。

### Q7. Why normalize weights?

让：

$$
\sum_i w_t^{(i)}=1
$$

使 weights 可以作为 probability distribution 用于 resampling。

### Q8. In the slides example, what are the normalized weights?

从：

$$
[0.50,\ 0.25,\ 0.25]
$$

和 sensor likelihoods：

$$
[0.02,\ 0.20,\ 0.08]
$$

得到：

$$
[0.125,\ 0.625,\ 0.250]
$$

### Q9. Why do we need resampling?

因为 low-probability particles 如果一直保留，会浪费有限的 particle budget。

### Q10. What happens during resampling?

根据 particle weights 重新 sample particles：

- high-weight particles 更可能被复制
- low-weight particles 更可能消失

### Q11. What are the weights after resampling?

通常：

$$
w_t^{(i)}=\frac1M
$$

### Q12. What is an SIS Filter?

只有：

- motion update
- sensor weighting

而没有 resampling 的 basic particle filter。

### Q13. What is Low-Variance Resampling?

一种更 systematic 的 resampling 方法，只需要一个 random starting sample，并更均匀地覆盖 sampling interval。

### Q14. Which lab implements low-variance resampling?

**Lab 5**

### Q15. What is Localization?

估计：

> Where is the robot in the world?

也是本课程 State Estimation 的主要问题。

### Q16. What is SLAM?

**Simultaneous Localization and Mapping**

同时估计：

- environment map
- robot pose inside the map

---

# Particle Filter Cheat Sheet

```text
INPUT:
Previous particles {x_(t-1)^(i), w_(t-1)^(i)}
Control u_t
Measurement z_t

FOR EACH PARTICLE:

1. MOTION UPDATE
   x_bar_t^(i) ~ P(x_t | u_t, x_(t-1)^(i))

2. SENSOR UPDATE
   w_tilde_t^(i)
   = w_(t-1)^(i) P(z_t | x_bar_t^(i))

3. NORMALIZE
   w_t^(i)
   = w_tilde_t^(i) / sum_j w_tilde_t^(j)

4. RESAMPLE
   Sample M particles according to w_t^(i)

5. RESET WEIGHTS
   w_t^(i) = 1 / M

OUTPUT:
New particle approximation of Bel(x_t)
```

---

# Connections

- [[Lecture 01 - Welcome + Intro to Computational Robotics]]
- [[Lecture 02 - Sense, Plan, Act + Intro to Perception]]
- [[Lecture 03 - Motion Models]]
- [[Lecture 04 - Sensor Models]]
- [[State Estimation]]
- [[Localization]]
- [[Hidden Markov Model]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Particle Filter]]
- [[Sampling]]
- [[Importance Sampling]]
- [[Low-Variance Resampling]]
- [[Perception]]
- [[SLAM]]
- [[Lab 3 - Motion Model]]
- [[Lab 4 - Sensor Model]]
- [[Lab 5 - Particle Filter]]
