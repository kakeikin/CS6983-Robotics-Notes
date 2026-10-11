---
topic: Particle Filter
course: CS6983 Computational Robotics
tags:
  - robotics
  - particle-filter
  - HMM
  - state-estimation
  - localization
  - sampling
status: reviewing
---

# Particle Filter

## 1. 一句话理解

**Particle Filter（粒子滤波）**是一种用有限数量的样本（particles）来近似机器人状态概率分布的方法。

它解决的核心问题是：

> 机器人的状态是连续的，我们无法在计算机中精确保存整个 belief distribution，因此用很多“可能的机器人状态”来近似它。

---

# 2. 为什么需要 Particle Filter？

在 [[Hidden Markov Model]] 中，我们希望维护：

$$
Bel(x_t)
$$

表示：

> 给定历史 action 和 measurement 后，机器人位于每一个 possible state 的概率。

HMM 的连续形式可以写成：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
$$

其中：

- $x_t$：当前 robot state
- $u_t$：当前 control / action
- $z_t$：当前 sensor measurement
- $P(x_t|x_{t-1},u_t)$：[[Motion Model]]
- $P(z_t|x_t)$：[[Sensor Model]]

问题在于，真实机器人状态通常是连续的。

例如：

$$
x_t=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

$x$、$y$、$\theta$ 都可以取连续值。

因此我们不可能在计算机里存：

```text
每一个可能的 x
每一个可能的 y
每一个可能的 θ
对应的 probability
```

因为状态数量是无限的。

---

# 3. Particle Filter 的核心思想

Particle Filter 不再尝试精确保存整个：

$$
Bel(x_t)
$$

而是保存：

$$
M
$$

个 samples。

每个 sample 就叫：

**particle**

记作：

$$
x_t^{(i)}
$$

其中：

$$
i=1,2,\dots,M
$$

---

## 4. 一个 Particle 是什么？

一个 particle 就是：

> 对机器人当前 state 的一个猜测。

例如：

$$
x_t^{(1)}
=
\begin{bmatrix}
1.2\\
3.8\\
0.5
\end{bmatrix}
$$

可以理解成：

> “机器人可能在 $(1.2,3.8)$，heading 是 $0.5$ rad。”

如果有 1000 个 particles：

```text
Particle 1
Particle 2
Particle 3
...
Particle 1000
```

它们整体形成一团分布，用来近似真实：

$$
Bel(x_t)
$$

---

# 5. Particle Weight

每个 particle 还有一个：

$$
w_t^{(i)}
$$

表示：

> 这个 particle 有多可信。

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

# 6. 直觉例子

假设我们只有 3 个 particles：

```text
Particle A      weight = 0.50
Particle B      weight = 0.25
Particle C      weight = 0.25
```

这表示：

> 我们最相信 A，B 和 C 的可信度各只有 A 的一半。

注意：

Particle Filter 不要求只有一个“正确答案”。

它允许同时存在多个可能的位置。

这对 localization 很重要，因为机器人一开始可能真的不知道自己在哪里。

---

# 7. Particle Filter 的完整流程

Particle Filter 每个 timestamp 通常有 3 个核心步骤：

```text
1. Motion Update
2. Sensor Update
3. Resampling
```

也可以记成：

```text
Move
→ Weight
→ Resample
```

---

# 8. Step 1：Motion Update

假设我们已经有上一时刻 particle：

$$
x_{t-1}^{(i)}
$$

机器人执行 control：

$$
u_t
$$

对每个 particle，通过 [[Motion Model]] 采样新的 state：

$$
\boxed{
\bar{x}_t^{(i)}
\sim
P(x_t|u_t,x_{t-1}^{(i)})
}
$$

意思是：

> 如果机器人真的在这个 particle 所代表的位置，那么执行当前动作后，它可能去哪里？

---

## 9. 为什么是“采样”而不是直接移动？

因为 Motion Model 本身是 probabilistic：

$$
P(x_t|x_{t-1},u_t)
$$

同样的：

- previous state
- control input

可能产生略微不同的结果。

原因包括：

- actuator error
- steering error
- model error
- environment uncertainty

所以每个 particle 都会通过 noisy motion model 向前传播。

---

## 10. Motion Update 时 weight 不变

在这一步：

$$
w_t^{(i)}
=
w_{t-1}^{(i)}
$$

因为我们只是根据：

$$
u_t
$$

更新“机器人可能去了哪里”。

此时还没有使用新的 sensor measurement。

---

# 11. Step 2：Sensor Update

接下来机器人收到新的 measurement：

$$
z_t
$$

对于每一个 propagated particle：

$$
\bar{x}_t^{(i)}
$$

我们利用 [[Sensor Model]]：

$$
P(z_t|\bar{x}_t^{(i)})
$$

判断：

> “如果机器人真的在这个 particle 的位置，现在看到这个 measurement 合不合理？”

---

## 12. 更新 Particle Weight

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

```text
旧可信度
×
当前 sensor observation 在这个位置下的 likelihood
=
新的可信度
```

---

# 13. Lecture 5 中的例子

假设之前的 weights：

$$
[0.50,\ 0.25,\ 0.25]
$$

Sensor Model 给出的 measurement likelihood：

$$
[0.02,\ 0.20,\ 0.08]
$$

那么：

### Particle 1

$$
0.50\times0.02=0.01
$$

### Particle 2

$$
0.25\times0.20=0.05
$$

### Particle 3

$$
0.25\times0.08=0.02
$$

得到：

$$
[0.01,\ 0.05,\ 0.02]
$$

---

# 14. Normalize Weights

因为：

$$
0.01+0.05+0.02=0.08
$$

所以 normalize：

$$
w_1=\frac{0.01}{0.08}=0.125
$$

$$
w_2=\frac{0.05}{0.08}=0.625
$$

$$
w_3=\frac{0.02}{0.08}=0.250
$$

最终：

$$
\boxed{
[0.125,\ 0.625,\ 0.250]
}
$$

含义：

> Sensor data 让 Particle 2 变成了最可信的位置假设。

---

# 15. Step 3：Resampling

这是 Particle Filter 最重要的步骤之一。

问题是：

即使某些 particles 的 weight 已经非常小，它们仍然存在。

例如：

```text
Particle A weight = 0.001
Particle B weight = 0.800
Particle C weight = 0.199
```

如果不做 resampling：

Particle A 仍然占一个 particle slot。

这相当于：

> 把计算资源浪费在一个几乎不可能的位置上。

---

# 16. Resampling 的核心思想

一句话：

> **删除不可信 particles，复制可信 particles。**

High-weight particles：

> 更容易被 sample 多次。

Low-weight particles：

> 更容易消失。

---

# 17. Resampling 的直觉

假设 normalized weights：

$$
[0.125,\ 0.625,\ 0.250]
$$

对应区间：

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

如果随机数是：

$$
[0.97,\ 0.26,\ 0.72]
$$

那么：

- $0.97$ → Particle 3
- $0.26$ → Particle 2
- $0.72$ → Particle 2

得到新的 particle set：

```text
Particle 3
Particle 2
Particle 2
```

Particle 1 消失。

Particle 2 被复制两次。

---

# 18. Resampling 后 weight 怎么办？

Slides 中采用：

$$
\boxed{
w_t^{(i)}=\frac1M
}
$$

如果：

$$
M=3
$$

那么：

$$
w_t^{(i)}=\frac13
$$

---

## 19. 为什么重新设成 equal weight？

因为 resampling 已经通过：

- particle 被复制多少次
- particle 是否被删除

把原来的 probability information 编码进 particle population。

所以 resampling 之后可以重新从 equal weight 开始。

---

# 20. Full Particle Filter Algorithm

完整流程：

```text
INPUT:
Previous particles
{x_(t-1)^(i), w_(t-1)^(i)}

Control u_t
Measurement z_t


STEP 1 - MOTION UPDATE

For each particle:

x_bar_t^(i)
~ P(x_t | u_t, x_(t-1)^(i))


STEP 2 - SENSOR UPDATE

w_tilde_t^(i)
=
w_(t-1)^(i)
P(z_t | x_bar_t^(i))


STEP 3 - NORMALIZE

w_t^(i)
=
w_tilde_t^(i)
/
sum_j w_tilde_t^(j)


STEP 4 - RESAMPLE

Sample M particles
according to w_t^(i)


STEP 5 - RESET WEIGHTS

w_t^(i)=1/M


OUTPUT:

New particle approximation
of Bel(x_t)
```

---

# 21. 可以记成三个动词

我最推荐这样记：

## 1. Move

利用：

[[Motion Model]]

移动 particles。

## 2. Weight

利用：

[[Sensor Model]]

判断哪些 particles 更符合 observation。

## 3. Resample

保留 good particles，淘汰 bad particles。

所以：

$$
\boxed{
\text{Move}
\rightarrow
\text{Weight}
\rightarrow
\text{Resample}
}
$$

---

# 22. Particle Filter 和 HMM 的关系

Particle Filter 不是另一套完全独立的算法。

它本质上是在做：

> **HMM belief update 的 sampling approximation。**

HMM 理论公式：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\int
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
dx_{t-1}
$$

Particle Filter 用 particles 来近似：

### Integral

通过 sampling approximates。

### Motion Model

负责 propagate particles。

### Sensor Model

负责 reweight particles。

### Normalization + Resampling

让 sampled belief 继续集中在 high-probability regions。

---

# 23. Basic Particle Filter vs Advanced Particle Filter

如果只做：

```text
Motion Update
+
Sensor Update
```

但不做：

```text
Resampling
```

Slides 称为：

**SIS Filter**

也叫：

**Basic Particle Filter**

加入 resampling 后：

> 才是课程重点使用的 advanced Particle Filter。

---

# 24. 为什么 Basic Particle Filter 不够好？

因为久而久之：

很多 particles 会出现：

$$
w\approx0
$$

但它们仍然占位置。

这叫：

> particles stuck in unlikely regions

结果：

```text
1000 particles
```

看起来很多，

但真正有效的可能只有几十个。

Resampling 的作用就是：

> 把 particle budget 重新集中到高概率区域。

---

# 25. Low-Variance Resampling

Naive resampling：

> 独立生成 $M$ 个 random numbers。

问题：

> 完全随机的 samples 不保证均匀覆盖 $[0,1]$。

可能发生 clustering。

---

## 26. Low-Variance Resampling 的思想

[[Low-Variance Resampling]]：

> 只生成一个 random starting point，然后按固定间隔系统性地走过整个 probability interval。

优点：

- sampling variance 更低
- coverage 更均匀
- computationally efficient
- robotics 中很常用

Slides 说明：

> Lab 5 会使用这种方法。

---

# 27. Particle 数量 M 的影响

$$
M
$$

是一个重要 hyperparameter。

### M 太小

优点：

- fast

缺点：

- approximation 粗糙
- 可能漏掉真实 state
- belief representation 差

---

### M 很大

优点：

- 更好 approximates belief
- 更稳定

缺点：

- 更多 computation
- Motion Model 要跑更多次
- Sensor Model 要算更多次

所以实际需要：

> accuracy 和 computational cost 之间做 trade-off。

---

# 28. Particle Filter 最适合什么问题？

Particle Filter 非常适合：

- nonlinear systems
- non-Gaussian uncertainty
- multi-modal belief

例如机器人可能同时认为：

```text
我可能在房间左边
也可能在房间右边
```

这种 belief 有多个 peaks。

Particle Filter 可以自然表示。

---

# 29. 为什么它适合 Localization？

Localization 的问题：

> Where is the robot?

Particle Filter 可以让 particles 分布在整个 map。

随着：

- Motion Model
- Sensor Model
- Resampling

不断运行，

particles 会逐渐集中到：

> 和实际 sensor observation 最一致的位置。

---

# 30. Particle Filter 和 Gaussian Filter 的区别直觉

Particle Filter：

> 用很多 samples 表示 distribution。

例如：

```text
• •
  •••
     •
 •      •••
```

它可以表示非常奇怪、multi-modal 的 distribution。

如果只用单个 Gaussian：

> 通常只能很好描述一个主要 peak。

所以 Particle Filter 的优势是：

> distribution shape 非常灵活。

---

# 31. 一个完整直觉例子

假设机器人一开始不知道自己在哪里。

我们在地图中随机撒：

```text
1000 particles
```

### 第一次移动

机器人向前走。

所有 particles：

> 根据 Motion Model 向前传播。

---

### 第一次看到 LIDAR

真实 robot 在某个走廊。

Sensor Model 检查：

> 哪些 particle 的 simulated LIDAR 和真实 LIDAR 最像？

这些 particle：

$$
weight\uparrow
$$

其他：

$$
weight\downarrow
$$

---

### Resampling

high-weight particles：

> 被复制。

low-weight particles：

> 消失。

---

### 再移动

particle cloud 继续根据 motion propagation。

---

### 再测量

Sensor Model 再次筛选。

---

经过多次：

```text
Move
→ Weight
→ Resample
```

particles 最终集中在机器人真实位置附近。

这就是：

[[Localization]]

---

# 32. Particle Filter 的三个核心模型 / 操作

| Component | 作用 |
| --- | --- |
| Motion Model | 预测 particle 怎么移动 |
| Sensor Model | 判断 particle 和 observation 是否匹配 |
| Resampling | 把 particle 集中到高概率区域 |

可以记成：

```text
Motion Model = prediction

Sensor Model = correction

Resampling = concentration
```

---

# 33. 常见误区

## 误区 1

Particle 就是“真实 robot”。

不是。

Particle 是：

> state hypothesis。

---

## 误区 2

weight 最大的 particle 一定是真实 state。

不是。

它只是：

> 当前 sampled hypotheses 中最 plausible 的一个。

---

## 误区 3

Particle Filter 直接输出一个位置。

不完全是。

Particle Filter 本质上输出：

> 一个 sampled belief distribution。

如果需要单个 position estimate，可以再计算：

- weighted mean
- highest-weight particle
- cluster center

但这些属于 belief 上面的额外 estimate。

---

## 误区 4

Resampling 会让 robot 移动。

不会。

Robot state hypothesis 的 physical propagation 由：

[[Motion Model]]

完成。

Resampling 只是：

> 重新分配 computational representation。

---

# 34. 和 CS6983 前几节的关系

```text
Lecture 2
HMM / State Estimation
       ↓
Lecture 3
Motion Model
       ↓
Lecture 4
Sensor Model
       ↓
Lecture 5
Particle Filter
```

也就是：

$$
\boxed{
\text{HMM theory}
+
\text{Motion Model}
+
\text{Sensor Model}
+
\text{Sampling}
=
\text{Particle Filter}
}
$$

---

# 35. 和 SLAM 的关系

[[SLAM]]

全称：

**Simultaneous Localization and Mapping**

比普通 localization 更复杂：

普通 localization：

> map 已知，只估计 robot pose。

SLAM：

> map 未知，同时估计 map 和 robot pose。

Slides 指出：

> SLAM 也可以使用 HMM / Particle Filter 的核心思想。

所以你现在学的 Particle Filter 是后续高级 robotics 的重要基础。

---

# Key Takeaways

> [!summary]
> 1. Particle Filter 用有限 particles 近似 continuous belief distribution。
> 2. 每个 particle 是一个 robot state hypothesis。
> 3. 每个 particle 有一个 weight。
> 4. Particle Filter 本质是 HMM state estimation 的 sampling approximation。
> 5. 完整更新有三步：
>    - Motion Update
>    - Sensor Update
>    - Resampling
> 6. Motion Update：
>
> $$
> x_t^{(i)}
> \sim
> P(x_t|u_t,x_{t-1}^{(i)})
> $$
>
> 7. Sensor Update：
>
> $$
> \tilde w_t^{(i)}
> =
> w_{t-1}^{(i)}
> P(z_t|x_t^{(i)})
> $$
>
> 8. 更新后需要 normalize weights。
> 9. Resampling 会复制 high-weight particles，删除 low-weight particles。
> 10. Resampling 后通常重新设：
>
> $$
> w_t^{(i)}=\frac1M
> $$
>
> 11. Low-Variance Resampling 比 naive random resampling 更稳定。
> 12. Particle Filter 特别适合 nonlinear、non-Gaussian、multi-modal state estimation。
> 13. Localization 和 SLAM 都是 Particle Filter 的重要应用。

---

# Review Questions

### Q1. What problem does Particle Filter solve?

它用 samples 近似无法精确表示的 continuous belief distribution。

---

### Q2. What is a particle?

一个 robot state hypothesis。

---

### Q3. What is the role of particle weight?

表示该 state hypothesis 的 relative likelihood。

---

### Q4. What are the three main Particle Filter steps?

1. Motion Update
2. Sensor Update
3. Resampling

---

### Q5. Why do we need resampling?

避免大量低概率 particles 一直占用 computational resources。

---

### Q6. What happens to high-weight particles during resampling?

它们更有可能被复制。

---

### Q7. What happens to low-weight particles?

它们更有可能被删除。

---

### Q8. Why are weights reset to $1/M$ after resampling?

因为 resampling 已经通过 particle multiplicity 编码了原本的 weight information。

---

### Q9. What is SIS?

没有 resampling 的 Basic Particle Filter。

---

### Q10. Why use Low-Variance Resampling?

因为它比完全独立随机采样更系统地覆盖 probability interval，并降低 sampling variance。

---

# One-Line Memory

> **Particle Filter = 用很多带权重的状态假设，经过 Motion Model 移动、Sensor Model 打分，再通过 Resampling 淘汰差的、复制好的，从而近似机器人真实状态的 probability distribution。**

---

# Connections

- [[State Estimation]]
- [[Localization]]
- [[Hidden Markov Model]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Sampling]]
- [[Importance Sampling]]
- [[Low-Variance Resampling]]
- [[SLAM]]
- [[Lecture 03 - Motion Models]]
- [[Lecture 04 - Sensor Models]]
- [[Lecture 05 - HMMs and Particle Filters]]
