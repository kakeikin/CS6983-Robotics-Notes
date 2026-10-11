---
topic: Sensor Model
course: CS6983 Computational Robotics
tags:
  - robotics
  - sensor-model
  - lidar
  - state-estimation
  - HMM
  - probability
status: reviewing
---

# Sensor Model

## 1. 一句话理解

**Sensor Model（传感器模型）**描述：

> 如果机器人真的处于某个 state $x_t$，那么得到当前 measurement $z_t$ 的概率是多少？

数学形式：

$$
\boxed{
P(z_t|x_t)
}
$$

在 [[Hidden Markov Model]] / [[State Estimation]] 中，它负责：

**Correction / Measurement Update**

---

# 2. Sensor Model 在 HMM 里的位置

HMM belief update：

$$
Bel(x_t)
=
\eta
P(z_t|x_t)
\overline{Bel}(x_t)
$$

其中：

$$
\overline{Bel}(x_t)
$$

是 Motion Model 做完 prediction 后得到的 predicted belief。

Sensor Model：

$$
P(z_t|x_t)
$$

则用当前 observation 去修正它。

流程：

```text
Predicted Belief
Bel_bar(x_t)
      ↓
Measurement z_t
      ↓
Sensor Model
      ↓
Correction
      ↓
Updated Belief
Bel(x_t)
```

---

# 3. Sensor Model 到底在问什么？

假设有两个 candidate states：

$$
x_t^{(A)}
$$

和：

$$
x_t^{(B)}
$$

真实 LIDAR scan 是：

$$
z_t
$$

Sensor Model 分别计算：

$$
P(z_t|x_t^{(A)})
$$

$$
P(z_t|x_t^{(B)})
$$

如果 A 的 predicted scan 与真实 measurement 很匹配：

$$
P(z_t|x_t^{(A)})
$$

就高。

如果 B 很不匹配：

$$
P(z_t|x_t^{(B)})
$$

就低。

因此 Sensor Model 本质上在做：

> **给 state hypothesis 打分。**

---

# 4. 为什么 Sensor Model 也必须是 Probabilistic？

Lecture 4 的解释和 Motion Model 类似：

> real world isn't perfect。

传感器不会永远给出理想 measurement。

LIDAR 的例子包括：

- beam 与 glass 发生复杂反应
- 来自其他 sensor 的 light interference
- sensor failures
- unexpected objects
- random measurements

因此不能只写一个完全 deterministic 的 measurement equation。

需要：

$$
P(z_t|x_t)
$$

来表达 uncertainty。

---

# 5. 为什么不能过度自信？

Slides 强调：

> **Overconfidence can be catastrophic for HMMs.**

LIDAR 虽然很 precise，但有明确的 failure modes。

所以好的 Sensor Model 不应该认为：

> “只要 measurement 不符合理想值，这个 state 就一定不可能。”

而应该：

> 针对不同 failure mode 加入 stochasticity。

---

# 6. 课程中的 Sensor：LIDAR

Lecture 4 使用：

[[LIDAR]]

作为 Sensor Model 的主要例子。

LIDAR 基本工作流程：

```text
Emit laser beam
      ↓
Beam hits object
      ↓
Laser returns
      ↓
Measure return
      ↓
Estimate distance
```

单个 LIDAR return 本质上可以看作：

> 到某个 obstacle 的 distance measurement。

---

# 7. 一次 Scan 是很多 Beams

整个 LIDAR scan：

$$
z_t
$$

由很多 individual beams 组成：

$$
z_t
=
(z_t^1,z_t^2,\dots,z_t^K)
$$

其中：

- $K$：beam 数量
- $z_t^k$：第 $k$ 个 beam 的 measured distance

---

# 8. Conditional Independence Assumption

课程做出一个重要假设：

> 给定 robot state $x_t$ 后，各个 beam measurements 条件独立。

因此：

$$
P(z_t|x_t)
=
P(z_t^1,\dots,z_t^K|x_t)
$$

近似为：

$$
\boxed{
P(z_t|x_t)
=
\prod_{k=1}^{K}
P(z_t^k|x_t)
}
$$

> [!warning]
> Lecture 4 明确说明：
>
> 这个假设并不完美，而是 Sensor Model 的一个 design choice。

---

# 9. 为什么这样做？

直接建立整个 scan 的 joint probability 很复杂。

利用 conditional independence 后：

> 只需要先解决单个 beam：

$$
P(z_t^k|x_t)
$$

然后把所有 beam likelihood 相乘即可。

所以问题从：

```text
How likely is the whole scan?
```

变成：

```text
How likely is each beam?
```

---

# 10. Map Assumption

课程假设：

> 已经有环境 obstacle map $m$。

因此对于一个 hypothesized state：

$$
x_t
$$

可以使用 map 预测：

> 如果机器人真的在这里，这束 LIDAR 应该测到多远？

---

# 11. Simulated / Expected Observation

对于第 $k$ 个 beam：

实际 measurement：

$$
z_t^k
$$

根据：

- robot state $x_t$
- map $m$

通过 [[Ray Casting]] 得到 expected measurement：

$$
\boxed{
z_t^{k*}
}
$$

Slides 称它为：

**simulated observation**

它表示：

> 如果机器人真的在当前 hypothesized state，这束 beam 理论上应该测到的距离。

---

# 12. Maximum Range

定义：

$$
z_{\max}
$$

表示：

> LIDAR sensor 的 maximum range。

通常有效 measurement：

$$
0\le z_t^k\le z_{\max}
$$

---

# 13. 为什么单个 Beam 也需要多种 Noise Model？

Lecture 4 把 single-beam stochasticity 分成 4 类：

1. Correct range with local measurement noise
2. Unexpected objects
3. Sensor failures
4. Random measurements

对应：

$$
p_{\text{hit}}
$$

$$
p_{\text{short}}
$$

$$
p_{\text{max}}
$$

$$
p_{\text{rand}}
$$

最终组合成一个 mixture model。

---

# 14. Factor 1：$p_{\text{hit}}$

## Correct Measurement With Local Noise

理想情况下：

$$
z_t^k
\approx
z_t^{k*}
$$

但 sensor measurement 会有小误差。

因此课程使用：

[[Gaussian Distribution]]

建模：

$$
\boxed{
p_{\text{hit}}(z_t^k|x_t,m)
=
\eta
\mathcal N
\left(
z_t^k;
z_t^{k*},
\sigma_{\text{hit}}^2
\right)
}
$$

在：

$$
0\le z_t^k\le z_{\max}
$$

范围内有效。

---

## Intuition

distribution 以：

$$
z_t^{k*}
$$

为中心。

```text
probability
    ^
    |          /\
    |         /  \
    |________/____\________> z
              z*
```

measurement 越接近 expected distance：

> likelihood 越高。

---

# 15. Factor 2：$p_{\text{short}}$

## Unexpected Objects

假设 map 认为 beam 应该一直走到：

$$
z_t^{k*}
$$

但中间突然出现：

- person
- moving object
- map 中没有的 obstacle

那么实际 return 会更短：

$$
z_t^k<z_t^{k*}
$$

因此课程用 exponential distribution：

$$
\boxed{
p_{\text{short}}(z_t^k|x_t,m)
=
\eta
\lambda_{\text{short}}
e^{-\lambda_{\text{short}}z_t^k}
}
$$

仅在：

$$
0\le z_t^k\le z_t^{k*}
$$

范围有效。

---

## Intuition

```text
probability
    ^
    |\
    | \
    |  \
    |   \____
    |___________> z
      0        z*
```

它专门解释：

> 为什么实际 obstacle 比 map 预测的更近。

---

# 16. Factor 3：$p_{\text{max}}$

## Sensor Failure

有时候 sensor 会完全 miss obstacle。

Lecture 4 举例：

- black / light-absorbing object
- bright-light related failure

此时 sensor 常见结果是：

$$
z_t^k=z_{\max}
$$

因此：

$$
\boxed{
p_{\text{max}}(z_t^k|x_t,m)
=
\begin{cases}
1,&z_t^k=z_{\max}\\
0,&\text{otherwise}
\end{cases}
}
$$

也就是：

> 在 $z_{\max}$ 位置有一个 spike。

---

# 17. Factor 4：$p_{\text{rand}}$

## Random Measurement

有时 range sensor 会产生无法解释的 measurement。

Slides 举例包括：

- reflection / bouncing effects
- sensor cross-talk / interference

为了简单处理，用 uniform distribution：

$$
\boxed{
p_{\text{rand}}(z_t^k|x_t,m)
=
\frac1{z_{\max}}
}
$$

当：

$$
0\le z_t^k<z_{\max}
$$

否则为 0。

---

## Intuition

```text
probability
    ^
    |----------------
    |
    |
    |________________> z
      0          zmax
```

意思：

> random error 在整个 measurement range 中都可能发生。

---

# 18. Four Components Summary

| Component | 解释 | Distribution |
| --- | --- | --- |
| $p_{\text{hit}}$ | 正常 measurement + 小误差 | Gaussian |
| $p_{\text{short}}$ | unexpected obstacle 导致过短 measurement | Exponential |
| $p_{\text{max}}$ | sensor miss / failure | Spike at $z_{\max}$ |
| $p_{\text{rand}}$ | random unexplained measurement | Uniform |

---

# 19. Weighted Mixture Model

最终不是只选择一种 noise。

而是将四种情况做 weighted average：

$$
\boxed{
P(z_t^k|x_t)
=
w_{\text{hit}}p_{\text{hit}}
+
w_{\text{short}}p_{\text{short}}
+
w_{\text{max}}p_{\text{max}}
+
w_{\text{rand}}p_{\text{rand}}
}
$$

并且 weights 必须满足：

$$
\boxed{
w_{\text{hit}}
+
w_{\text{short}}
+
w_{\text{max}}
+
w_{\text{rand}}
=
1
}
$$

---

# 20. 为什么要用 Mixture？

因为一束真实 LIDAR measurement 可能来自多种原因：

```text
正常测量
or
突然出现的 obstacle
or
sensor failure
or
random noise
```

如果只用一个 Gaussian：

> 无法很好描述这些 distinct failure modes。

所以 Sensor Model 使用：

> **mixture of distributions**

来更合理地覆盖真实情况。

---

# 21. Full LIDAR Sensor Model Algorithm

整个 Sensor Model 可以记成 4 步。

## Step 1：Collect Real LIDAR Returns

得到真实 scan：

$$
z_t
$$

---

## Step 2：Ray Casting

对每一个 beam：

$$
z_t^k
$$

根据：

- state $x_t$
- map $m$

计算：

$$
z_t^{k*}
$$

---

## Step 3：Compute Single-Beam Likelihood

使用四个 components：

$$
p_{\text{hit}},
p_{\text{short}},
p_{\text{max}},
p_{\text{rand}}
$$

得到：

$$
P(z_t^k|x_t)
$$

---

## Step 4：Multiply All Beams

利用 conditional independence：

$$
\boxed{
P(z_t|x_t)
=
\prod_{k=1}^{K}
P(z_t^k|x_t)
}
$$

得到：

> 整个 scan 在 hypothesized state $x_t$ 下的 likelihood。

---

# 22. 一个最重要的理解

Sensor Model **不是**直接告诉你：

> “机器人在哪里。”

它回答的是：

> “如果机器人在这里，看到这个 measurement 有多合理？”

也就是说：

```text
State Hypothesis
      ↓
Predict Sensor Reading
      ↓
Compare With Real Measurement
      ↓
Likelihood
```

然后 HMM / Particle Filter 再利用这个 likelihood 更新 belief。

---

# 23. Sensor Model 和 Particle Filter

在 [[Particle Filter]] 中：

每一个 particle：

$$
x_t^{(i)}
$$

代表一个 possible robot state。

Sensor Model 给它打分：

$$
P(z_t|x_t^{(i)})
$$

然后更新 particle weight：

$$
\boxed{
\tilde w_t^{(i)}
=
w_{t-1}^{(i)}
P(z_t|x_t^{(i)})
}
$$

因此可以记成：

> **Sensor Model = Weight the hypotheses.**

---

# 24. Forward Probability vs Inverse Intuition

Sensor Model 本身给：

$$
P(z_t|x_t)
$$

也就是：

> 给定 state，measurement 的 likelihood。

Lab 中的一些 visualization 则会帮助你直观理解：

> 给定 observation，哪些位置比较 plausible？

这种图更接近：

$$
P(x_t|z_t)
$$

但课程的 Sensor Model 本身仍然是：

$$
\boxed{
P(z_t|x_t)
}
$$

---

# 25. Symmetry 的问题

如果地图存在对称结构：

> 不同 robot locations 可能产生非常相似的 LIDAR scans。

因此：

$$
P(z_t|x_t)
$$

可能在多个不同 state 上都很高。

这也是为什么 localization 需要维护：

> distribution / belief

而不是过早只保留一个位置。

---

# 26. Sensor Fusion

Lecture 4 最后提醒：

现实机器人通常不只使用 LIDAR。

还可能使用：

- camera
- radar
- other sensors

这叫：

[[Sensor Fusion]]

一个主要优势：

> 不同 sensors 有不同 failure modes。

例如：

- LIDAR 在某些吸光表面可能失败
- camera 可能仍然有效
- camera 夜间可能变差
- LIDAR 有自己的光源，可以在黑暗中工作

---

# 27. Sensor Model vs Motion Model

| | Sensor Model | Motion Model |
| --- | --- | --- |
| Probability | $P(z_t|x_t)$ | $P(x_t|x_{t-1},u_t)$ |
| Main Question | 在这里看到这个 measurement 合理吗？ | 动完以后可能在哪里？ |
| HMM Role | Correction | Prediction |
| Particle Filter | Weight particles | Move particles |
| Main Uncertainty | measurement / sensor failure | control / dynamics uncertainty |

---

# Key Takeaways

> [!summary]
> 1. Sensor Model：
>
> $$
> P(z_t|x_t)
> $$
>
> 2. 它描述给定 state 后，当前 measurement 的 likelihood。
> 3. Lecture 4 使用 LIDAR 作为主要例子。
> 4. 一次 scan 包含许多 beams。
> 5. 课程假设 beams conditionally independent：
>
> $$
> P(z_t|x_t)
> =
> \prod_kP(z_t^k|x_t)
> $$
>
> 6. 通过 map + ray casting 得到 expected observation：
>
> $$
> z_t^{k*}
> $$
>
> 7. Single-beam model 有四个主要 components：
>    - $p_{\text{hit}}$
>    - $p_{\text{short}}$
>    - $p_{\text{max}}$
>    - $p_{\text{rand}}$
> 8. 四个 components 通过 weighted mixture 组合。
> 9. Sensor Model 是 HMM 的 Correction component。
> 10. 在 Particle Filter 中，它负责给 particles 重新赋权。
> 11. Sensor Model 的核心不是“直接找位置”，而是：
>
> **evaluate how well a state explains the measurement.**

---

# Review Questions

### Q1. What is a Sensor Model?

$$
P(z_t|x_t)
$$

给定 robot state 后，当前 measurement 出现的 likelihood。

### Q2. Why is it probabilistic?

因为 sensor measurement 存在正常 noise、unexpected objects、failures 和 random errors。

### Q3. What is $z_t^{k*}$?

在 state $x_t$ 和 map $m$ 下，通过 ray casting 得到的 expected / simulated beam measurement。

### Q4. Why use conditional independence?

为了把整个 scan likelihood 简化成 individual beam likelihood 的乘积。

### Q5. What are the four LIDAR noise components?

- $p_{\text{hit}}$
- $p_{\text{short}}$
- $p_{\text{max}}$
- $p_{\text{rand}}$

### Q6. What does Sensor Model do in Particle Filter?

根据当前 observation 对每个 particle 计算 likelihood，并更新它的 weight。

---

# One-Line Memory

> **Sensor Model = 假设机器人在某个 state，用地图预测传感器应该看到什么，再和真实 measurement 比较，为这个 state 计算 likelihood。**

---

# Connections

- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Particle Filter]]
- [[Motion Model]]
- [[LIDAR]]
- [[Ray Casting]]
- [[Gaussian Distribution]]
- [[Conditional Independence]]
- [[Sensor Fusion]]
- [[Lecture 04 - Sensor Models]]
