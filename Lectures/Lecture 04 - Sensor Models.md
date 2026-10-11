---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 4
topic: Sensor Models
tags:
  - robotics
  - sensor-model
  - lidar
  - state-estimation
  - HMM
  - probability
  - sensor-fusion
status: reviewing
---

# Lecture 04 - Sensor Models

> [!note]
> 这份 slide 封面写的是 **CS 7690 Fall 2026**。这里为了和你当前 Obsidian 中 Lecture 1–3 的 CS6983 课程结构保持一致，文件仍归在 CS6983 Computational Robotics 笔记中。

## 1. Big Picture

这节课接着 [[Lecture 03 - Motion Models]]。

在 HMM state estimation 中：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

我们需要两个核心 probability model：

### Motion Model

$$
P(x_t|u_t,x_{t-1})
$$

回答：

> 给定 previous state 和 action，机器人下一时刻可能在哪里？

这个已经在 Lecture 3 建好了。

### Sensor Model

$$
P(z_t|x_t)
$$

回答：

> 如果机器人真的在 state $x_t$，那么得到当前 measurement $z_t$ 的概率是多少？

Lecture 4 的核心任务就是：

$$
\boxed{\text{Build }P(z_t|x_t)}
$$

本节课使用的 sensor 是：

[[LIDAR]]

---

# Part I - Review: State Estimation

## 2. Belief

机器人维护：

$$
Bel(x_t)
$$

它表示：

> 给定历史信息后，每一个 possible state 的 probability。

Belief 也可以叫：

- posterior distribution
- information state
- state of knowledge

---

## 3. HMM State Estimator

完整公式：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

可以拆成两步：

### Prediction

$$
\overline{Bel}(x_t)
=
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

使用：

[[Motion Model]]

### Correction

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\overline{Bel}(x_t)
$$

使用：

[[Sensor Model]]

> [!important]
> Lecture 3 完成了 Motion Model。
>
> Lecture 4 完成 Sensor Model。
>
> 两个模型都有以后，就拥有构建完整 HMM state estimator 所需要的核心组件。

---

# Part II - Intro to LIDAR

## 4. What Is LIDAR?

课程选择：

**LIDAR**

作为 sensor model 的主要例子。

LIDAR 的基本过程：

```text
Shoot laser beam
      ↓
Beam hits object
      ↓
Laser returns
      ↓
Measure return time
      ↓
Infer distance / 3D point
```

Slides 的核心描述：

> LIDAR sensors shoot lasers into the environment and wait for those lasers to bounce back.

---

## 5. Beam and Return

一束 LIDAR laser 发出去：

**Beam**

然后碰到物体并反射回来：

**Return**

通过测量：

$$
\text{time between emission and return}
$$

可以得到被击中物体的位置 / 距离信息。

现实中的大量 return 会形成：

**3D point cloud**

其中每一个 point 都对应一次 LIDAR return。

---

## 6. LIDAR Pros and Cons

### Pros

#### Works in the dark

因为 LIDAR：

> provides its own light source.

不像普通 camera 那样依赖外部照明。

#### High-fidelity 3D measurements

LIDAR 可以直接产生 3D geometric information。

### Cons

#### Expensive

Slides 指出 LIDAR 的成本虽然下降，但仍然可能比较高。

#### Weather sensitivity

由于依赖 laser/light，可能在：

- fog
- other adverse weather

中遇到问题。

> [!note]
> Slides 也明确提醒：LIDAR 的优劣是 robotics 中长期存在争议的话题，这里并不是在声称它一定比 camera 更好。

---

# Part III - Why Is the Sensor Model Probabilistic?

## 7. Sensor Model

我们想建立：

$$
P(z_t|x_t)
$$

即：

> 给定 robot state $x_t$，出现当前 sensor measurement $z_t$ 的概率。

---

## 8. Why Not Deterministic?

原因与 Motion Model 类似：

> The real world isn't perfect.

即使知道：

- robot state
- map
- sensor geometry

也无法保证传感器永远得到唯一、完全准确的 measurement。

Slides 给出的例子包括：

- LIDAR beam interacting with glass
- light interference from other sensors
- other real-world imperfections

因此 Sensor Model 必须包含：

**stochasticity** 随机性

---

## 9. Avoid Overconfidence

Slides 特别强调：

> Overconfidence can be catastrophic for HMMs.

因为如果 sensor model 认为：

```text
某 measurement 只有一个 state 能产生
```

但现实 sensor 恰好出现异常，那么正确的 state 可能被赋予极低概率。

因此好的 sensor model 应该：

- 利用 LIDAR 很精确这一特点
- 同时明确建模常见 failure modes
- 对这些 failure 加入合理 stochasticity

---

# Part IV - From a LIDAR Scan to Individual Beams

## 10. A Scan Contains Many Beams

一次 LIDAR scan：

$$
z_t
$$

实际上由许多 individual beam measurements 组成：

$$
z_t
=
\left[
z_t^1,
z_t^2,
\dots,
z_t^K
\right]
$$

其中：

- $K$：beam 数量
- $z_t^k$：第 $k$ 个 beam 的 measurement

---

## 11. Conditional Independence Assumption

课程作出一个重要设计假设：

> 给定 robot state $x_t$ 后，各个 LIDAR beam measurement 条件独立。

因此：

$$
P(z_t|x_t)
=
P(z_t^1,z_t^2,\dots,z_t^K|x_t)
$$

可以近似分解为：

$$
\boxed{
P(z_t|x_t)
=
\prod_{k=1}^{K}
P(z_t^k|x_t)
}
$$

这意味着：

> 先计算每一束 beam 的 probability，再把所有 beam probabilities 相乘。

> [!warning]
> Slides 明确指出：这个 conditional independence assumption 并不完美。
>
> 它是 Sensor Model 的一个 **design choice**。

---

# Part V - Single Beam Sensor Model

## 12. Goal

现在问题简化成：

$$
P(z_t^k|x_t)
$$

即：

> 给定 robot state $x_t$，第 $k$ 个 LIDAR beam 出现当前 measurement 的概率是多少？

---

## 13. Map Assumption

课程做了一个重要假设：

> 我们已经拥有环境中大部分 obstacle 的 map $m$。

因此 Sensor Model 实际上会利用：

- robot state $x_t$
- map $m$
- measured beam distance $z_t^k$

Slides 指出：

> Building the map itself is another major perception problem, but this course does not focus on it here.

---

## 14. Beam Measurement Is a Distance

单个 beam measurement 本质上是：

> 到该 beam 击中 obstacle 的距离 measurement。

记实际 measurement：

$$
z_t^k
$$

---

## 15. Expected / Simulated Measurement

根据：

- hypothesized robot state $x_t$
- map $m$

我们可以通过：

[[Ray Casting]]

模拟这束 beam 理论上应该碰到哪里。

得到：

$$
z_t^{k*}
$$

它表示：

> 当前 state 假设为 $x_t$ 时，第 $k$ 束 beam **应该测到的距离**。

Slides 把它称为：

**simulated observation**

---

## 16. Maximum Sensor Range

另外定义：

$$
z_{\max}
$$

表示：

> LIDAR sensor 的 maximum measurable range。

所以常见 measurement 范围是：

$$
0 \le z_t^k \le z_{\max}
$$

---

# Part VI - Four Sources of LIDAR Noise

## 17. The Four Factors

Slides 将 single-beam noise 分成四种：

1. Correct measurement with local noise
2. Unexpected objects
3. Sensor failures
4. Random measurements

对应四个 probability components：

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

---

# Factor 1 - Correct Measurement With Local Noise

## 18. $p_{\text{hit}}$

第一种情况：

> Sensor 测到了正确 obstacle，只是 measurement 有一点正常误差。

理想 expected measurement：

$$
z_t^{k*}
$$

实际 measurement：

$$
z_t^k
$$

通常应该非常接近。

因此用：

[[Gaussian Distribution]]

来建模。

---

## 19. Gaussian Model

核心形式：

$$
p_{\text{hit}}(z_t^k|x_t,m)
=
\eta
\mathcal N
\left(
z_t^k;
z_t^{k*},
\sigma_{\text{hit}}^2
\right)
$$

在有效 sensor range：

$$
0 \le z_t^k \le z_{\max}
$$

之外概率为 0。

这里：

- mean：

$$
z_t^{k*}
$$

- variance：

$$
\sigma_{\text{hit}}^2
$$

---

## 20. Intuition of $p_{\text{hit}}$

图像是一条窄 Gaussian：

```text
probability
     ^
     |          /\
     |         /  \
     |        /    \
     |_______/______\________> measurement
             z*
```

含义：

> Measurement 越接近 expected distance $z_t^{k*}$，probability 越高。

$\sigma_{\text{hit}}$ 控制：

> 正常 measurement noise 有多大。

---

# Factor 2 - Unexpected Objects

## 21. $p_{\text{short}}$

第二种情况：

> LIDAR hit 到了 map 中没有的 unexpected object。

例如：

- human
- temporary object
- moving obstacle

假设 map 认为 obstacle 应该在：

$$
z_t^{k*}
$$

但中间突然站了一个人。

那么实际 measurement：

$$
z_t^k
<
z_t^{k*}
$$

也就是说：

> Unexpected object 会造成比 expected measurement **更短的 range**。

---

## 22. Exponential Model

Slides 使用 exponential distribution：

$$
p_{\text{short}}(z_t^k|x_t,m)
=
\eta
\lambda_{\text{short}}
e^{-\lambda_{\text{short}}z_t^k}
$$

在：

$$
0 \le z_t^k \le z_t^{k*}
$$

范围内有效。

否则：

$$
p_{\text{short}}=0
$$

---

## 23. Intuition of $p_{\text{short}}$

直觉：

> 越短的 unexpected reading，模型给出的 likelihood 越高，然后随着距离增加指数下降。

大致形状：

```text
probability
     ^
     |\
     | \
     |  \
     |   \____
     |___________> measurement
       0        z*
```

这个 factor 专门解释：

> “为什么实际 return 比 map 预测的更近？”

---

# Factor 3 - Sensor Failures

## 24. $p_{\text{max}}$

第三种情况：

> Sensor completely misses an obstacle.

Slides 举例：

- black / light-absorbing objects
- bright light
- other sensor failure conditions

当 sensor miss 掉 obstacle 时，一个常见输出是：

$$
z_{\max}
$$

也就是：

> sensor 报告 maximum range。

---

## 25. Point Mass at $z_{\max}$

因此：

$$
p_{\text{max}}(z_t^k|x_t,m)
=
\begin{cases}
1, & z_t^k=z_{\max}\\
0, & \text{otherwise}
\end{cases}
$$

也就是在：

$$
z_{\max}
$$

位置产生一个 spike。

直觉：

```text
probability
     ^
     |                 |
     |                 |
     |                 |
     |_________________|__> measurement
                      zmax
```

---

# Factor 4 - Random Measurements

## 26. $p_{\text{rand}}$

第四种情况：

> Sensor 产生完全无法解释的 random measurement。

可能来自：

- weird reflections
- bouncing off surfaces
- cross-talk / interference between sensors

Slides 举的直觉例子包括：

> 两台 robot / autonomous vehicle 的 sensors 相互干扰。

---

## 27. Uniform Model

课程用 uniform distribution：

$$
p_{\text{rand}}(z_t^k|x_t,m)
=
\frac{1}{z_{\max}}
$$

当：

$$
0 \le z_t^k < z_{\max}
$$

否则：

$$
0
$$

直觉：

> 既然是 random reading，就假设整个 sensor range 内任何值都差不多可能。

```text
probability
     ^
     |-------------
     |
     |
     |________________> measurement
       0          zmax
```

---

# Part VII - Putting the Four Noise Models Together

## 28. Mixture Model

Single-beam probability 不是只选其中一个 component。

而是将四个 component 做：

**weighted average**

Slides 使用 weights：

$$
w_{\text{hit}},
w_{\text{short}},
w_{\text{max}},
w_{\text{rand}}
$$

要求：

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

## 29. Final Single-Beam Sensor Model

于是：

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

更完整地写：

$$
P(z_t^k|x_t)
=
\begin{bmatrix}
w_{\text{hit}}\\
w_{\text{short}}\\
w_{\text{max}}\\
w_{\text{rand}}
\end{bmatrix}^{T}
\begin{bmatrix}
p_{\text{hit}}(z_t^k|x_t)\\
p_{\text{short}}(z_t^k|x_t)\\
p_{\text{max}}(z_t^k|x_t)\\
p_{\text{rand}}(z_t^k|x_t)
\end{bmatrix}
$$

---

## 30. Shape of the Final Distribution

组合后的 distribution 会同时保留四种结构：

- expected measurement 附近的 Gaussian peak
- shorter measurements 上的 exponential tail
- $z_{\max}$ 位置的 failure spike
- 整个 range 上的 low uniform background

所以最终模型不是简单 Gaussian，而是：

> 一个针对 LIDAR failure modes 设计的 mixture distribution。

---

# Part VIII - Full LIDAR Scan Algorithm

## 31. Complete Sensor Model

整个 scan：

$$
z_t
=
[z_t^1,\dots,z_t^K]
$$

使用 conditional independence：

$$
\boxed{
P(z_t|x_t)
=
\prod_{k=1}^{K}
P(z_t^k|x_t)
}
$$

---

## 32. LIDAR Sensor Model Algorithm

Slides 给出的 algorithm：

### Step 1 - Collect Real Returns

获得实际 LIDAR scan：

$$
z_t
$$

### Step 2 - Ray Cast

对于每一个 beam $k$：

根据：

- current state $x_t$
- map $m$

计算 expected return：

$$
z_t^{k*}
$$

### Step 3 - Score Each Beam

计算：

$$
P(z_t^k|x_t)
$$

使用四种 noise components：

- $p_{\text{hit}}$
- $p_{\text{short}}$
- $p_{\text{max}}$
- $p_{\text{rand}}$

### Step 4 - Multiply All Beam Likelihoods

最终：

$$
\boxed{
P(z_t|x_t)
=
\prod_{k=1}^{K}
P(z_t^k|x_t)
}
$$

得到：

> 整个 real laser scan 在假设 state $x_t$ 下的 likelihood。

---

# Part IX - How to Interpret the Sensor Model

## 33. What Does $P(z_t|x_t)$ Mean?

Sensor Model 给出：

$$
P(z_t|x_t)
$$

要读成：

> **如果机器人真的在 $x_t$，看到当前 scan $z_t$ 有多合理？**

它不是直接回答：

> “机器人在哪里？”

而是在为不同 state 打 likelihood score。

---

## 34. High Likelihood State

如果一个 hypothesized state：

$$
x_t^{(A)}
$$

经过 ray casting 得到的 simulated scan 和真实 scan 非常接近：

$$
z_t^* \approx z_t
$$

那么：

$$
P(z_t|x_t^{(A)})
$$

会较高。

---

## 35. Low Likelihood State

如果 state：

$$
x_t^{(B)}
$$

预测出来的 obstacles / beam distances 与真实 scan 差很多：

$$
z_t^* \not\approx z_t
$$

那么：

$$
P(z_t|x_t^{(B)})
$$

会较低。

因此 sensor model 可以帮助 HMM：

> 判断哪些 possible states 更符合当前 sensor observation。

---

# Part X - Lab 4 Preview

## 36. Lab 4 Goal

Slides 预告 Lab 4 会：

- build a LIDAR sensor model in simulation
- tune the sensor model
- plot an inverse probability image
- use the image to tune the model

---

## 37. Forward vs Inverse Probability

Sensor Model 本身给：

$$
P(z_t|x_t)
$$

Slides 说明 Lab 4 中看到的图实际上近似：

$$
P(x_t|z_t)
$$

也就是：

> 给定当前 measurement，哪些 robot locations / states 看起来更合理？

---

## 38. Inverse Probability Image

Lab 中会把不同 spatial positions 的 likelihood 画出来。

这可以帮助观察：

- 哪些位置与当前 scan 更匹配
- map geometry 如何影响 likelihood
- symmetry 如何产生多个相似的 high-likelihood regions

> [!important]
> 如果地图中存在对称结构，相同或相似的 LIDAR scan 可能对应多个不同的位置。
>
> 所以 observation 不一定唯一确定 robot state。

---

# Part XI - Motion Model + Sensor Model

## 39. What Have We Accomplished?

现在已经有：

### Motion Model

$$
P(x_t|u_t,x_{t-1})
$$

来自 Lecture 3。

### Sensor Model

$$
P(z_t|x_t)
$$

来自 Lecture 4。

因此 HMM state estimation 所需的两个关键 model 都已经有了。

---

## 40. These Are Examples, Not the Only Models

Slides 特别做了一个 disclaimer：

> 这不是唯一的 Motion Model，也不是唯一的 Sensor Model。

### Different Motion Models

不同 robot：

- 有不同 dynamics / kinematics
- 因此需要不同 motion models

即使同一个 robot：

> 也可以选择更 accurate 但 computationally more expensive 的 model。

### Different Sensor Models

不同 sensor hardware：

- LIDAR
- radar
- camera
- others

需要不同 sensor models。

同样：

> 更复杂的 sensor model 可能更准确，但计算成本更高。

---

# Part XII - Sensor Fusion

## 41. Single Sensor Assumption

这一节构建的 model 只假设：

**one sensor type**

也就是：

LIDAR

---

## 42. Real Robots Use Multiple Sensors

现实机器人通常会融合：

- radar
- LIDAR
- camera
- other sensor types

这叫：

[[Sensor Fusion]]

---

## 43. Why Sensor Fusion?

最大好处之一：

> 一个 sensor 失败时，另一个 sensor 可能仍然有效。

Slides 给的例子：

### Example 1

LIDAR 可能被非常黑、吸光的车辆表面影响。

但：

camera 可能仍然看得到它。

### Example 2

Camera 在夜间可能表现较差。

但：

LIDAR 可以自己提供 light source，因此仍然可以工作。

> [!summary]
> Sensor Fusion 的核心价值之一：
>
> **Different sensors have different failure modes.**

---

# Part XIII - Connection to HMM

## 44. Now We Have Everything

Lecture 2 得到 HMM：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

Lecture 3 建立：

$$
P(x_t|x_{t-1},u_t)
$$

Lecture 4 建立：

$$
P(z_t|x_t)
$$

因此课程现在已经完成：

```text
Previous Belief
      ↓
Motion Model
      ↓
Prediction
      ↓
Sensor Model
      ↓
Correction
      ↓
New Belief
```

接下来就可以真正构建：

[[Hidden Markov Model]]

state estimator。

---

# Key Takeaways

> [!summary]
> 1. Sensor Model 描述：
>
> $$
> P(z_t|x_t)
> $$
>
> 2. Lecture 4 使用 LIDAR 作为 sensor model 示例。
> 3. 一个 LIDAR scan 由很多 individual beams 构成。
> 4. 课程假设 beams 在给定 state 后 conditionally independent：
>
> $$
> P(z_t|x_t)=\prod_kP(z_t^k|x_t)
> $$
>
> 5. 对每个 beam，通过 map + ray casting 得到 expected measurement：
>
> $$
> z_t^{k*}
> $$
>
> 6. Single-beam model 包含四种 failure / noise components：
>    - $p_{\text{hit}}$: correct measurement + Gaussian noise
>    - $p_{\text{short}}$: unexpected object + exponential distribution
>    - $p_{\text{max}}$: sensor failure + max-range spike
>    - $p_{\text{rand}}$: random measurement + uniform distribution
> 7. 四种 components 通过 weighted average 组合。
> 8. Weights 必须 sum to 1。
> 9. 整个 scan likelihood 是所有 beam likelihood 的乘积。
> 10. Lab 4 会 build、tune 并 visualize LIDAR sensor model。
> 11. 实际 robotics 中还会使用更复杂的 Sensor Models 和 Sensor Fusion。
> 12. Lecture 3 + Lecture 4 给出了构建 HMM 所需的 Motion Model 和 Sensor Model。

---

# Review Questions

### Q1. What is a sensor model?

$$
P(z_t|x_t)
$$

它表示：

> 给定 robot state，出现当前 sensor measurement 的 probability。

### Q2. Why must a sensor model be probabilistic?

因为真实 sensor 和 environment 并不完美，会出现：

- normal measurement noise
- unexpected objects
- failures
- random measurements

### Q3. What is $z_t^{k*}$?

在假设 robot state $x_t$ 和 map $m$ 下，通过 ray casting 得到的：

**expected / simulated beam measurement**

### Q4. What is $z_{\max}$?

LIDAR sensor 的 maximum measurement range。

### Q5. Why can the full scan probability be written as a product?

因为课程假设 individual LIDAR beams 在给定 $x_t$ 时：

**conditionally independent**

因此：

$$
P(z_t|x_t)
=
\prod_{k=1}^{K}P(z_t^k|x_t)
$$

### Q6. What does $p_{\text{hit}}$ model?

正确 obstacle 被测到，但有 small local measurement noise。

使用：

Gaussian distribution centered around $z_t^{k*}$。

### Q7. What does $p_{\text{short}}$ model?

Map 中不存在的 unexpected object 导致：

$$
z_t^k < z_t^{k*}
$$

使用 exponential distribution。

### Q8. What does $p_{\text{max}}$ model?

Sensor completely misses an obstacle，并返回：

$$
z_{\max}
$$

### Q9. What does $p_{\text{rand}}$ model?

完全无法解释的 random measurement。

使用整个 measurement range 上的 uniform distribution。

### Q10. What constraint do the mixture weights satisfy?

$$
w_{\text{hit}}
+
w_{\text{short}}
+
w_{\text{max}}
+
w_{\text{rand}}
=
1
$$

### Q11. What is the complete single-beam model?

$$
P(z_t^k|x_t)
=
w_{\text{hit}}p_{\text{hit}}
+
w_{\text{short}}p_{\text{short}}
+
w_{\text{max}}p_{\text{max}}
+
w_{\text{rand}}p_{\text{rand}}
$$

### Q12. What is the complete scan likelihood?

$$
P(z_t|x_t)
=
\prod_{k=1}^{K}P(z_t^k|x_t)
$$

### Q13. What is sensor fusion?

Combining measurements from multiple different sensor types。

它的主要优势之一是：

> 一个 sensor 的 failure mode 可以被另一个 sensor 补偿。

### Q14. How does Lecture 4 connect to Lecture 3?

Lecture 3：

$$
P(x_t|x_{t-1},u_t)
$$

Motion Model。

Lecture 4：

$$
P(z_t|x_t)
$$

Sensor Model。

两个结合以后就具备构建 HMM state estimator 所需的核心模型。

---

# Connections

- [[Lecture 02 - Sense, Plan, Act + Intro to Perception]]
- [[Lecture 03 - Motion Models]]
- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Sensor Model]]
- [[Motion Model]]
- [[LIDAR]]
- [[Ray Casting]]
- [[Gaussian Distribution]]
- [[Conditional Independence]]
- [[Sensor Fusion]]
- [[Localization]]
