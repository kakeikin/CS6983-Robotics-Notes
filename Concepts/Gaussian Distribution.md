# Gaussian Distribution（高斯分布 / 正态分布）

**Gaussian Distribution（高斯分布）**，就是我们常说的 **Normal Distribution（正态分布）**。它是概率统计里最重要的分布之一。

可以先直观地理解成：

> **大多数数据集中在平均值附近，离平均值越远，出现的概率越小。**

它的形状就是经典的“钟形曲线”。

---

## 1. 一个简单例子

假设统计一个班学生的身高：

- 172 cm、173 cm、174 cm 这种接近平均身高的人很多
- 160 cm 或 185 cm 的人少一些
- 145 cm 或 200 cm 的人非常少

画成图大概是：

```text
Probability
   ^
   |
   |               /\
   |              /  \
   |            /      \
   |          /          \
   |________/______________\________> x
                   μ
                mean
```

中间最高的地方就是平均值 **μ（mu）**。

---

## 2. Gaussian Distribution 由两个参数决定

通常写成：

$$
X \sim N(\mu,\sigma^2)
$$

其中：

- **μ（mu）= mean，均值**
- **σ（sigma）= standard deviation，标准差**
- **σ² = variance，方差**

例如：

$$
X \sim N(100,15^2)
$$

表示：

- 平均值 = 100
- 标准差 = 15

所以数据主要集中在 100 附近。

---

## 3. μ 决定“中心在哪里”

比如两个 Gaussian：

$$
N(0,1)
$$

和：

$$
N(10,1)
$$

它们形状一样，只不过一个中心在 0，一个中心在 10。

```text
       μ=0                 μ=10
        /\                   /\
       /  \                 /  \
______/____\_______________/____\____
       0                   10
```

所以：

> **μ 控制曲线左右移动。**

---

## 4. σ 决定“有多分散”

比如平均值都等于 0：

$$
N(0,1)
$$

和：

$$
N(0,4^2)
$$

标准差越小：

- 数据越集中
- 曲线越高、越窄

标准差越大：

- 数据越分散
- 曲线越矮、越宽

可以记：

```text
small σ
         /\
        /  \
       /    \
______/______\______

large σ
      ______
    /        \
___/__________\___
```

所以：

> **μ 决定位置，σ 决定宽度。**

这个一定要记住。

---

## 5. Gaussian Distribution 最重要的规则：68–95–99.7 Rule

这是考试和机器学习里都很常见的知识点。

如果：

$$
X \sim N(\mu,\sigma^2)
$$

那么大约：

| 范围 | 包含的数据 |
|---|---:|
| $\mu \pm 1\sigma$ | **68%** |
| $\mu \pm 2\sigma$ | **95%** |
| $\mu \pm 3\sigma$ | **99.7%** |

例如：

$$
X \sim N(100,15^2)
$$

### ±1σ

$$
100-15 \le X \le 100+15
$$

也就是：

$$
85 \le X \le 115
$$

大约 **68%** 的数据在这里。

### ±2σ

$$
70 \le X \le 130
$$

大约 **95%**。

### ±3σ

$$
55 \le X \le 145
$$

大约 **99.7%**。

可以记成：

```text
                 μ
                 |
          ______/ \______
        /                 \
      /                     \
----|----|----|----|----|----|----
  μ-3σ μ-2σ μ-σ   μ   μ+σ μ+2σ μ+3σ
```

---

## 6. 为什么它叫 Gaussian？

因为它和数学家 **Carl Friedrich Gauss（高斯）** 的工作密切相关。

所以：

**Gaussian Distribution = Normal Distribution = 正态分布**

很多时候下面这些词都在讨论同一个东西：

- Gaussian
- Normal distribution
- Gaussian distribution
- Bell curve

---

## 7. 概率密度函数 PDF

Gaussian 的正式公式是：

$$
f(x)=
\frac{1}{\sigma\sqrt{2\pi}}
e^{-\frac{(x-\mu)^2}{2\sigma^2}}
$$

刚开始其实不用死背，理解里面两个核心部分就行。

首先：

$$
(x-\mu)^2
$$

表示：

> x 距离平均值 μ 有多远。

如果：

$$
x=\mu
$$

那么：

$$
(x-\mu)^2=0
$$

此时概率密度最大。

如果 x 离 μ 越远：

$$
(x-\mu)^2
$$

越来越大，于是指数部分：

$$
e^{-\frac{(x-\mu)^2}{2\sigma^2}}
$$

越来越小。

所以自然形成：

> 中间高，两边低。

这就是钟形曲线产生的原因。

---

## 8. 一个非常容易混淆的地方

曲线某一点的高度：

$$
f(x)
$$

**不是**：

$$
P(X=x)
$$

对于连续型随机变量：

$$
P(X=x)=0
$$

概率要看一个**区间下面的面积**。

例如：

$$
P(90<X<110)
$$

就是 Gaussian 曲线从 90 到 110 下面的面积。

所以：

> **概率 = 曲线下面的面积，而不是曲线的高度。**

这对理解后面的 PDF、CDF 特别重要。

---

## 9. Standard Normal Distribution

Gaussian 中还有一个特别重要的情况：

$$
Z\sim N(0,1)
$$

也就是：

$$
\mu=0
$$

$$
\sigma=1
$$

叫：

**Standard Normal Distribution（标准正态分布）**

任何一个 Gaussian 都可以通过：

$$
Z=\frac{X-\mu}{\sigma}
$$

转换成标准正态分布。

这个过程叫：

**standardization / Z-score normalization**

例如：

$$
X\sim N(100,15^2)
$$

如果：

$$
X=130
$$

那么：

$$
Z=\frac{130-100}{15}=2
$$

意味着：

> 130 比平均值高 **2 个标准差**。

所以 Z-score 本质上是在问：

> **“这个数据距离平均值几个 standard deviations？”**

---

## 10. 为什么 Gaussian Distribution 这么重要？

因为现实世界里非常多现象都**近似** Gaussian，比如：

- 测量误差
- 身高
- 考试成绩
- 传感器噪声
- 实验误差

而且在计算机科学、AI、Robotics 里尤其常见。

例如机器人认为自己的位置是：

$$
x\sim N(5,0.2^2)
$$

意思不是：

> “机器人就在 x=5。”

而是：

> “我认为它最可能在 x=5 附近，但存在一定 uncertainty。”

这也是为什么在 **Robotics、Kalman Filter、Bayesian inference、sensor fusion、machine learning** 里会不断看到 Gaussian。

尤其对于 Robotics，可以把它记成：

> **Gaussian = 用 mean 表示“我认为在哪里”，用 variance 表示“我有多不确定”。**

例如：

$$
X\sim N(10,0.1^2)
$$

说明非常有信心位置接近 10。

而：

$$
X\sim N(10,5^2)
$$

说明虽然最佳估计也是 10，但**非常不确定**。

---

## 11. 最后压缩成 5 句话

最重要的是记住：

1. **Gaussian Distribution = Normal Distribution = 正态分布**
2. 它是一个对称的 **bell-shaped curve**
3. **μ** 控制中心位置
4. **σ** 控制数据有多分散
5. **68% / 95% / 99.7%** 分别落在 ±1σ / ±2σ / ±3σ 内

而在 Robotics 里，最重要的理解是：

$$
\boxed{\text{Mean = estimate,\qquad Variance = uncertainty}}
$$

这个思想后面理解 **Gaussian noise、Bayes Filter、Kalman Filter、motion model 和 sensor model** 都会直接用到。
