---
topic: Low-Variance Resampling
course: CS6983 Computational Robotics
tags:
  - robotics
  - particle-filter
  - resampling
  - low-variance-resampling
  - state-estimation
  - HMM
status: reviewing
---

# Low-Variance Resampling

## 1. 一句话理解

**Low-Variance Resampling（低方差重采样）**是 [[Particle Filter]] 中的一种 resampling 方法。

它的核心思想是：

> 不要独立生成 $M$ 个完全随机的数字；只随机生成一个起点，然后以固定间隔 $\frac{1}{M}$ 系统地扫过整个 $[0,1]$ 概率区间。

因此它能比 naive resampling：

- 更系统地覆盖整个 sampling space
- 减少因为随机数“扎堆”造成的不稳定
- 更高效地把 particles 分配到高概率区域

Lecture 5 明确指出：

> 这是实际中常用的方法，也是 Lab 5 会使用的方法。

---

# 2. 它在 Particle Filter 的哪里？

完整 [[Particle Filter]] 一般有：

```text
1. Motion Update
2. Sensor Update
3. Resampling
```

前两步之后，我们已经得到每个 particle 的 normalized weight：

$$
w_t^{(1)},w_t^{(2)},\dots,w_t^{(M)}
$$

并且：

$$
\sum_{i=1}^{M}w_t^{(i)}=1
$$

Resampling 的任务是：

> 根据这些 weights 重新选择 $M$ 个 particles。

High-weight particles：

> 更容易被保留或复制。

Low-weight particles：

> 更容易消失。

Low-Variance Resampling 就是完成这个 Step 3 的一种方法。

---

# 3. 先回顾普通 Resampling

假设现在有 3 个 particles：

$$
M=3
$$

weights：

$$
w^{(1)}=0.125=\frac18
$$

$$
w^{(2)}=0.625=\frac58
$$

$$
w^{(3)}=0.250=\frac28
$$

将它们排到：

$$
[0,1]
$$

区间：

```text
0          1/8                         6/8        1
|-----------|---------------------------|---------|
 Particle 1            Particle 2         Particle 3
   0.125                 0.625              0.250
```

等价于 cumulative intervals：

### Particle 1

$$
[0,\frac18)
$$

### Particle 2

$$
[\frac18,\frac68)
$$

### Particle 3

$$
[\frac68,1]
$$

区间长度正好等于 particle weight。

因此：

> weight 越大，在 $[0,1]$ 上占的区间越大，也越容易被抽到。

---

# 4. Naive Resampling 怎么做？

最直接的方法是：

> 独立生成 $M$ 个 random numbers，全部来自 $[0,1]$。

Lecture 5 的例子：

$$
[0.97,\ 0.26,\ 0.72]
$$

然后看它们落在哪个区间。

### $0.26$

落在 Particle 2。

### $0.72$

也落在 Particle 2。

### $0.97$

落在 Particle 3。

所以新的 particle set 是：

```text
Particle 2
Particle 2
Particle 3
```

---

# 5. Naive Approach 的问题

Lecture 5 指出的核心问题：

> 独立随机采 $M$ 个数字，不能保证很好地覆盖整个 $[0,1]$ sampling space。

例如理论上你想覆盖：

```text
left
middle
right
```

但 random numbers 可能偶然变成：

```text
0.51
0.53
0.55
```

全部集中在中间。

那么 resampling 的结果会受到比较大的随机波动。

> [!important]
> 问题不是 naive resampling “错误”。
>
> 问题是：
>
> **完全独立随机采样可能覆盖不均匀。**

---

# 6. Low-Variance Resampling 的核心修正

Lecture 5 的方法：

只随机生成 **一个** 起点：

$$
\boxed{
r\sim
\left[0,\frac1M\right]
}
$$

然后其他 sampling positions 不再独立随机生成。

而是：

$$
\boxed{
r,\quad
r+\frac1M,\quad
r+\frac2M,\quad
\dots,\quad
r+\frac{M-1}{M}
}
$$

因此第 $m$ 个 sampling position 可以写成：

$$
\boxed{
U_m
=
r+\frac{m-1}{M}
}
$$

其中：

$$
m=1,2,\dots,M
$$

---

# 7. 为什么这样更系统？

因为相邻两个 sample 永远相隔：

$$
\frac1M
$$

所以它们会比较均匀地分布在：

$$
[0,1]
$$

上。

Naive：

```text
random     random random
   ↓          ↓    ↓
|----|--------------|---------|
```

可能聚成一团。

Low-Variance：

```text
      r       r+1/M       r+2/M      ...
      ↓         ↓            ↓
|----------|----------|----------|----------|
```

samples 之间保持固定 spacing。

因此：

> 只保留“起点”的随机性，而不是让每一个 sample 都独立随机。

---

# 8. 一个完整例子

仍然使用 Lecture 5 的 weights：

$$
\left[
\frac18,\frac58,\frac28
\right]
$$

所以 particle intervals 是：

```text
0          1/8                         6/8        1
|-----------|---------------------------|---------|
    P1                    P2                 P3
```

并且：

$$
M=3
$$

所以：

$$
\frac1M=\frac13
$$

---

## Step 1：随机一个起点

假设：

$$
r=0.10
$$

因为：

$$
0\le0.10\le\frac13
$$

所以这是合法起点。

---

## Step 2：生成三个系统性 sample points

$$
U_1=r=0.10
$$

$$
U_2=r+\frac13
\approx0.433
$$

$$
U_3=r+\frac23
\approx0.767
$$

因此：

```text
0      0.10    1/8          0.433          6/8   0.767     1
|-------↓-------|-------------↓--------------|------↓-------|
       P1                    P2                    P3
```

---

## Step 3：查找落入哪个 particle interval

### $U_1=0.10$

落在：

$$
[0,\frac18)
$$

所以选择：

**Particle 1**

### $U_2\approx0.433$

落在：

$$
[\frac18,\frac68)
$$

所以选择：

**Particle 2**

### $U_3\approx0.767$

落在：

$$
[\frac68,1]
$$

所以选择：

**Particle 3**

得到：

```text
P1
P2
P3
```

> [!note]
> 这是为了解释公式构造的一个示例。
> 实际结果取决于随机起点 $r$ 和当前 particle weights。

---

# 9. 如果某个 Particle Weight 很大，会发生什么？

假设某个 particle 的 interval 很宽。

例如：

$$
w^{(2)}=0.625
$$

意味着 Particle 2 占据：

$$
62.5\%
$$

的整个 $[0,1]$ interval。

由于 sample points 每隔：

$$
\frac1M
$$

出现一次，

一个足够宽的 interval：

> 可能包含多个 sample points。

因此同一个 high-weight particle 会被：

**复制多次**

这正是 resampling 想要的效果。

---

# 10. 如果 Particle Weight 很小呢？

假设：

$$
w^{(1)}=0.01
$$

它只占很小一段 interval。

Low-Variance sample points 很可能一个都不落进去。

因此这个 particle：

> 很可能在 resampling 后消失。

所以本质还是：

```text
high weight
→ more descendants

low weight
→ fewer or zero descendants
```

---

# 11. Algorithm 思路

假设：

- particles：$x^{(1)},\dots,x^{(M)}$
- normalized weights：$w^{(1)},\dots,w^{(M)}$

并且：

$$
\sum_iw^{(i)}=1
$$

首先构造 cumulative weights：

$$
c_1=w^{(1)}
$$

$$
c_2=w^{(1)}+w^{(2)}
$$

$$
\dots
$$

$$
c_M=1
$$

然后生成：

$$
r\sim
\left[0,\frac1M\right]
$$

对于：

$$
m=1,\dots,M
$$

计算：

$$
U_m=r+\frac{m-1}{M}
$$

然后找到第一个满足：

$$
U_m\le c_i
$$

的 particle $i$。

把：

$$
x^{(i)}
$$

复制到新的 particle set。

---

# 12. Obsidian 版伪代码

```text
Input:
    particles x[1...M]
    normalized weights w[1...M]

r = random value in [0, 1/M]

c = w[1]
i = 1

for m = 1 to M:

    U = r + (m - 1) / M

    while U > c:
        i = i + 1
        c = c + w[i]

    new_particles[m] = particles[i]

set every new particle weight to 1/M
```

---

# 13. 为什么只需要一个 Random Number？

这是 Low-Variance Resampling 最值得记住的地方。

Naive：

$$
r_1,r_2,\dots,r_M
\sim U(0,1)
$$

需要：

$$
M
$$

个 independent random samples。

Low-Variance：

只需要：

$$
r\sim
U\left(0,\frac1M\right)
$$

其余位置全部由：

$$
r+\frac{k}{M}
$$

确定。

所以：

> 随机性只决定整个 sampling grid 在 $[0,1]$ 上向左或向右偏多少。

grid 内部 spacing 始终是规则的。

---

# 14. 为什么叫 “Low-Variance”？

课程 slides 的核心 framing 是：

> 它比独立随机 sampling 更系统地覆盖 sampling space。

因此，相比完全独立的 random draws：

> resampling 结果不会因为随机点偶然大量扎堆而产生那么大的波动。

也就是希望降低：

**resampling randomness / sampling variability**

这就是 “Low-Variance” 名称背后的直觉。

---

# 15. 和普通 Resampling 的区别

| | Naive Resampling | Low-Variance Resampling |
| --- | --- | --- |
| 随机数数量 | $M$ 个 | 1 个 |
| Sample spacing | 完全随机 | 固定为 $1/M$ |
| Coverage | 可能不均匀 | 更系统 |
| Random clustering | 更容易 | 更少 |
| Lecture 5 / Lab 5 | 用来说明问题 | 实际采用 |

---

# 16. 为什么它适合 Particle Filter？

Particle Filter 的 particle 数量：

$$
M
$$

是有限的。

所以每一个 particle slot 都很宝贵。

如果 resampling 本身 randomness 太大：

> 可能不必要地丢失一些仍然合理的 hypotheses。

Low-Variance Resampling 用更均匀的 sampling pattern：

> 更稳定地按照 weights 分配 particle descendants。

---

# 17. Resampling 前后到底发生了什么？

Resampling 前：

```text
Particle state + unequal weights
```

例如：

```text
P1 → 0.125
P2 → 0.625
P3 → 0.250
```

Resampling 后：

```text
Selected / duplicated particle states
+
equal weights
```

通常重新设：

$$
\boxed{
w^{(i)}=\frac1M
}
$$

因为原来的 relative probability 已经通过：

> 每个 particle 被复制了多少次

编码进新的 particle population。

---

# 18. 它不做什么？

## 它不会移动机器人

particle state 的 movement 来自：

[[Motion Model]]

不是 resampling。

---

## 它不会计算 Sensor Likelihood

particle likelihood 来自：

[[Sensor Model]]

不是 resampling。

---

## 它只重新分配 Particle Population

所以完整 Particle Filter 可以记：

```text
Motion Model
    ↓
Move

Sensor Model
    ↓
Weight

Low-Variance Resampling
    ↓
Select / Duplicate
```

---

# 19. 和 Lecture 5 的关系

Lecture 5 的逻辑：

```text
Continuous HMM
      ↓
不能精确表示 Bel(x)
      ↓
Particle approximation
      ↓
Motion Update
      ↓
Sensor Update
      ↓
发现 low-weight particles 仍占资源
      ↓
Resampling
      ↓
Naive random sampling coverage 不稳定
      ↓
Low-Variance Resampling
```

所以 Low-Variance Resampling 是：

> Particle Filter 最后一个关键 refinement。

---

# 20. 和 Lab 5 的关系

Lecture 5 明确指出：

> Lab 5 会使用 Low-Variance Resampling。

因此做 Lab 时尤其要记住：

### Random starting point

$$
r\sim
\left[0,\frac1M\right]
$$

### Systematic sample positions

$$
r,\quad
r+\frac1M,\quad
r+\frac2M,\dots
$$

### Find corresponding cumulative-weight intervals

然后：

> 复制对应 particles。

---

# Key Takeaways

> [!summary]
> 1. Low-Variance Resampling 是 [[Particle Filter]] 的 resampling 方法。
> 2. Resampling 的目标是根据 weights 重新分配 particle population。
> 3. Naive 方法独立生成 $M$ 个 $[0,1]$ random numbers。
> 4. Naive 方法的问题是不能保证 sampling space 被均匀覆盖。
> 5. Low-Variance 方法只生成一个：
>
> $$
> r\sim\left[0,\frac1M\right]
> $$
>
> 6. 然后生成：
>
> $$
> U_m=r+\frac{m-1}{M}
> $$
>
> 7. 相邻 sample point 间距恒为：
>
> $$
> \frac1M
> $$
>
> 8. high-weight particle 的 interval 更宽，因此更可能包含多个 sample points。
> 9. low-weight particles 更容易不被选择。
> 10. 方法比完全独立 random sampling 更系统、更高效。
> 11. Lecture 5 指出这是实际常用方法，也是 Lab 5 会实现的方法。
> 12. Resampling 后通常把每个 particle weight 重置为：
>
> $$
> \frac1M
> $$

---

# Review Questions

### Q1. Why do we need resampling?

因为 low-weight particles 如果一直保留，会浪费有限的 particle budget。

---

### Q2. What is wrong with naive resampling?

它独立生成 $M$ 个 random numbers，不能保证很好地覆盖整个 $[0,1]$ interval。

---

### Q3. How many random numbers does Low-Variance Resampling initially sample?

只有 **1 个**。

---

### Q4. What range is the starting random number sampled from?

$$
r\sim
\left[0,\frac1M\right]
$$

---

### Q5. What are the sampling positions?

$$
U_m
=
r+\frac{m-1}{M}
$$

---

### Q6. What is the spacing between adjacent sample points?

$$
\frac1M
$$

---

### Q7. Why do high-weight particles get duplicated?

因为它们对应的 cumulative probability interval 更宽，因此可能包含多个 sample points。

---

### Q8. Why do low-weight particles disappear?

因为它们的 interval 很窄，可能没有任何 sample point 落入其中。

---

### Q9. Does resampling move particles according to robot dynamics?

No.

这是 [[Motion Model]] 的作用。

---

### Q10. What happens to particle weights after resampling?

通常重新设置：

$$
w^{(i)}=\frac1M
$$

---

# One-Line Memory

> **Low-Variance Resampling = 随机一个起点 $r\in[0,1/M]$，然后每隔 $1/M$ 系统性取一个 sample，用这些点按照 cumulative weights 重新选择 particles。**

---

# Connections

- [[Particle Filter]]
- [[Resampling]]
- [[Importance Sampling]]
- [[Motion Model]]
- [[Sensor Model]]
- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Lecture 05 - HMMs and Particle Filters]]
- [[Lab 5 - Particle Filter]]
