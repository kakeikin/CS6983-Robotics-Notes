# CS6983 Practice Midterm Review Notes

> Source: CS6983 Robotics Practice Midterm Exam  
> Goal: 按题目主题整理 HMM、Particle Filter、Motion Model、LIDAR Sensor Model 和 HMM 推导的复习笔记。

---

## 0. Exam Topic Map

这份 practice midterm 主要考 6 个主题：

| Question | Topic | Core Idea |
|---|---|---|
| Q1 | Potpourri | HMM、Particle Filter、Sensor Model、Resampling 基础概念 |
| Q2 | Bayesian Network Conditional Independence | 用 Markov Blanket / D-separation 判断条件独立 |
| Q3 | Motion Model | 按三步更新 particle state |
| Q4 | LIDAR Sensor Model | Hit + Short mixture likelihood |
| Q5 | Advanced Particle Filter Update | Motion update、sensor update、normalize、resample |
| Q6 | HMM Derivation | correction step、prediction step、recursive update |

---

## 1. Q1 Potpourri

### Q1.1 HMM 条件独立

**Answer: False**

题目问：如果 `x_t` 没有被观测，只给定过去 measurements `z_1:t-1`，当前 measurement `z_t` 和当前 control input `u_t` 是否 conditionally independent？

结论是 **False**。

原因：

```text
u_t -> x_t -> z_t
```

当前 control 会影响当前 hidden state，当前 hidden state 又会影响当前 measurement。因为 `x_t` 没有被 condition on，所以这条路径没有被阻断。

**易错点：**

不要看到给定了 past measurements 就以为当前所有东西都独立。当前 measurement 和当前 control 之间仍然通过 hidden state 连接。

---

### Q1.2 Open-loop Particle Filter

**Answer: spatial variance and uncertainty grow over time**

如果 robot 只执行 noisy control actions，不接收任何 sensor measurements，那么 particle filter 只能做 prediction，没有 correction。

所以随着时间增加：

```text
motion noise accumulates -> particle distribution spreads out -> uncertainty increases
```

**关键词：**

- Open loop
- No sensor update
- Motion uncertainty accumulates
- Particle cloud spreads

---

### Q1.3 为什么维护 Belief Distribution

**Answer: hidden state + noisy sensors/actuators + multiple hypotheses**

机器人不只维护一个 best guess pose，而是维护：

```text
Bel(x_t)
```

因为：

- true state `x_t` 是 hidden variable；
- sensors 有噪声；
- actuators / motion model 有噪声；
- 环境可能有 symmetry，比如相似走廊；
- 单点估计会丢失 uncertainty 和 multiple plausible hypotheses。

---

### Q1.4 LIDAR 最大距离读数

**Answer: `p_max`**

如果 LIDAR 打到镜子或黑色吸收表面，sensor 没有收到 return pulse，于是记录最大距离：

```text
z_t = z_max
```

在标准 beam sensor model 中，负责这个现象的是：

```text
p_max
```

它会在 `z = z_max` 处放一个 probability spike。

---

### Q1.5 Particle Weight Normalization

Given:

```text
prior weights = [0.50, 0.30, 0.20]
likelihoods   = [0.20, 0.50, 0.25]
```

先算 unnormalized weights：

```text
w1 = 0.50 * 0.20 = 0.10
w2 = 0.30 * 0.50 = 0.15
w3 = 0.20 * 0.25 = 0.05
```

总和：

```text
η_sum = 0.10 + 0.15 + 0.05 = 0.30
```

Normalize：

```text
w1' = 0.10 / 0.30 = 1/3
w2' = 0.15 / 0.30 = 1/2
w3' = 0.05 / 0.30 = 1/6
```

**Final Answer:**

```text
[1/3, 1/2, 1/6]
```

---

### Q1.6 SIS Filter Without Resampling

**Answer: bad particles cannot be deleted**

SIS filter，也就是 basic particle filter，如果长期不 resample，会出现：

```text
weight degeneracy
```

意思是：

- 少数 particles 权重很高；
- 大多数 particles 权重接近 0；
- 但低概率 particles 没有机制被删除；
- particle set 变得低效。

---

### Q1.7 Low-Variance Resampling Property

**Answer: any particle with `w[m] >= 1/M` is guaranteed to be selected at least once**

Low-variance resampling 使用间隔为：

```text
1 / M
```

的 evenly spaced pointers。

如果某个 particle 的 normalized weight 至少覆盖一个完整 pointer spacing：

```text
w[m] >= 1/M
```

那么它一定会被至少一个 pointer hit 到。

**易错点：**

Low-variance resampling 的 selections 不是完全 independent，因为所有 pointers 共享同一个 random offset `r`。

---

### Q1.8 Measurement Update Normalizer

Measurement update:

```text
Bel(x_t) = η P(z_t | x_t) \bar{Bel}(x_t)
```

为了让 updated belief 积分为 1，需要：

```text
η = 1 / ∫ P(z_t | x_t) \bar{Bel}(x_t) dx_t
```

**Answer:**

```text
η = 1 / ∫ P(z_t | x_t) \bar{Bel}(x_t) dx_t
```

**易错点：**

有些选项会写成积分本身，但 `η` 是 normalizing factor，所以是积分的倒数。

---

## 2. Q2 Markovian Madness

这一题重点是用 Bayesian Network 判断 conditional independence。

常用规则：

| Structure | Example | Path Status |
|---|---|---|
| Chain | `A -> B -> C` | condition on `B` blocks path |
| Fork | `A <- B -> C` | condition on `B` blocks path |
| Collider | `A -> B <- C` | not condition on `B` blocks path |

---

### Q2.1 Camera and IMU

**Answer: True**

`C2` 的 parents 是：

```text
X2, L
```

给定 `{X2, L}` 后，camera observation `C2` 和 IMU observation `I2` 的关联路径被阻断。

```text
I2 <- X2 -> C2
```

condition on `X2` blocks the fork。

---

### Q2.2 Motor Command and Encoder

**Answer: False**

Network path:

```text
C -> τ -> V -> E
```

即使给定 `{P, B}`，这条从 command 到 encoder 的 causal chain 仍然打开。

所以：

```text
C is not conditionally independent of E given {P, B}
```

---

### Q2.3 Steering Command and Speed

**Answer: True**

Relevant path:

```text
δ -> a_y <- v
```

这是 collider structure。只要没有 condition on `a_y` 或它的 descendant，这条路径默认是 blocked。

所以给定 `{κ, θ}` 后：

```text
δ independent of v
```

---

### Q2.4 SLAM Factor Network

**Answer: False**

`X1` 和 `Z2` 之间仍然可以通过：

```text
X1 -> X2 -> Z2
```

连接。给定 `{U2, L1}` 不能阻断这条路径。

所以：

```text
X1 is not conditionally independent of Z2 given {U2, L1}
```

---

## 3. Q3 HMM Motion Model

题目给定：

```text
x_{t-1} = [-4, 6, 3]^T
u = [5, -1]^T
Δt = 2
ε_ctrl = [-2, -1]^T
ε_model = [3, -5, -2]^T
```

Motion model from lecture 有三步：

1. Add control noise
2. Apply deterministic EOM
3. Add model noise

---

### Q3.1 Step 1: Add Control Noise

```text
u' = u + ε_ctrl
```

Compute:

```text
u' = [5, -1]^T + [-2, -1]^T
   = [3, -2]^T
```

**Final Answer:**

```text
v' = 3
δ' = -2
```

---

### Q3.2 Step 2: Apply EOM

Equations:

```text
θ'_t = θ_{t-1} + δ' Δt
x'_t = x_{t-1} + (2v' - θ'_t) Δt
y'_t = y_{t-1} + (v' + 2θ'_t) Δt
```

Substitute values:

```text
θ'_t = 3 + (-2)(2)
     = -1
```

```text
x'_t = -4 + (2(3) - (-1))(2)
     = -4 + (6 + 1)(2)
     = -4 + 14
     = 10
```

```text
y'_t = 6 + (3 + 2(-1))(2)
     = 6 + (1)(2)
     = 8
```

**Final Answer:**

```text
x'_t = [10, 8, -1]^T
```

---

### Q3.3 Step 3: Add Model Noise

```text
x_t = x'_t + ε_model
```

Compute:

```text
x_t = [10, 8, -1]^T + [3, -5, -2]^T
    = [13, 3, -3]^T
```

**Final Answer:**

```text
x_t = [13, 3, -3]^T
```

---

## 4. Q4 LIDAR Sensor Model

This question uses a simplified two-component beam model:

```text
p(z_k | x) = w_hit p_hit(z_k | x) + w_short p_short(z_k | x)
```

Expected distances:

```text
z1* = x_w - x_r
z2* = y_w - y_r
```

Beam 1:

```text
0 < z1 < z1*
```

Beam 2:

```text
z2 > z2*
```

---

### Q4.1 Beam 1 Hit Component

General form:

```text
p_hit(z_k | x) = 1 / sqrt(2πσ_k^2) * exp(-(z_k - z_k*)^2 / (2σ_k^2))
```

For Beam 1:

```text
z1* = x_w - x_r
```

**Final Answer:**

```text
p_hit(z1 | x)
= 1 / sqrt(2πσ1^2) * exp(-(z1 - (x_w - x_r))^2 / (2σ1^2))
```

---

### Q4.2 Beam 1 Short Component

Short component:

```text
p_short(z_k | x) = λ exp(-λz_k), if 0 <= z_k <= z_k*
```

Because Beam 1 has:

```text
0 < z1 < z1*
```

the short component is non-zero.

**Final Answer:**

```text
p_short(z1 | x) = λ exp(-λz1)
```

---

### Q4.3 Beam 2 Hit Component

For Beam 2:

```text
z2* = y_w - y_r
```

**Final Answer:**

```text
p_hit(z2 | x)
= 1 / sqrt(2πσ2^2) * exp(-(z2 - (y_w - y_r))^2 / (2σ2^2))
```

---

### Q4.4 Beam 2 Short Component

Beam 2 has:

```text
z2 > z2*
```

But `p_short` only models unexpected obstacles **in front of** the static wall:

```text
0 <= z_k <= z_k*
```

So Beam 2 short component is zero.

**Final Answer:**

```text
p_short(z2 | x) = 0
```

---

### Q4.5 Total Scan Likelihood

Assume beams are conditionally independent given state `x`:

```text
P(z | x) = P(z1, z2 | x)
         = P(z1 | x) P(z2 | x)
```

Beam 1 mixture:

```text
P(z1 | x) = w_hit p_hit(z1 | x) + w_short p_short(z1 | x)
```

Beam 2 mixture:

```text
P(z2 | x) = w_hit p_hit(z2 | x) + w_short p_short(z2 | x)
```

Since:

```text
p_short(z2 | x) = 0
```

Beam 2 simplifies to:

```text
P(z2 | x) = w_hit p_hit(z2 | x)
```

**Final Answer:**

```text
P(z | x)
= [w_hit p_hit(z1 | x) + w_short p_short(z1 | x)]
  [w_hit p_hit(z2 | x)]
```

---

## 5. Q5 Advanced Particle Filter Update

Initial particles:

| Particle | State | Prior Weight |
|---|---:|---:|
| 1 | 1.0 | 0.40 |
| 2 | 3.0 | 0.20 |
| 3 | 4.0 | 0.10 |
| 4 | 6.0 | 0.30 |

Control:

```text
u_t = +2.0
```

Motion noises:

```text
ε1 = +0.2
ε2 = -0.4
ε3 = +0.1
ε4 = -0.2
```

---

### Q5.1 Motion Propagation

Motion model:

```text
x_t[m] = x_{t-1}[m] + u_t + ε_m
```

Compute:

```text
x1 = 1.0 + 2.0 + 0.2 = 3.2
x2 = 3.0 + 2.0 - 0.4 = 4.6
x3 = 4.0 + 2.0 + 0.1 = 6.1
x4 = 6.0 + 2.0 - 0.2 = 7.8
```

**Final Answer:**

```text
[3.2, 4.6, 6.1, 7.8]
```

---

### Q5.2 Weights After Motion Update

Motion update changes states, not weights.

**Final Answer:**

```text
[0.40, 0.20, 0.10, 0.30]
```

---

### Q5.3 Sensor Model Unnormalized Weights

Likelihoods:

```text
[0.25, 0.75, 0.10, 0.80]
```

Unnormalized weight:

```text
w_unnorm[m] = prior_weight[m] * likelihood[m]
```

Compute:

```text
w1 = 0.40 * 0.25 = 0.10
w2 = 0.20 * 0.75 = 0.15
w3 = 0.10 * 0.10 = 0.01
w4 = 0.30 * 0.80 = 0.24
```

**Final Answer:**

```text
[0.10, 0.15, 0.01, 0.24]
```

---

### Q5.4 Weight Normalization

Normalizer:

```text
η_sum = 0.10 + 0.15 + 0.01 + 0.24 = 0.50
```

Normalized weights:

```text
w1 = 0.10 / 0.50 = 0.20
w2 = 0.15 / 0.50 = 0.30
w3 = 0.01 / 0.50 = 0.02
w4 = 0.24 / 0.50 = 0.48
```

**Final Answer:**

```text
η_sum = 0.50
weights = [0.20, 0.30, 0.02, 0.48]
```

---

### Q5.5 Resampling Selection Intervals

Cumulative boundaries:

```text
0
0.20
0.50
0.52
1.00
```

Intervals:

| Particle | Interval |
|---|---|
| 1 | `[0, 0.20)` |
| 2 | `[0.20, 0.50)` |
| 3 | `[0.50, 0.52)` |
| 4 | `[0.52, 1.00)` |

---

### Q5.6 Low-Variance Resampling

Given:

```text
M = 4
r = 0.10
```

Pointer formula:

```text
u_j = r + (j - 1) / M
```

Compute:

```text
u1 = 0.10 + 0/4 = 0.10
u2 = 0.10 + 1/4 = 0.35
u3 = 0.10 + 2/4 = 0.60
u4 = 0.10 + 3/4 = 0.85
```

Map each pointer to interval:

```text
u1 = 0.10 -> particle 1 -> state 3.2
u2 = 0.35 -> particle 2 -> state 4.6
u3 = 0.60 -> particle 4 -> state 7.8
u4 = 0.85 -> particle 4 -> state 7.8
```

**Final Answer:**

```text
[3.2, 4.6, 7.8, 7.8]
```

---

### Q5.7 Survival Dynamics and Weight Reset

Selected particles:

```text
particle 1, particle 2, particle 4, particle 4
```

So:

```text
Eliminated: particle 3, state 6.1
Duplicated: particle 4, state 7.8
```

After resampling, all new particles receive equal weight:

```text
1 / M = 1 / 4 = 0.25
```

**Final Answer:**

```text
new weights = [0.25, 0.25, 0.25, 0.25]
```

---

## 6. Q6 Big Scary HMM Derivation

This question asks for the recursive HMM update with two controls:

```text
u_t: primary steering / drive control
v_t: auxiliary stabilization control
```

Belief definition:

```text
bel(x_t) = P(x_t | z_1:t, u_1:t, v_1:t)
```

Predicted belief:

```text
\bar{bel}(x_t) = P(x_t | z_1:t-1, u_1:t, v_1:t)
```

---

### Q6.1 Correction Step

Start:

```text
bel(x_t)
= P(x_t | z_1:t, u_1:t, v_1:t)
```

Rewrite measurement history:

```text
= P(x_t | z_t, z_1:t-1, u_1:t, v_1:t)
```

Apply Bayes' Rule:

```text
= η P(z_t | x_t, z_1:t-1, u_1:t, v_1:t)
    P(x_t | z_1:t-1, u_1:t, v_1:t)
```

Apply Markov Blanket:

```text
P(z_t | x_t, z_1:t-1, u_1:t, v_1:t)
= P(z_t | x_t)
```

because measurement `z_t` only directly depends on current state `x_t`.

Recognize predicted belief:

```text
P(x_t | z_1:t-1, u_1:t, v_1:t)
= \bar{bel}(x_t)
```

**Final Answer:**

```text
bel(x_t) = η P(z_t | x_t) \bar{bel}(x_t)
```

---

### Q6.2 Prediction Step

Start:

```text
\bar{bel}(x_t)
= P(x_t | z_1:t-1, u_1:t, v_1:t)
```

Use marginalization over previous state:

```text
= ∫ P(x_t, x_t-1 | z_1:t-1, u_1:t, v_1:t) dx_t-1
```

Use chain rule:

```text
= ∫ P(x_t | x_t-1, z_1:t-1, u_1:t, v_1:t)
     P(x_t-1 | z_1:t-1, u_1:t, v_1:t) dx_t-1
```

Use Markov property:

```text
P(x_t | x_t-1, z_1:t-1, u_1:t, v_1:t)
= P(x_t | x_t-1, u_t, v_t)
```

because current state depends only on previous state and current controls.

Recognize previous belief:

```text
P(x_t-1 | z_1:t-1, u_1:t-1, v_1:t-1)
= bel(x_t-1)
```

So:

```text
\bar{bel}(x_t)
= ∫ P(x_t | x_t-1, u_t, v_t) bel(x_t-1) dx_t-1
```

**Final Answer:**

```text
\bar{bel}(x_t)
= ∫ P(x_t | x_t-1, u_t, v_t) bel(x_t-1) dx_t-1
```

---

### Q6.3 Full Recursive HMM Update

Combine correction and prediction:

```text
bel(x_t)
= η P(z_t | x_t)
   ∫ P(x_t | x_t-1, u_t, v_t) bel(x_t-1) dx_t-1
```

This is the full continuous recursive HMM update for Chad Bot.

---

## 7. High-Yield Review Checklist

Before the exam, make sure you can do these without notes:

- Explain why hidden state causes uncertainty in localization.
- Distinguish prediction step and correction step.
- Normalize particle weights after multiplying by sensor likelihood.
- Draw cumulative intervals for resampling.
- Use low-variance resampling pointers correctly.
- Identify chain, fork, and collider structures in Bayesian Networks.
- Write the LIDAR mixture model and know when `p_short = 0`.
- Derive:

```text
bel(x_t) = η P(z_t | x_t) \bar{bel}(x_t)
```

and:

```text
\bar{bel}(x_t) = ∫ P(x_t | x_t-1, u_t, v_t) bel(x_t-1) dx_t-1
```

---

## 8. Common Mistakes

### Mistake 1: Confusing `η` with the denominator

Correct:

```text
η = 1 / ∫ P(z_t | x_t) \bar{Bel}(x_t) dx_t
```

Not:

```text
η = ∫ P(z_t | x_t) \bar{Bel}(x_t) dx_t
```

---

### Mistake 2: Thinking motion update changes weights

In the particle filter used here:

```text
motion update -> changes particle states
sensor update -> changes particle weights
resampling -> resets weights uniformly
```

---

### Mistake 3: Treating low-variance resampling as independent sampling

Low-variance resampling uses one random offset and evenly spaced pointers, so selected particles are correlated.

---

### Mistake 4: Forgetting `p_short` domain

Short component only applies when:

```text
0 <= z <= z*
```

If the measurement is beyond the wall:

```text
z > z*
```

then:

```text
p_short = 0
```

---

### Mistake 5: Conditioning on a collider

For:

```text
A -> C <- B
```

If `C` is not observed, the path is blocked.  
If `C` or its descendant is observed, the path opens.

---

## 9. One-Page Formula Sheet

### HMM Correction

```text
bel(x_t) = η P(z_t | x_t) \bar{bel}(x_t)
```

### HMM Prediction

```text
\bar{bel}(x_t)
= ∫ P(x_t | x_t-1, u_t) bel(x_t-1) dx_t-1
```

With two controls:

```text
\bar{bel}(x_t)
= ∫ P(x_t | x_t-1, u_t, v_t) bel(x_t-1) dx_t-1
```

### Particle Sensor Update

```text
w_unnorm[m] = w_prior[m] P(z_t | x_t[m])
```

### Weight Normalization

```text
w[m] = w_unnorm[m] / Σ_i w_unnorm[i]
```

### Low-Variance Resampling

```text
r ~ Uniform(0, 1/M)
u_j = r + (j - 1) / M
```

### Beam Sensor Mixture

```text
p(z_k | x) = w_hit p_hit(z_k | x) + w_short p_short(z_k | x)
```

### Gaussian Hit Component

```text
p_hit(z_k | x)
= 1 / sqrt(2πσ_k^2) * exp(-(z_k - z_k*)^2 / (2σ_k^2))
```

### Short Component

```text
p_short(z_k | x)
= λ exp(-λz_k), if 0 <= z_k <= z_k*
= 0, otherwise
```

