---
title: "CS6983 Lab 3 - NumPy Indexing & Kinematic Motion Model"
course: CS6983
topic:
  - NumPy
  - Robotics
  - Motion Model
  - State Estimation
  - Particle Filter
tags:
  - CS6983
  - MuSHR
  - NumPy
  - Robotics
  - Motion-Model
  - State-Estimation
---

# CS6983 Lab 3 — NumPy Indexing & Kinematic Motion Model

## 1. Lab 3 核心内容

这个 Lab 主要学习了四件事：

1. NumPy Integer Array Indexing
2. NumPy Boolean Array Indexing
3. Kinematic Car Motion Model
4. Probabilistic / Noisy Motion Model

这些知识后面会用于：

- State Estimation
- Hidden Markov Model (HMM)
- Particle Filter

---

# 2. NumPy Integer Array Indexing

## 核心概念

NumPy 可以使用一个整数列表作为索引，一次选出多个 row。

例如：

```python
data = np.array([
    [10, 11],
    [20, 21],
    [30, 31],
    [40, 41]
])

data[[0, 1, 1, 3]]
```

得到：

```python
array([
    [10, 11],
    [20, 21],
    [20, 21],
    [40, 41]
])
```

注意：

> 同一个 index 可以重复出现。

例如：

```python
[0, 1, 1, 2, 3]
```

会让 row 1 出现两次。

---

## Lab 中的应用：Fibonacci Rows

Fibonacci sequence：

```text
0, 1, 1, 2, 3, 5, 8, ...
```

如果：

```python
data.shape[0] == 4
```

合法 row index 是：

```text
0, 1, 2, 3
```

所以可使用的 Fibonacci index 是：

```text
0, 1, 1, 2, 3
```

实现逻辑：

```python
num_rows = data.shape[0]

fib_indices = []
n = 0

while True:
    fib = compute_fibonacci(n)

    if fib >= num_rows:
        break

    fib_indices.append(fib)
    n += 1

fib_indices = np.array(fib_indices, dtype=int)

return data[fib_indices]
```

## 需要记住

```python
data[[0, 2, 3]]
```

是 Integer Array Indexing。

它比：

```python
for i in indices:
    ...
```

更符合 NumPy vectorization 的思想。

---

# 3. NumPy Boolean Array Indexing

## 核心概念

Boolean indexing 的核心是先构造一个：

```text
True / False mask
```

例如：

```python
data = np.array([
    [1, 2, 3],
    [4, 5, 6],
    [7, 8, 9]
])
```

如果想找到第一列为奇数的 rows：

```python
mask = data[:, 0] % 2 == 1
```

结果：

```python
[True, False, True]
```

然后：

```python
data[mask]
```

只会选：

```text
row 0
row 2
```

---

## Lab 中的应用

要求：

> 如果 row 的第一个元素是奇数，则整行 +1。

实现：

```python
mask = data[:, 0] % 2 == 1
data[mask] += 1
```

---

## In-place Modification

这里非常重要：

```python
data[mask] += 1
```

是在修改原来的 `data`。

不需要：

```python
return data
```

这种操作叫：

> in-place modification

---

# 4. NumPy Vectorization

Lab 3 的核心思想之一就是：

> 尽可能一次处理整个 array，而不是使用 Python for-loop。

例如：

```python
theta = states[:, 2]
vel = controls[:, 0]
delta = controls[:, 1]
```

一次把所有 particles / states 的数据取出来。

相比：

```python
for state in states:
    ...
```

NumPy vectorization 通常：

- 更快
- 代码更短
- 更适合科学计算
- 更适合 robotics / ML / numerical computing

---

# 5. State 和 Control 的表示

Motion Model 中：

## State

$$
x_t = (x_t, y_t, \theta_t)
$$

表示：

```text
x      → x position
y      → y position
theta  → heading / orientation
```

NumPy 格式：

```python
states.shape == (M, 3)
```

每一行：

```text
[x, y, theta]
```

---

## Control

$$
u_t = (v_t, \delta_t)
$$

其中：

```text
v      → velocity
delta  → steering angle
```

NumPy 格式：

```python
controls.shape == (M, 2)
```

每一行：

```text
[v, delta]
```

---

# 6. Kinematic Car Motion Model

Motion model 描述的是：

> 给定当前位置和 control，汽车经过一段时间后会移动到哪里。

可以理解为：

```text
Current State
    +
Control
    +
Time
    ↓
New State
```

---

# 7. Straight Motion

当 steering angle 很小时：

```python
abs(delta) < delta_threshold
```

将它视为：

```text
delta = 0
```

Lab 默认：

```python
delta_threshold = 1e-2
```

---

## Straight Motion Equations

$$
\theta_{t+1} = \theta_t
$$

$$
x_{t+1}
=
x_t + v\cos(\theta_t)\Delta t
$$

$$
y_{t+1}
=
y_t + v\sin(\theta_t)\Delta t
$$

因此：

$$
\Delta x
=
v\cos(\theta_t)\Delta t
$$

$$
\Delta y
=
v\sin(\theta_t)\Delta t
$$

$$
\Delta \theta = 0
$$

代码：

```python
changes[straight_mask, 0] = (
    vel[straight_mask]
    * np.cos(theta[straight_mask])
    * dt
)

changes[straight_mask, 1] = (
    vel[straight_mask]
    * np.sin(theta[straight_mask])
    * dt
)

changes[straight_mask, 2] = 0.0
```

---

# 8. Turning Motion

当：

```python
abs(delta) >= delta_threshold
```

汽车进行转弯。

---

## Heading Update

$$
\theta_{t+1}
=
\theta_t
+
\frac{v}{L}
\tan(\delta)
\Delta t
$$

其中：

```text
L = car_length
```

代码：

```python
new_theta = (
    turning_theta
    + (turning_vel / self.car_length)
    * np.tan(turning_delta)
    * dt
)
```

---

## X Position

$$
x_{t+1}
=
x_t
+
\frac{L}{\tan(\delta)}
[
\sin(\theta_{t+1})
-
\sin(\theta_t)
]
$$

因此：

```python
dx = (
    L / np.tan(delta)
    * (np.sin(new_theta) - np.sin(theta))
)
```

---

## Y Position

$$
y_{t+1}
=
y_t
+
\frac{L}{\tan(\delta)}
[
-\cos(\theta_{t+1})
+
\cos(\theta_t)
]
$$

因此：

```python
dy = (
    L / np.tan(delta)
    * (-np.cos(new_theta) + np.cos(theta))
)
```

---

# 9. 最重要的易错点：Return DELTA

`compute_changes()` 不是返回：

```text
new_x
new_y
new_theta
```

而是：

```text
dx
dy
dtheta
```

即：

$$
\Delta x
=
x_{t+1} - x_t
$$

$$
\Delta y
=
y_{t+1} - y_t
$$

$$
\Delta\theta
=
\theta_{t+1} - \theta_t
$$

所以：

```python
changes[turning_mask, 2] = (
    new_theta - turning_theta
)
```

最后：

```python
return changes
```

而不是：

```python
return new_state
```

## 为什么？

因为调用者会做：

```python
states + changes
```

如果返回 absolute state，就会变成：

```text
old_state + new_state
```

结果完全错误。

---

# 10. Boolean Mask 在 Motion Model 中的再次应用

可以同时处理：

- straight particles
- turning particles

先：

```python
straight_mask = np.abs(delta) < delta_threshold
turning_mask = ~straight_mask
```

然后：

```python
changes[straight_mask]
```

处理直行。

```python
changes[turning_mask]
```

处理转弯。

这说明 Boolean indexing 不只是用于简单数组处理，也是 vectorized robotics computation 的重要工具。

---

# 11. Deterministic vs Probabilistic Motion Model

## Deterministic Model

输入相同：

```text
state
control
dt
```

每一次都会产生相同结果。

例如：

```python
compute_changes(...)
```

---

## Probabilistic Model

真实机器人存在：

- motor error
- steering error
- wheel slip
- sensor uncertainty
- mechanical differences

所以：

```text
同样的 control
```

每次实际移动结果可能不同。

因此需要加入 noise。

---

# 12. 两类 Noise

Lab 中有两类 noise。

## 1. Action / Control Noise

作用于：

```text
velocity
steering angle
```

即：

```text
vel_std
delta_std
```

例如：

```python
noisy_vel = np.random.normal(
    vel,
    self.vel_std,
    n_particles
)

noisy_delta = np.random.normal(
    delta,
    self.delta_std,
    n_particles
)
```

数学上：

$$
v'
\sim
\mathcal{N}(v,\sigma_v^2)
$$

$$
\delta'
\sim
\mathcal{N}(\delta,\sigma_\delta^2)
$$

---

## 2. Model / State Noise

作用于最终 state：

```text
x
y
theta
```

对应：

```text
x_std
y_std
theta_std
```

例如：

```python
states[:, 0] += np.random.normal(
    0.0,
    self.x_std,
    n_particles
)

states[:, 1] += np.random.normal(
    0.0,
    self.y_std,
    n_particles
)

states[:, 2] += np.random.normal(
    0.0,
    self.theta_std,
    n_particles
)
```

---

# 13. np.random.normal()

基本格式：

```python
np.random.normal(
    mean,
    std,
    size
)
```

例如：

```python
np.random.normal(
    vel,
    self.vel_std,
    n_particles
)
```

意思是：

> 生成 `n_particles` 个以 `vel` 为平均值、`vel_std` 为标准差的随机 velocity。

---

# 14. 构造 Controls Matrix

采样完：

```python
noisy_vel
noisy_delta
```

以后需要重新组合：

```python
controls = np.column_stack(
    (noisy_vel, noisy_delta)
)
```

结果：

```text
[
  [v1, delta1],
  [v2, delta2],
  [v3, delta3],
  ...
]
```

shape：

```python
(M, 2)
```

---

# 15. In-place State Update

`apply_motion_model()` 要修改原始：

```python
states
```

所以：

```python
states[:] = states + changes
```

而不是：

```python
states = states + changes
```

区别：

## `states[:] = ...`

修改原 array：

```text
caller 可以看到变化
```

## `states = ...`

只是让 local variable 指向一个新的 array：

```text
caller 原始 array 可能没有被修改
```

这是 Python / NumPy 很重要的 reference / mutation 概念。

---

# 16. Angle Wrapping

Heading angle 必须保持在：

$$
(-\pi, \pi]
$$

常用公式：

```python
states[:, 2] = (
    states[:, 2] + np.pi
) % (2 * np.pi) - np.pi
```

它通常产生：

```text
[-π, π)
```

题目要求：

```text
(-π, π]
```

所以还需要：

```python
states[
    states[:, 2] == -np.pi,
    2
] = np.pi
```

---

# 17. 为什么 Angle Wrapping 很重要？

角度具有周期性：

```text
0
2π
4π
```

实际上方向相同。

例如：

```text
370°
```

等价于：

```text
10°
```

如果不 normalize：

```text
theta
```

可能不断变成：

```text
7π
10π
20π
```

这会给：

- state estimation
- particle filter
- orientation comparison

带来问题。

---

# 18. Particle 的概念

在 Particle Filter 中：

```text
一个 particle = 对机器人 state 的一个假设
```

例如：

```text
Particle 1 → (x1, y1, theta1)
Particle 2 → (x2, y2, theta2)
Particle 3 → (x3, y3, theta3)
...
```

Motion model 会对每个 particle：

1. sample noisy control
2. apply movement
3. add model noise

于是原来集中的 particles 会变成一个 distribution。

---

# 19. 为什么会出现 Banana-Shaped Distribution？

汽车不是：

```text
向所有方向随机移动
```

它受到 kinematic constraints。

转弯时：

```text
steering noise
    ↓
不同 turning radius
    ↓
不同 heading
    ↓
不同 x / y
```

因此 particles 会沿车辆可能行驶的轨迹形成：

> curved / banana-shaped distribution

而不是一个简单的圆形 Gaussian cloud。

---

# 20. Noise 对结果的影响

## vel_std

控制：

```text
velocity uncertainty
```

增大：

```text
particle 沿运动方向更分散
```

---

## delta_std

控制：

```text
steering uncertainty
```

它对 turning case 影响非常明显。

增大：

```text
turning radius 差异更大
heading 差异更大
banana curve 更宽
```

本 Lab 中它是 tuning 最明显的参数。

---

## x_std

直接增加：

```text
x-position uncertainty
```

---

## y_std

直接增加：

```text
y-position uncertainty
```

---

## theta_std

增加：

```text
heading uncertainty
```

---

# 21. 本次 Lab 的 Parameter Tuning

## Initial Parameters — mm1

```yaml
vel_std:    0.05
delta_std:  0.50
x_std:      0.05
y_std:      0.05
theta_std:  0.05
```

观察：

```text
Long-turn case:
1 / 100 particles within 10 cm
```

问题：

```text
particle distribution 太宽
steering uncertainty 明显过大
```

说明：

```text
delta_std = 0.50
```

太大。

---

## Second Version — mm2

```yaml
vel_std:    0.05
delta_std:  0.15
x_std:      0.03
y_std:      0.03
theta_std:  0.03
```

结果：

```text
Short case:
100 / 100 within 10 cm

Long-turn case:
11 / 100 within 10 cm
```

相比 mm1：

```text
distribution 明显更紧凑
```

---

## Final Version — mm3

```yaml
vel_std:    0.05
delta_std:  0.10
x_std:      0.03
y_std:      0.03
theta_std:  0.03
```

结果：

```text
Short case:
99 / 100 within 10 cm

Long-turn case:
21 / 100 within 10 cm
```

最终：

```text
shape 与 staff example 接近
同时保留明显的 banana-shaped distribution
```

---

# 22. 为什么长时间 / 高速度运动 Noise 影响更明显？

比较：

```text
slow + short duration
```

和：

```text
fast + longer duration
```

后者的 noise 会累计得更多。

尤其：

$$
\Delta\theta
=
\frac{v}{L}
\tan(\delta)
\Delta t
$$

可以看到：

```text
v ↑
dt ↑
```

都会放大：

```text
steering error 对 heading 的影响
```

然后 heading error 又会进一步影响：

```text
x
y
```

所以：

> 小的 control error 在长时间或高速运动下，会变成更大的 state error。

这也是为什么 long-turn case 的 particle cloud 更宽。

---

# 23. 一个重要概念：Uncertainty Propagation

Lab 3 实际上是在展示：

> 输入 uncertainty 如何通过 nonlinear motion model 传播到 state uncertainty。

流程：

```text
Control Noise
      ↓
v', delta'
      ↓
Nonlinear Motion Model
      ↓
x', y', theta'
      ↓
State Noise
      ↓
Distribution of Possible States
```

这就是后面 Particle Filter 的重要基础。

---

# 24. 为什么 Turning Noise 特别明显？

公式中存在：

$$
\tan(\delta)
$$

`tan()` 是 nonlinear function。

因此：

```text
delta 的小变化
```

不一定对应：

```text
trajectory 的小变化
```

特别是在：

```text
high velocity
long dt
larger steering angle
```

情况下，误差会更加明显。

---

# 25. Lab 3 最重要的 Python / NumPy 技巧

## Column Selection

```python
states[:, 2]
```

表示：

```text
所有 row
第 2 column
```

---

## Boolean Mask

```python
mask = np.abs(delta) < threshold
```

---

## Boolean Assignment

```python
changes[mask, 0] = ...
```

---

## Integer Array Indexing

```python
data[[0, 1, 1, 2, 3]]
```

---

## Create Zero Array With Same Shape

```python
np.zeros_like(states, dtype=float)
```

---

## Combine Columns

```python
np.column_stack((a, b))
```

---

## Random Gaussian Sampling

```python
np.random.normal(mean, std, size)
```

---

## Element-wise Trigonometric Functions

```python
np.sin(array)
np.cos(array)
np.tan(array)
```

---

## Absolute Value

```python
np.abs(array)
```

---

# 26. 常见易错点

## ❌ 1. 忘记 import NumPy

需要：

```python
import numpy as np
```

---

## ❌ 2. Fibonacci row 1 只能出现一次

错误。

Fibonacci：

```text
0, 1, 1, 2, 3
```

因此：

```text
row 1
```

必须出现两次。

---

## ❌ 3. Q2 return 新 array

题目要求：

```text
in-place modification
```

所以：

```python
data[mask] += 1
```

即可。

---

## ❌ 4. 判断 delta == 0

不能只写：

```python
delta == 0
```

应该：

```python
np.abs(delta) < delta_threshold
```

---

## ❌ 5. compute_changes 返回 new state

错误：

```python
return new_state
```

正确：

```python
return changes
```

即：

```text
dx, dy, dtheta
```

---

## ❌ 6. apply_motion_model 不做 in-place update

错误：

```python
states = states + changes
```

推荐：

```python
states[:] = states + changes
```

---

## ❌ 7. 忘记 normalize theta

最终必须保证：

```text
theta ∈ (-π, π]
```

---

## ❌ 8. 把 action noise 和 model noise 混在一起

需要区分：

```text
Action Noise
→ vel, delta

Model Noise
→ x, y, theta
```

---

# 27. Testing

## NumPy Indexing

```bash
python3 $(rospack find introduction)/test/indexing.py
```

本次结果：

```text
TESTS: 2
ERRORS: 0
FAILURES: 0
```

---

## Motion Model

```bash
python3 $(rospack find localization)/test/motion_model.py
```

本次结果：

```text
TESTS: 18
ERRORS: 0
FAILURES: 0
```

---

# 28. ROS Environment

如果：

```bash
rospack
```

报：

```text
command not found
```

需要加载 ROS：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

检查：

```bash
which rospack
```

正常：

```text
/opt/ros/noetic/bin/rospack
```

然后：

```bash
rospack find localization
```

可以找到 ROS package。

---

# 29. Git 提交流程

先检查：

```bash
git status
```

不要提交：

```text
__pycache__/
```

只添加真正需要的文件。

例如：

```bash
git add introduction/src/introduction/indexing.py
git add localization/src/localization/motion_model.py
git add localization/config/parameters.yaml
git add localization/writeup/lab3.md
git add localization/writeup/mm1.png
git add localization/writeup/mm2.png
git add localization/writeup/mm3.png
```

提交：

```bash
git commit -m "Complete Lab 3"
git push origin main
```

打 tag：

```bash
git tag submit-lab3
git push origin submit-lab3
```

检查：

```bash
git status
```

最终：

```text
nothing to commit, working tree clean
```

---

# 30. Lab 3 一句话理解

> Lab 3 的核心是使用 NumPy vectorization 实现一个能够同时处理多个 robot states 的 kinematic motion model，并通过 Gaussian noise 将 deterministic motion model 扩展成 probabilistic motion model。

---

# 31. 面试 / 考试需要真正记住的内容

## NumPy

```python
data[[0, 2, 3]]
```

→ Integer indexing

```python
mask = data[:, 0] > 0
data[mask]
```

→ Boolean indexing

---

## State

$$
x_t = (x, y, \theta)
$$

## Control

$$
u_t = (v, \delta)
$$

---

## Straight Motion

$$
\Delta x = v\cos\theta\Delta t
$$

$$
\Delta y = v\sin\theta\Delta t
$$

$$
\Delta\theta = 0
$$

---

## Turning Motion

$$
\Delta\theta
=
\frac{v}{L}
\tan(\delta)
\Delta t
$$

---

## Noise

```text
Control noise:
vel_std
delta_std

State/model noise:
x_std
y_std
theta_std
```

---

## Motion Model Pipeline

```text
State
  +
Noisy Control
  ↓
Deterministic Motion Model
  ↓
State Change
  ↓
Update State
  ↓
Add Model Noise
  ↓
Normalize Theta
```

---

# 32. 与后续课程的联系

Lab 3 建立的是 Particle Filter 的：

> Motion / Transition Model

后面的 particle filter 大致会执行：

```text
1. Maintain many particles

2. Motion Update
   ↓
   使用 Lab 3 motion model

3. Sensor Update
   ↓
   根据 sensor measurement
   给 particle 权重

4. Resampling
   ↓
   保留更可能的 particles

5. Estimate robot pose
```

因此 Lab 3 可以理解为：

> Particle Filter 中负责预测机器人“可能移动到哪里”的部分。

---

# Related Notes

- [[CS6983 Lecture 1]]
- [[CS6983 Lecture 2]]
- [[CS6983 Lecture 3]]
- [[NumPy Vectorization]]
- [[State Estimation]]
- [[Hidden Markov Model]]
- [[Particle Filter]]
- [[Kinematic Bicycle Model]]
