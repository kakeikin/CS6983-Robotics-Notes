---
topic: Frenet Frame
course: CS6983 Computational Robotics
tags:
  - robotics
  - control
  - frenet-frame
  - trajectory-tracking
  - path-tracking
  - mushr
  - feedback-control
status: reviewing
---

# Frenet Frame

## 1. 一句话理解

**Frenet Frame（Frenet 坐标系）**是一种：

> **以参考路径当前点的切线方向作为局部坐标轴，来描述机器人相对于 reference path 的误差。**

在 Lecture 10 中，它主要用于：

> **定义 robot current state 和 reference configuration 之间的 tracking error。**

特别适合：

- wheeled robots
- cars
- MuSHR
- path tracking / trajectory tracking

---

# 2. 为什么不用 Global Coordinates？

假设机器人当前状态：

$$
q=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

reference state：

$$
q_{ref}
=
\begin{bmatrix}
x_{ref}\\
y_{ref}\\
\theta_{ref}
\end{bmatrix}
$$

最直接的 error 是：

$$
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
$$

但这个 error 是在：

> **global / world coordinate frame**

中定义的。

问题是：

> Control 真正关心的通常不是“global x 差多少、global y 差多少”，而是“沿着 path 偏了多少”和“横向偏离 path 多少”。

所以需要换一个更适合 path tracking 的 coordinate frame。

---

# 3. Frenet Frame 的核心思想

Lecture 10 的做法是：

> 取 reference configuration 所在 path 的 tangent direction，作为新的局部坐标轴。

也就是说：

```text
World Frame

        y
        ↑
        |
        |
        +------→ x
```

变成：

```text
Frenet Frame

              lateral
                ↑
                |
reference  ---- + ----→ longitudinal
configuration
```

其中：

- longitudinal axis：沿着 reference path 的切线方向
- lateral axis：垂直于 path

---

# 4. Frenet Frame 的三个 Error Components

Lecture 10 对 MuSHR 定义了三个主要 error。

---

## 4.1 Longitudinal Error

也叫：

- along-track error
- longitudinal distance

记作：

$$
e_{at}
$$

表示：

> robot 相对于 reference configuration，在 path 前进方向上偏了多少。

直觉：

```text
path direction →

reference      robot
   ●-----------●
        e_at
```

如果 robot 在 reference 前面或后面：

> longitudinal error 不为 0。

---

# 5. Cross-Track Error

也叫：

- lateral error
- cross-track error

记作：

$$
e_{ct}
$$

表示：

> robot 偏离 reference path 左右多少。

直觉：

```text
          robot
            ●
            |
            | e_ct
            |
------------●------------→ path
        reference
```

这是 path tracking 中非常重要的 error。

因为 controller 常常需要根据它判断：

> 应该往左修还是往右修。

---

# 6. Heading Error

记作：

$$
\theta_e
$$

定义为：

$$
\boxed{
\theta_e
=
\theta-\theta_{ref}
}
$$

表示：

> robot 当前 heading 和 reference path heading 的差。

例如：

```text
reference heading →→→

robot heading
       ↗
```

即使 robot 位置就在 path 上，

如果 heading 不一致：

> heading error 仍然不为 0。

---

# 7. Error Vector

Lecture 10 把 Frenet error 写成：

$$
\boxed{
e(t)
=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
}
$$

其中：

- $e_{at}$：along-track / longitudinal error
- $e_{ct}$：cross-track / lateral error
- $\theta_e$：heading error

---

# 8. Frenet Frame 为什么更适合 Control？

因为它把 tracking problem 直接转换成：

```text
我沿 path 超前/落后多少？
我横向偏离 path 多少？
我朝向和 path 差多少？
```

而不是：

```text
global x 差多少？
global y 差多少？
```

所以对于 car-like robot，

Frenet Frame 更符合 controller 真正关心的问题。

---

# 9. Lecture 10 的完整转换公式

Lecture 10 给出：

$$
\boxed{
e(t)
=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta_{ref} & \sin\theta_{ref} & 0\\
-\sin\theta_{ref} & \cos\theta_{ref} & 0\\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
}
$$

这是这部分最值得记住的公式。

---

# 10. 先看右边的 Global Error

首先：

$$
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
$$

表示：

> actual robot state 和 reference state 在 world frame 中的差。

定义：

$$
\Delta x=x-x_{ref}
$$

$$
\Delta y=y-y_{ref}
$$

$$
\Delta\theta=\theta-\theta_{ref}
$$

---

# 11. 前面的 Matrix 在做什么？

矩阵：

$$
\begin{bmatrix}
\cos\theta_{ref} & \sin\theta_{ref}\\
-\sin\theta_{ref} & \cos\theta_{ref}
\end{bmatrix}
$$

本质上是在做：

> **coordinate rotation**

也就是：

> 把 global position error rotate 到 reference configuration 的 local Frenet frame。

所以：

```text
Global:
Δx, Δy

        ↓ rotate

Frenet:
e_at, e_ct
```

---

# 12. Longitudinal Error Formula

从矩阵展开：

$$
\boxed{
e_{at}
=
\cos\theta_{ref}(x-x_{ref})
+
\sin\theta_{ref}(y-y_{ref})
}
$$

它表示：

> global position error 在 reference heading direction 上的 projection。

---

# 13. Cross-Track Error Formula

展开第二行：

$$
\boxed{
e_{ct}
=
-\sin\theta_{ref}(x-x_{ref})
+
\cos\theta_{ref}(y-y_{ref})
}
$$

它表示：

> global position error 在 reference path lateral direction 上的 projection。

---

# 14. Heading Error Formula

第三行直接是：

$$
\boxed{
\theta_e
=
\theta-\theta_{ref}
}
$$

所以 heading 不需要做 position rotation。

---

# 15. 一个最简单的例子：Reference 朝 x 正方向

假设：

$$
\theta_{ref}=0
$$

那么：

$$
\cos0=1
$$

$$
\sin0=0
$$

矩阵变成：

$$
\begin{bmatrix}
1 & 0\\
0 & 1
\end{bmatrix}
$$

于是：

$$
e_{at}=x-x_{ref}
$$

$$
e_{ct}=y-y_{ref}
$$

这很合理：

> 如果 reference path 本来就沿 world x-axis，那么 world coordinates 和 Frenet coordinates 刚好一致。

---

# 16. 第二个例子：Reference 朝 y 正方向

假设：

$$
\theta_{ref}=\frac{\pi}{2}
$$

那么：

$$
\cos\theta_{ref}=0
$$

$$
\sin\theta_{ref}=1
$$

所以：

$$
e_{at}
=
y-y_{ref}
$$

而：

$$
e_{ct}
=
-(x-x_{ref})
$$

这说明：

> 当 path 朝 y 方向时，原来的 world y 方向变成 longitudinal direction。

这正是 coordinate rotation 的意义。

---

# 17. Frenet Frame 和 Path Tangent

Lecture 10 特别强调：

> We take the tangent of the reference configuration along the motion plan and use that as the origin / orientation of the coordinate system.

核心不是：

> 任意 local frame。

而是：

> **frame orientation 跟 reference path 的 tangent 对齐。**

所以 Frenet Frame 会随着 path：

> 旋转。

---

# 18. Frenet Frame 是 Local Frame

World frame：

```text
固定不动
```

Frenet frame：

```text
跟着 reference point / path orientation 改变
```

例如 path 在转弯：

```text
      /
     /
----/
```

Frenet frame 的 longitudinal direction 也跟着：

> 转弯。

---

# 19. 为什么这对 Curved Path 很重要？

如果 path 是 curve，

global x/y error 不能直接告诉你：

> robot 到底是偏离 path 左边还是右边。

但 Frenet Frame 会始终根据 local tangent 重新定义：

- forward
- lateral

所以：

> 即使 path 在不断转弯，error definition 仍然保持一致的控制意义。

---

# 20. Frenet Frame 在 Control Loop 的位置

Lecture 10 的 main control loop：

```text
1. Get reference path / trajectory
2. Pick reference state
3. Compute error
4. Compute control law
5. Repeat
```

Frenet Frame 主要出现在：

$$
\boxed{\text{Step 3: Compute Error}}
$$

---

# 21. 完整 Control Flow

```text
Reference Path
      ↓
Select q_ref
      ↓
Current State q
      ↓
Compute Frenet Error
      ↓
e = [e_at, e_ct, theta_e]
      ↓
Control Law
      ↓
u = K(e)
      ↓
Actuator Commands
```

---

# 22. Control Law 和 Frenet Error

Lecture 10 写：

$$
\boxed{
u=K(e)
}
$$

其中：

$$
e=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
$$

所以 controller 的工作就是：

> 根据 Frenet tracking error 决定 steering / throttle 等 actuator commands。

---

# 23. Frenet Frame 和 PID

Lecture 10 后续重点会使用：

[[PID Control]]

虽然 Lecture 10 这一页还没有展开 PID 公式，

但结构已经很清楚：

```text
Frenet Error
     ↓
PID / Other Controller
     ↓
Actuator Command
```

所以 Frenet Frame 负责：

> **定义 error**

PID 负责：

> **根据 error 产生 correction**

---

# 24. Frenet Frame 和 Reference Selection

Frenet error 必须相对于某个：

$$
q_{ref}
$$

计算。

所以 Reference Selection 非常重要。

Lecture 10 对 discrete path 给出：

- Closest Configuration
- Lookahead

---

# 25. Closest Configuration

先在 path 中找到：

> 离 robot 最近的 reference point。

然后计算：

$$
e(t)
$$

问题：

> reference point 太靠近当前 robot，可能不能提前感知 upcoming turn。

所以可能：

- overshoot
- late steering
- jerky steering

---

# 26. Lookahead

Lookahead 选择：

> robot 前方一定距离 $\ell$ 的 reference configuration。

然后 Frenet error 是：

> robot 相对于这个 forward reference 的 error。

这样 controller 可以：

> anticipate upcoming turns。

---

# 27. Frenet Frame + Lookahead 的直觉

假设 path 即将向左转。

Closest point：

```text
robot → closest ref
```

reference 可能还在直线段。

controller：

> 还不知道应该开始转。

Lookahead：

```text
robot --------> future ref
                    ↖
                 on turn
```

reference 已经进入 curve。

于是：

> heading error 和 lateral error 会更早体现 upcoming turn。

---

# 28. 三个 Error 各自告诉 Controller 什么？

## $e_{at}$

告诉 controller：

> robot 相对于 reference 是前了还是后了。

---

## $e_{ct}$

告诉 controller：

> robot 是偏 path 左边还是右边。

通常对 steering correction 特别重要。

---

## $\theta_e$

告诉 controller：

> robot heading 和 path heading 差多少。

对 wheeled robot 的 steering 也很重要。

---

# 29. 一个直观 Control Example

假设：

```text
reference path
--------------------→
```

robot 在 path 下方，并且 heading 稍微向上：

```text
--------------------→

          ↗ robot
```

那么：

### Along-track error

可能比较小。

### Cross-track error

不为 0。

### Heading error

也不为 0。

Controller 就会根据：

$$
e_{ct}
$$

和：

$$
\theta_e
$$

调整 steering，使 robot：

> 回到 path 并重新和 path heading 对齐。

---

# 30. Frenet Frame 与 State Estimation

Control 要计算：

$$
x,\ y,\ \theta
$$

所以必须知道：

> current robot pose。

这个 pose 来自：

[[State Estimation]]

例如：

[[Particle Filter]]

因此：

```text
Perception
→ current pose
→ Frenet Error
→ Control
```

---

# 31. 为什么 Frenet Frame 不是独立模块？

它不是：

> 一个单独的 planner 或 controller。

它更像是：

> **一种 error representation / coordinate transformation。**

所以它通常嵌在：

[[Trajectory Tracking]]

和：

[[Feedback Control]]

里面。

---

# 32. Frenet Frame vs World Frame

| | World Frame | Frenet Frame |
| --- | --- | --- |
| Axes | fixed global x/y | path tangent / normal |
| Error | $\Delta x,\Delta y$ | $e_{at},e_{ct}$ |
| Depends on path heading? | No | Yes |
| Best for | global geometry | path tracking |
| Rotates with path? | No | Yes |

---

# 33. Frenet Error vs Raw State Difference

Raw state difference：

$$
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
$$

Frenet error：

$$
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
$$

区别：

> Frenet Frame 会把 position error rotate 到 reference path 的 local frame。

---

# 34. 最容易混淆的地方

## Frenet Frame ≠ New Robot State

Robot state 还是：

$$
(x,y,\theta)
$$

Frenet Frame 只是：

> 重新表达 robot 与 reference 的 error。

---

## Longitudinal Error ≠ Global x Error

只有当：

$$
\theta_{ref}=0
$$

时，

$$
e_{at}
$$

才刚好等于：

$$
x-x_{ref}
$$

一般情况下并不是。

---

## Lateral Error ≠ Global y Error

同理，

$$
e_{ct}
$$

是 relative to path tangent 的横向误差，

不是固定 world y-direction error。

---

## Heading Error 仍然是 Relative Heading

$$
\theta_e
=
\theta-\theta_{ref}
$$

它描述的是：

> robot 和 reference path 的方向差。

---

# 35. Lecture 10 中最重要的公式

## Global Difference

$$
\Delta q
=
\begin{bmatrix}
x-x_{ref}\\
y-y_{ref}\\
\theta-\theta_{ref}
\end{bmatrix}
$$

---

## Frenet Transform

$$
\boxed{
e
=
\begin{bmatrix}
\cos\theta_{ref} & \sin\theta_{ref} & 0\\
-\sin\theta_{ref} & \cos\theta_{ref} & 0\\
0 & 0 & 1
\end{bmatrix}
\Delta q
}
$$

---

## Error Vector

$$
\boxed{
e=
\begin{bmatrix}
e_{at}\\
e_{ct}\\
\theta_e
\end{bmatrix}
}
$$

---

## Control Law

$$
\boxed{
u=K(e)
}
$$

---

# Key Takeaways

> [!summary]
> 1. Frenet Frame 是一种 path-relative local coordinate frame。
> 2. Lecture 10 用它定义 robot 相对于 reference configuration 的 tracking error。
> 3. Frenet Frame 的 longitudinal axis 与 reference path tangent 对齐。
> 4. lateral axis 与 path tangent 垂直。
> 5. MuSHR 的 Frenet error 有三个 components：
>    - along-track / longitudinal error $e_{at}$
>    - cross-track / lateral error $e_{ct}$
>    - heading error $\theta_e$
> 6. Error vector：
>
> $$
> e=
> [e_{at},e_{ct},\theta_e]^T
> $$
>
> 7. Global position difference 会通过 rotation matrix 转到 Frenet Frame。
> 8. $e_{at}$ 是 position error 在 reference heading direction 上的 projection。
> 9. $e_{ct}$ 是 position error 在 lateral direction 上的 projection。
> 10. $\theta_e=\theta-\theta_{ref}$。
> 11. Frenet Frame 比 global x/y error 更适合 curved-path tracking。
> 12. 它位于 Control Loop 的 “Compute Error” step。
> 13. Control law 使用：
>
> $$
> u=K(e)
> $$
>
> 14. Frenet Frame 本身不是 controller，而是 controller 使用的 error representation。
> 15. 它与 reference selection、lookahead、PID 等 tracking methods 紧密相关。

---

# Review Questions

### Q1. What is the Frenet Frame?

以 reference path 的 local tangent direction 为轴建立的 path-relative coordinate frame。

---

### Q2. Why use it?

为了把 global x/y error 转换成更适合 path tracking 的 longitudinal / lateral error。

---

### Q3. What are the three MuSHR Frenet errors?

- $e_{at}$：along-track / longitudinal
- $e_{ct}$：cross-track / lateral
- $\theta_e$：heading

---

### Q4. What is the heading error?

$$
\theta_e=\theta-\theta_{ref}
$$

---

### Q5. What does the rotation matrix do?

把 global position error rotate 到 reference path 的 local coordinate frame。

---

### Q6. Where is Frenet Frame used in the control loop?

Step 3：

> Compute error from reference state.

---

### Q7. Is Frenet Frame itself a controller?

No.

它是 error representation / coordinate transformation。

---

### Q8. How does it connect to PID?

Frenet Frame 提供 tracking error，PID 使用这些 error 计算 actuator correction。

---

# One-Line Memory

> **Frenet Frame = 以 reference path 的切线方向为局部前进方向，把 robot 和 reference 之间的 global position error 转成 longitudinal、lateral 和 heading error，让 controller 更自然地判断“偏前/偏后、偏左/偏右、朝向差多少”。**

---

# Connections

- [[Control]]
- [[Feedback Control]]
- [[Trajectory Tracking]]
- [[Reference Configuration]]
- [[Lookahead]]
- [[PID Control]]
- [[MuSHR]]
- [[State Estimation]]
- [[Lecture 10 - Control I]]
