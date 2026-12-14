---
title: Configuration Space
aliases:
  - C-space
  - 配置空间
tags:
  - robotics
  - motion-planning
  - configuration-space
course: CS6983 Computational Robotics
related:
  - "[[PRM]]"
  - "[[Halton Sampling]]"
  - "[[Collision Checking]]"
  - "[[Graph Search]]"
---

# Configuration Space

> [!abstract] 一句话理解
> **配置空间把机器人的每一种完整几何配置表示成一个点。运动规划就是让这个点在允许的配置中，从起点走到终点。**

本篇衔接 [[Lecture 06 - Introduction to Motion Planning]] 与 [[Lecture 07 - Roadmap Generation]]。课程中的平面机器人和 MuSHR 是主要例子；拓扑、距离和非完整约束部分补充解释课程中容易被简化的地方。

## 1. Configuration 到底是什么？

Configuration（配置）是一组能够确定机器人各部分**位置与朝向**的变量，通常写成 $q$。所有可能配置组成的集合就是配置空间：

$$
q\in\mathcal C.
$$

如果知道 $q$，结合机器人的几何模型和运动学模型，就能确定机器人身体在现实空间中占据哪里。

| 机器人模型 | 配置 $q$ | 独立配置自由度 |
| --- | --- | --- |
| 只能沿直线移动的滑块 | $x$ | 1 |
| 只考虑平移的平面机器人 | $(x,y)$ | 2 |
| 平面刚体／简化 MuSHR | $(x,y,\theta)$ | 3 |
| 2 关节平面机械臂 | $(\theta_1,\theta_2)$ | 2 |
| 空间中的自由刚体 | 位置与三维朝向 | 6 |

这里的自由度指**独立配置变量的数量**。写出更多坐标并不一定增加自由度，例如用 4 个四元数分量表示旋转时，各分量之间存在约束。

> [!warning] Configuration 不总等于完整 State
> 几何规划中常把 $q$ 简称 state，但动力学状态还可能包含速度，例如 $x=(q,\dot q)$。两辆车位置和朝向相同、速度不同，configuration 相同，动力学 state 可以不同。

## 2. Workspace、Task Space 和 C-space

这几个空间回答的问题不同：

| 空间 | 主要问题 | 机械臂中的例子 |
| --- | --- | --- |
| Workspace（工作空间） | 机器人与障碍物存在于哪个物理空间？ | 桌子、墙壁、机械臂所在的三维世界 |
| Task space（任务空间） | 任务关心的输出变量是什么？ | 夹爪的位置或位姿 |
| Configuration space | 机器人本身采用哪一种完整配置？ | 所有关节角度 |

对于 2 关节机械臂，配置可以是：

$$
q=(\theta_1,\theta_2),
$$

而末端位置可能是：

$$
\begin{aligned}
x_e&=L_1\cos\theta_1+L_2\cos(\theta_1+\theta_2),\\
y_e&=L_1\sin\theta_1+L_2\sin(\theta_1+\theta_2).
\end{aligned}
$$

从关节配置计算末端位置叫 forward kinematics。反过来求关节配置叫 inverse kinematics，同一个末端位置可能对应“肘上”和“肘下”等多个解。

因此，只知道夹爪在哪里，未必知道整条机械臂在哪里，也未必知道哪段连杆会撞到障碍物。

> [!note] 关于“在任务空间规划”
> 课程强调 C-space，是为了完整表达机器人配置和碰撞。实际也存在任务空间规划方法，但它们仍需处理逆运动学、全身碰撞和可执行性；不能把“只规划末端的一条线”直接当作完整机器人运动。

## 3. 为什么机器人在 C-space 中可以变成一个点？

机器人在现实世界里有大小，但一个 $q$ 已经编码了整个身体的位置。于是可以用一个点代表这个配置，把“身体是否撞到东西”的结果编码成这个点是否被允许。

设：

- $\mathcal A(q)$：机器人在配置 $q$ 时占据的物理区域。
- $\mathcal O$：障碍物占据的物理区域。

发生碰撞的配置构成：

$$
\mathcal C_{\mathrm{obs}}
=\{q\in\mathcal C\mid\mathcal A(q)\cap\mathcal O\ne\varnothing\}.
$$

无碰撞配置构成：

$$
\mathcal C_{\mathrm{free}}=\mathcal C\setminus\mathcal C_{\mathrm{obs}}.
$$

本套笔记把边界接触也视为碰撞。关节限制等硬约束可以直接纳入允许的配置域，也可以在程序的 validity checker 中统一检查。

“机器人变成点”是**表示方式改变**，机器人的尺寸仍然体现在 $\mathcal C_{\mathrm{obs}}$ 中。

## 4. 算例：圆形机器人与障碍物膨胀

假设机器人是半径 $r=0.5$ m 的圆盘，只允许平移；障碍物也是圆盘，中心为 $(5,5)$、半径 $R=1$ m。

机器人中心为 $q=(x,y)$。安全条件是：

$$
\sqrt{(x-5)^2+(y-5)^2}>R+r=1.5.
$$

因此，可以把机器人中心当作一个点，同时将障碍物半径扩大为 $1.5$ m。

| 机器人中心 | 到障碍物中心的距离 | 结果 |
| --- | --- | --- |
| $(3,5)$ | $2$ m | 无碰撞 |
| $(3.5,5)$ | $1.5$ m | 接触，按碰撞处理 |
| $(4,5)$ | $1$ m | 碰撞 |

对固定朝向、只平移的机器人，更一般的表达是：

$$
\mathcal C_{\mathrm{obs}}=\mathcal O\oplus(-\mathcal A_0),
$$

其中 $\mathcal A_0$ 是以参考点为原点的机器人形状，$\oplus$ 是 Minkowski sum。圆盘关于原点对称，所以这个运算直观上表现为障碍物膨胀。[2]

> [!warning] 任意形状不能一律“加一个半径”
> 矩形机器人是否碰撞通常与朝向有关。用外接圆膨胀可以得到保守近似，但可能把实际能通过的窄门判为不可通过。

## 5. 同一个位置，不同朝向，配置也不同

MuSHR 的常见几何配置是：

$$
q=(x,y,\theta).
$$

下面 2 个配置位置相同，但朝向不同：

$$
q_a=(2,3,0),\qquad q_b=(2,3,\pi/2).
$$

对于长方形车身，$q_a$ 可能顺利停在窄通道内，$q_b$ 则可能横过来撞墙。因此，在 $(x,y)$ 地图上只检查车中心往往不够。

## 6. 为什么角度维度是 $S^1$？

平面位置可以表示在 $\mathbb R^2$ 中，但朝向是周期变量：

$$
0\equiv2\pi.
$$

所以平面刚体的配置空间通常写成：

$$
\mathcal C\cong\mathbb R^2\times S^1,
$$

也常用刚体变换群 $SE(2)$ 表示。$S^1$ 的直觉就是一个首尾相接的圆，而不是两端互不相连的线段。

机械臂也要根据关节类型区分：

| 关节设置 | 配置域的典型形式 |
| --- | --- |
| $n$ 个具有有限行程的独立关节 | $\prod_{j=1}^{n}[l_j,u_j]$ |
| $n$ 个能够连续旋转的独立转动关节 | $(S^1)^n$ |
| 转动关节与移动关节混合 | 对应圆周、区间等空间的乘积 |

因此，$n$ 关节机械臂是 $n$ 维，**不代表其完整拓扑一定是 $\mathbb R^n$**。有闭链等额外约束时，可行配置还可能位于更低维的约束集合上。[1]

## 7. 配置空间中的距离怎么计算？

对于只平移的模型，可以使用欧氏距离：

$$
d(q_a,q_b)=\sqrt{(x_a-x_b)^2+(y_a-y_b)^2}.
$$

对于带朝向的配置，直接相减角度会出错。$179^\circ$ 与 $-179^\circ$ 的最小朝向差是 $2^\circ$，而不是 $358^\circ$。

可以先把角差映射到 $[-\pi,\pi)$：

$$
\Delta\theta=\operatorname{wrap}_{[-\pi,\pi)}(\theta_b-\theta_a),
$$

再定义一种加权距离：

$$
d(q_a,q_b)=\sqrt{(\Delta x)^2+(\Delta y)^2+(\ell\Delta\theta)^2}.
$$

这里 $\ell>0$ 是把角度变化换算到位置尺度的权重。这是一个模型选择，并不是所有机器人的唯一正确距离。

```python
from math import pi, sqrt

def pose_distance(a, b, angle_scale=1.0):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    dtheta = (b[2] - a[2] + pi) % (2 * pi) - pi
    return sqrt(dx * dx + dy * dy
                + (angle_scale * dtheta) ** 2)

a = (0.0, 0.0, 179 * pi / 180)
b = (0.0, 0.0, -179 * pi / 180)
print(pose_distance(a, b))  # 约 0.03491，即 2° 的弧度值
```

距离定义会影响 [[PRM]] 的邻居选择、边权，以及 [[Graph Search]] 中启发函数的设计。

## 8. 用数学表达运动规划问题

几何路径是一条连续函数：

$$
\tau:[0,1]\rightarrow\mathcal C_{\mathrm{free}}.
$$

需要满足：

$$
\tau(0)=q_s,\qquad\tau(1)\in Q_g.
$$

$q_s$ 是起点；$Q_g$ 是允许的终点集合。比如停车任务可以允许某个区域内的一系列终点，而不只接受一个精确坐标。

在离散 roadmap 上，路径可以表示为配置序列：

$$
P=(q_0,q_1,\ldots,q_k),\qquad
J(P)=\sum_{i=0}^{k-1}w(q_i,q_{i+1}).
$$

每条边都要对应一段有效运动。**只有各个 $q_i$ 无碰撞还不够，中间连接路径也必须无碰撞**，见 [[Collision Checking]]。

## 9. 对车而言，无碰撞路径还不一定能开

汽车不能像全向机器人一样任意横向移动。简化自行车模型具有：

$$
\dot x=v\cos\theta,\qquad
\dot y=v\sin\theta,\qquad
\dot\theta=\frac{v}{L}\tan\delta.
$$

所以，即使在 $(x,y,\theta)$ 中画出的插值曲线都没有碰撞，也需要检查它能否由允许的速度、转向和转弯半径实现。

这说明：配置空间描述“有哪些配置”；local planner／steering 描述“哪些运动能连接这些配置”。两者缺一不可。

几何路径的参数 $t\in[0,1]$ 也不一定是物理时间。加入速度、加速度和时间安排后，才进一步得到可执行轨迹。

## 10. 为什么需要采样？

如果每一维都放 100 个格点，$d$ 维空间就需要 $100^d$ 个格点。二维是 $10^4$ 个，六维已经是 $10^{12}$ 个。

完整构造高维碰撞区域也很困难。Lecture 7 的办法是：用有限配置构成图，用检查器判断具体配置与连接是否有效。

- [[Halton Sampling]]：决定在哪里放候选配置。
- [[Collision Checking]]：判断配置和局部运动是否有效。
- [[PRM]]：将有效配置及其连接组织为 roadmap。
- [[Graph Search]]：在已有 roadmap 上寻找路径。

## 11. 常见误区

| 误区 | 正确理解 |
| --- | --- |
| 机器人在二维地图上，所以 C-space 一定二维 | 还可能需要朝向、关节角等变量 |
| 把机器人表示为点，就能忽略大小 | 大小被编码进碰撞判定与 C-space 障碍物 |
| 同一末端位置就是同一配置 | 机械臂可能有多个关节解 |
| 所有角度都可以普通相减 | 连续旋转角需要周期处理；有限关节角还要尊重限位 |
| 2 个合法配置一定能直接连接 | 中间可能碰撞，也可能不满足运动约束 |

## 12. 自测

> [!question]- 为什么同一个 $(x,y)$ 可能既安全又不安全？
> 因为完整配置还包含朝向或其他变量。对于非圆形机器人，身体占据的区域会随朝向变化。

> [!question]- 半径 0.3 m 的圆盘机器人经过宽 0.5 m 的直通道，可行吗？
> 在刚性、无形变的几何模型下不可行。机器人直径是 0.6 m，大于通道宽度。按半径膨胀两边障碍后，通道会被封住。

> [!question]- 同一配置下，车的速度不同，会改变 C-space 点吗？
> 如果配置定义为 $(x,y,\theta)$，不会；但包含速度的动力学状态会改变。

> [!summary] 复习抓手
> 一个点 $q$ 代表整个机器人配置；一个禁区代表所有会碰撞的配置；规划需要连接合法配置，并检查整段运动。

## 参考与继续阅读

1. LaValle, *Planning Algorithms*, [4.2 Defining the Configuration Space](https://lavalle.pl/planning/node144.html)。用于配置空间的定义与维度背景。
2. LaValle, *Planning Algorithms*, [4.3.2 The Translational Case](https://lavalle.pl/planning/node161.html)。用于仅平移时的 Minkowski 表达。
3. 课程衔接：[[Lecture 06 - Introduction to Motion Planning]]、[[Lecture 07 - Roadmap Generation]]。本篇算例与 Python 示例为补充教学内容。
