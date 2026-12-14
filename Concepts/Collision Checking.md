---
title: Collision Checking
aliases:
  - Collision Detection
  - 碰撞检查
  - 碰撞检测
tags:
  - robotics
  - motion-planning
  - collision-checking
course: CS6983 Computational Robotics
related:
  - "[[Configuration Space]]"
  - "[[PRM]]"
  - "[[Halton Sampling]]"
  - "[[Graph Search]]"
---

# Collision Checking

> [!abstract] 一句话理解
> **碰撞检查判断机器人处于某个配置、或执行某段运动时，身体是否与障碍物或自身发生不允许的相交。节点和整条边需要分别检查。**

[[Lecture 07 - Roadmap Generation]] 第 45–63 页讨论配置合法性、mesh-to-mesh 检查和运行时间瓶颈。下文的连续路径检查、二维几何算例、实现与加速方法是补充说明。

## 1. 输入是什么，输出是什么？

对于单个配置，碰撞检查器通常需要：

- 配置 $q$，例如 $(x,y,\theta)$ 或所有关节角度。
- 机器人几何与运动学模型。
- 地图／环境障碍物 $m$。
- 必要的碰撞规则，例如哪些连杆对允许接触。

它输出是否碰撞，某些检查器还可以给出最近距离、接触位置等信息。

设机器人在 $q$ 时占据的区域为 $\mathcal A(q)$，障碍物区域为 $\mathcal O$，则：

$$
\operatorname{collision}(q)
\iff\mathcal A(q)\cap\mathcal O\ne\varnothing.
$$

本篇把边界接触也视为碰撞。实现时需要明确返回值语义：`collision(q) == True` 表示撞了；`state_valid(q) == True` 则表示通过全部有效性检查，二者通常方向相反。

## 2. Bounds、Collision 和 Validity 的关系

Lecture 7 强调，采样出的配置可能因为越界或碰撞而无效。

$$
\operatorname{valid}(q)
=\operatorname{withinBounds}(q)
\land\neg\operatorname{collision}(q)
\land\operatorname{otherConstraints}(q).
$$

| 检查 | 例子 |
| --- | --- |
| 配置范围 | 关节角是否超过限位 |
| 环境碰撞 | 车身是否撞墙 |
| 自碰撞 | 机械臂的非允许连杆对是否相交 |
| 任务约束 | 端着的杯子是否保持允许姿态 |

并非所有任务都需要最后 2 类检查。通常先做廉价范围检查，再调用昂贵的几何检查。

## 3. State checking 与 Motion checking

这两层判断必须分清：[1]

| 层次 | 问题 | 检查对象 |
| --- | --- | --- |
| State validity | 机器人放在这里是否合法？ | 一个 $q$ |
| Motion validity | 从这里到那里，整段运动是否合法？ | 一条 $\tau(t)$ |

对于局部运动：

$$
\tau:[0,1]\rightarrow\mathcal C,
$$

需要检查：

$$
\forall t\in[0,1],\quad\tau(t)\in\mathcal C_{\mathrm{free}}.
$$

例如障碍物在 $(5,4)$ 附近，起点 $(1,4)$ 与终点 $(9,4)$ 都不在障碍内，但直接连线会穿过障碍。因此：

$$
\operatorname{valid}(q_a)\land\operatorname{valid}(q_b)
\not\Rightarrow\operatorname{validMotion}(q_a,q_b).
$$

## 4. 最简单的几何算例：圆盘与圆盘

机器人中心为 $(x,y)$、半径为 $r$；圆形障碍中心为 $(c_x,c_y)$、半径为 $R$。

碰撞条件是：

$$
(x-c_x)^2+(y-c_y)^2\le(r+R)^2.
$$

使用平方距离可以省去平方根。把障碍物半径扩大为 $R+r$ 后，问题就变成点是否进入膨胀后的圆盘，与 [[Configuration Space]] 中的障碍物膨胀是一回事。

如果还要求安全余量 $\varepsilon$，可把阈值改为 $R+r+\varepsilon$。这是一种保守几何模型，不等于完整处理了定位误差或动态风险。

## 5. 完整示例：圆盘机器人、矩形地图和圆障碍

以下代码适用于二维刚性圆盘机器人。地图是闭合矩形边界，接触边界或障碍物按无效处理。

```python
def state_valid(q, robot_radius, bounds, obstacles):
    x, y = q
    (xmin, xmax), (ymin, ymax) = bounds

    # 整个圆盘必须严格处于地图内部。
    if not (xmin + robot_radius < x < xmax - robot_radius):
        return False
    if not (ymin + robot_radius < y < ymax - robot_radius):
        return False

    for cx, cy, obstacle_radius in obstacles:
        total_radius = robot_radius + obstacle_radius
        if (x - cx) ** 2 + (y - cy) ** 2 <= total_radius ** 2:
            return False
    return True

bounds = ((0.0, 10.0), (0.0, 8.0))
obstacles = [(5.0, 4.0, 1.0)]

print(state_valid((3.0, 4.0), 0.5, bounds, obstacles))  # True
print(state_valid((4.0, 4.0), 0.5, bounds, obstacles))  # False
print(state_valid((0.2, 4.0), 0.5, bounds, obstacles))  # False
```

第三个点的中心虽然在地图范围内，半径 0.5 的身体却伸出地图，因此无效。机械臂或矩形车身需要其他几何模型，不能直接套用这个圆盘检查器。

## 6. 怎么检查整条边？方法一：离散采样

对于二维直线连接：

$$
\tau(t)=(1-t)q_a+tq_b.
$$

给定检查间距上限 $\Delta>0$，先计算：

$$
K=\max\left(1,\left\lceil\frac{\|q_b-q_a\|}{\Delta}\right\rceil\right),
$$

再检查 $t_j=j/K$，$j=0,1,\ldots,K$。

```python
from math import ceil, hypot

def motion_valid_discrete(a, b, step, valid):
    if step <= 0:
        raise ValueError("step must be positive")
    length = hypot(b[0] - a[0], b[1] - a[1])
    segments = max(1, ceil(length / step))
    for j in range(segments + 1):
        t = j / segments
        q = (a[0] + t * (b[0] - a[0]),
             a[1] + t * (b[1] - a[1]))
        if not valid(q):
            return False
    return True

valid = lambda q: state_valid(q, 0.5, bounds, obstacles)
print(motion_valid_discrete((1, 4), (9, 4), 0.1, valid))
# False：连线穿过障碍物。
```

这里的 `True` 精确含义是：**所有被抽查的配置都通过了检查**。在没有额外几何保证时，不应把它解释为整段运动绝对无碰撞。

## 7. 为什么检查间距过大可能“穿墙”？

假设一个极薄障碍位于 $x\in[0.49,0.51]$。沿 $x$ 轴从 0 到 1 移动时，如果只检查 $x=0$ 和 $x=1$，两端都安全，但中间会穿过障碍。

如果选择 $\Delta=1$，上一节的代码恰好只查端点，可能漏检；选择 $\Delta=0.5$ 时会增加 $x=0.5$ 的检查，从而发现本例碰撞。

不过，换一个更薄或位置不同的障碍，固定步长仍可能漏检。减小步长降低风险，但对任意几何不自动给出严格保证。[2]

| 间距选择 | 影响 |
| --- | --- |
| 太大 | 更快，但可能遗漏中间的碰撞 |
| 很小 | 检查调用更多，规划明显变慢 |
| 自适应间距 | 可根据几何距离与运动界调整，但实现更复杂 |

对于机械臂，关节角只变一点，远端连杆仍可能扫过很大距离。因此不能简单把“0.1 rad”当作固定的安全物理距离。

## 8. 方法二：简单模型的整段几何判定

对圆盘机器人沿直线移动、圆盘障碍物静止的模型，可以直接求障碍中心到运动线段的最短距离。

设起终点为 $a,b$，障碍中心为 $c$：

$$
v=b-a,\qquad
t^*=\operatorname{clip}_{[0,1]}
\left(\frac{(c-a)\cdot v}{v\cdot v}\right).
$$

线段最近点是 $p=a+t^*v$。如果：

$$
\|c-p\|\le R+r,
$$

就有碰撞。若 $a=b$，退化为单个点检查，不做除法。

这个模型不需要沿线取无数个点：它利用几何结构直接覆盖整段直线。对一般复杂机器人，也可以采用适合运动模型的 continuous collision detection，但算法和几何假设会更复杂。

## 9. 复杂机器人：mesh-to-mesh 如何理解？

Lecture 7 的例子使用机器人与环境的三维模型：给定 $q$，先确定各部分在世界中的姿态，再判断几何体是否相交。

对于机械臂，流程大致是：

1. 从关节值 $q$ 计算各连杆的变换，即 forward kinematics。
2. 将连杆碰撞几何放到对应位置。
3. 检查机器人与环境，以及需要检查的自碰撞对。

Mesh 常用很多三角形近似表面。直接比较所有机器人三角形和障碍物三角形可能很贵，因此通常会使用包围结构减少实际精查数量。

本质上，检查器按需回答“这个配置是否碰撞”，无需先显式求出整个高维 $\mathcal C_{\mathrm{obs}}$。

## 10. 常见加速思路

| 方法 | 为什么能省时间 | 需要注意 |
| --- | --- | --- |
| 先检查范围与简单约束 | 快速排除明显无效配置 | 不能代替几何检查 |
| Broad phase | 用包围盒等快速排除相距很远的对象 | 包围盒重叠通常只是“可能碰撞” |
| Narrow phase | 只对候选对象做精确或更细致检查 | 结果依赖实际几何算法 |
| 层次包围结构 | 一次排除大量不可能相交的几何部分 | 模型移动时要维护相应结构 |
| 提前返回 | 一旦发现碰撞就停止后续检查 | 适合只需要布尔结果的接口 |
| 缓存 | 避免同一条件下重复计算 | 地图、几何或规则改变后应失效 |

有限数值精度也需要考虑：非常接近的几何边界可能需要容差策略。容差如何选应由尺寸单位、检查器和任务要求决定。

## 11. 为什么在 PRM 中会成为瓶颈？

[[Halton Sampling]] 生成数值坐标可能很快，但每个候选配置都可能需要几何检查。[[PRM]] 建边时还要检查很多局部运动，每条运动可能调用许多次 state checker。

粗略地，如果 $A$ 次节点尝试、$M$ 条候选边、每边平均 $L$ 个配置检查，检查器调用量接近：

$$
A+ML.
$$

因此，图很小并不意味着构图便宜；大量失败连接也可能已经付出了昂贵验证成本。实际瓶颈应通过计时确认，Lecture 7 重点讨论的是复杂几何检查非常耗时的情况。

## 12. Lazy planning 怎么减少无用检查？

Lazy 思想是先生成包含未知有效性连接的候选图，随后：

1. 用 [[Graph Search]] 找一条候选路线。
2. 检查这条路线需要的节点与边。
3. 遇到碰撞，删除或标记相应无效对象。
4. 重新搜索，直到找到已验证路径或当前候选图不再有路。

这样可能避免精查大量最终不会使用的连接。具体 Lazy 方法在节点、边与检查顺序上会有不同设计。

> [!warning] 未验证不等于安全
> 候选路径不能直接执行。只有其全部所需运动通过验证，才具备当前模型与检查器意义下的有效性。

## 13. 常见误区

| 误区 | 正确理解 |
| --- | --- |
| 中心点在空白地图上就安全 | 需要考虑身体大小、朝向与边界 |
| 没有碰环境就一定 valid | 可能越界、自碰撞或违反任务约束 |
| 2 个端点安全就可以加边 | 还要检查边对应的整段运动 |
| 离散检查返回 True 就严格连续安全 | 一般只表示被检查的配置都安全 |
| 只做碰撞检查就能保证车开得过去 | 还要满足转向、速度等运动约束 |
| 检查过的边永久有效 | 依赖地图、机器人模型、运动与规则是否改变 |

## 14. 自测

> [!question]- 半径 0.4 m 的圆机器人与半径 0.6 m 的圆障碍，中心距离 1 m，算碰撞吗？
> 按本文“接触算碰撞”的约定，是。距离等于两半径之和。

> [!question]- 为什么 Broad phase 的包围盒重叠不能直接认定碰撞？
> 包围盒包含实际几何，也可能包含大量空白；需要进一步检查内部形状。

> [!question]- Lazy planning 是不是跳过所有碰撞检查？
> 不是。它调整检查时机与对象，最终采用的路径仍必须验证。

> [!summary] 复习抓手
> 检查配置要看整个身体；检查连接要看整段运动；离散分辨率决定速度与漏检风险之间的取舍。

## 参考与继续阅读

1. OMPL 官方文档：[State Validity Checking](https://ompl.kavrakilab.org/stateValidation.html)。用于 state validity 与 motion validation 的接口区别及离散分辨率问题。
2. LaValle, *Planning Algorithms*, [5.3.4 Checking a Path Segment](https://lavalle.pl/planning/node217.html)。用于离散路径检查为何可能漏检的背景。
3. 课程衔接：[[Lecture 07 - Roadmap Generation]] 第 45–63 页。二维几何算例、代码与加速方法为补充教学内容。
