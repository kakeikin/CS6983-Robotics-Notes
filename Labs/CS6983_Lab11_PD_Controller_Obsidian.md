---
title: "CS6983 Lab 11 - PD Feedback Controller"
course: CS6983 Computational Robotics
lab: 11
status: submitted
date: 2026-12-15
tags:
  - robotics
  - mushr
  - control
  - pid
  - ros
  - lab11
aliases:
  - Lab 11
  - PD Feedback Controller
  - PD Controller Lab
---

# CS6983 Lab 11 — PD Feedback Controller

> [!abstract] 本实验的核心
> Lab 10 解决「选择哪个参考状态」和「如何计算 Frenet 坐标系下的误差」；Lab 11 解决「根据误差应该如何转向」。通过实现 PD 控制器、使用 RViz 观察路径跟踪效果、调整 $K_p$ 与 $K_d$，最终完成 MuSHR 的反馈运动控制模块。
>
> 最终提交参数：$K_p=2.0$，$K_d=1.0$。Q1 单元测试 4/4 通过，Q2 性能测试 5/5 通过，Git 提交 `e814812`，远程标签 `submit-lab11` 已验证。

相关笔记：[[Frenet Frame]] · [[Lecture 10 - Control I]] · [[Lecture 11 - Control II + Farewell]] · [[PRM]] · [[Graph Search]] · [[State Estimation]]

资料依据：课程 [Lab 11 官方说明](https://sniyaz.github.io/comp-robo/lab11/)（本次上传的 5 页 PDF）、本次实验中的 starter code、单元测试与性能测试源代码、终端日志以及四组 Wave 和最终 Circle / Left Turn 的 RViz 截图。文中额外的推导、术语解释和复习题属于学习补充；实验观察与真实测量分开记录。

## 1. 实验目标与评分要求

| 部分 | 内容 | 分值 |
|---|---|---:|
| Q1 | 实现 `PIDController.get_control()`，4 项单元测试 | 40 |
| Q2 | 调整 PD 参数，5 条参考路径的性能测试 | 30 |
| Write-up | 分析 $K_p$ 的影响、调参过程与最终参数 | 15 |
| RViz | Circle、Left Turn、Wave 三张完成后的截图 | 15 |
| 合计 | | 100 |

本次实验没有实现 Integral 项，也没有重新实现 Localization 或 Motion Planning。重点是将 Lab 10 的反馈控制基础接入 PD 控制律。

## 2. 在机器人自主系统中的位置

```mermaid
flowchart TD
    A[Sense: Localization / State Estimation] --> B[Current pose: x, y, theta]
    C[Plan: PRM / Graph Search] --> D[Reference path: x, y, theta, v]
    B --> E[Lab 10: Reference state selection]
    D --> E
    E --> F[Lab 10: Frenet frame error]
    B --> F
    F --> G[Lab 11: PD controller]
    E --> G
    G --> H[Control: velocity and steering]
    H --> I[MuSHR simulator / vehicle]
    I --> A
```

- **Sense（感知与定位）**：估计当前状态，例如 Particle Filter。
- **Plan（规划）**：计算可行路径，例如 PRM、Dijkstra、LazySP。
- **Act（执行与控制）**：跟踪规划好的路径，输出运动指令。

需要区分：Planning 决定去哪、走哪条路；Control 决定下一时刻如何运动。路径规划得到的 waypoint 不会自动让真实机器人沿路径运动，因为车辆有运动约束、初始误差以及扰动。

### 2.1 Open-loop vs Closed-loop

| 类型 | 特点 | 示例 |
|---|---|---|
| Open-loop control（开环） | 不根据实际输出持续修正 | 给小车固定速度和转角 |
| Closed-loop / feedback control（闭环） | 持续测量状态、计算误差、调整控制 | 本实验的 PD controller |

闭环不是只算一次转向角，而是反复进行 `pose → error → control → new pose`。这正是反馈控制的意义。

## 3. Lab 10 知识回顾：Reference State 与 Frenet Frame

### 3.1 状态和控制量

```python
pose = [x, y, theta]
reference_xytv = [x_ref, y_ref, theta_ref, v_ref]
error = [e_at, e_ct]
control = [v, delta]
```

| 变量 | 含义 | 常见单位 |
|---|---|---|
| $x,y$ | 当前车辆位置 | m |
| $\theta$ | 当前航向角 | rad |
| $x_{ref},y_{ref}$ | 参考位置 | m |
| $\theta_{ref}$ | 参考路径航向角 | rad |
| $v_{ref}$ | 参考速度 | m/s |
| $e_{at}$ | Along-track error，沿参考方向的位置误差 | m |
| $e_{ct}$ | Cross-track error，横向位置误差 | m |
| $\delta$ | Steering angle，转向角 | rad |

注意：`theta` 是小车自身朝向，`delta` 是控制器给出的转向角；二者不是同一个量。`reference_xytv` 是单个参考状态，不是整条路径。

### 3.2 Reference State Selection（参考状态选择）

Lab 10 中 `BaseController.get_reference_index()` 从离当前车辆最近的 waypoint 开始，向路径后方寻找距离超过 `distance_lookahead` 的第一个 waypoint；若没有则返回路径最后一个点。本次 merge 中保留的实现是：

```python
distances = np.linalg.norm(path_xytv[:, :2] - pose[:2], axis=1)
closest_index = np.argmin(distances)

for i in range(closest_index + 1, len(path_xytv)):
    if distances[i] > distance_lookahead:
        return i
return len(path_xytv) - 1
```

- `path_xytv[:, :2]` 取所有 waypoint 的位置列。
- `axis=1` 分别计算每个 waypoint 到当前车辆的欧氏距离。
- `np.argmin()` 返回最小距离对应的索引，而不是距离值。
- Lookahead 表示此处按车辆到 waypoint 的欧氏距离选参考点，并非沿曲线累计的弧长。
- 参考点会随车辆运动更新。Lookahead 也可能影响跟踪偏差与控制平滑程度，但本 Lab 的调参变量只有 PID 配置中的 `kp`、`kd`。

### 3.3 为什么 Frenet Frame 要用 reference pose？

Global frame 下的 $\Delta x,\Delta y$ 是地图坐标轴上的差值，不能直接告诉车辆是在参考路径左侧还是右侧。以 reference pose 为原点、reference heading 为局部 x 轴，可以把位置误差分解为沿路径方向和垂直路径方向。

```text
                y'（左侧，e_ct > 0）
                ↑
                │       P (actual pose)
                │       ●
                │       │ e_ct
                │       │
Reference pose  ●───────┼──────────→ x' (reference heading)
                └ e_at ─┘
```

首先平移：

$$
\Delta x=x-x_{ref},\qquad \Delta y=y-y_{ref}
$$

然后将 global displacement 旋转 $-\theta_{ref}$：

$$
\begin{bmatrix}e_{at}\\e_{ct}\end{bmatrix}
=
\begin{bmatrix}
\cos\theta_{ref} & \sin\theta_{ref}\\
-\sin\theta_{ref} & \cos\theta_{ref}
\end{bmatrix}
\begin{bmatrix}\Delta x\\\Delta y\end{bmatrix}
$$

即：

$$
e_{at}=\Delta x\cos\theta_{ref}+\Delta y\sin\theta_{ref}
$$

$$
e_{ct}=-\Delta x\sin\theta_{ref}+\Delta y\cos\theta_{ref}
$$

Lab 10 的实现：

```python
def compute_position_in_frame(p, frame):
    dx = p[0] - frame[0]
    dy = p[1] - frame[1]
    theta = frame[2]
    e_x = dx * np.cos(theta) + dy * np.sin(theta)
    e_y = -dx * np.sin(theta) + dy * np.cos(theta)
    return np.array([e_x, e_y])
```

注意旋转角使用 `frame[2]`，即参考坐标系的航向，不是当前车的航向。这里是以参考状态为原点的局部切向坐标转换，不是完整的全局曲线 Frenet 参数化。

> [!important] 符号约定
> 相对于参考航向，车辆在左侧时 $e_{ct}>0$，右侧时 $e_{ct}<0$。在通常的 ROS / Ackermann 转向约定下，正转向角向左，负转向角向右。因此比例修正项需要负号。

### 3.4 手算示例（对应 test_get_error）

给定 `pose = [2, 2, π/2]`，`reference_xytv = [1, 1, π, 0.5]`。

$$
\Delta x=1,\quad \Delta y=1,\quad \theta_{ref}=\pi
$$

$$
e_{at}=1\cdot(-1)+1\cdot0=-1
$$

$$
e_{ct}=-1\cdot0+1\cdot(-1)=-1
$$

因此 `get_error()` 应返回 `[-1, -1]`（浮点误差范围内）。即使 global 坐标差都是正值，reference heading 为 $\pi$ 时局部坐标也可能为负。

## 4. PID Controller 原理

PID = Proportional（比例） + Integral（积分） + Derivative（微分）。课程使用的负反馈形式为：

$$
u(t)=-\left(K_p e(t)+K_i\int_0^t e(\tau)d\tau+K_d\frac{de(t)}{dt}\right)
$$

| 项 | 对什么进行响应 | 主要作用 | 过强时可能的问题 |
|---|---|---|---|
| P | 当前误差 | 提高纠偏力度 | 过冲、振荡 |
| I | 累积误差 | 减少持续的稳态误差 | Integral windup、超调 |
| D | 误差变化速度 | 提供阻尼，抑制过度修正 | 噪声敏感、响应迟缓 |

积分项是补充知识，本实验明确不实现它：$K_i=0$。因此名称虽然是 `PIDController`，实际执行的是 **PD controller**。

## 5. PD Controller：本实验的核心公式

### 5.1 选择横向误差作为控制目标

本实验指定 $e(t)=e_{ct}(t)$，输出为车辆转向角 $\delta$：

$$
\delta=-K_pe_{ct}-K_d\dot e_{ct}
$$

速度不由这个 PD 控制律计算，而是直接复制参考速度：

$$
v=v_{ref}
$$

`error[0]` 虽然是有效的 along-track error，但不是本实验 PD 转向律使用的误差。控制器返回 `[v, delta]`，而不是新位置、新航向或整个 trajectory。

### 5.2 P 项（Proportional Term）

$$
\delta_P=-K_p e_{ct}
$$

- 如果 $e_{ct}>0$（在参考方向左侧），P 项为负，给出向右的修正。
- 如果 $e_{ct}<0$（在参考方向右侧），P 项为正，给出向左的修正。
- 如果 $e_{ct}=0$，P 项为零。

这些符号是 **P 项单独作用** 时的方向；最终转向还要叠加 D 项。

### 5.3 D 项（Derivative Term）：为什么是 $v\sin(\theta-\theta_{ref})$？

定义 heading error：

$$
\Delta\theta=\theta-\theta_{ref}
$$

在简化车辆运动模型中，global frame 下的速度向量：

$$
\dot x=v\cos\theta,\qquad \dot y=v\sin\theta
$$

参考路径的法向单位向量：

$$
\mathbf n=(-\sin\theta_{ref},\cos\theta_{ref})
$$

将速度向量投影到参考路径法向：

$$
\begin{aligned}
\dot e_{ct}&\approx \mathbf n\cdot\begin{bmatrix}\dot x\\\dot y\end{bmatrix}\\
&=-v\cos\theta\sin\theta_{ref}+v\sin\theta\cos\theta_{ref}\\
&=v\sin(\theta-\theta_{ref})
\end{aligned}
$$

```text
           y' (cross-track direction)
           ↑
           │        ↗ v
           │      / │
           │    /   │ v sin(Δtheta)
           │  / Δθ  │
           ●────────┴────────→ x' (reference direction)
              v cos(Δtheta)
```

- $v\cos\Delta\theta$：沿参考方向的速度分量。
- $v\sin\Delta\theta$：横向速度分量。
- 当朝向误差为零时，横向速度为零，即使横向位置误差不为零。

> [!note] 公式适用条件（学习补充）
> 课程要求直接使用 $\dot e_{ct}=v\sin(\theta-\theta_{ref})$，其中 $v$ 取参考速度。在固定局部参考方向、或以曲线正交投影点定义的常见横向误差模型中，这个投影有相应的严格依据。如果参考点和参考航向本身任意随时间变化，完整地对局部坐标变换求导还可能出现参考运动与参考坐标轴旋转产生的项。不要为本 Lab 擅自添加这些项，也不要把课程简化公式泛化为任意移动坐标系的完整导数。

### 5.4 为什么不使用数值差分？

另一种常见估计方法是：

$$
\dot e(t)\approx\frac{e(t)-e(t-\Delta t)}{\Delta t}
$$

它需要存储历史误差、处理时间步长和初始值，且对采样噪声敏感。本次课程已给出解析形式，可以直接利用速度与航向角差计算，不需要缓存 `previous_error` 或手动设置 `dt`。

### 5.5 最终控制公式（必须记住）

$$
\boxed{\delta=-K_p e_{ct}-K_d v_{ref}\sin(\theta-\theta_{ref})}
$$

$$
\boxed{u=[v_{ref},\delta]}
$$

P 决定对「已经偏离多少」的反应，D 决定对「正在如何偏离」的反应。D 项可以在车辆已经朝路径返回时抵消部分过强的 P 项，减少过冲。

### 5.6 特殊情况

| 情况 | P 项 | D 项 | 直觉 |
|---|---|---|---|
| $e_{ct}=0,\Delta\theta=0$ | 0 | 0 | 位置与朝向都正确时，此控制律给出零转角 |
| $e_{ct}>0,\Delta\theta=0$ | 负 | 0 | 平行于路径但在左侧，需要向右纠偏 |
| $e_{ct}=0,\Delta\theta>0$（小角度） | 0 | 负 | 虽然在路径上，但朝向将导致向左偏离 |
| $e_{ct}>0,\Delta\theta<0$（小角度） | 负 | 正 | 已经朝路径返回，D 项可减少过度纠偏 |

在有曲率的路径上，维持理想轨迹通常需要非零转向；本实验没有单独的曲率 feedforward 项，因此不能从零误差公式推断曲线上始终零误差。

## 6. Q1：代码实现

目录：`~/mushr_ws/src/mushr478/control`。

文件：`src/control/pid.py`。

Starter code 已提供 `__init__()` 和 `get_error()`，仅需替换 `get_control()` 的 `NotImplementedError` 占位符。

```python
from __future__ import division
import numpy as np

from control.controller import BaseController
from control.controller import compute_position_in_frame


class PIDController(BaseController):
    def __init__(self, **kwargs):
        self.kp = kwargs.pop("kp")
        self.kd = kwargs.pop("kd")
        super(PIDController, self).__init__(**kwargs)

    def get_error(self, pose, reference_xytv):
        return compute_position_in_frame(pose, reference_xytv[:3])

    def get_control(self, pose, reference_xytv, error):
        # BEGIN Lab 11, Q1
        v = reference_xytv[3]
        e_ct = error[1]

        theta = pose[2]
        theta_ref = reference_xytv[2]
        e_ct_dot = v * np.sin(theta - theta_ref)

        delta = -(self.kp * e_ct + self.kd * e_ct_dot)
        return np.array([v, delta])
        # END Lab 11, Q1
```

以上为保留关键逻辑、精简 docstring 的学习版代码。仓库中的完整文件仍以实际提交为准。

### 6.1 Python 细节

- `**kwargs` 将配置作为字典传入；`pop()` 取出 PD 自己使用的参数，剩余参数交给父类。
- `self.kp`、`self.kd` 是实例属性，来源于传入的配置。
- `reference_xytv[:3]` 取前三项 `[x_ref, y_ref, theta_ref]`，不包含速度。
- `np.sin()` 接受弧度（radians），不要把角度值直接当弧度传入。
- `np.array([v, delta])` 的 shape 是 `(2,)`，不能返回 `(2,1)` 或普通 list 来替代作业指定的 NumPy array。
- 每次计算只使用当前状态、参考状态和误差，时间与额外空间复杂度均为 $O(1)$（不包括 reference selection）。
- 不要在这里擅自添加 `np.clip()` 转角限制：例如单元测试期望输出转角 5，测试的是未经额外裁剪的控制律，而不是物理执行器限制。

## 7. Q1：单元测试与手算

```bash
source ~/mushr_ws/devel/setup.bash
roscd control
python3 test/pid.py
# 等价：python3 $(rospack find control)/test/pid.py
```

本次实际结果：`RESULT: SUCCESS`，`TESTS: 4`，`ERRORS: 0`，`FAILURES: 0`。

测试中的固定状态为：

```python
pose = np.array([2, 2, np.pi / 2])
reference_xytv = np.array([1, 1, np.pi, 0.5])
```

因此：$v=0.5$，$\Delta\theta=-\pi/2$，$\dot e_{ct}=0.5\sin(-\pi/2)=-0.5$。

| 测试 | Kp | Kd | 输入 error | 预期输出或误差 |
|---|---:|---:|---|---|
| `test_get_error` | 默认 | 默认 | 由 pose 计算 | `[-1, -1]` |
| `test_get_control_p` | 10 | 0 | `[0.3, 0.4]` | `[0.5, -4]` |
| `test_get_control_p`（同一测试第二个 case） | 10 | 0 | `[0.3, -0.4]` | `[0.5, 4]` |
| `test_get_control_d` | 0 | 10 | `[0.3, 0.4]` | steering = `5` |
| `test_get_control_pd` | 1 | 1 | `[0.3, 0.4]` | `[0.5, 0.1]` |

PD 组合测试计算：

$$
\delta=-\left(1\cdot0.4+1\cdot(-0.5)\right)=0.1
$$

注意表中是四个 unittest 方法，P 测试包含两个 case，不是五个测试。控制律测试显式传入 `error`，不能用 `pose` 重新计算来替代这一输入。

## 8. Q2：Gain Tuning（参数调整）

### 8.1 Kp 与 Kd 的作用和权衡

| 参数情况 | 常见现象 | 原因 |
|---|---|---|
| Kp 太小 | 修正慢、横向偏差较大 | P 项纠偏力度弱 |
| Kp 增大 | 响应更快，可能改善跟踪 | 相同误差下修正更强 |
| Kp 太大且阻尼不足 | Overshoot、Oscillation | 过度修正，越过目标 |
| Kd 适当增大 | 减少过冲与振荡 | 对误差变化率施加负反馈 |
| Kd 过大 | 可能响应过慢或对噪声敏感 | 微分反馈太强 |

- **Overshoot（过冲）**：修正后越过目标或参考轨迹。
- **Oscillation（振荡）**：在目标两侧反复摆动，不等于每一次过冲。
- **Damping（阻尼）**：抑制过度变化，帮助系统趋向稳定。
- **Tracking error（跟踪误差）**：实际轨迹与参考轨迹的偏差。
- **Steady-state error（稳态误差）**：长期运动后仍保留的误差；曲线路径上的持续偏差不一定说明振荡。

这些是一般控制理论中的趋势，不是保证。具体效果还取决于速度、车辆模型、lookahead、路径曲率、执行器限制和延迟。

### 8.2 控制变量法

先固定 `kd=0.5`，依次对比 `kp=0.5 / 0.1 / 2.0`；再固定 `kp=2.0`，把 `kd` 增大到 `1.0`。每次使用 Wave 路径，并按实验流程重置小车、重启 controller 以读取新参数。

本次实际实验记录：

| 实验 | Kp | Kd | Wave 的 RViz 定性观察 | 自动性能测试 |
|---|---:|---:|---|---|
| Baseline | 0.5 | 0.5 | 整体较稳定；首个波峰实际轨迹低于参考轨迹 | 5/5 PASS |
| Low Kp | 0.1 | 0.5 | 初始偏差较大，两个波谷红色轨迹明显低于绿色轨迹，后段仍有较大偏差 | 未运行 |
| High Kp | 2.0 | 0.5 | 首个波峰明显过冲，随后快速修正；后半段贴合较好 | 未运行 |
| Increased Kd | 2.0 | 1.0 | 首个波峰过冲减小，初段转向更平滑；后半段仍有一定偏差 | 5/5 PASS |

实验截图颜色：绿色为 reference path，红色为 actual path；蓝色箭头表示车辆朝向。上表是根据上传的截图做的定性比较，不是从轨迹数据计算出的 RMSE、最大横向误差或整体 Fréchet Distance。截图本身也不能独立证明参数加载；参数对应关系来自本次操作记录（Baseline 和 Low Kp 有显式启动日志）。

### 8.3 最终参数选择

文件 `control/config/parameters.yaml`：

```yaml
pid:
  kp: 2.0
  kd: 1.0
```

其他 `pp`、`mpc` 参数保持原样。

选择理由：较大的 Kp 提供较强的纠偏能力，将 Kd 从 0.5 提高到 1.0 后，RViz 上初始过冲明显改善；最终五条路径全部通过课程的性能测试。默认参数同样通过了所有自动测试，因此不能宣称最终参数是唯一可行解，也没有证据证明它具有最小全程误差。选择的是一个兼顾响应与初始过冲的、经过测试的方案。

## 9. 性能测试（ROS Integration Test）

### 9.1 命令与区别

先停止手动启动的 simulator、controller 和 RViz，避免与 `rostest` 重复启动节点。

```bash
rostest control controller_performance.test type:=pid
```

可选：带可视化运行（不是本次通过测试使用的命令）：

```bash
rostest control controller_performance.test type:=pid rviz:=true
```

`controller_performance.test` 是 ROS launch 配置：自动启动 simulator（`fake_localization=true`、`teleop=false`），加载 controller 与 localization 参数，并运行 `controller_performance.py`。

| 单元测试 | 性能测试 |
|---|---|
| 检查公式、输出形状、符号和数值 | 检查闭环路径跟踪与 ROS 组件配合 |
| 直接调用 Python 方法 | 启动模拟器、控制器、ROS 服务和 TF |
| 人工构造输入 | 实际模拟车辆运动 |

### 9.2 五条路径及测试阈值

| 路径（test name） | `path_sender` 参数 | 课程 Fréchet 阈值 | 最终结果 |
|---|---|---:|---|
| line | `line` | 0.12 | PASS |
| left_turn | `left-turn` | 0.12 | PASS |
| right_turn | `right-turn` | 0.12 | PASS |
| circle | `circle` | 0.12 | PASS |
| wave | `wave` | 1.10 | PASS |

`saw` 也是课程提供的可视化路径，但不是 Q2 的五项评分测试之一。课程说明指出它较难跟踪。

### 9.3 测试执行逻辑（来自实际提供的源代码）

1. 根据 YAML 参数初始化 controller，并将测试用 `min_speed` 设为 `0.0`。
2. 等待 `/mushr_sim/reposition` 服务，将车辆置于 `(0,0,0)`。
3. 启动 `ControlROS` 并等待 `ready_event`。
4. 调用 `follow_path_with_speed(path, 2.0)`。
5. 在最多 30 秒的轨迹采集循环内等待 controller 的 `looped_event`（单次 timeout 1 秒），记录 `car_trace`。
6. 调用 `wait_for_finish(timeout=20.0)`。
7. 计算课程代码中的 Fréchet Distance，检查 `errored` 为 False 且距离严格小于阈值。
8. 关闭 controller，再进行下一项测试。

本次两次运行（默认及最终参数）均返回：

```text
[control.rosunit-controller/test_pid_circle_performance][passed]
[control.rosunit-controller/test_pid_left_turn_performance][passed]
[control.rosunit-controller/test_pid_line_performance][passed]
[control.rosunit-controller/test_pid_right_turn_performance][passed]
[control.rosunit-controller/test_pid_wave_performance][passed]

SUMMARY
 * RESULT: SUCCESS
 * TESTS: 5
 * ERRORS: 0
 * FAILURES: 0
```

### 9.4 Fréchet Distance 是什么？（学习补充）

Fréchet Distance 衡量两条曲线的形状差异，同时考虑沿曲线前进的顺序。经典理解：一个人沿一条曲线走，狗沿另一条曲线走，两者都不能沿各自曲线倒退，可以调整速度，求整个过程所需要的最短最大牵引绳长度。

离散 Fréchet Distance 对两个点序列寻找保持顺序的匹配，最小化匹配过程中最大的点间距离。它不是逐点平均距离，也不是简单的最短点到路径距离。

> [!warning] 本次性能测试代码的实际限制
> 课程源代码写的是 `frechet_distance = frdist(path[:2], car_trace[:2])`。对常见的二维 NumPy 行式点序列而言，`[:2]` 是取前两行，而不是所有点的前两列。如果意图是比较完整轨迹的 xy 坐标，通常应检查数组形状并考虑 `[:, :2]`；但此处没有擅自修改老师提供的测试代码。
>
> 另外，代码获取了 `finished, errored`，但断言直接检查的是 `errored`，没有单独断言 `finished`。因此本笔记将 PASS 严格表述为「通过老师当前实现的测试」，不把阈值当作实测全程最大横向误差，也不从 PASS 推导完整轨迹的精确误差。手动 Wave 的日志另有 `finished: True, error: False`。

## 10. ROS 与 RViz 实操流程

### 10.1 四个终端

每个新终端都需要在尚未加载 ROS 工作区环境时执行：

```bash
source ~/mushr_ws/devel/setup.bash
```

Terminal 1：Simulator（模拟小车）

```bash
roslaunch cse478 teleop.launch teleop:=false
```

Terminal 2：Controller（PD 控制节点）

```bash
roslaunch control controller.launch type:=pid
```

Terminal 3：RViz（可视化）

```bash
rosrun rviz rviz -d $(rospack find control)/config/control.rviz
```

Terminal 4：Path Sender（发送路径并查看结果）

```bash
roscd control
rosrun control path_sender wave
```

路径执行成功时，手动运行曾输出：

```text
Sending path and waiting for execution to finish
finished: True
error: False
```

### 10.2 修改参数为什么要重启 Controller？

本实验 controller 启动时加载 YAML 参数并初始化实例中的 `self.kp` 与 `self.kd`。保存 YAML 文件不代表正在运行的 Python 对象自动更新参数。

每次修改：

```bash
roscd control
code config/parameters.yaml
```

保存文件后，在 Terminal 2 按 `Ctrl+C`，再运行 `roslaunch control controller.launch type:=pid`。

确认启动日志中 `/car/controller/pid/kp`、`/car/controller/pid/kd` 的值，或查询：

```bash
rosparam get /car/controller/pid
```

然后在 Terminal 4 重置初始状态、发送路径：

```bash
rosservice call /mushr_sim/reposition "car" 0 0 0
rosrun control path_sender wave
```

不需要为了修改 gain 而重新启动 simulator 或 RViz；如果前一条路径未结束或残留轨迹影响观察，应先确认控制器处于合适状态并清除旧可视化，再开始新的对比。

### 10.3 RViz 显示不全如何处理？

本次 Wave 第一次显示时右侧轨迹被截断，实际只是视角问题，不是控制失败。

- 滚轮缩小画面；移动视角中心，使路径的起点、终点与小车都在窗口内。
- 若使用 TopDownOrtho，也可通过 `Panels → Views` 调整 Scale、X、Y。
- 参数对比应尽可能使用相同视角、相同路径和相同初始状态。
- 视角变更不必保存到课程的 `control.rviz` 文件中。

## 11. 本次遇到的环境问题与解决办法

### 11.1 Git merge conflict（保留 Lab 10 的已完成实现）

```bash
cd ~/mushr_ws/src/mushr478
git status
git pull skeleton main
```

本次在 `control/src/control/controller.py` 出现两处冲突：

- `compute_position_in_frame()`：本地有已实现的坐标转换，incoming 是重新标记为 Lab 10 Q2 的占位符。
- `get_reference_index()`：本地有已实现的 waypoint 选择，incoming 是重新标记为 Lab 10 Q1 的占位符。

使用 `git --no-pager diff -- control/src/control/controller.py` 检查完整冲突，在 VS Code 中对这两处选择保留 Current Change。不能看到所有冲突就一律选 Current，其他项目应按冲突内容具体判断。

```bash
grep -nE '^(<<<<<<<|=======|>>>>>>>)' control/src/control/controller.py
python3 -m py_compile control/src/control/controller.py
git add control/src/control/controller.py
git status
git commit -m "Merge Lab 11 skeleton updates"
cd ~/mushr_ws
catkin build
source ~/mushr_ws/devel/setup.bash
```

本次 `catkin build` 曾在 merge 未解决时就成功。这不等于 Python 文件无语法错误：catkin 的构建成功不能替代运行单元测试。

### 11.2 ROS warning 与 shutdown exception

本次两次性能测试均出现 URDF/KDL root link inertia warning，以及测试结束附近的 `publish() to a closed topic` 异常。后者的堆栈来自 simulator / fake VESC / throttle interpolator，可能是 ROS shutdown 时的回调竞争。

由于最终 summary 明确为 5/5 PASS、0 errors、0 failures，没有为这些日志修改 URDF 或依赖代码。若以后出现相同日志但测试失败，应重新排查，不能一概忽略所有 ROS ERROR。

### 11.3 无需安装额外软件的截图方式

本次 Ubuntu 的 `gnome-screenshot` 未安装，apt / dpkg 又存在 kernel headers 依赖冲突。旧 Pillow 的 `ImageGrab` 不支持 Linux，`xwd` 可以保存 XWD，但旧 Pillow 无法读取该格式。最后验证 **PyQt5** 已存在，可直接保存 PNG：

```bash
mkdir -p ~/lab11_experiments
sleep 5; python3 -c "from PyQt5.QtWidgets import QApplication; app = QApplication([]); print(app.primaryScreen().grabWindow(0).save('/home/robot/lab11_experiments/wave_kp05_kd05.png'))"
```

执行后切回 RViz，确保窗口显示完整路径。返回 `True` 表示保存成功，随后用 `ls -lh`、`xdg-open` 或 VS Code 检查图片。此方式截图的是整个主屏幕，切换窗口很重要。

本次不再为了截图更新系统内核或强行修复 apt 依赖；系统包问题与 Lab 代码分开处理。需要日后修复时可先模拟 `sudo apt --fix-broken install --simulate`，检查将发生的变更。

## 12. 最终截图、报告与 Git 提交

### 12.1 作业目录

```text
control/
├── config/
│   └── parameters.yaml
├── src/control/
│   └── pid.py
└── writeup/
    ├── lab10.md        # 原有文件
    ├── lab11.md        # 本次报告
    ├── pid_circle.png
    ├── pid_left.png
    └── pid_wave.png
```

课程要求在每条路径完成后保存 RViz 截图。本次三张正式截图均已在上述目录创建并提交。Circle 的轨迹大体贴合参考圆，略偏向内侧；Left Turn 的直线部分接近重合，转弯部分有小偏差；Wave 的首个波峰过冲比 High Kp、Low Kd 组合小。上述是视觉判断。

如需在 Obsidian 中同时展示图片，可将 VM 仓库 `control/writeup/` 中的三张原始 PNG 复制到 vault 的附件目录，并按实际路径添加图片嵌入，例如 `![[pid_wave.png]]`。本学习笔记是独立 Markdown 文件，不捆绑图片，避免将聊天界面截图冒充原始实验文件。

### 12.2 Write-up 必答问题

1. **Effect of Kp**：固定 Kd，对比低、中、高 Kp；说明纠偏能力与过冲的权衡。
2. **Tuning Process & Final Gains**：从默认参数开始，控制变量，观察 RViz，最后验证 `kp=2.0, kd=1.0` 五项性能测试通过。需要填写学生姓名及 Northeastern 邮箱，附三张截图。

### 12.3 提交流程（已完成，仅作记录）

```bash
cd ~/mushr_ws/src/mushr478
git add control/config/parameters.yaml \
        control/src/control/pid.py \
        control/writeup/lab11.md \
        control/writeup/pid_circle.png \
        control/writeup/pid_left.png \
        control/writeup/pid_wave.png
git diff --cached --stat
git status
git commit -m "Complete Lab 11 PD controller implementation and gain tuning"
git tag submit-lab11
git push origin main submit-lab11
git log -1 --oneline
git ls-remote --tags origin refs/tags/submit-lab11
```

本次实际最终记录：

```text
Commit: e814812
Branch: main (up to date with origin/main)
6 files changed, 88 insertions(+), 4 deletions(-)
Remote tag:
e81481270e28d2240dbf1700ada3ebedcdd81b96    refs/tags/submit-lab11
```

`__pycache__/` 为 Python 自动生成缓存，本次未被提交。不需要为它再次创建提交。所有要求的文件均已推送；实际课程分数以教师评分为准。

## 13. 期末考试复习题（自测）

> [!question]- 1. PID 和 PD 的区别是什么？为什么本 Lab 叫 PIDController？
> PID 有 P、I、D 三项，PD 令 $K_i=0$，只保留 P、D。类名沿用 PIDController，但本次控制律没有积分项。

> [!question]- 2. Cross-track error 与 along-track error 有什么不同？
> Cross-track 是垂直参考航向的误差，along-track 是沿参考航向的误差。Lab 11 的转向 P 项只使用 `error[1]`，即 cross-track error。

> [!question]- 3. 为什么 global frame 的 Δy 不能直接作为横向误差？
> 路径方向不一定与全局 x 轴一致。必须以 reference heading 为局部 x 轴，旋转位移后才能获得横向分量。仅当参考轴恰好与 global frame 对齐时，两者才在此符号约定下相等。

> [!question]- 4. 为什么使用 reference heading 而不是车辆 heading 计算 Frenet error？
> 因为误差要表示车辆相对于参考路径的位置，不是相对于车辆自己车身的位置。参考坐标系由参考状态确定。

> [!question]- 5. 推导横向误差变化率。
> 将 global velocity $(v\cos\theta,v\sin\theta)$ 投影至法向 $(-\sin\theta_{ref},\cos\theta_{ref})$，通过正弦差角公式得到课程模型中的 $v\sin(\theta-\theta_{ref})$。

> [!question]- 6. 为什么 PD 控制律有负号？
> 误差定义为 actual 相对于 reference 的偏差。正的横向误差表示车辆位于参考方向左侧，P 项必须向右修正，即给出负转向角。D 项也采用负反馈。

> [!question]- 7. 如果 e_ct=0，但是 θ≠θ_ref，转向是否一定为零？
> 不一定。P 项为零，但 D 项通常不为零，车辆可以提前纠正航向偏差。例如朝向误差 $\pi/6$、速度 1、Kd=2 时，D 项为 -1。

> [!question]- 8. 如果 e_ct≠0，但是 θ=θ_ref 呢？
> D 项为零，但 P 项仍然提供转向修正。车辆可以与参考路径平行却存在位置偏差。

> [!question]- 9. 手算：Kp=2, Kd=1, e_ct=0.2, v=1, Δθ=-π/6。
> $\dot e_{ct}=-0.5$，$\delta=-(2\times0.2-0.5)=0.1$，输出 `[1, 0.1]`。负的误差变化率抵消了一部分 P 修正。

> [!question]- 10. Kp 增大是不是一定更准确？
> 不是。增大 Kp 可提高纠偏力度，但阻尼不足时可能产生过冲、振荡。本实验 Kp=2、Kd=0.5 的第一波峰过冲就是例子。

> [!question]- 11. 为什么增加 Kd 有时可以减少过冲？
> 当车辆正在返回目标时，误差变化率的符号可与当前误差相反，D 项抵消部分 P 项，从而避免过度修正。Kd 过大也可能带来不利影响。

> [!question]- 12. 是否需要自己计算 dt、previous_error 或 Integral error？
> 本 Lab 不需要。使用老师提供的解析形式计算 D 项，Ki=0，不保存积分误差。

> [!question]- 13. 修改 YAML 后为何一定要重启 Controller？
> 运行中的实例已将启动参数加载至 `self.kp`、`self.kd`，修改磁盘文件并不会自动修改对象。重启节点让其重新加载配置。

> [!question]- 14. 为什么 Q1 全部通过不代表 Q2 也能通过？
> Q1 只验证局部计算正确；Q2 涉及闭环动态、路径选择、速度、转向、模拟器等。公式正确但增益不合适仍可能导致跟踪失败。

> [!question]- 15. PD 能保证任意曲线路径零误差吗？
> 不能。路径曲率、参考点选择、速度、运动约束等都会影响跟踪。这个控制律没有积分或独立曲率前馈，也没有任意轨迹稳定性证明。

> [!question]- 16. Fréchet Distance 与 RMSE 有何区别？
> Fréchet Distance 考虑路径的顺序匹配及最大匹配距离；RMSE 衡量指定误差样本平方的平均再开根号。两者不能混用。本次没有完整轨迹的定量误差统计。

## 14. 最重要的公式速查（考试前）

| 知识点 | 公式 |
|---|---|
| Global displacement | $\Delta x=x-x_{ref},\ \Delta y=y-y_{ref}$ |
| Along-track error | $e_{at}=\Delta x\cos\theta_{ref}+\Delta y\sin\theta_{ref}$ |
| Cross-track error | $e_{ct}=-\Delta x\sin\theta_{ref}+\Delta y\cos\theta_{ref}$ |
| Heading error | $\Delta\theta=\theta-\theta_{ref}$ |
| Cross-track derivative | $\dot e_{ct}=v\sin\Delta\theta$ |
| P term | $\delta_P=-K_pe_{ct}$ |
| D term | $\delta_D=-K_d\dot e_{ct}$ |
| PD steering | $\delta=-K_pe_{ct}-K_d v_{ref}\sin(\theta-\theta_{ref})$ |
| Control output | $[v_{ref},\delta]$ |

> [!tip] 最短代码记忆版
> ```python
> v = reference_xytv[3]
> e = error[1]
> e_dot = v * np.sin(pose[2] - reference_xytv[2])
> return np.array([v, -self.kp * e - self.kd * e_dot])
> ```
> 如果能够独立解释每行代码、每个变量的符号，以及为什么增加 Kp 和 Kd 会改变路径跟踪表现，就掌握了本实验最重要的内容。

## 15. 学习完成清单

- [ ] 能区分 planning 和 feedback control
- [ ] 能手算 global frame 到 reference frame 的坐标变换
- [ ] 能解释 along-track 与 cross-track error
- [ ] 能推导 $v\sin(\theta-\theta_{ref})$ 的几何含义
- [ ] 能独立写出 `get_control()`（正确 shape 和负号）
- [ ] 能手算 P-only、D-only、PD 三种输出
- [ ] 能解释 Kp/Kd 的作用、overshoot、oscillation 和 damping
- [ ] 能区分定性 RViz 观察与定量性能指标
- [ ] 能说明 ROS simulator、controller、RViz、path_sender 的关系
- [ ] 能解释为什么每次改 gain 需要重启 controller

---

**一句话总结：** Lab 11 将 Lab 10 的参考点选择及 Frenet-frame error 转化为闭环 steering command，借助比例纠偏和微分阻尼实现路径跟踪，并使用可视化及性能测试验证控制器。
