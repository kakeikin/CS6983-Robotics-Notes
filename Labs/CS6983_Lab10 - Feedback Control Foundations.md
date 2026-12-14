---
title: "Lab 10 - Feedback Control Foundations"
course: CS 6983 - Computational Robotics
lab: 10
status: submitted
tags:
  - robotics
  - mushr
  - feedback-control
  - frenet-frame
  - numpy
aliases:
  - Lab 10
  - Reference State Selection and Frenet Frame Error
---

# Lab 10 - Feedback Control Foundations

> [!abstract] 核心内容
> Lab 10 从 Motion Planning 转向 Feedback Control，完成路径跟踪控制器的两个基础模块：
> 1. **Reference State Selection**：选择机器人接下来应该跟踪的参考路径点。
> 2. **Frenet Frame Error Computation**：将机器人的全局位置转换到参考状态的局部坐标系，得到纵向误差与横向误差。
>
> 本 Lab 不实现 PD 控制律；该部分属于 Lab 11。

## 1. Lab 10 在 Robotics Stack 中的位置

```mermaid
flowchart TD
    A[Motion Planning - Labs 7 to 9] --> B[Reference Path]
    B --> C[Reference State Selection - Lab 10 Q1]
    L[Localization / Current Pose] --> C
    C --> D[Frenet Frame Error - Lab 10 Q2]
    L --> D
    D --> E[PD Control Law - Lab 11]
    E --> F[Velocity and Steering Angle]
    F --> G[Robot]
    G --> L
```

| 模块 | 解决的问题 | 对应内容 |
|---|---|---|
| Motion Planning | 从起点到终点应该走哪条路径？ | [[Halton Sampling]]、[[PRM]]、[[Dijkstra]]、[[LazySP]] |
| Localization | 机器人当前在哪里、朝向哪里？ | [[State Estimation]]、[[Particle Filter]] |
| Reference State Selection | 当前应该跟踪路径上的哪个点？ | Lab 10 Q1 |
| Error Computation | 机器人相对于目标点偏离了多少？ | Lab 10 Q2、[[Frenet Frame]] |
| Feedback Control | 应该如何转向以减少误差？ | Lab 11、PD Controller |

运动规划提供理想路径，但实际机器人可能受到定位噪声、运动模型误差和外界扰动的影响，不能仅靠规划结果就保证准确行驶。因此需要反馈控制，根据实际状态不断重新计算控制指令。

## 2. Feedback Control（反馈控制）

### 2.1 Open-loop 与 Closed-loop

| | Open-loop control | Closed-loop / Feedback control |
|---|---|---|
| 是否使用当前状态反馈 | 否 | 是 |
| 能否根据偏差纠正动作 | 不能直接纠正 | 可以 |
| 典型过程 | 按预定指令执行 | 测量状态 → 计算误差 → 调整控制 → 再测量 |

在 MuSHR 的控制循环中：

1. 通过定位系统获得当前 `pose`。
2. 根据 reference path 和 lookahead distance 选出参考状态。
3. 计算机器人相对于参考状态的误差。
4. 调用具体控制器计算速度和转向角。
5. 检查是否到达路径终点或偏离过大。
6. 重复上述过程。

Lab 提供的默认控制频率为 50 Hz，即每次循环的目标间隔为：

$$
\Delta t=\frac{1}{f}=\frac{1}{50}=0.02\text{ s}
$$

因此 Q1 和 Q2 应避免不必要的 Python 循环和重复计算。

## 3. 代码结构与数据表示

### 3.1 项目文件

```text
mushr478/
└── control/
    ├── src/control/
    │   ├── controller.py   # BaseController, Q1 and Q2
    │   ├── pid.py          # PIDController, Lab 11
    │   └── control_ros.py  # ROS interface
    ├── test/
    │   ├── controller.py   # 4 required Lab 10 tests
    │   └── pid.py          # 1 error test and 3 Lab 11 control tests
    └── writeup/
        └── lab10.md
```

| 类或函数 | 职责 |
|---|---|
| `BaseController` | 公共控制流程、路径管理、参考点选择、完成判断 |
| `get_reference_index()` | 返回参考路径点的索引（Q1） |
| `compute_position_in_frame()` | 返回参考坐标系中的二维位置误差（Q2） |
| `PIDController.get_error()` | 调用 Q2 函数计算控制误差 |
| `PIDController.get_control()` | 根据误差计算控制指令（Lab 11） |
| `ControlROS` | 提供 ROS 服务和可视化接口 |
| `FollowPath.srv` | 接收路径和期望速度的 ROS service |

实际 starter code 的标记与 PDF 稍有不同：`QUESTION 1.1` 对应 Lab 10 Q1，`QUESTION 1.2` 对应 Q2。

### 3.2 Robot pose

```python
pose = np.array([x, y, heading])
```

$$
q=(x,y,\theta)
$$

- `x, y`：全局坐标系中的位置。
- `heading` 或 $\theta$：机器人朝向，以弧度表示。
- `pose.shape == (3,)`。

### 3.3 Reference path

不含速度时称为 `path_xyt`，shape 为 `(L, 3)`。

含速度时称为 `path_xytv`，shape 为 `(L, 4)`：

$$
P=\begin{bmatrix}
x_0&y_0&\theta_0&v_0\\
x_1&y_1&\theta_1&v_1\\
\vdots&\vdots&\vdots&\vdots\\
x_{L-1}&y_{L-1}&\theta_{L-1}&v_{L-1}
\end{bmatrix}
$$

其中 $L$ 为 waypoint 数量。ControlROS 将速度信息加入几何路径，使速度能在起点和终点附近渐变。提供的 `time_parameterize_ramp_up_ramp_down()` 是这类速度参数化逻辑，不需要在 Lab 10 修改。

```python
reference_xytv = path_xytv[index]
# [x_ref, y_ref, theta_ref, v_ref]
```

| 数据 | Shape | 本 Lab 使用的部分 |
|---|---|---|
| `pose` | `(3,)` | Q1 取前两项；Q2 取前两项 |
| `path_xytv` | `(L, 4)` | Q1 取所有点的 x、y |
| `reference_xytv` | `(4,)` | Q2 取前三项作为 frame |
| `frame` | `(3,)` | Q2 使用 x、y、heading |
| `error` | `(2,)` | along-track、cross-track |
| `control` | `(2,)` | velocity、steering angle；Lab 11 |

> [!important] 区分三种角度
> 机器人 heading 是当前朝向，reference heading 是目标路径点的朝向，steering angle 是控制器发出的转向指令。它们不是同一个变量。

## 4. Q1 — Reference State Selection

### 4.1 Lookahead Distance（前视距离）

控制器需要选出一个前方的参考点，作为当前跟踪目标。设期望前视距离为 $\ell$（代码中的 `distance_lookahead`）。

本 Lab 使用机器人与 waypoint 的 **Euclidean Distance（欧氏距离）**，而不是路径累计弧长。

$$
d_i=\lVert P_i^{xy}-q^{xy}\rVert_2
=\sqrt{(x_i-x)^2+(y_i-y)^2}
$$

几何上，相当于以机器人当前位置为圆心，以 $\ell$ 为半径画一个前视圆，然后沿有序路径向前寻找合适的 waypoint。

### 4.2 为什么先找最近点？

设最近 waypoint 的索引为：

$$
i_{\mathrm{near}}=\arg\min_{0\le i<L}d_i
$$

如果直接在整条路径中寻找距离最接近 $\ell$ 的点，可能选中已经走过的路径段。例如直线路径上，机器人位于 x=4，前方 x=5 和后方 x=3 到机器人的距离都是 1，但选择 x=3 会使机器人尝试回到之前的路径段。

因此先用最近点估计机器人在路径中的进度，再限制搜索范围。

> [!note] 局限性（扩展理解）
> 最近点只是路径进度的近似。对于自交路径、折返路径或定位跳变，空间中最近的 waypoint 可能属于另一个路径段。更复杂的控制器可以记录上一次参考索引、限制索引回退或使用路径进度变量；这些不是本 Lab 的要求。

### 4.3 实际实现的算法

本次采用 PDF 推荐的 first-crossing 方法，从最近点的下一个索引开始，找到第一个满足 $d_i>\ell$ 的 waypoint。

$$
i_{\mathrm{ref}}=\begin{cases}
\min\{i\mid i>i_{\mathrm{near}},\ d_i>\ell\},&\text{if such an index exists}\\
L-1,&\text{otherwise}
\end{cases}
$$

步骤：计算所有距离 → 找最近点 → 向后续索引搜索 → 找不到则返回最后一点。

### 4.4 实际提交的实现方式

文件：`control/src/control/controller.py`，`BaseController.get_reference_index()`。

```python
def get_reference_index(self, pose, path_xytv, distance_lookahead):
    with self.path_condition:
        distances = np.linalg.norm(
            path_xytv[:, :2] - pose[:2], axis=1
        )

        closest_index = np.argmin(distances)

        for i in range(closest_index + 1, len(path_xytv)):
            if distances[i] > distance_lookahead:
                return i

        return len(path_xytv) - 1
```

以上为本次对话采用并通过测试的实现（省略 starter code 原有 docstring 和标记）。没有加入作业允许的回看前一个 waypoint 比较误差的可选优化。

### 4.5 NumPy 切片与 Broadcasting

```python
path_xytv = np.array([
    [0, 0, 0, 1],
    [1, 0, 0, 1],
    [2, 0, 0, 1],
    [3, 0, 0, 1],
    [4, 0, 0, 1],
    [5, 0, 0, 1]
])
pose = np.array([4, 0, 0])
```

`path_xytv[:, :2]` 的 `:` 表示所有行，`:2` 表示第 0、1 列（不包含索引 2）。

```python
path_xytv[:, :2]
# [[0, 0], [1, 0], [2, 0], [3, 0], [4, 0], [5, 0]]

pose[:2]
# [4, 0]
```

NumPy broadcasting 自动将 shape `(2,)` 的机器人坐标与 shape `(L, 2)` 的每一行相减：

```python
deltas = path_xytv[:, :2] - pose[:2]
# [[-4, 0], [-3, 0], [-2, 0], [-1, 0], [0, 0], [1, 0]]
```

注意：Q1 中计算的是距离的大小，所以减法方向反过来仍得到相同距离；Q2 的误差有方向，减法顺序不能颠倒。

### 4.6 `np.linalg.norm()`

```python
distances = np.linalg.norm(deltas, axis=1)
# [4., 3., 2., 1., 0., 1.]
```

- `axis=1`：沿列方向计算，每行得到一个范数，结果 shape `(L,)`。
- `axis=0`：每列得到一个范数，不适用于本题。
- 不提供 axis：对于这里的二维矩阵，默认得到一个整体 Frobenius 范数，而非每个 waypoint 的距离。

### 4.7 `np.argmin()` 与 `np.min()`

```python
np.argmin(distances)  # 4: index
np.min(distances)     # 0.0: value
```

`argmin` 返回最小值所在索引。若多个元素并列最小，NumPy 返回第一个。

### 4.8 手动例题：Robot on Path

直线路径 x=0, 1, ..., 9，y=0。机器人 x=4，lookahead=0.8。

| Index | x | Distance | 是否进入前向搜索 |
|---:|---:|---:|---|
| 3 | 3 | 1 | 否，位于最近点之前 |
| 4 | 4 | 0 | 否，本实现从下一个点开始 |
| 5 | 5 | 1 | 是，1 > 0.8，返回 5 |
| 6 | 6 | 2 | 不再搜索 |

因此 `reference_index = 5`，实际目标距离 1，和期望的差为 0.2。

### 4.9 手动例题：Robot near Path

机器人 x=4.15，路径几何仍按原 waypoint 位置 4、5、6 考虑：距离 x=4 为 0.15，距离 x=5 为 0.85，故选 x=5。

注意实际 starter test 中 `pose = straight_path_xytv[closest_index, :3]` 返回 NumPy view，后续 `pose += ...` 也会修改该行 waypoint。这不影响本实现通过测试，但在自己编写独立测试时，如不希望修改原路径，应使用 `.copy()`。

### 4.10 End-of-path edge case

机器人 x=8.8，路径最后一个点 x=9，lookahead=0.8。最近点已是 index 9，后续无点可搜索，因此返回 `len(path_xytv) - 1 = 9`。

为什么不返回 `None`？后续 controller 需要合法的参考索引，而且机器人仍需向终点收敛。

本函数假设路径非空。Starter code 的 `_control_loop()` 已单独处理空路径，避免直接调用 `argmin` 时出错。若独立复用函数，需要明确空路径的处理约定。

### 4.11 Lookahead 太小或太大

| 前视距离 | 优点 | 风险 |
|---|---|---|
| 太小 | 对局部偏差反应更快 | 对定位噪声敏感、频繁转向、可能产生振荡 |
| 太大 | 往往使控制动作更平滑 | 弯道跟踪不精确、切弯、可能靠近障碍物 |
| 合适 | 平衡跟踪精度与平滑性 | 需要结合速度、路径密度、曲率、控制增益等调节 |

这些是常见趋势，不是对所有控制器必然成立的结论。

### 4.12 复杂度与可选优化

- 计算距离：$O(L)$。
- 查找最近点：$O(L)$。
- 向前搜索：最坏 $O(L)$。
- 总时间复杂度：$O(L)$，额外空间复杂度：$O(L)$。

扩展写法可以利用 `np.flatnonzero()` 进一步减少 Python 层的循环：

```python
start = closest_index + 1
candidates = np.flatnonzero(distances[start:] > distance_lookahead)
if candidates.size > 0:
    return start + int(candidates[0])
return len(path_xytv) - 1
```

该写法仍为 $O(L)$，只是向量化方式不同，并非本次已提交代码。当前实现已经通过所提供的测试。

## 5. Q2 — Frenet Frame Error Computation

### 5.1 为什么不能只减 Global Coordinates？

给定机器人位置 $p=(x,y)$，参考状态 $q_r=(x_r,y_r,\theta_r)$，直接相减得到：

$$
\Delta p=\begin{bmatrix}x-x_r\\y-y_r\end{bmatrix}
$$

这只是沿 global x/y 轴的位移，不能直接告诉控制器机器人位于参考方向的前方、后方、左侧还是右侧。路径朝向变化时，相同的全局位移可能对应完全不同的控制误差。

### 5.2 Frenet Frame（参考状态的局部坐标系）

本 Lab 使用固定在所选参考状态上的二维局部坐标系：

- 原点：$(x_r,y_r)$。
- 局部 x 轴：reference heading 的方向，即切向方向。
- 局部 y 轴：局部 x 轴逆时针旋转 90°，即左侧法向方向。

对应两个单位向量：

$$
\hat t=\begin{bmatrix}\cos\theta_r\\\sin\theta_r\end{bmatrix},\qquad
\hat n=\begin{bmatrix}-\sin\theta_r\\\cos\theta_r\end{bmatrix}
$$

```text
                 Local y (left normal)
                       ^
                       |       Robot
                       |       *
                       |       |
                       |       | e_y
Reference state -------+-------+------> Local x (tangent)
                       <---e_x->
```

这是一种基于 reference pose 的局部误差表达，不需要额外计算整条曲线路径上的弧长坐标或最近点投影。

### 5.3 Along-track Error 与 Cross-track Error

$$
e_x=e_{at}=\Delta p\cdot\hat t
$$

$$
e_y=e_{ct}=\Delta p\cdot\hat n
$$

| 分量 | 物理含义 | 符号 |
|---|---|---|
| $e_x$ | 沿参考朝向的纵向位移 | 正：前方；负：后方 |
| $e_y$ | 垂直于参考朝向的横向位移 | 正：左侧；负：右侧 |

这里误差定义为 **current robot position minus reference position**。因此如果参考点在机器人前方，$e_x$ 往往为负。

注意：这里的 cross-track error 是相对于所选 reference state 的局部切线，而不一定等于机器人到整条曲线的最短距离。

### 5.4 Rotation Matrix（旋转矩阵）

标准二维逆时针旋转矩阵：

$$
R(\theta)=\begin{bmatrix}
\cos\theta&-\sin\theta\\
\sin\theta&\cos\theta
\end{bmatrix}
$$

它可将局部向量旋转到全局朝向。若要把全局位移表示在已经旋转了 $\theta_r$ 的局部坐标系中，则需要逆旋转：

$$
R(-\theta_r)=R(\theta_r)^T
=\begin{bmatrix}
\cos\theta_r&\sin\theta_r\\
-\sin\theta_r&\cos\theta_r
\end{bmatrix}
$$

> [!important] 必记公式：先平移，再旋转
> $$
> \boxed{e=R(-\theta_r)(p-p_r)}
> $$
> 使用参考状态的 heading，而非机器人自己的 heading。

完整展开：

$$
\begin{bmatrix}e_x\\e_y\end{bmatrix}
=\begin{bmatrix}
\cos\theta_r&\sin\theta_r\\
-\sin\theta_r&\cos\theta_r
\end{bmatrix}
\begin{bmatrix}x-x_r\\y-y_r\end{bmatrix}
$$

设 $\Delta x=x-x_r$，$\Delta y=y-y_r$，则：

$$
\boxed{e_x=\Delta x\cos\theta_r+\Delta y\sin\theta_r}
$$

$$
\boxed{e_y=-\Delta x\sin\theta_r+\Delta y\cos\theta_r}
$$

这与分别向切向和法向单位向量做 dot product 完全等价。

### 5.5 实际实现代码

文件：`control/src/control/controller.py`，独立函数 `compute_position_in_frame()`。

```python
def compute_position_in_frame(p, frame):
    dx = p[0] - frame[0]
    dy = p[1] - frame[1]

    theta = frame[2]

    e_x = dx * np.cos(theta) + dy * np.sin(theta)
    e_y = -dx * np.sin(theta) + dy * np.cos(theta)

    return np.array([e_x, e_y])
```

输入是两个 3D state（含 heading），输出只有二维位置误差，shape 为 `(2,)`。不需要在此函数返回 heading error。

时间复杂度和额外空间复杂度均为 $O(1)$。

### 5.6 等价的矩阵乘法写法（扩展）

```python
def compute_position_in_frame(p, frame):
    delta = p[:2] - frame[:2]
    theta = frame[2]
    c, s = np.cos(theta), np.sin(theta)
    rotation = np.array([[c, s], [-s, c]])
    return rotation @ delta
```

`@` 是矩阵乘法；`rotation * delta` 是逐元素乘法及 broadcasting，并不是所需要的坐标变换。

### 5.7 手算例题：相同位置，不同 reference heading

固定机器人 `p = [2, 2, pi/2]`，参考位置 `(1, 1)`，所以全局位置差始终是 `[1, 1]`。

| Reference heading | Along-track $e_x$ | Cross-track $e_y$ |
|---|---:|---:|
| $0$ | 1 | 1 |
| $\pi/4$（45°） | $\sqrt{2}$ | 0 |
| $\pi/2$（90°） | 1 | -1 |
| $\pi$（180°） | -1 | -1 |
| $3\pi/2$（270°） | -1 | 1 |

当 heading 为 $\pi/2$ 时，局部 x 轴向全局上方，局部 y 轴向全局左方；机器人位于参考点右上方，因此沿轨迹方向为正、横向为负。

实际测试包含 0° 和 180° 两种情况。

### 5.8 例题：参考点在前，机器人在左侧

设机器人位置 `(1, 3)`，参考状态 `[4, 2, 0]`：

$$
\Delta p=(-3,1),\qquad e=(-3,1)
$$

解释：机器人在参考点后方 3 个单位，左侧 1 个单位。若车辆需要朝前沿参考方向跟踪，正 cross-track error 通常需要向右纠偏。

### 5.9 Rotation 保持距离大小

旋转矩阵是正交矩阵：

$$
R^TR=I
$$

因此全局位移和局部位置误差的欧氏范数相同：

$$
\sqrt{\Delta x^2+\Delta y^2}=\sqrt{e_x^2+e_y^2}
$$

Frenet frame 改变的是误差在两个方向上的分解，而不是位移的长度。这也解释了 starter code 为什么可以用 `np.linalg.norm(error)` 判断误差大小。

> [!tip] 公式自检
> $\theta_r=0$ 时输出必须等于全局坐标差；$\theta_r=\pi$ 时两项必须反号。旋转前后范数应该相同（允许浮点误差）。

## 6. Q1 和 Q2 如何连接到 PIDController

`control/src/control/pid.py` 中 `get_error()` 已经由老师实现：

```python
def get_error(self, pose, reference_xytv):
    return compute_position_in_frame(pose, reference_xytv[:3])
```

数据流：

```python
index = self.get_reference_index(
    self.current_pose, self.path, self.distance_lookahead
)
self.selected_pose = self.get_reference_pose(index)
error = self.get_error(self.current_pose, self.selected_pose)
self.next_ctrl = self.get_control(
    self.current_pose, self.selected_pose, error
)
```

- Q1 输出索引，而非 waypoint 本身。
- `get_reference_pose(index)` 从路径中取出 `[x, y, theta, v]`。
- Q2 将其前三项作为参考坐标系，输出 `[e_x, e_y]`。
- Lab 11 使用误差与 heading 信息计算控制指令 `[velocity, steering_angle]`。

### 6.1 Lab 11 预习：PD Controller

以下为衔接知识，并非本次已完成的控制器代码。

一般 PD 控制律包含比例项与微分项：

$$
u(t)=-K_p e(t)-K_d\dot e(t)
$$

对路径跟踪而言，横向误差提供比例纠偏信息，误差变化趋势提供微分信息。具体到下一 Lab，需要根据课程给出的车辆模型及误差定义推导微分项，不能直接假定用相邻两次误差的差分或照搬其他 PID 代码。

- $K_p$：比例增益，控制对当前偏差的响应强度。
- $K_d$：微分增益，利用误差变化趋势改善动态响应。
- 参考速度 `reference_xytv[3]` 将直接复制到控制输出。
- heading error 在 Lab 11 中单独处理，本 Lab 的 Q2 不返回它。

`PIDController.get_control()` 的 `NotImplementedError` 在 Lab 10 中应保留。

## 7. Starter Code 中值得理解的工程设计

### 7.1 Thread synchronization

`BaseController` 使用 `threading.Condition()` 与 `threading.RLock()` 管理控制循环和共享状态。

```python
with self.path_condition:
    # access path-related data
```

`with` 进入时获取锁，离开时释放锁，即使遇到 `return` 或异常，也由 context manager 负责释放。它用于保护路径相关状态，而不是 NumPy 计算本身需要加锁。

| 对象 | 用途 |
|---|---|
| `path_condition` | 协调路径设置、等待、读取与取消 |
| `state_lock` | 保护控制器内部共享状态 |
| `ready_event` | 通知控制线程已启动 |
| `finished_event` | 通知路径跟踪完成或结束 |
| `shutdown_event` | 通知控制循环停止 |

### 7.2 Path completion

Starter code 的 `path_complete()` 检查：

```python
ref_is_path_end = self.get_reference_index(
    pose, self.path, distance_lookahead
) == (len(self.path) - 1)
err_l2 = np.linalg.norm(error)
within_error = err_l2 < self.finish_threshold
beyond_exceed = err_l2 > self.exceed_threshold
return ref_is_path_end and within_error, beyond_exceed
```

- 成功条件：参考索引是终点且误差小于 `finish_threshold`。
- 失败条件：误差超过 `exceed_threshold`。
- 选中终点不等于已经到达终点，还必须检查距离误差。

Q1 测试使用的默认参数：

```python
frequency = 50
finish_threshold = 0.2
exceed_threshold = 2
distance_lookahead = 0.8
min_speed = 0.5
```

构造函数还检查 `distance_lookahead < exceed_threshold`，避免正常前视距离本身就触发误差超限。

## 8. Unit Testing（单元测试）

### 8.1 环境准备

```bash
cd ~/mushr_ws/src/mushr478
git pull skeleton main
cd ~/mushr_ws
catkin build
source ~/mushr_ws/devel/setup.bash
roscd control
```

这是首次开始 Lab 时的准备流程。已经提交后复习代码时无需重复 pull 或 build，除非环境或代码发生变化。

### 8.2 Controller tests

```bash
cd ~/mushr_ws/src/mushr478/control
python3 test/controller.py
```

或者从任意已加载 ROS 环境的目录运行：

```bash
python3 $(rospack find control)/test/controller.py
```

| Test | 测试内容 | 结果 |
|---|---|---|
| `test_get_reference_index_on_path` | 机器人在直线路径上，索引必须严格位于当前点之后，距离误差 < 1.0 | PASS |
| `test_get_reference_index_near_path` | 机器人在最近点附近，索引不能更早，距离误差 < 1.0 | PASS |
| `test_get_reference_index_near_dense_path` | 100 个密集 waypoint，距离误差 < 0.21 | PASS |
| `test_compute_position_in_frame` | 输出长度为 2；参考 heading 为 0 和 π 时的误差正确 | PASS |

密集路径测试的点间距：$20/99\approx0.202$。所以使用 0.21 作为误差容差。

### 8.3 NumPy 测试函数

```python
np.testing.assert_allclose(actual, expected)
```

因为 `np.sin(np.pi)` 等浮点运算可能产生极小的非零值，不宜使用浮点数的严格相等判断。`assert_allclose` 在相对与绝对容差范围内比较结果。对于期望为零的分量，必要时显式设置 `atol`。

```python
np.testing.assert_allclose(actual, expected, atol=1e-9)
```

### 8.4 实际测试结果

仅完成 Q1 时，三个 reference index 测试通过，Q2 仍有预期的 `NotImplementedError`：

```text
TESTS: 4
ERRORS: 1 [test_compute_position_in_frame]
FAILURES: 0 []
```

完成 Q2 后，本次实际终端输出：

```text
[Testcase: test_compute_position_in_frame] ... ok
[Testcase: test_get_reference_index_near_dense_path] ... ok
[Testcase: test_get_reference_index_near_path] ... ok
[Testcase: test_get_reference_index_on_path] ... ok
SUMMARY:
 * RESULT: SUCCESS
 * TESTS: 4
 * ERRORS: 0 []
 * FAILURES: 0 []
```

### 8.5 Optional PID error test

```bash
python3 -m unittest discover -s test -p pid.py -k test_get_error -v
```

实际结果：

```text
test_get_error (pid.TestPIDController) ... ok
Ran 1 test in 0.001s
OK
```

只运行 `test_get_error`，因为 `test_get_control_p`、`test_get_control_d`、`test_get_control_pd` 属于 Lab 11。

### 8.6 当前测试未覆盖的情况（扩展）

还可以自行测试路径终点、只有一个 waypoint 的路径、非零 y 坐标的曲线路径、90° reference heading、误差范数不变等。这些属于额外练习，不代表已在虚拟机中运行过。

## 9. 常见错误与 Debugging

| 错误 | 原因与修正 |
|---|---|
| `python3: can't open file 'test/controller.py'` | 当前在 `mushr478` 根目录而非 `control`；先 `cd control` 或使用 `rospack find control` |
| `NotImplementedError` | 对应函数尚未实现；Q1 后 Q2 报错是预期行为 |
| 把 `path_xytv` 全部四列用于距离计算 | heading 和速度不是位置坐标，应使用 `[:, :2]` |
| 用 `np.argmin()` 的结果当作距离 | 它返回索引；最小距离用 `np.min()` |
| 省略 `axis=1` | 会得到一个矩阵整体范数，而非逐点距离 |
| 从整条路径找最接近 lookahead 的点 | 可能选中已走过的路径段 |
| 找不到前视目标时返回 `None` | 应返回末尾合法索引 |
| Q2 使用 `p[2]` | 应使用 `frame[2]` 作为旋转角度 |
| Q2 使用正角度旋转 `R(theta)` | 从 global 转到 local 应使用 `R(-theta)` |
| Q2 计算 `frame[:2] - p[:2]` | 会将位置误差方向反转 |
| Q2 返回 `[e_x, e_y, heading_error]` | 本次要求 shape `(2,)`，不包含 heading error |
| 用 Python list 返回误差 | 测试及下游代码需要 NumPy array 的 shape 和向量操作 |
| 用 degrees 直接传给 `np.sin` | NumPy 三角函数使用 radians，可用 `np.deg2rad()` |
| 把 `__pycache__` 加入 Git | Python 自动生成的缓存，不属于本 Lab 提交内容 |

本次真实遇到的问题是运行测试时目录错误，切换到 `control` 后即正常执行。

## 10. Write-up 的两个核心问题

### Q1: Why find the closest waypoint and search forward? What if lookahead is too small or too large?

- 最近点用于估计机器人在有序路径上的当前位置，限制向后续 waypoint 搜索，避免跟踪已经走过的点。
- 前视距离过小通常使控制器对噪声和小偏差过于敏感，可能导致转向振荡。
- 前视距离过大可能提高平滑性，但在弯道切弯并降低跟踪精度。

英文复习表达：

> Finding the closest waypoint first establishes the robot's approximate progress along the reference path. Searching forward avoids selecting a previously visited waypoint. A small lookahead distance may increase sensitivity to noise and cause oscillations, while a large lookahead distance may reduce tracking accuracy and cause corner cutting. The lookahead distance should balance tracking accuracy and control stability.

### Q2: Why use the Frenet frame rather than global coordinate differences?

- Global coordinate difference 只说明沿全局轴的位移，无法直接区分沿轨迹方向和垂直轨迹方向的误差。
- Frenet frame 与参考朝向对齐，使两个分量具有清晰的控制意义。
- 先减去 reference position，再使用 reference heading 的逆旋转，将全局位移投影到局部切向和法向。

英文复习表达：

> Global coordinate differences depend on the orientation of the global axes and do not directly indicate lateral or longitudinal displacement relative to the reference path. Transforming the displacement into the reference state's Frenet frame produces along-track and cross-track errors, which have consistent physical meanings for feedback control.

## 11. Git 提交记录

| 项目 | 实际结果 |
|---|---|
| Branch | `main` |
| Commit | `86b6323` |
| Tag | `submit-lab10` |
| Changed files | 2 |
| Changes | 54 insertions, 4 deletions |
| Remote push | SUCCESS |
| Working tree | Clean |

实际提交了 `control/src/control/controller.py` 与 `control/writeup/lab10.md`，未提交 Python 缓存。

```bash
cd ~/mushr_ws/src/mushr478
git add control/src/control/controller.py control/writeup/lab10.md
git commit -m "Complete Lab 10 reference state selection and Frenet frame error computation"
git tag submit-lab10
git push origin main submit-lab10
git status
```

此次已经成功执行，不需要再次 commit 或 tag。评分标准为 Q1 45 分、Q2 35 分、Write-up 20 分；已通过的必需测试对应 80 分，最终成绩仍由课程方评定。

## 12. 考前速记（Cheat Sheet）

| 知识点 | 必须记住 |
|---|---|
| Reference selection | 最近点 → 只向路径后续索引搜索 → 第一个超过 lookahead 的点 → 否则终点 |
| Lookahead | 机器人到 waypoint 的直线距离，不是累计路径长度 |
| Euclidean distance | $\sqrt{\Delta x^2+\Delta y^2}$ |
| NumPy slicing | `path[:, :2]`、`pose[:2]` |
| Vectorization | `np.linalg.norm(path[:, :2] - pose[:2], axis=1)` |
| Closest index | `np.argmin(distances)` |
| Frenet transformation | $R(-\theta_r)(p-p_r)$ |
| Along-track | $e_x=\Delta x\cos\theta_r+\Delta y\sin\theta_r$ |
| Cross-track | $e_y=-\Delta x\sin\theta_r+\Delta y\cos\theta_r$ |
| Reference heading | 使用 `frame[2]`，不使用 `p[2]` |
| Q2 return | `np.array([e_x, e_y])`，shape `(2,)` |
| Q1 Complexity | $O(L)$ time / $O(L)$ space |
| Q2 Complexity | $O(1)$ time / $O(1)$ space |
| PD input/output | error → velocity and steering angle；Lab 11 |

## 13. 自测问题（Active Recall）

> [!question]- 1. 为什么 Q1 不考虑 heading 和 velocity？
> 本题定义的 lookahead 是二维位置欧氏距离，因此只需要 x、y。Heading 和 velocity 将在后续控制器中发挥作用。

> [!question]- 2. 为什么使用 `closest_index + 1`？
> 本实现从最近 waypoint 的下一点开始向前寻找，避免选择先前路径段；如果没有合适的前方点，就使用末尾 fallback。

> [!question]- 3. 如果 lookahead=0.8、候选距离恰好等于 0.8，会立即返回吗？
> 不会。当前实现使用严格的 `>`，所以继续搜索直到找到更远的点或返回终点。

> [!question]- 4. `axis=1` 是对行还是列进行计算？
> 沿列维度进行归约，结果是每行一个范数，即每个 waypoint 对应一个距离。

> [!question]- 5. 为什么不是 `R(theta_ref)`？
> 参考坐标系相对全局坐标系旋转了 theta_ref，要把全局向量表示在参考坐标系中必须使用逆旋转。

> [!question]- 6. 机器人 heading 改变但位置和 reference frame 不变，Q2 输出会变化吗？
> 不会，因为本函数只使用机器人 x、y 和参考坐标系的 x、y、heading。

> [!question]- 7. 若全局位移是 (3, 4)，参考 heading 是 90°，Frenet error 是多少？
> `e_x = 4`，`e_y = -3`。两种坐标系中位移的范数都是 5。

> [!question]- 8. 若 cross-track error 为零，是否代表机器人已到达目标点？
> 不一定。它可能仍存在非零 along-track error，位于参考点的前方或后方。

> [!question]- 9. 为什么 Q2 返回两个元素而不是三个？
> 它只负责位置误差分解。Heading error 将在 Lab 11 的 PD 控制逻辑中单独计算。

> [!question]- 10. 为什么全部 Controller 测试通过后，整个 pid.py 测试套件仍可能失败？
> Lab 10 仅完成 get_error 所依赖的函数；get_control 尚未实现，属于 Lab 11。

## 14. 相关 Obsidian 笔记与资料

- [[Frenet Frame]]
- [[State Estimation]]
- [[Particle Filter]]
- [[Configuration Space]]
- [[Motion Planning]]
- [[PRM]]
- [[Dijkstra]]
- [[LazySP]]
- [[MuSHR]]
- [[PD Controller]]
- [[Rotation Matrix]]
- [[NumPy]]

课程资料：[CS 6983 — Lab 10](https://sniyaz.github.io/comp-robo/lab10/)（本笔记依据用户提供的 6 页 Lab 10 PDF、实际 starter code、测试代码以及本次虚拟机测试与 Git 输出整理）。

本笔记中标为“扩展”或“预习”的部分用于理解和复习，不属于已经验证完成的 Lab 10 功能。Obsidian 双向链接可根据自己的 vault 文件名调整；未创建的目标笔记会显示为尚未创建的链接。
