---
title: CS6983 Lab 2 - NumPy, ROS Subscriber, Data Visualization
course: CS6983 / MUSHr478
lab: Lab 2
tags:
  - CS6983
  - MUSHr
  - ROS
  - NumPy
  - Matplotlib
  - Robotics
  - Python
  - Obsidian
date: 2026-09-30
---

# CS6983 Lab 2 — NumPy, ROS Subscriber, Data Visualization

## 1. Lab 目标

Lab 2 主要把三类内容结合起来：

1. **NumPy 数值计算**
   - 用 Python `for` loop 计算 Euclidean norm
   - 用 NumPy vectorization 计算 Euclidean norm
   - 比较两种实现的运行时间
2. **ROS Subscriber**
   - 订阅小车位姿 topic
   - 理解 ROS message type
   - 使用 callback 处理收到的数据
   - 保存小车的 `(x, y)` 位置
3. **Matplotlib 数据可视化**
   - 绘制小车轨迹
   - 计算小车到原点的距离
   - 绘制 distance vs. time
   - 保存图像用于 write-up

> 这个 Lab 的很多知识会在后续涉及 **Hidden Markov Models (HMMs)**、状态估计、轨迹分析等内容时继续使用。

---

# 2. 核心知识地图

```text
NumPy Array
   │
   ├── shape
   ├── indexing
   ├── axis
   ├── vectorization
   └── Euclidean norm
           │
           ▼
ROS Topic ──> Subscriber ──> Callback ──> storage
                                      │
                                      ▼
                               NumPy Array
                                      │
                                      ▼
                                  Matplotlib
                                      │
                          ┌───────────┴───────────┐
                          ▼                       ▼
                    locations.png         distances.png
```

---

# 3. NumPy：Euclidean Norm

## 3.1 Euclidean Norm 是什么

对于一个 D 维向量：

\[
x = (x_1, x_2, \dots, x_D)
\]

它的 Euclidean norm 是：

\[
\|x\|_2 = \sqrt{x_1^2+x_2^2+\cdots+x_D^2}
\]

例如：

\[
(3,4) \Rightarrow \sqrt{3^2+4^2}=5
\]

\[
(5,12) \Rightarrow \sqrt{5^2+12^2}=13
\]

## 3.2 Lab 中的数据形状

输入是二维 NumPy array：

```python
data.shape == (N, D)
```

- `N`：vector 的数量
- `D`：每个 vector 的维度

例如：

```python
data = np.array([
    [3, 4],
    [5, 12]
])
```

此时：

```text
data.shape = (2, 2)
N = 2
D = 2
```

输出是一维数组：

```python
array([5., 13.])
```

shape 为：

```text
(N,)
```

---

# 4. Q1 — `norm_python`

## 4.1 目标

使用普通 Python `for` loop，逐个元素计算每一行的 Euclidean norm。

```python
def norm_python(data):
    n, d = data.shape
    norm = np.zeros(n)

    for i in range(n):
        sum_squares = 0.0
        for j in range(d):
            sum_squares += data[i, j] ** 2
        norm[i] = sum_squares ** 0.5

    return norm
```

## 4.2 要理解的逻辑

外层循环：

```python
for i in range(n):
```

遍历每一行，也就是每一个 vector。

内层循环：

```python
for j in range(d):
```

遍历该 vector 的每一个维度。

二维 NumPy array 的索引：

```python
data[i, j]
```

代表第 `i` 行、第 `j` 列。

## 4.3 计算示例

```text
[3, 4]
→ 3² + 4² = 25
→ sqrt(25) = 5

[5, 12]
→ 5² + 12² = 169
→ sqrt(169) = 13
```

---

# 5. Q2 — `norm_numpy`

## 5.1 目标

不用显式 Python `for` loop，而是使用 NumPy vectorization。

```python
def norm_numpy(data):
    return np.sqrt(np.sum(np.square(data), axis=1))
```

## 5.2 三步理解

### 第一步：平方

```python
np.square(data)
```

```text
[[3, 4],
 [5, 12]]

↓

[[9, 16],
 [25, 144]]
```

### 第二步：按行求和

```python
np.sum(..., axis=1)
```

得到：

```python
[25, 169]
```

### 第三步：开平方

```python
np.sqrt(...)
```

得到：

```python
[5., 13.]
```

---

# 6. `axis`：Lab 2 最重要的 NumPy 概念之一

假设：

```python
a = np.array([
    [1, 2, 3],
    [4, 5, 6]
])
```

## `axis=0`

```python
np.sum(a, axis=0)
```

结果：

```python
[5, 7, 9]
```

可以理解为：**每一列求和**。

## `axis=1`

```python
np.sum(a, axis=1)
```

结果：

```python
[6, 15]
```

可以理解为：**每一行求和**。

在 Lab 2 中，每一行就是一个 vector，因此使用：

```python
axis=1
```

---

# 7. Vectorization

## 7.1 什么是 Vectorization

Vectorization 指：

> 使用 NumPy 一次对整个 array 或 array 的一部分执行运算，而不是让 Python 逐个元素循环。

普通 Python：

```python
for i in range(n):
    for j in range(d):
        ...
```

Vectorized NumPy：

```python
np.sqrt(np.sum(np.square(data), axis=1))
```

## 7.2 为什么 NumPy 通常更快

```text
Python loop
→ Python interpreter 多次执行
→ overhead 较大

NumPy vectorization
→ 底层批量运算
→ overhead 较小
→ 通常更快
```

Lab 的测试包含：

```python
test_norm_numpy_faster
```

实际最终结果：

```text
RESULT: SUCCESS
TESTS: 8
ERRORS: 0
FAILURES: 0
```

说明：

- `norm_python` 正确
- `norm_numpy` 正确
- 两者结果一致
- NumPy 实现通过速度测试

---

# 8. Norm 测试涉及的数学性质

测试不仅检查具体数字，还检查 norm 的性质。

## 8.1 Triangle Inequality

\[
\|x+y\| \le \|x\|+\|y\|
\]

## 8.2 Scaling

\[
\|ax\| = |a|\|x\|
\]

## 8.3 Positive Definiteness

零向量：

```python
[0, 0, ..., 0]
```

norm 必须等于：

```text
0
```

## 8.4 Pythagorean Triples

例如：

```text
3² + 4² = 5²
5² + 12² = 13²
```

测试使用 Pythagorean triples 验证 Euclidean norm。

---

# 9. ROS Subscriber 基本模型

ROS 中的重要通信模型：

```text
Publisher
    │
    │ publishes messages
    ▼
Topic
    │
    ▼
Subscriber
    │
    ▼
Callback
```

Lab 2 中：

```text
car simulation
     │
     ▼
/car/car_pose
     │
     ▼
PoseListener
     │
     ▼
callback(msg)
```

---

# 10. Q3 — Subscriber Initialization

Lab 中的 topic：

```text
/car/car_pose
```

message type：

```text
geometry_msgs/PoseStamped
```

import：

```python
from geometry_msgs.msg import PoseStamped
```

Subscriber：

```python
self.subscriber = rospy.Subscriber(
    "/car/car_pose",
    PoseStamped,
    self.callback
)
```

---

# 11. `rospy.Subscriber`

基本格式：

```python
rospy.Subscriber(topic_name, message_type, callback)
```

| 参数 | 含义 |
|---|---|
| `topic_name` | 要订阅的 ROS topic |
| `message_type` | topic 上发送的 message 类型 |
| `callback` | 每次收到消息时自动调用的函数 |

Lab 2：

```python
rospy.Subscriber(
    "/car/car_pose",
    PoseStamped,
    self.callback
)
```

---

# 12. 如何在 ROS 中查 Topic

实际开发中通常不能靠猜。

查看所有 topic：

```bash
rostopic list
```

查看 topic 信息：

```bash
rostopic info /car/car_pose
```

查看实时 message：

```bash
rostopic echo /car/car_pose
```

这三个命令要记住。

---

# 13. `PoseStamped` Message 结构

Lab 中关心的部分：

```text
PoseStamped
│
├── header
│   └── stamp
│
└── pose
    ├── position
    │   ├── x
    │   ├── y
    │   └── z
    │
    └── orientation
```

因此：

```python
msg.pose.position.x
msg.pose.position.y
```

可以取得小车的 x、y 坐标。

---

# 14. Q4 — Callback

核心代码：

```python
x = msg.pose.position.x
y = msg.pose.position.y
self.storage.append((x, y))
```

## Callback 是什么

> 当 ROS subscriber 收到新的 message 时，由 ROS 自动调用的函数。

不需要手动写：

```python
self.callback(...)
```

ROS 会自动调用。

数据流：

```text
PoseStamped
   │
   ├── extract x
   ├── extract y
   │
   ▼
(x, y)
   │
   ▼
self.storage
```

---

# 15. `self.storage`

初始化：

```python
self.storage = []
```

存储形式：

```python
[
    (x1, y1),
    (x2, y2),
    (x3, y3),
    ...
]
```

之后转换成 NumPy array：

```python
locations = np.array(listener.storage)
```

于是：

```text
locations.shape == (N, 2)
```

---

# 16. Subscriber 的停止逻辑

```python
if len(self.storage) == self.size:
    self.done = True
    self.subscriber.unregister()
```

含义：

```text
收到足够多的数据
        │
        ▼
done = True
        │
        ▼
unsubscribe
```

避免继续无限收集数据。

---

# 17. ROS 测试

运行：

```bash
rostest introduction pose_listener.test
```

最终结果：

```text
RESULT: SUCCESS
TESTS: 1
ERRORS: 0
FAILURES: 0
```

测试会创建 publisher：

```python
rospy.Publisher("/car/car_pose", PoseStamped)
```

并发送类似：

```python
PoseStamped(
    pose=Pose(
        position=Point(x=1, y=2)
    )
)
```

然后检查 subscriber 是否正确收到 `(1, 2)`。

---

# 18. Q5 — Data Collection

最终运行时需要多个 ROS process 同时存在。

```text
Simulator
   │
   ▼
Car Pose
   │
   ▼
/car/car_pose
   │
   ▼
PoseListener
   │
   ▼
self.storage
   │
   ▼
NumPy
   │
   ├── trajectory
   └── distance from origin
```

---

# 19. Distance from Origin

机器人位置：

\[
(x,y)
\]

到原点：

\[
(0,0)
\]

距离：

\[
d=\sqrt{x^2+y^2}
\]

这和前面实现的 Euclidean norm 完全相同，因此可以直接：

```python
distances = norm_numpy(locations)
```

这是这个 Lab 非常重要的设计点：

> 前面写的 NumPy 函数不是孤立练习，而是在机器人数据处理中直接复用。

---

# 20. Distance Plot

实现：

```python
distances = norm_numpy(locations)
time = np.arange(len(distances))

plt.figure()
plt.plot(time, distances)
plt.title("Distance from Origin Over Time")
plt.xlabel("Time")
plt.ylabel("Distance (m)")
plt.savefig("distances.png")
```

## 关于 `time`

```python
time = np.arange(len(distances))
```

得到：

```text
0, 1, 2, 3, ...
```

这里更准确地说是 **sample index**，并不是真实 wall-clock seconds。

如果以后需要真实时间，可以利用：

```python
msg.header.stamp
```

---

# 21. Matplotlib 常用命令

```python
plt.figure()
```

新建 figure。

```python
plt.plot(x, y)
```

画 line plot。

```python
plt.title("...")
plt.xlabel("...")
plt.ylabel("...")
```

设置标题和坐标轴。

```python
plt.axis("equal")
```

保持 x/y 比例一致。

```python
plt.savefig("figure.png")
```

保存图片。

```python
plt.show()
```

显示图片。

---

# 22. Lab 2 最终生成的三张图

## `runtime_comparison.png`

比较：

```text
norm_python vs. norm_numpy
```

## `locations.png`

表示：

```text
x position vs. y position
```

用于展示机器人轨迹。

## `distances.png`

表示：

```text
distance from origin vs. sample index
```

---

# 23. `compare_norm`

运行：

```bash
python3 $(rospack find introduction)/scripts/compare_norm
```

生成或显示运行时间对比图：

```text
runtime_comparison.png
```

Lab 实际观察到 NumPy vectorization 明显更快。

---

# 24. ROS Environment

这次 Lab 中一个很重要的实际问题：

如果出现：

```text
Command 'rospack' not found
```

通常不是 ROS 没安装，而是新 terminal 没有 source ROS 环境。

解决：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

验证：

```bash
which rospack
```

正常应看到：

```text
/opt/ros/noetic/bin/rospack
```

---

# 25. 每开一个新 Terminal 都要注意环境

通常运行：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

可以检查 package：

```bash
rospack find cse478
rospack find mushr_sim
```

---

# 26. Shell 中不要把两条命令粘在一起

错误：

```bash
source ~/mushr_ws/devel/setup.bashroslaunch ...
```

Shell 会认为文件名是：

```text
setup.bashroslaunch
```

正确做法：

```bash
source ~/mushr_ws/devel/setup.bash
```

然后再单独：

```bash
roslaunch ...
```

---

# 27. `rospack find`

格式：

```bash
rospack find PACKAGE_NAME
```

例如：

```bash
rospack find introduction
```

因此：

```bash
python3 $(rospack find introduction)/test/norms.py
```

会先找到 package 路径，再拼出测试文件路径。

---

# 28. `$(...)` Shell Command Substitution

```bash
$(rospack find introduction)
```

含义：

> 先执行括号中的命令，再用命令输出替换整个表达式。

例如最终可能变成：

```bash
python3 /home/robot/mushr_ws/src/mushr478/introduction/test/norms.py
```

---

# 29. Launch File

格式：

```bash
roslaunch PACKAGE_NAME FILE.launch
```

例如：

```bash
roslaunch cse478 teleop.launch
```

Launch file 可以一次启动多个 ROS nodes。

---

# 30. ROS Master

启动 simulator 时会看到类似：

```text
auto-starting new master
ROS_MASTER_URI=http://localhost:11311
```

ROS Master 用于帮助 nodes：

```text
发现彼此
注册 topics
建立通信
```

---

# 31. RViz 的角色

RViz 是 **visualization tool**，不是 simulation engine。

```text
Simulator = 产生机器人状态
RViz      = 显示机器人状态
```

---

# 32. Lab 2 完整运行流程

## Terminal 1 — Simulator

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash

roslaunch cse478 teleop.launch map:='$(find mushr_sim)/maps/sandbox.yaml'
```

## Terminal 2 — RViz

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash

rosrun rviz rviz -d ~/mushr_ws/src/mushr478/cse478/config/default.rviz
```

## Terminal 3 — Figure-8 Path

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash

roslaunch introduction path_publisher.launch plan_file:='$(find introduction)/plans/figure_8.txt'
```

## Terminal 4 — Pose Listener

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash

cd ~/mushr_ws/src/mushr478/introduction
./scripts/pose_listener
```

---

# 33. 文件组织

Lab 2 最终主要修改：

```text
introduction/
├── scripts/
│   └── pose_listener
│
├── src/
│   └── introduction/
│       └── listener.py
│
└── writeup/
    ├── lab2.md
    ├── runtime_comparison.png
    ├── locations.png
    └── distances.png
```

---

# 34. 为什么图片放在 `writeup/`

Markdown：

```markdown
![Runtime Comparison](runtime_comparison.png)
```

表示图片与 `.md` 在同一目录时可以直接使用相对路径。

---

# 35. 不要提交 `__pycache__`

Python 运行后经常生成：

```text
__pycache__/
```

这是 Python bytecode cache，不属于 Lab 源代码，通常不应该提交。

---

# 36. Git 提交前检查

```bash
git status
```

Lab 2 核心提交文件：

```text
introduction/scripts/pose_listener
introduction/src/introduction/listener.py
introduction/writeup/lab2.md
introduction/writeup/runtime_comparison.png
introduction/writeup/locations.png
introduction/writeup/distances.png
```

精确 `git add` 比 `git add .` 更安全。

---

# 37. Commit / Push / Tag

Commit：

```bash
git commit -m "Complete Lab 2"
```

Push：

```bash
git push origin main
```

确认：

```bash
git status
```

理想结果：

```text
nothing to commit, working tree clean
```

提交 tag：

```bash
git tag submit-lab2
git push origin submit-lab2
```

成功时：

```text
[new tag] submit-lab2 -> submit-lab2
```

---

# 38. 如果需要 Re-submit

```bash
git tag -d submit-lab2
git push origin :refs/tags/submit-lab2
git tag submit-lab2
git push origin submit-lab2
```

---

# 39. Lab 2 常见错误总结

## 错误 1：Q1 代码放到了 Q2

症状：

```text
NameError: name 'n' is not defined
```

而 traceback 出现在：

```text
norm_numpy
```

说明 `for i in range(n)` 被贴到了错误函数。

## 错误 2：`norm_python` 返回全 0

如果看到：

```text
x: array([0., 0., 0., ...])
```

通常说明：

```python
norm = np.zeros(n)
```

创建之后没有真正更新 `norm[i]`。

## 错误 3：`rospack` 找不到

```text
Command 'rospack' not found
```

解决：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

## 错误 4：ROS package 找不到

先检查：

```bash
rospack find cse478
```

如果找不到，优先检查 workspace 是否 source 正确。

## 错误 5：路径重复

如果当前已经在：

```text
.../introduction
```

再使用：

```text
introduction/writeup/
```

实际会变成：

```text
.../introduction/introduction/writeup/
```

先用：

```bash
pwd
```

确认当前位置。

## 错误 6：把目录名直接当 command

错误：

```bash
introduction/writeup/
```

进入目录应使用：

```bash
cd writeup
```

查看目录：

```bash
ls writeup/
```

---

# 40. Test-Driven Debugging

Lab 2 非常适合形成以下习惯：

```text
写一小部分
   ↓
立刻测试
   ↓
看 traceback
   ↓
定位问题
   ↓
再修改
```

不要一次写完所有内容再统一测试。

---

# 41. 如何读 Python Traceback

重点从底部往上看。

例如：

```text
File "...listener.py", line 36, in norm_numpy
    for i in range(n)
NameError: name 'n' is not defined
```

立刻可以得到：

```text
函数：norm_numpy
行号：36
出错代码：for i in range(n)
问题：n 没定义
```

---

# 42. Lab 2 的核心抽象关系

## NumPy

```text
多个机器人位置
       │
       ▼
(N, 2) array
       │
       ▼
vectorized norm
       │
       ▼
(N,) distances
```

## ROS

```text
continuous messages
       │
       ▼
subscriber
       │
       ▼
callback
       │
       ▼
Python data structure
```

## Robotics

```text
Robot State
    │
    ▼
ROS Message
    │
    ▼
Numerical Representation
    │
    ▼
Analysis / Visualization
```

这是机器人软件中非常典型的数据 pipeline。

---

# 43. 为什么这个 Lab 对后续 HMM 很重要

后续 HMM、Bayes Filter、概率机器人学等会频繁处理：

```text
state vectors
observations
probabilities
matrices
arrays
```

因此 NumPy vectorization 是基础。

ROS subscriber/callback 模式也会继续用于：

```text
sensor input
odometry
localization
laser scan
camera
state estimation
```

---

# 44. 面试 / 考试可能问的问题

## What is vectorization?

关键词：

```text
array-level operations
avoid explicit Python loops
optimized low-level implementation
faster execution
```

## What does `axis=1` mean?

二维 array 中：

```text
对每一行分别执行运算
```

## What is a ROS subscriber?

```text
A ROS subscriber listens to messages published on a topic.
```

## What is a callback?

```text
A function automatically invoked when a new subscribed message arrives.
```

## Publisher vs Subscriber?

```text
Publisher  → sends messages
Subscriber → receives messages
Topic      → communication channel
```

## Why convert storage to NumPy?

因为 NumPy 更适合：

```text
batch numerical computation
vectorized operations
plot preparation
matrix operations
```

---

# 45. 最需要记住的代码

## NumPy norm

```python
np.sqrt(np.sum(np.square(data), axis=1))
```

## ROS Subscriber

```python
rospy.Subscriber(
    "/car/car_pose",
    PoseStamped,
    self.callback
)
```

## Pose extraction

```python
x = msg.pose.position.x
y = msg.pose.position.y
```

## Store position

```python
self.storage.append((x, y))
```

## NumPy conversion

```python
locations = np.array(listener.storage)
```

## Distance from origin

```python
distances = norm_numpy(locations)
```

## Plot

```python
plt.figure()
plt.plot(time, distances)
plt.savefig("distances.png")
```

---

# 46. 最需要记住的 ROS 命令

```bash
rostopic list
rostopic info /car/car_pose
rostopic echo /car/car_pose
rospack find introduction
roslaunch package file.launch
rosrun package executable
rostest introduction pose_listener.test
```

---

# 47. 最终测试命令

NumPy：

```bash
python3 $(rospack find introduction)/test/norms.py
```

目标：

```text
RESULT: SUCCESS
TESTS: 8
ERRORS: 0
FAILURES: 0
```

ROS：

```bash
rostest introduction pose_listener.test
```

目标：

```text
RESULT: SUCCESS
TESTS: 1
ERRORS: 0
FAILURES: 0
```

---

# 48. Lab 2 Checklist

- [x] `norm_python`
- [x] `norm_numpy`
- [x] NumPy tests passed
- [x] Subscriber initialized
- [x] Callback implemented
- [x] ROS test passed
- [x] Simulator launched
- [x] RViz launched
- [x] Figure-8 path launched
- [x] Pose data collected
- [x] `locations.png`
- [x] `distances.png`
- [x] `runtime_comparison.png`
- [x] `lab2.md`
- [x] Git commit
- [x] Git push
- [x] `submit-lab2` tag
- [x] Tag pushed to GitHub

---

# 49. 一句话总结

> Lab 2 的本质是：**用 NumPy 高效处理机器人位置数据，通过 ROS Subscriber + Callback 获取实时状态，再使用 Matplotlib 把数值结果可视化。**

---

# 50. Related Notes

建议在 Obsidian 中后续建立这些关联：

```text
[[ROS Basics]]
[[ROS Publisher and Subscriber]]
[[ROS Topics and Messages]]
[[NumPy Vectorization]]
[[NumPy Axis]]
[[Euclidean Norm]]
[[Matplotlib Basics]]
[[Robotics State Representation]]
[[Hidden Markov Models]]
[[CS6983 Lab 1]]
[[CS6983 Lab 3]]
```
