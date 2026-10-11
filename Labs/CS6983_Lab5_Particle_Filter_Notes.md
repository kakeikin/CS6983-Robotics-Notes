# CS 6983 Lab 5: Particle Filter 知识点总结

## 1. Lab 5 的核心目标

Lab 5 是 perception module 的最后一个 lab，目标是把前面 Lab 3 的 motion model 和 Lab 4 的 sensor model 组合起来，完成一个 Advanced Particle Filter。

这次真正需要自己实现的核心部分只有两个：

1. Particle initialization：根据 RViz 中用户点击的初始位姿，初始化一组 particles。
2. Low-variance resampling：根据每个 particle 的权重，保留高概率粒子，淘汰低概率粒子。

另外还需要：

- 用 ROS bag file 回放真实或仿真传感器数据。
- 生成 estimated path 和 ground truth path 的对比图。
- 写 `localization/writeup/lab5.md`。
- 提交代码、write-up、路径图，并打 tag `submit-lab5`。

## 2. Particle Filter 是什么

Particle Filter 是一种用大量样本近似表示机器人位置概率分布的方法。

每个 particle 表示机器人可能处于的一个状态：

```text
[x, y, theta]
```

其中：

- `x`：机器人在地图中的 x 坐标
- `y`：机器人在地图中的 y 坐标
- `theta`：机器人朝向角

Particle Filter 不保存完整的概率表，而是保存很多个 particles。particles 越密集的区域，表示机器人越可能在那里。

## 3. Particle Filter 的基本循环

Particle Filter 通常包含 4 个步骤：

1. Initialization：初始化 particles 和 weights。
2. Motion update：根据控制输入更新 particles 的位置。
3. Sensor update：根据激光雷达等观测数据更新 particles 的权重。
4. Resampling：根据权重重新采样 particles。

在本 lab 中：

- Motion model 已经在 Lab 3 实现。
- Sensor model 已经在 Lab 4 实现。
- Lab 5 需要实现 initialization 和 resampling。

## 4. 异步更新机制

Lab 5 的 particle filter 不是在一个同步循环中一次性完成所有步骤。

它是 asynchronous updates：

- 当收到控制消息时，motion model 更新 particles。
- 当收到 laser scan 时，sensor model 更新 weights。
- 当 sensor model 判断需要 resample 时，主循环调用 resampler。

这样做的好处是可以利用所有到达的 ROS messages，而不是被最慢的 topic 限制。

## 5. Shared State 和 Lock

Lab 5 中 `particles` 和 `weights` 是多个类共享的 NumPy array。

相关类包括：

- `ParticleFilter`
- `ParticleInitializer`
- `KinematicCarMotionModelROS`
- `LaserScanSensorModelROS`
- `LowVarianceSampler`

因为它们共享同一组数组，所以需要注意：

- 不能随便把 `self.particles` 或 `self.weights` 重新赋值成新数组。
- 应该使用 in-place modification。
- 修改 shared arrays 时需要用 `state_lock` 防止并发冲突。

## 6. 什么是 In-place Modification

In-place modification 指的是修改原数组中的内容，而不是创建一个新数组替换变量。

正确写法：

```python
particles[:, 0] = new_x_values
weights[:] = 1.0 / n_particles
self.particles[:, :] = new_particles
```

错误写法：

```python
particles = new_particles
self.particles = new_particles
self.weights = new_weights
```

错误原因是其他类仍然引用旧数组。如果重新赋值，shared memory link 会断掉，filter 的其他部分看不到更新。

## 7. Q1: Particle Initialization

### 目标

实现：

```python
ParticleInitializer.reset_click_pose
```

文件位置：

```text
localization/src/localization/particle_filter.py
```

### 输入

`reset_click_pose` 接收：

- `msg`：一个 `geometry_msgs/Pose` message
- `particles`：粒子数组，shape 是 `(M, 3)`
- `weights`：权重数组，shape 是 `(M,)`

### 要做什么

用户在 RViz 中给出初始 pose 后，需要围绕该 pose 采样 particles。

每个 particle 应该从 Gaussian distribution 中采样：

```text
x ~ N(msg.position.x, x_std)
y ~ N(msg.position.y, y_std)
theta ~ N(theta_from_quaternion, theta_std)
```

所有 particles 初始权重相同：

```text
weight = 1 / M
```

### 为什么需要 quaternion 转 theta

ROS 的 `Pose` 中 orientation 不是直接存储角度，而是 quaternion。

Lab 中 particle state 使用的是：

```text
[x, y, theta]
```

所以需要把 quaternion 转成 yaw angle，也就是 `theta`。

代码中可以使用：

```python
theta = utils.quaternion_to_angle(msg.orientation)
```

### 参考实现逻辑

```python
theta = utils.quaternion_to_angle(msg.orientation)

particles[:, 0] = np.random.normal(msg.position.x, self.x_std, n_particles)
particles[:, 1] = np.random.normal(msg.position.y, self.y_std, n_particles)
particles[:, 2] = np.random.normal(theta, self.theta_std, n_particles)

weights[:] = 1.0 / n_particles
```

### 初始化测试命令

```bash
python3 $(rospack find localization)/test/particle_initializer.py
```

通过时应看到：

```text
test_initializer_inplace ... ok
test_initializer_particles_are_centered ... ok
RESULT: SUCCESS
```

## 8. Q2: Low-Variance Resampling

### 目标

实现：

```python
LowVarianceSampler.resample
```

文件位置：

```text
localization/src/localization/resampler.py
```

### Resampling 的作用

Sensor model 会给每个 particle 一个权重。

- 高权重：particle 更可能接近真实位置。
- 低权重：particle 不太可能接近真实位置。

Resampling 会：

- 复制高权重 particles。
- 删除低权重 particles。
- 重置所有 weights 为均匀分布。

### Low-Variance Resampling 的思想

普通随机采样是每次独立随机抽一个点，随机性较大。

Low-variance resampling 只随机选择一个起点：

```text
r ∈ [0, 1/M]
```

然后生成均匀间隔的采样位置：

```text
r, r + 1/M, r + 2/M, ..., r + (M - 1)/M
```

这些位置会落在 cumulative weight distribution 上，从而决定选哪些 particles。

### 为什么叫 Low-Variance

因为它减少了采样的随机波动。

相比独立随机抽样，它更系统地覆盖整个概率分布，所以结果更稳定。

### 核心步骤

1. Normalize weights。
2. 计算 cumulative sum。
3. 生成 low-variance positions。
4. 用 `np.searchsorted` 找每个 position 对应的 particle index。
5. 复制被选中的 particles。
6. In-place 更新 `self.particles`。
7. 把所有 weights 重置为 `1/M`。

### 参考实现逻辑

```python
if np.sum(self.weights) == 0:
    self.weights[:] = 1.0 / self.n_particles
    return

normalized_weights = self.weights / np.sum(self.weights)
cumulative_weights = np.cumsum(normalized_weights)
cumulative_weights[-1] = 1.0

step = 1.0 / self.n_particles
r = np.random.uniform(0.0, step)
positions = r + step * np.arange(self.n_particles)

indices = np.searchsorted(cumulative_weights, positions, side="right")
indices = np.minimum(indices, self.n_particles - 1)

new_particles = self.particles[indices].copy()
self.particles[:, :] = new_particles
self.weights[:] = 1.0 / self.n_particles
```

### 为什么需要 `.copy()`

因为 `new_particles` 是从 `self.particles` 里选出来的。

如果不 `.copy()`，后面 in-place 写回 `self.particles` 时可能影响原数据读取，导致采样结果混乱。

### 为什么用 `side="right"`

测试会检查 zero-weight particles 不应该被 resample。

`np.searchsorted(cumulative_weights, positions, side="right")` 可以避免某些边界情况下选到权重为 0 的 particle。

### Resampling 测试命令

```bash
python3 $(rospack find localization)/test/resample.py
```

通过时应看到：

```text
test_resampler_inplace ... ok
test_resampler_is_complete ... ok
test_resampler_is_fair ... ok
test_resampler_resets_weights ... ok
RESULT: SUCCESS
```

## 9. ROS 环境加载

如果运行测试时看到：

```text
Command 'rospack' not found
```

说明 ROS 环境没有加载。

本 lab 的 VM 使用 ROS Noetic，所以需要：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

检查：

```bash
which rospack
rospack find localization
```

正确时应该能看到：

```text
/opt/ros/noetic/bin/rospack
/home/robot/mushr_ws/src/mushr478/localization
```

## 10. Q3: Bag File Test

### Bag file 是什么

ROS bag file 是 ROS topic 的录制文件。

它可以保存：

- laser scan
- odometry
- control command
- map-related messages
- ground truth path

Lab 5 用 bag file 离线回放数据，测试 particle filter 的 localization 效果。

### 下载 bags

```bash
rosrun localization download_bags.sh
```

下载后会有：

```text
localization/bags/full.bag
localization/bags/circle.bag
```

### 运行 particle filter

推荐先关闭 RViz，减少卡顿：

```bash
rostest localization particle_filter.test bag_name:="full" rviz:="false" plot:="true"
```

如果想看 RViz：

```bash
rostest localization particle_filter.test bag_name:="full" rviz:="true" plot:="true"
```

### 注意 timeout

`rostest` 可能有 60 秒 timeout。

如果图弹出来但还没保存，测试可能自动 shutdown，图窗口会消失。

解决方法：

1. 图一弹出立刻保存。
2. 或者临时把 `particle_filter.test` 中的 timeout 调大，但不要提交这个测试文件。
3. 或者关闭 RViz，只保留 plot。

### 图保存位置

Lab 要求把路径对比图保存为：

```text
localization/writeup/path_compare.png
```

检查命令：

```bash
ls -lh localization/writeup/path_compare.png
```

## 11. Path Comparison 图怎么看

图中通常有两条线：

- Estimated State：particle filter 估计出来的路径。
- Ground Truth：真实路径。

判断是否合理：

- 两条线整体形状接近。
- 转弯处可能有轻微偏差。
- 长距离运动后可能有小漂移。
- 如果 estimated path 完全跑偏，通常说明 initialization、resampling、motion model 或 sensor model 有问题。

这次 Lab 的 grading policy 比较宽松，只要 estimated path 大体跟 ground truth 形状一致即可。

## 12. Write-up 要回答的问题

Write-up 文件：

```text
localization/writeup/lab5.md
```

### Q1: Kidnapped Robot Problem

核心回答：

如果机器人突然被移动到未知位置，particle filter 一开始仍然会相信机器人在旧位置附近。

因为 particles 都集中在旧位置，新的 sensor readings 会和大部分 particles 不匹配，weights 会变得很低或不稳定。

如果没有 global reinitialization 或 random particle injection，filter 可能很难恢复。

### Q2: Low-Variance Resampling 的目的

核心回答：

Low-variance resampling 根据权重选择 particles，但比独立随机采样更稳定。

它只随机选一个 offset，然后用均匀间隔覆盖 cumulative weight distribution，减少随机波动。

### Q3: 路径误差随时间变化

核心回答：

Estimated path 应该大体跟 ground truth path 一致。

误差可能在转弯、长距离运动、传感器不确定或地图局部相似时变大。

Laser observations 和 resampling 可以帮助修正 motion model 积累的漂移。

## 13. Git 提交流程

### 检查状态

```bash
git status
```

本 lab 应提交：

```text
localization/src/localization/particle_filter.py
localization/src/localization/resampler.py
localization/writeup/lab5.md
localization/writeup/path_compare.png
```

不要提交：

```text
__pycache__/
```

### Add

```bash
git add localization/src/localization/particle_filter.py \
        localization/src/localization/resampler.py \
        localization/writeup/lab5.md \
        localization/writeup/path_compare.png
```

### Commit

```bash
git commit -m "Complete Lab 5 particle filter"
```

### Tag

```bash
git tag submit-lab5
```

### Push

```bash
git push origin main submit-lab5
```

### 验证

```bash
git show --no-patch --oneline submit-lab5
```

正确结果应类似：

```text
c8fdd18 (HEAD -> main, tag: submit-lab5, origin/main) Complete Lab 5 particle filter
```

## 14. 常见错误和解决方法

### rospack not found

原因：

ROS 环境没有 source。

解决：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

### 图窗口消失

原因：

`rostest` timeout，自动关闭 plot。

解决：

```bash
rostest localization particle_filter.test bag_name:="full" rviz:="false" plot:="true"
```

图一弹出来立刻保存。

### 测试说不是 in-place

原因：

用了重新赋值：

```python
self.particles = new_particles
```

解决：

使用切片写回：

```python
self.particles[:, :] = new_particles
```

### Zero-weight particles 被选中

原因：

resampling 边界处理不对。

解决：

使用：

```python
np.searchsorted(cumulative_weights, positions, side="right")
```

### git status 有 __pycache__

原因：

Python 运行测试后自动生成缓存。

解决：

不用提交它们。只 add lab 需要的 4 个文件。

## 15. 本 Lab 需要记住的高频知识点

### Algorithm

- Particle Filter 用 particles 近似 belief distribution。
- 每个 particle 表示一个可能状态 `[x, y, theta]`。
- Motion model 预测状态。
- Sensor model 根据观测更新权重。
- Resampling 根据权重重新分配计算资源。

### Initialization

- RViz 给的是 `geometry_msgs/Pose`。
- Position 中有 `x` 和 `y`。
- Orientation 是 quaternion，需要转成 `theta`。
- 用 Gaussian distribution 围绕初始 pose 采样。
- 初始 weights 全部设为 `1/M`。

### Low-Variance Resampling

- 用 cumulative weights 表示权重分布。
- 随机起点 `r ∈ [0, 1/M]`。
- 采样点间距固定为 `1/M`。
- 用 `np.searchsorted` 找对应 particle。
- 采样后 weights 重置为均匀分布。

### Implementation

- 共享数组必须 in-place 修改。
- 不能替换 `self.particles` 或 `self.weights`。
- `state_lock` 用来保护 shared state。
- `.copy()` 可以避免 in-place 写回时污染采样结果。

### ROS

- 测试前要 source ROS 和 workspace。
- `rospack find localization` 用来找到 package 路径。
- `rostest` 可以运行带 ROS node 的集成测试。
- ROS bag 可以回放 recorded topics。

### Submission

- 提交代码、write-up、路径图。
- tag 名字必须是 `submit-lab5`。
- push 时要 push main 和 tag。

## 16. 最短复习版

Lab 5 只需要记住一句话：

Particle Filter 用一堆 `[x, y, theta]` particles 表示机器人位置的概率分布；初始化时围绕 RViz 点击的 pose 用 Gaussian 采样，传感器更新后用 low-variance resampling 按权重复制高概率 particles，并且所有 shared NumPy arrays 都必须 in-place 修改。

## 17. 最终命令清单

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash

cd ~/mushr_ws/src/mushr478

python3 $(rospack find localization)/test/particle_initializer.py
python3 $(rospack find localization)/test/resample.py

rosrun localization download_bags.sh
rostest localization particle_filter.test bag_name:="full" rviz:="false" plot:="true"

mkdir -p localization/writeup
ls -lh localization/writeup/path_compare.png

git status
git add localization/src/localization/particle_filter.py \
        localization/src/localization/resampler.py \
        localization/writeup/lab5.md \
        localization/writeup/path_compare.png
git commit -m "Complete Lab 5 particle filter"
git tag submit-lab5
git push origin main submit-lab5
git show --no-patch --oneline submit-lab5
```

