# CS 6983 Lab 4 — LIDAR Sensor Model 完整复习笔记

> 主题：为 MuSHR 粒子滤波定位实现 **LIDAR Sensor Model**，并通过参数调优理解测量模型、似然、raycasting 与 particle weights 的关系。

---

## 1. Lab 4 的整体目标

Lab 4 完成粒子滤波 / HMM State Estimator 的第二个核心组件：

- Lab 3：Motion Model
- Lab 4：Sensor Model

Motion Model 回答：

> 已知上一时刻状态和控制输入，机器人下一时刻可能在哪里？

Sensor Model 回答：

> 已知一个假设位姿和地图，当前 LIDAR scan 在这个位姿下有多合理？

Sensor Model 的核心概率是：

\[
P(z_t \mid x_t)
\]

其中：

- \(x_t\)：机器人假设状态 / pose
- \(z_t\)：当前 LIDAR scan

粒子滤波会利用这个 likelihood 更新 particles 的权重：

- expected scan 与真实 scan 越接近 → weight 越高
- 差异越大 → weight 越低

---

## 2. LIDAR Scan 与 Conditional Independence

一次完整 LIDAR scan 可以写成：

\[
z_t=(z_t^1,z_t^2,\dots,z_t^K)
\]

其中 \(z_t^k\) 是第 \(k\) 根 beam 的测量距离。

Lab 假设给定 robot pose 后，各 beam 条件独立：

\[
P(z_t\mid x_t)=\prod_{k=1}^{K}P(z_t^k\mid x_t)
\]

因此 Lab 4 真正需要实现的是：

\[
P(z_t^k\mid x_t)
\]

也就是 **单根 LIDAR beam 的 observation probability**。

### Conditional Independence 的缺点

现实中相邻 beam 往往相关。例如多根 beam 同时打到同一面墙，它们并不是真正独立的。若仍把它们当作独立 evidence 相乘，可能对同一信息重复计数，导致模型 **overconfidence**。

常见相关来源：

- 同一面墙或障碍物
- sensor calibration error
- systematic noise
- reflection effects
- environmental effects

所以独立性假设主要是为了简化计算，并不是严格的物理事实。

---

## 3. Observed Range 和 Expected Range

这是 Lab 4 最重要的一组概念。

### Observed / measured range

记作：

\[
z
\]

表示 LIDAR 实际测得的距离。

### Expected / simulated range

记作：

\[
z^*
\]

表示如果机器人真的处在当前假设 pose，根据地图和 raycasting 应该测到的距离。

例如：

```text
地图预测墙在 50 pixels
实际 LIDAR 测到 48 pixels
```

那么：

```text
expected = 50
observed = 48
```

Sensor Model 就要判断：

> observed = 48 在 expected = 50 的情况下有多合理？

---

## 4. 单根 Beam 的四种 Sensor Model Mode

Lab 使用一个 mixture model：

\[
P(z\mid x)=
w_{hit}p_{hit}
+w_{short}p_{short}
+w_{max}p_{max}
+w_{rand}p_{rand}
\]

四个 component：

1. Hit
2. Short
3. Max
4. Random

---

## 5. Hit Mode

Hit 表示：

> LIDAR 正常测到了地图中的障碍物，但 measurement 存在 Gaussian noise。

如果 expected distance 是 50，实际可能得到 48、49、50、51、52，其中越接近 50 越合理。

公式：

\[
p_{hit}(z)=
\frac{1}{\sqrt{2\pi}\sigma_{hit}}
\exp\left(
-\frac12
\left(
\frac{z-z^*}{\sigma_{hit}}
\right)^2
\right)
\]

代码中的关键参数：

```text
hit_std = σ_hit
```

### hit_std 较小

Gaussian 更窄：

- 模型更严格
- 只有很接近 expected 的 reading 才有高概率
- likelihood peak 更集中

### hit_std 较大

Gaussian 更宽：

- 模型更宽容
- 偏离 expected 一些的 reading 也仍被接受
- likelihood 分布更平滑、更分散

---

## 6. `hit_std == 0` 的特殊情况

Gaussian 中有 \(1/\sigma\)，所以 `hit_std = 0` 会除零。

Lab 要求将其视为 Dirac Delta：

\[
p_{hit}=
\begin{cases}
1 & z=z^*\\
0 & z\neq z^*
\end{cases}
\]

代码：

```python
if self.hit_std == 0:
    p_hit = 1.0 if r == d else 0.0
```

这是官方 test 明确覆盖的 edge case。

---

## 7. Short Mode

Short 表示：

> 实际障碍物比地图预测位置更近。

例如：

```text
expected = 100
observed = 60
```

可能原因：

- 行人突然出现
- 临时障碍物
- 地图中没有记录的新物体

只有在：

\[
z<z^*
\]

时有效。

Lab 公式：

\[
p_{short}=
\frac{2(z^*-z)}{(z^*)^2}
\]

代码：

```python
if d > 0 and r < d:
    p_short = 2.0 * (d - r) / (d ** 2)
else:
    p_short = 0.0
```

`d > 0` 是为了避免 `d ** 2 == 0` 导致除零。

---

## 8. Max Mode

Max 表示 LIDAR 返回最大量程，可能来自：

- 没检测到障碍物
- sensor failure
- 无法正常反射
- measurement 被截断到最大距离

公式：

\[
p_{max}=\mathbb{I}(z=z_{max})
\]

代码：

```python
if r == max_r:
    p_max = 1.0
else:
    p_max = 0.0
```

### 最容易混淆的点

```text
max_r      = LIDAR 最大距离
self.z_max = Max component 的权重
```

所以正确的是：

```python
if r == max_r:
```

而不是：

```python
if r == self.z_max:
```

---

## 9. Random Mode

Random 表示：

> 无法由正常地图和 sensor behavior 解释的随机 / phantom reading。

Lab 使用 uniform distribution：

\[
p_{rand}=\frac{1}{z_{max}}
\]

对于：

\[
0\le z<z_{max}
\]

代码：

```python
if max_r > 0 and r < max_r:
    p_rand = 1.0 / max_r
else:
    p_rand = 0.0
```

注意 `r == max_r` 不属于 Random，而属于 Max。

---

## 10. 为什么需要 Mixture Model

真实 LIDAR reading 不可能永远只是 Gaussian noise。

一根 beam 可能：

- 正常击中障碍物 → Hit
- 被意外障碍物挡住 → Short
- 返回最大量程 → Max
- 出现异常值 → Random

因此用多个 component 混合比单纯 Gaussian 更能描述现实 sensor behavior。

---

## 11. 四个 Weight 的含义

代码中的：

```python
self.z_hit
self.z_short
self.z_max
self.z_rand
```

对应 mixture weights：

```text
w_hit
w_short
w_max
w_rand
```

### `z_hit` 增大

更相信实际 LIDAR 应该和地图 raycast prediction 接近。

通常：

- 正确 pose 更突出
- 错误 pose 更容易被压低

### `z_short` 增大

更能接受：

```text
observed < expected
```

即临时障碍物等情况。

### `z_max` 增大

更能接受 max-range reading。

### `z_rand` 增大

对异常 / 不可解释 reading 更宽容。

通常会让：

- likelihood distribution 更平
- 更多 pose 留下非零概率
- localization discrimination 下降

---

## 12. Precomputed Sensor Model Table

Lab 4 不在每次收到 LIDAR scan 时重新计算全部 probability，而是提前建立二维 lookup table。

因为 simulation 中 range 是整数 pixel，所以所有 `(observed, expected)` 组合是有限的。

### Table Shape

如果：

```python
max_r = 123
```

那么：

```python
table.shape == (124, 124)
```

一般为：

```text
(max_r + 1, max_r + 1)
```

### Row / Column 含义

```python
prob_table[r, d]
```

其中：

```text
r = real / observed measurement
d = expected / simulated measurement
```

所以：

\[
prob\_table[r,d]=P(r\mid d)
\]

必须牢记：

```text
row    = observed
column = expected
```

---

## 13. 为什么 Precompute

实时粒子滤波可能有：

```text
大量 particles × 大量 LIDAR beams
```

如果每次都重新计算 Gaussian、Short、Max、Random，代价很大。

precompute 后只需：

```python
prob_table[observed, expected]
```

直接 lookup。

核心思想：

> **用内存换计算时间。**

---

## 14. Column Normalization

Lab 要求 `prob_table` 每一列和为 1。

固定 expected distance \(d\) 后：

\[
\sum_r P(r\mid d)=1
\]

NumPy：

```python
prob_table /= np.sum(
    prob_table,
    axis=0,
    keepdims=True
)
```

### 为什么是 `axis=0`

二维数组中：

```text
rows    = observed
columns = expected
```

`axis=0` 表示沿 rows 求和，因此得到每一列的总和。

---

## 15. 为什么某些情况应该得到 NaN

假设：

```text
max_r = 0
```

且只有 `z_short > 0`。

唯一组合是：

```text
r = 0
d = 0
```

但 Short 要求 `r < d`，因此所有 probability 都是 0。

normalize 时：

```text
0 / 0 → NaN
```

官方 test 反而要求这里得到 NaN，因为这种配置无法形成合法 probability distribution。

因此不能擅自把 undefined distribution 强行改成 0 或 1。

可以用：

```python
with np.errstate(divide="ignore", invalid="ignore"):
```

关闭 warning，但不改变 NaN 结果。

---

## 16. 核心实现框架

真正需要记住的是结构：

```python
for expected in all_expected_ranges:
    for observed in all_observed_ranges:
        compute p_hit
        compute p_short
        compute p_max
        compute p_rand

        prob_table[observed, expected] = (
            z_hit * p_hit
            + z_short * p_short
            + z_max * p_max
            + z_rand * p_rand
        )

normalize each column
```

---

## 17. Raycasting 在 Sensor Model 中的作用

Sensor Model 必须知道：

> 如果某个 particle 的 pose 是真的，LIDAR 应该看到什么？

MuSHR 通过 `range_libc` 做 raycasting：

```text
particle pose
      ↓
map + raycasting
      ↓
expected LIDAR scan
      ↓
compare with observed scan
      ↓
sensor likelihood
      ↓
particle weight
```

---

## 18. Sensor Model 如何更新 Particle Weight

对于每个 particle：

1. 根据 particle pose 做 raycasting
2. 得到 expected scan
3. 与真实 observed scan 比较
4. 使用 Sensor Model 计算 likelihood
5. 更新 particle weight

如果：

```text
expected scan ≈ observed scan
```

则：

```text
weight ↑
```

否则：

```text
weight ↓
```

---

## 19. 为什么可能出现多个高概率区域

地图可能具有 symmetry。

例如：

- 两条类似走廊
- 重复房间结构
- 大块相似墙面

多个不同 pose 可能产生几乎相同的 scan。

所以：

\[
P(x_t\mid z_t)
\]

可以是 multi-modal 的。

这不是 bug，而是 sensor ambiguity。

---

## 20. 为什么会出现 Likelihood Streak

如果环境沿某个方向变化很小，robot 沿这个方向移动时 scan 仍可能相似。

于是很多相邻 pose 都得到较高 likelihood，图中可能形成：

```text
vertical streak
horizontal streak
```

走廊是典型例子。

---

## 21. Sensor Model Visualization

运行：

```bash
rosrun localization make_sensor_model_likelihood_plot
```

得到 `Sensor model likelihood` 图。

颜色含义：

```text
亮色 → likelihood 高
暗色 → likelihood 低
```

Sensor Model 本身计算：

\[
P(z_t\mid x_t)
\]

而 visualization 更直观地表现：

\[
P(x_t\mid z_t)
\]

也就是：

> 给定当前 LIDAR scan，机器人可能在哪里？

---

## 22. Lab 4 实际 Parameter Tuning 过程

### sm1 — Default

```yaml
sensor_params:
  hit_std:    1.0
  z_hit:      0.5
  z_short:    0.05
  z_max:      0.05
  z_rand:     0.5
```

观察：

- 高 likelihood 区域比较宽
- 右侧出现较长的 vertical region
- `z_hit` 和 `z_rand` 一样大，模型对随机 reading 较宽容

### sm2 — 强化 Hit，减少 Random

```yaml
sensor_params:
  hit_std:    1.0
  z_hit:      0.8
  z_short:    0.05
  z_max:      0.05
  z_rand:     0.2
```

调整：

```text
z_hit:  0.5 → 0.8
z_rand: 0.5 → 0.2
```

效果：

- 更相信 raycast prediction
- 减少 unexplained random measurement 的影响
- high-probability region 更集中

### sm3 — 缩小 Hit Gaussian

最终：

```yaml
sensor_params:
  hit_std:    0.5
  z_hit:      0.8
  z_short:    0.05
  z_max:      0.05
  z_rand:     0.2
```

调整：

```text
hit_std: 1.0 → 0.5
```

效果：

- Gaussian 更窄
- 模型更严格要求 observed ≈ expected
- likelihood peak 进一步集中

### Tuning 的正确思维

不要随便试数字，而要形成：

```text
现象 → 原因假设 → 改一个/少数参数 → 观察结果
```

例如：

```text
likelihood 太分散
→ random component 可能过强
→ z_rand ↓, z_hit ↑
→ 正确区域更突出
```

再例如：

```text
peak 仍不够集中
→ Hit Gaussian 太宽
→ hit_std ↓
→ peak 更尖锐
```

---

## 23. ROS 环境初始化

如果新 Terminal 出现：

```text
rospack: command not found
```

通常不是没安装，而是没有 source 环境。

运行：

```bash
source /opt/ros/noetic/setup.bash
source ~/mushr_ws/devel/setup.bash
```

第一条加载 ROS Noetic；第二条加载自己的 Catkin workspace。

检查：

```bash
rospack find localization
```

应该找到：

```text
~/mushr_ws/src/mushr478/localization
```

---

## 24. 官方 Sensor Model Tests

运行：

```bash
python3 $(rospack find localization)/test/sensor_model.py
```

最终成功结果：

```text
TESTS: 6
ERRORS: 0
FAILURES: 0
RESULT: SUCCESS
```

六个重要 tests：

```text
test_rejects_invalid_params
test_cache_shape_is_correct
test_cache_is_probability
test_compute_sensor_model_at_min
test_sensor_model_hit_symmetric
test_compute_sensor_model_at_max
```

### 各 test 检查什么

- `rejects_invalid_params`：所有 weights 都为 0 时 model 无定义，应 `ValueError`
- `cache_shape`：table 必须是 `(max_r+1, max_r+1)`
- `cache_is_probability`：每列 sum 为 1
- `at_min / at_max`：检查 Short、Random、Max、Hit 的边界行为
- `hit_symmetric`：Gaussian Hit table 应具有中心对称性质

---

## 25. 为什么 Hit Table 是 Centrosymmetric

Pure Gaussian Hit Model 只依赖：

\[
(r-d)^2
\]

所以：

```text
r 比 d 小 N
```

和：

```text
r 比 d 大 N
```

概率相同。

因此 Hit table 会呈现中心对称。

---

## 26. ROS Visualization 启动流程

本次使用：

```bash
roslaunch cse478 teleop.launch \
  map:='$(find cse478)/maps/shapes_world_small.yaml' \
  initial_x:=9 \
  initial_y:=9 \
  initial_theta:=0
```

最终 tuning pose：

```text
[9, 9, 0]
```

为了公平比较 `sm1 / sm2 / sm3`，应保持：

```text
same map
same pose
same scan condition
```

否则无法判断变化来自参数还是 robot pose。

---

## 27. RViz 要记住什么

RViz 用于：

- 看 Map
- 看 RobotModel
- 看 LaserScan
- 看 TF
- 检查 robot pose

常见设置：

```text
Fixed Frame = map
```

常见 Displays：

```text
Map
RobotModel
LaserScan
TF
```

`teleop.launch` 出现的小 Tk 窗口只是 keyboard teleoperation interface，不是 RViz。

RViz 可以单独启动：

```bash
rviz
```

或：

```bash
rosrun rviz rviz
```

---

## 28. Lab 3 + Lab 4 的完整 Particle Filter Pipeline

把 Motion Model 和 Sensor Model 连起来：

```text
上一时刻 particles
       ↓
Motion Model
       ↓
预测新的 particle states
       ↓
地图 + raycasting
       ↓
每个 particle 的 expected LIDAR
       ↓
真实 LIDAR measurement
       ↓
Sensor Model
       ↓
particle likelihood / weights
       ↓
Resampling
       ↓
新的 particle distribution
```

### Motion Model

\[
P(x_t\mid x_{t-1},u_t)
\]

回答：

> robot 根据 control 可能移动到哪里？

### Sensor Model

\[
P(z_t\mid x_t)
\]

回答：

> 如果 robot 在这里，现在的 sensor reading 合不合理？

可以记成：

```text
Motion Model = Prediction
Sensor Model = Correction / Measurement Update
```

---

## 29. Sensor Model 与 Bayes Rule

人更容易理解的是：

\[
P(x_t\mid z_t)
\]

即：

> 看到了这个 scan 后，robot 在哪里？

但 Sensor Model 直接计算：

\[
P(z_t\mid x_t)
\]

Bayes Rule：

\[
P(x_t\mid z_t)
=
\frac{P(z_t\mid x_t)P(x_t)}{P(z_t)}
\]

Particle Filter 实际上就是用：

```text
prior particle distribution
× sensor likelihood
→ posterior
```

---

## 30. 实现时最容易犯的错误

### 错误 1：Row / Column 写反

正确：

```python
prob_table[observed, expected]
```

### 错误 2：把 `self.z_max` 当 maximum sensor range

正确：

```text
self.z_max = weight
max_r      = max sensor range
```

### 错误 3：没处理 `hit_std == 0`

会导致 divide-by-zero。

### 错误 4：Short 没检查 `d > 0`

会导致 `(d ** 2)` 除零。

### 错误 5：Random 错误包含 `r == max_r`

Lab 定义是：

\[
0\le r<max_r
\]

### 错误 6：Normalize rows 而不是 columns

正确：

```python
axis=0
```

### 错误 7：把 undefined distribution 强制修成 0 或 1

某些官方 test 期望 NaN。

---

## 31. Debugging 思路

如果 `cache_shape` 失败：

```text
检查 shape == (max_r + 1, max_r + 1)
```

如果 `cache_is_probability` 失败：

```text
检查 column normalization
检查 axis=0
```

如果 `hit_symmetric` 失败：

- 检查 Gaussian formula
- 检查 observed / expected 是否写反
- 检查 Hit 是否被错误截断

如果 `compute_at_max` 失败：

- 检查 `r == max_r`
- 检查 Random 是否错误包含 max
- 检查 Short 是否错误在 `r == d` 生效

如果出现 divide-by-zero：

检查：

```text
hit_std == 0
expected == 0
max_r == 0
```

---

## 32. Git：Staged、Committed、Pushed 的区别

这次 Lab 中一个很重要的 Git 知识点：

如果 `git status` 显示：

```text
Changes to be committed:
```

只表示文件已经 `git add`，还没有进入 Git history。

完整流程：

```text
Working Directory
      ↓ git add
Staging Area
      ↓ git commit
Local Repository
      ↓ git push
Remote Repository
```

所以：

```text
git add ≠ git commit
git commit ≠ git push
```

如果文件只是 staged，却执行：

```bash
git push origin main
```

可能看到：

```text
Everything up-to-date
```

因为 push 只上传 commits，不上传 staging area。

---

## 33. Git Tag 的本质

Tag 指向一个具体 commit。

因此：

```bash
git tag submit-lab4
```

只会标记当前 `HEAD`。

如果最新 Lab 文件还没 commit，tag 就会错误地指向旧 commit。

正确顺序：

```bash
git add ...
git commit -m "Complete Lab 4 tuning and writeup"
git push origin main
git tag submit-lab4
git push origin submit-lab4
```

如果 tag 打错：

```bash
git tag -d submit-lab4
git push origin :refs/tags/submit-lab4
git tag submit-lab4
git push origin submit-lab4
```

验证：

```bash
git log --oneline -3
git show --no-patch --oneline submit-lab4
```

如果最新 commit hash 和 tag 指向的 hash 一样，说明 submission 正确。

最终状态应是：

```text
nothing to commit, working tree clean
```

---

## 34. 不要提交 `__pycache__`

Python 运行后可能生成：

```text
__pycache__/
*.pyc
```

这是 bytecode cache，通常不应提交。

可以删除：

```bash
rm -rf path/to/__pycache__
```

更好的项目设置是 `.gitignore`：

```gitignore
__pycache__/
*.pyc
```

---

## 35. Lab 4 最终文件

主要修改 / 新增：

```text
localization/
├── config/
│   └── parameters.yaml
├── src/localization/
│   └── sensor_model.py
└── writeup/
    ├── lab4.md
    ├── sm1.png
    ├── sm2.png
    └── sm3.png
```

最终 tuning 参数：

```yaml
sensor_params:
  hit_std:    0.5
  z_hit:      0.8
  z_short:    0.05
  z_max:      0.05
  z_rand:     0.2
```

注意：这些值是针对本次 simulator / map / reference 得到的 reasonable configuration，不是所有机器人和环境下的普适最优值。

---

## 36. 最重要的数学公式

### Full Scan

\[
P(z_t\mid x_t)=\prod_k P(z_t^k\mid x_t)
\]

### Mixture Sensor Model

\[
P(z\mid x)=
w_{hit}p_{hit}
+w_{short}p_{short}
+w_{max}p_{max}
+w_{rand}p_{rand}
\]

### Hit

\[
p_{hit}=\frac{1}{\sqrt{2\pi}\sigma}
e^{-\frac12((z-z^*)/\sigma)^2}
\]

### Short

\[
p_{short}=\frac{2(z^*-z)}{(z^*)^2},\quad z<z^*
\]

### Max

\[
p_{max}=\mathbb{I}(z=z_{max})
\]

### Random

\[
p_{rand}=\frac{1}{z_{max}},\quad 0\le z<z_{max}
\]

---

## 37. 最容易考的 Concept Questions

### 为什么 Sensor Model 需要多个 modes？

因为真实 LIDAR reading 的来源不只有 Gaussian noise，还可能有 unexpected obstacle、max-range failure 和 random reading。

### 为什么可以 precompute？

因为 simulator 中 range 是离散整数 pixel，所有 `(observed, expected)` 组合有限。

### 为什么每一列 normalize？

固定 expected measurement 后，所有 possible observed measurements 必须构成一个 probability distribution。

### 为什么降低 `hit_std` 会让 peak 更尖？

因为 Gaussian variance 变小，模型只接受更接近 expected 的 reading。

### 为什么 `z_rand` 太大会降低定位能力？

因为 predicted scan 即使与 real scan 不匹配，也不会被惩罚太多，不同 pose 的 likelihood 差异变小。

### 为什么 Independence Assumption 可能导致 overconfidence？

因为 correlated beams 被当作多份 independent evidence 重复相乘。

### 为什么 symmetry 会产生多个 modes？

因为多个不同 pose 可能产生几乎相同的 LIDAR scan。

---

## 38. 一句话总结 Lab 4

> **Lab 4 的核心，就是用 Hit、Short、Max、Random 四种情况构成的概率模型，判断真实 LIDAR scan 和某个假设 robot pose 的 raycast scan 有多匹配，并利用这个 likelihood 给粒子滤波中的 particles 重新赋权。**

---

## 39. 和 Lab 3 连起来记

```text
Lab 3 — Motion Model
Where could the robot move?

Lab 4 — Sensor Model
Which predicted location best explains what the robot sees?
```

进一步：

```text
Motion Model = Prediction
Sensor Model = Correction
```

它们共同构成 Particle Filter Localization。

---

## 40. 最终复习 Checklist

完成 Lab 4 后应能解释：

- [ ] Sensor Model 计算什么
- [ ] \(P(z_t\mid x_t)\) 的含义
- [ ] observed 和 expected LIDAR range 的区别
- [ ] Hit / Short / Max / Random 四个 modes
- [ ] 每个 mode 对应的现实情况
- [ ] `hit_std` 控制什么
- [ ] `z_hit / z_short / z_max / z_rand` 控制什么
- [ ] 为什么需要 mixture model
- [ ] 为什么可以 precompute
- [ ] `prob_table[r,d]` 的 row / column 含义
- [ ] 为什么 normalize columns
- [ ] 为什么 `hit_std=0` 要特殊处理
- [ ] 为什么某些 undefined distribution 会得到 NaN
- [ ] raycasting 在 Sensor Model 中的作用
- [ ] Sensor Model 如何更新 particle weight
- [ ] 为什么环境 symmetry 会产生多个 likelihood modes
- [ ] conditional independence assumption 的缺点
- [ ] `max_r` 和 `self.z_max` 的区别
- [ ] 为什么 `z_rand` 太大会让 localization 变模糊
- [ ] 为什么降低 `hit_std` 会让 likelihood 更集中
- [ ] 新 Terminal 为什么要 source ROS 和 workspace
- [ ] staging、commit、push、tag 的区别
- [ ] 为什么 tag 必须在最终 commit 之后创建
- [ ] 如何验证 `submit-lab4` 指向正确 commit

---

## Related Notes

建议在 Obsidian 中和这些笔记互相链接：

- [[Particle Filter]]
- [[Motion Model]]
- [[Sensor Model]]
- [[Low-Variance Resampling]]
- [[Gaussian Distribution]]
- [[Bayes Rule]]
- [[Hidden Markov Model]]
- [[LIDAR]]
- [[Ray Casting]]
- [[ROS]]
- [[RViz]]

---

## Quick Mental Model

```text
REAL LIDAR
    │
    │ observed scan
    ▼
┌───────────────────────┐
│     SENSOR MODEL      │
│                       │
│  Hit                  │
│  Short                │
│  Max                  │
│  Random               │
└──────────┬────────────┘
           │ compare
           │
           ▲
           │ expected scan
           │
     MAP + RAYCASTING
           ▲
           │
       PARTICLE POSE

           ↓

     likelihood / weight

           ↓

       RESAMPLING
```

核心：

> **Particle Filter 不需要直接知道机器人在哪里。它维护很多可能的位置，然后通过 Motion Model 预测、Sensor Model 打分、Resampling 淘汰低概率粒子，逐渐逼近真实位置。**
