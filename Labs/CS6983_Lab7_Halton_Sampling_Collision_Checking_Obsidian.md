---
title: "Lab 07 - Halton Sampling 与 State Collision Checking"
aliases:
  - Lab 7
  - Lab7 知识点总结
  - Halton Sampling and State Validity
tags:
  - robotics
  - motion-planning
  - cs6983
  - python
  - numpy
  - halton
type: study-note
course: CS 6983
lab: 7
status: completed
---

# Lab 07：Halton Sampling 与 State Collision Checking

> [!abstract] 本 Lab 的核心
> 在配置空间中生成候选状态，再保留边界内、没有碰撞的状态，为后续 PRM 路线图提供顶点。Q1 实现 Halton 序列和坐标缩放，Q2 实现批量状态合法性检测。

本笔记依据对话中的 Lab 7 作业说明、完整 `samplers.py` 与 `problems.py` starter code、实际采用的实现、测试输出、绘图和 Git 提交记录整理。沿用 Lab 9 笔记的复习结构。计算示例、复杂度分析与自测题为学习补充。本次整理未重新运行 MuSHR/ROS 环境。

## 阅读顺序

1. 第 1～3 节理解 C-space、PRM 和采样方法。
2. 第 4～6 节掌握 Halton 计算、生成器及缩放。
3. 第 7～9 节掌握碰撞检测、坐标转换与 NumPy。
4. 第 10～15 节查看测试记录、易错点、自测和复习清单。

关联笔记：[[Configuration Space]]、[[Halton Sampling]]、[[Collision Checking]]、[[PRM]]、[[Graph Search]]、[[CS6983_Lab8_PRM_Dijkstra_Obsidian|Lab 8]]、[[CS6983_Lab9_Lazy_PRM_Shortcutting_LazySP_Obsidian|Lab 9]]。

双向链接可以按自己的 Obsidian 文件名调整。笔记中的原作业图片文件名仅用于说明，正文不依赖额外图片即可阅读。

## 1. Lab 7 在运动规划中的位置

```mermaid
flowchart TD
    A["定义配置空间与地图"] --> B["Halton 生成候选状态"]
    B --> C{"状态在范围内且无碰撞？"}
    C -->|否| B
    C -->|是| D["保留为 Roadmap 顶点"]
    D --> E["Lab 8：连接、验证边并搜索"]
    E --> F["Lab 9：延迟检测与路径优化"]
```

| Lab | 主要工作 | 本 Lab 为它准备什么 |
| --- | --- | --- |
| Lab 7 | 采样、状态合法性检测 | 合法的配置点 |
| Lab 8 | 构建 Roadmap，Dijkstra 搜索 | 使用合法点建立图 |
| Lab 9 | Lazy PRM、Shortcutting、LazySP | 复用状态及边碰撞检测 |

### 1.1 本次任务与提交文件

| 任务 | 文件 | 需要完成的内容 |
| --- | --- | --- |
| Q1 | `planning/src/planning/samplers.py` | `compute_sample()` 与 `sample()` 缩放 |
| Q2 | `planning/src/planning/problems.py` | `PlanarProblem.check_state_validity()` 的两个区域 |
| 报告 | `planning/writeup/lab7.md` | Halton 与伪随机均匀采样的区别，以及 PRM 优势 |
| 图 1 | `planning/writeup/halton_empty.png` | 空地图中的 100 个 Halton 点 |
| 图 2 | `planning/writeup/halton_map1.png` | map1 中的 100 个无碰撞 Halton 点 |

本次完成的是两个类中的四处填空。Roadmap、Dijkstra 和路径后处理在后续 Lab 学习。

## 2. 前置知识：Configuration Space

### 2.1 Configuration 与 State

Configuration 是描述机器人配置的一组变量。本项目的状态数组也用来存储这些配置。

| 空间 | 配置 | 含义 |
| --- | --- | --- |
| $\mathbb{R}^2$ | $q=(x,y)$ | 平面位置 |
| $SE(2)$ | $q=(x,y,\theta)$ | 平面位置和朝向 |

本 Lab 的主要实验使用 R2 点机器人。`check_state_validity()` 的接口允许输入 N×2 或 N×3 数组，实际检测 x、y 的边界和地图单元格。

- $C$ 表示配置空间。
- $C_{obs}$ 表示导致碰撞的配置集合。
- $C_{free}$ 表示没有碰撞的配置集合。

机器人有实际尺寸时，配置空间障碍物通常还要体现机器人形状。本 Lab 已明确采用点机器人近似，因此直接查询点所在的地图单元格。

### 2.2 `extents` 表示什么

Sampler 中 `extents` 的形状为 D×2，每行是一维的下界和上界。

```python
extents = np.array([
    [-5.0, 5.0],   # x 的范围
    [0.0, 9.0],    # y 的范围
])
```

因此合法坐标范围是：

$$-5 \le x < 5, \qquad 0 \le y < 9$$

| 表达式 | 结果 |
| --- | --- |
| `extents[0]` | x 的下界、上界 |
| `extents[1]` | y 的下界、上界 |
| `extents[:, 0]` | 所有维度的下界 |
| `extents[:, 1]` | 所有维度的上界 |

> [!important] 半开区间
> 合法范围是 `[lower, upper)`，下界包含，上界排除。若地图宽度为 10，有效列索引为 0～9，因此 `x == 10` 必须被拒绝。

### 2.3 地图中 True 的含义

`permissible_region` 是一个布尔数组，形状为 `(height, width)`。

- `True` / 1 表示该单元格可以通行。
- `False` / 0 表示该单元格不可通行。
- 数组访问顺序为 `[row, column]`，对应 `[y, x]`。

## 3. 三种采样方法

### 3.1 为什么需要采样

连续空间中有无限多个配置。PRM 用有限数量的合法配置构建图，再在图中找路。

采样覆盖影响路线图能否表示重要区域。如果大量点聚集在同一处，而狭窄通道附近几乎没有点，即使空间中存在路径，有限路线图也可能无法连接起终点。

### 3.2 Halton、Random 与 Lattice

| 方法 | 生成方式 | 有限样本下的特点 | 本项目的实现 |
| --- | --- | --- | --- |
| Random | 用伪随机数生成均匀分布样本 | 可能有聚集或空白区域 | `np.random.uniform()` |
| Halton | 用互质进制生成低差异确定性序列 | 倾向于更均匀地覆盖空间 | 本次 Q1 |
| Lattice | 按规则格点生成配置 | 点排列规则 | starter code 已提供 |

Quasi-random 在这里指低差异的确定性序列。Pseudorandom 则由算法模拟随机采样。固定随机种子也能让伪随机实验复现，Halton 的覆盖规律来自序列本身的构造。

### 3.3 Halton 对 PRM 的帮助和边界

- 相同数量的候选样本通常具有更均匀的空间覆盖。
- 可以减少有限随机采样造成的聚集与大块未覆盖区域。
- 确定性的样本便于比较代码改动和复现实验。
- 不同坐标边界可以通过线性缩放统一处理。

Halton 的覆盖性质针对所采样的区域。障碍物会使样本被过滤，自由空间中的覆盖也会受地图形状影响。狭窄通道、样本数和连接规则仍然影响是否找到路径。Halton 的使用本身不能保证有限 PRM 连通或获得连续空间全局最优路径。

## 4. Q1：单个 Halton 数值怎样计算

### 4.1 Radical inverse 的公式

将正整数 n 写成 base 为 b 的形式：

$$n=a_0+a_1b+a_2b^2+\cdots+a_mb^m$$

其中 $a_0$ 是最低位。对应的 radical inverse 为：

$$\phi_b(n)=\frac{a_0}{b}+\frac{a_1}{b^2}+\cdots+\frac{a_m}{b^{m+1}}$$

算法从整数的最低位开始取数字，将其依次放到小数点后。

### 4.2 示例：n=5、base=2

$$5=101_2$$

$$\phi_2(5)=0.101_2=\frac12+\frac04+\frac18=0.625$$

| 轮次 | 当前 index | `index % 2` | fraction | 本轮增加 | 累计 result | 更新后的 index |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 5 | 1 | 1/2 | 1/2 | 0.5 | 2 |
| 2 | 2 | 0 | 1/4 | 0 | 0.5 | 1 |
| 3 | 1 | 1 | 1/8 | 1/8 | 0.625 | 0 |

### 4.3 示例：n=5、base=3

$$5=12_3, \qquad \phi_3(5)=0.21_3=\frac23+\frac19=\frac79$$

注意整数写法 `12` 中最低位是 2，因此它成为小数的第一位。

### 4.4 本次实际函数

```python
def compute_sample(self, index, base):
    # starter code 已有：排除序列开头的 0
    index += 1

    # BEGIN Lab 7, Q1
    result = 0.0
    fraction = 1.0 / base

    while index > 0:
        digit = index % base
        result += digit * fraction
        index //= base
        fraction /= base

    return result
    # END Lab 7, Q1
```

| 代码 | 含义 |
| --- | --- |
| `index += 1` | 本课程函数把输入 index 映射为正整数 n=index+1 |
| `result = 0.0` | 累积结果 |
| `fraction = 1.0 / base` | 第一位的权重为 1/base |
| `index % base` | 取出当前最低位 |
| `index //= base` | 去掉当前最低位 |
| `fraction /= base` | 下一位权重再除以 base |

> [!warning] 数学 n 与代码 index
> 本项目 `compute_sample(index, base)` 计算的是 $\phi_b(index+1)$。例如得到 $\phi_2(5)=0.625$ 的调用是 `compute_sample(4, 2)`。

### 4.5 快速检查表

| 函数传入 index | 实际 n | base=2 的结果 | base=3 的结果 |
| ---: | ---: | ---: | ---: |
| 0 | 1 | 1/2 | 1/3 |
| 1 | 2 | 1/4 | 2/3 |
| 2 | 3 | 3/4 | 1/9 |
| 3 | 4 | 1/8 | 4/9 |
| 4 | 5 | 5/8 | 7/9 |

## 5. 多维 Halton 与生成器

### 5.1 每个维度使用不同进制

二维样本可以表示为：

$$q_n=(\phi_2(n),\phi_3(n))$$

三维样本可以表示为：

$$q_n=(\phi_2(n),\phi_3(n),\phi_5(n))$$

starter code 提供：

```python
primes = [2, 3, 5, 7, 11, 13]
```

各维度使用互质进制有助于避免坐标之间直接重复。若二维的两个坐标都使用相同进制和相同 n，就会有 x=y，样本集中到单位正方形对角线上。

### 5.2 课程代码为什么不是从第一个点开始

```python
self.index = self.primes[self.dim]
self.gen = self.make_generator()
```

二维时 `self.dim == 2`，所以 `self.index == 5`。再加上 `compute_sample()` 内部的 `index += 1`，第一个样本使用 n=6。

| 输出次序 | self.index | 实际 n | x，base=2 | y，base=3 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 5 | 6 | 3/8 | 2/9 |
| 2 | 6 | 7 | 7/8 | 5/9 |
| 3 | 7 | 8 | 1/16 | 8/9 |

例如在 `[0,10) × [0,10)` 中，第一个点为 `(3.75, 20/9)`。老师的代码主动跳过了部分初始项，绘图点位也取决于此初始化。

### 5.3 `make_base_generator()`

```python
def make_base_generator(self, base):
    while True:
        yield self.compute_sample(self.index, base)
```

`yield` 产生一个值并暂停函数。下一次请求时从暂停处继续。该函数始终读取共享的 `self.index`，自身不增加它。

### 5.4 `make_generator()`

```python
def make_generator(self):
    seqs = [self.make_base_generator(p) for p in self.primes[:self.dim]]
    for x in zip(*seqs):
        yield np.array(x)
        self.index += 1
```

执行顺序如下：

1. 为每个维度创建一个 base generator。
2. `zip(*seqs)` 从所有维度各取一个数，这一组数使用相同的 `self.index`。
3. 组合成一个 D 维点并 `yield` 给调用者。
4. 下一次继续执行这个生成器时，先把 `self.index` 加 1，再生成下一点。

如果在每个 base generator 中都增加 index，同一个点的不同维度会使用不同序号，导致参考序列不一致。

### 5.5 分批调用时如何保持连续

`self.gen` 保存在采样器对象中。先调用 `sample(3)`，再调用 `sample(2)`，会继续取后面两个点。它应当与同一个初始配置下新采样器调用 `sample(5)` 的五个点一致。

`yield` 后的 index 更新可能在下一次取值时才执行。因此不要仅观察一次调用结束后的 `self.index`，就推断序列是否漏了更新。应比较实际输出点序列。

## 6. Q1：从单位区间缩放到配置空间

### 6.1 线性缩放公式

对单位区间内的 u，下界为 l，上界为 h：

$$q=l+u(h-l)$$

- u=0 对应下界 l。
- u 趋近 1 时 q 趋近上界 h。
- 本课程 Halton 从正整数开始，数学上生成的值处于 `(0,1)`。

以 x∈[-5,5)、y∈[0,9) 为例，若原始样本为 `(0.625,1/3)`：

$$x=-5+0.625(5-(-5))=1.25$$

$$y=0+\frac13(9-0)=3$$

### 6.2 完整的 `sample()`

```python
def sample(self, num_samples):
    batch = np.empty((num_samples, self.dim))
    for i, x in zip(range(num_samples), self.gen):
        batch[i, :] = x

    # BEGIN Lab 7, Q1
    lower = self.extents[:, 0]
    upper = self.extents[:, 1]
    return lower + batch * (upper - lower)
    # END Lab 7, Q1
```

`np.empty()` 分配未初始化的数组，本代码随后逐行填入全部样本。返回前必须完成填充。

### 6.3 Broadcasting 怎样工作

| 数组 | 形状 |
| --- | --- |
| batch | `(N, D)` |
| lower | `(D,)` |
| upper-lower | `(D,)` |
| 缩放结果 | `(N, D)` |

NumPy 将长度为 D 的上下界向量用于 batch 的每一行。乘法是逐元素缩放，每个维度使用自己的区间宽度。

只写 `batch * upper` 在下界为 0 的部分情况中可能正确，但下界非零时就错了。只加 lower 而不乘区间宽度，同样无法覆盖目标空间。

## 7. Q2：状态合法性检测

### 7.1 接口与判定条件

```python
valid = problem.check_state_validity(states)
```

| 输入/输出 | 形状 | 含义 |
| --- | --- | --- |
| states | `(N, D)` | 一批配置，D 为 2 或 3 |
| valid | `(N,)`，dtype=bool | 每个输入配置对应一个检测结果 |

本 Lab 的点位置有效性可以写成：

$$valid(q)=in\_bounds(x,y)\land permissible\_region[y_{pixel},x_{pixel}]$$

必须先确定候选点在边界内，再读取对应地图单元格。

### 7.2 第一处实现：半开边界

```python
x = states[:, 0]
y = states[:, 1]
valid = np.ones_like(x, dtype=bool)

# BEGIN Lab 7, Q2
x_min, x_max = self.extents[0]
y_min, y_max = self.extents[1]

valid &= (x >= x_min) & (x < x_max)
valid &= (y >= y_min) & (y < y_max)
# END Lab 7, Q2
```

`valid &= condition` 将已有结果与新条件逐元素取 AND。x 合法但 y 越界的点也会得到 False。

数组布尔表达式使用 `&`，并给比较式加括号。Python 的 `and` 不适合直接合并多元素 NumPy 布尔数组。

### 7.3 第二处实现：仅检查边界内的点

starter code 在两处填空之间完成坐标转换：

```python
if self.map_info is not None:
    utils.world_to_map(states, self.map_info)
```

然后填入：

```python
# BEGIN Lab 7, Q2
x_pixels = x[valid].astype(int)
y_pixels = y[valid].astype(int)
valid[valid] = self.permissible_region[y_pixels, x_pixels]
# END Lab 7, Q2
```

最后由已有代码把坐标单位转换回去：

```python
if self.map_info is not None:
    utils.map_to_world(states, self.map_info)

return valid
```

### 7.4 完整函数，便于对照

```python
def check_state_validity(self, states):
    x = states[:, 0]
    y = states[:, 1]
    valid = np.ones_like(x, dtype=bool)

    x_min, x_max = self.extents[0]
    y_min, y_max = self.extents[1]
    valid &= (x >= x_min) & (x < x_max)
    valid &= (y >= y_min) & (y < y_max)

    if self.map_info is not None:
        utils.world_to_map(states, self.map_info)

    x_pixels = x[valid].astype(int)
    y_pixels = y[valid].astype(int)
    valid[valid] = self.permissible_region[y_pixels, x_pixels]

    if self.map_info is not None:
        utils.map_to_world(states, self.map_info)

    return valid
```

这段省略原 docstring 和解释性注释，仅用于复习。实际修改保留 starter code 的其他部分。

## 8. 坐标转换与 NumPy 的关键细节

### 8.1 世界坐标与像素坐标

在本代码允许的零地图旋转前提下，若地图原点为 `(origin_x, origin_y)`、分辨率 r 为每格的米数：

$$x_{pixel}=\frac{x_{world}-origin_x}{r},\qquad y_{pixel}=\frac{y_{world}-origin_y}{r}$$

世界范围由原点、分辨率和地图宽高决定。`PlanarProblem.__init__()` 已计算世界坐标中的 extents，`world_to_map()` 提供像素坐标转换。

| 阶段 | 所用坐标 |
| --- | --- |
| 范围检查 | 与 `self.extents` 一致的原始坐标 |
| `map_info` 存在时执行 `world_to_map` | 转成像素坐标 |
| `permissible_region[y, x]` | 使用整数像素索引 |
| 函数末尾 | 转回调用者原来的单位 |

当 `map_info is None` 时，输入位置直接按地图格子坐标解释，无需单位转换。

### 8.2 转换示例

假设地图宽 4 格、高 3 格，原点为 `(-2, 10)`，分辨率为 `0.5 m/pixel`。

$$x\in[-2,0),\qquad y\in[10,11.5)$$

状态 `(-1.2,10.7)` 转换为：

$$x_{pixel}=1.6,\qquad y_{pixel}=1.4$$

转为整数后访问 `permissible_region[1,1]`。状态 `(0,10.7)` 恰好处于 x 上界，必须在转换和索引前判为无效。

### 8.3 为什么 `x` 和 `y` 会跟着改变

```python
x = states[:, 0]
y = states[:, 1]
```

这是 NumPy 基本切片，得到共享底层数据的视图。已有的 `world_to_map()` 原地修改 `states` 后，`x` 和 `y` 读到的也成为像素坐标。

如果将这两行改成 `.copy()`，它们将保留转换前的数值。随后若仍按原代码使用 `x[valid]` 查询地图，就会拿世界坐标当像素坐标。

| 表达式 | 本例中的行为 |
| --- | --- |
| `states[:, 0]` | 基本切片，得到视图 |
| `x[valid]` | 布尔索引读取，产生筛选后的数组 |
| `.astype(int)` | 生成整数类型数组 |
| `valid[valid] = values` | 将 values 写回选中的原数组位置 |

### 8.4 `valid[valid] = ...` 的逐步示例

假设边界检查后：

```python
valid = np.array([True, False, True, True])
```

只对第 0、2、3 个状态查询地图，查询结果为：

```python
free_cells = np.array([True, False, True])
valid[valid] = free_cells
# valid == [True, False, False, True]
```

第 1 个状态越界，所以始终是 False。第 2 个状态虽然在范围内，但地图查询表明碰撞，因此也变成 False。赋值使用更新前的 True 位置选择目标，不会因本次写入 False 而改变尚待写入的位置。

`valid[valid][:] = free_cells` 则会操作布尔索引产生的临时数组，无法按这里的目的更新原始 valid。

### 8.5 为什么必须过滤越界点

- 正向越界索引可能触发 `IndexError`。
- 负索引可能合法地访问地图末尾，产生错误结果。
- 例如 `int(-0.2) == 0`，先转整数会把微小的负数隐藏成 0。

`.astype(int)` 对浮点数向 0 截断。在本项目已确认边界内的、非负像素坐标上，这与向下取整一致。该结论依赖先做边界过滤和正确的坐标转换。

### 8.6 `(x_pixels, y_pixels)` 是配对索引

```python
self.permissible_region[y_pixels, x_pixels]
```

这里按相同位置配对取值。若 y 为 `[0,2]`、x 为 `[1,3]`，得到地图的 `[0,1]` 和 `[2,3]` 两个格子，不会生成所有行列组合。

### 8.7 输入坐标恢复的含义

starter code 原地转为像素，再原地转回世界坐标。数学上两次转换互逆，但浮点计算可能带来微小舍入误差。当前实现依赖课程提供的转换工具和输入约定。正式工程中若要求调用者输入逐位不变，应重新评估是否在副本上计算。

## 9. 完整手动推演与状态/边的区别

### 9.1 用小地图跟踪 valid

无 map_info 的地图：

```python
permissible_region = np.array([
    [True, True,  True, True],
    [True, False, True, True],
    [True, True,  True, True],
])

states = np.array([
    [0.2, 0.4],
    [1.4, 1.8],
    [4.0, 1.0],
    [-0.2, 0.5],
    [3.9, 2.9],
])
```

地图范围为 `[0,4) × [0,3)`。

| 状态 | 边界结果 | 查询的格子 | 最终结果 |
| --- | --- | --- | --- |
| `(0.2,0.4)` | True | `[0,0]` 为 True | True |
| `(1.4,1.8)` | True | `[1,1]` 为 False | False |
| `(4.0,1.0)` | False，达到上界 | 跳过 | False |
| `(-0.2,0.5)` | False，小于下界 | 跳过 | False |
| `(3.9,2.9)` | True | `[2,3]` 为 True | True |

输出：

```python
np.array([True, False, False, False, True])
```

### 9.2 两端点合法为什么不够

一条直线可能从障碍物左边的合法点连接到右边的合法点，却在中间穿过障碍物。检测顶点与检测连接轨迹是不同任务。

| 函数 | 检测/生成对象 |
| --- | --- |
| `check_state_validity(states)` | 一批离散配置 |
| `steer(q1,q2)` | 生成两配置之间的局部轨迹 |
| `check_edge_validity(q1,q2)` | 检查局部轨迹上的中间配置 |

已有代码：

```python
path, length = self.steer(q1, q2)
if length == 0:
    return False
return self.check_state_validity(path).all()
```

`.all()` 要求采样轨迹的所有状态都有效。R2 中 `steer()` 生成直线插值，`check_resolution` 控制间隔。更细的间隔通常增加检测点数量，也增加计算量。有限离散检测的能力受间隔和地图几何条件限制。

### 9.3 100 个有效顶点不等于只采样 100 次

Q2 图要求保留 100 个无碰撞点。落在障碍物中的候选点会被丢弃，需要继续从 Halton 序列取样。

令 p 为候选点落在自由区域的面积比例，在理想独立均匀抽样模型下，收集 N 个有效点的期望尝试数为 N/p。Halton 是确定性序列，这个公式只用于建立采样效率直觉，不能直接当作其有限批次的严格次数保证。

### 9.4 图上的黑色圆点为什么可能贴着障碍物

绘图 marker 有显示尺寸，检测使用的是配置点对应的单元格。圆形 marker 的边缘与障碍物图形重叠，不等于该配置中心碰撞。检查时结合坐标、地图单元格和测试结果理解。

## 10. 复杂度与实现成本

令 N 为样本数量、D 为维度数、n 为计算的序列整数。

| 操作 | 时间 | 额外空间 |
| --- | --- | --- |
| 单个 `compute_sample` | $O(\log_b n)$ | $O(1)$ |
| N 个 D 维 Halton 点 | 固定小进制下可估为 $O(ND\log(n_{max}+1))$ | batch 为 $O(ND)$ |
| batch 线性缩放 | $O(ND)$ | 返回数组为 $O(ND)$ |
| N 个点的边界和栅格查询 | $O(N)$ | mask 和索引数组为 $O(N)$ |
| 一条包含 K 个状态的边检测 | 本栅格模型下为 $O(K)$ | 与局部轨迹长度成比例 |

向量化减少 Python 层逐点循环开销，但仍要处理 N 个点。这里只分析当前栅格地图与点机器人模型，不包含复杂形状的几何碰撞检测成本。

## 11. 本次测试、绘图与提交记录

### 11.1 Q1 实际测试

```bash
roscd planning
python3 test/samplers.py
```

HaltonSampler 通过 9 个测试：

- `test_compute_sample_base_three`
- `test_compute_sample_base_two`
- `test_sample_2d`
- `test_sample_2d_scaled_asymmetric_extent`
- `test_sample_2d_scaled_domain`
- `test_sample_2d_scaled_lower_extent`
- `test_sample_2d_scaled_upper_extent`
- `test_sample_3d`
- `test_sample_3d_scaled`

LatticeSampler 的 `test_sample_2d` 也通过。合计 10 项，0 errors、0 failures。

这些测试覆盖了单点数值、维度、下界偏移、上界和非对称缩放。LatticeSampler 本次沿用已有实现。

### 11.2 Q2 实际测试

```bash
python3 test/problems.py
```

| 测试 | 验证内容 |
| --- | --- |
| `test_planar_state_validity_collision` | 障碍物检测 |
| `test_planar_state_validity_extents` | 半开边界 |
| `test_planar_state_validity_extents_with_map_resolution` | 地图分辨率 |
| `test_planar_state_validity_extents_with_map_translation` | 地图原点平移 |
| `test_r2_heuristic` | 已有 R2 欧氏距离 heuristic |

合计 5 项，0 errors、0 failures。两组测试总计 15 项均通过，其中包括已有组件的回归检查。

### 11.3 绘图命令

从 planning 包目录运行：

```bash
roscd planning
mkdir -p writeup
python3 scripts/roadmap --num-vertices 100 --lazy
```

保存 `writeup/halton_empty.png`，关闭图窗后再运行：

```bash
python3 scripts/roadmap --text-map test/share/map1.txt --num-vertices 100 --lazy
```

保存 `writeup/halton_map1.png`。两张图均已在本次 Lab 对话中生成并确认保存。独立学习笔记未打包原始 PNG。

### 11.4 write-up 与评分

报告顶端需要所有组员姓名与 Northeastern 邮箱，然后解释 quasi-random 与 pseudorandom uniform sampling 的差别及 PRM 中的好处。

| 项目 | 分值 |
| --- | ---: |
| Q1 测试 | 30 |
| Q2 测试 | 30 |
| 问答 | 10 |
| 两张图 | 20 |
| 合计 | 90 |

### 11.5 已验证的提交

- 5 个作业文件进入提交，包括两个 `.py`、两张 `.png` 和 `lab7.md`。
- `main` 与 `submit-lab7` 已推送至 GitHub。
- 本地 HEAD 和远程标签均指向 `0d8b699cd265db66af98b8966a5afe2d8598767a`。

这一记录来自当时实际终端输出。报告最终组员信息未在对话中展示其完整文件内容，因此笔记不代替对该信息的核实。

## 12. 常见错误与排查

| 错误 | 后果 | 应掌握的处理 |
| --- | --- | --- |
| 删除/重复 `index += 1` | 序列整体偏移 | 单次函数计算 n=index+1 |
| 在 base generator 内增加共享 index | 同一点各维使用不同序号 | 多维点生成后统一推进 |
| 每次 sample 重新创建生成器 | 分批调用重复前面的点 | 复用 self.gen |
| 所有维度使用相同 base | 坐标强相关 | 使用已有的互质进制 |
| 仅乘以上界 | 下界非零时缩放错误 | lower+u*(upper-lower) |
| 边界用 `<= upper` | 上界位置访问越界 | 上界用 `<` |
| 转整数后才判断边界 | -0.2 可能变成 0 | 先检查原始坐标 |
| 对所有点直接查地图 | 越界报错或负索引误判 | 仅查询 valid 对应的点 |
| 地图使用 `[x,y]` | 行列颠倒 | 使用 `[y,x]` |
| 对布尔数组使用 `and` | 数组真值歧义 | 用带括号的 `&` |
| 将 x/y 改成副本后沿用原索引逻辑 | 世界坐标被误当作像素 | 理解原地转换与视图 |
| 忘记转回原坐标 | 调用者数据单位改变 | 保留已有 map_to_world |
| 用 `valid[valid][:] = ...` | 写入临时数组 | 使用 `valid[valid] = ...` |
| 端点有效就接受整条边 | 连接可能穿过障碍物 | 对插值轨迹调用状态检测 |
| 把 100 顶点理解为 100 候选 | 无法获得足够有效点 | 丢弃无效点并继续采样 |

### 12.1 终端与图形窗口

Matplotlib 图窗打开时，脚本可能在等待窗口关闭，终端尚未出现新的 `$`。先保存图片，再关闭 Figure 窗口，等提示符出现后输入下一条命令。

Git pull 弹出 `.git/MERGE_MSG` 时，终端正在运行提交说明编辑器。需先完成编辑并退出，再输入构建命令。Python 缓存目录 `__pycache__` 无需作为本 Lab 作业文件提交。

## 13. Python 知识点速查

| 语法/API | 本 Lab 中的用途 |
| --- | --- |
| `%` | 取出整数当前进制的最低位 |
| `//` | 整除以去掉最低位 |
| `yield` | 暂停生成器并产生一个样本 |
| `zip(*seqs)` | 合并多个维度的序列 |
| `np.empty((N,D))` | 分配待填充样本矩阵 |
| `batch[i,:]` | 填写第 i 个 D 维点 |
| `extents[:,0]` | 提取所有维度的下界 |
| Broadcasting | 每行按各维边界缩放 |
| `np.ones_like(x,dtype=bool)` | 建立初始合法性 mask |
| `&` / `&=` | 逐元素合并布尔条件 |
| `array[mask]` | 选出满足条件的元素 |
| `.astype(int)` | 生成地图整数索引 |
| `grid[y_array,x_array]` | 配对读取多个地图单元格 |
| `.all()` | 检查所有轨迹状态是否有效 |
| 基本切片视图 | 原数组变化可以被 x/y 观察到 |

## 14. 复习自测

> [!question]- 1. Lab 7 的采样结果如何用于 PRM？
> 候选样本经状态合法性检测后成为路线图顶点，后续再构建并验证候选边。

> [!question]- 2. Halton 为什么称为 quasi-random？
> 它是确定性的低差异序列，通过数学构造使有限前缀的点更均匀覆盖空间。

> [!question]- 3. compute_sample(4,2) 返回什么？
> 函数先使 index=5，再计算二进制 radical inverse，结果为 0.625。

> [!question]- 4. base=3、n=5 的 radical inverse 是多少？
> 5=12₃，最低位 2 先放到小数部分，得到 0.21₃=7/9。

> [!question]- 5. 二维采样器为什么从 n=6 开始？
> self.index=primes[2]=5，compute_sample 再加 1，因此实际整数为 6。

> [!question]- 6. 同一个样本的各维如何共享同一序号？
> 各 base generator 读取共享 self.index，make_generator 在 yield 完整样本后统一推进 index。

> [!question]- 7. 如何把 u=0.25 缩放到 [-2,6)？
> -2+0.25×8=0。

> [!question]- 8. 为什么 x=width 必须被拒绝？
> 宽度为 width 的数组只有 0 到 width-1 的列索引，合法区间排除上界。

> [!question]- 9. 为什么先转整数再判断边界会有问题？
> 小负数向 0 截断后可能变为 0，掩盖实际越界。负整数又可能访问数组末尾。

> [!question]- 10. 世界坐标如何转换为像素坐标？
> 在零旋转情况下减去地图原点，再除以每格的米数。实际程序使用已有的 world_to_map。

> [!question]- 11. 为什么 world_to_map 修改 states 后 x、y 也变了？
> states[:,0] 和 states[:,1] 是共享底层数据的 NumPy 视图。

> [!question]- 12. 为什么地图查询顺序是 [y,x]？
> 二维数组第一维为行/高度，对应 y，第二维为列/宽度，对应 x。

> [!question]- 13. valid=[True,False,True]，地图查询结果=[False,True]，更新后是什么？
> valid[valid]=结果 后得到 [False,False,True]。

> [!question]- 14. 所有点越界时索引数组会怎样？
> x[valid] 和 y[valid] 都为空数组，地图查询返回空结果，valid 保持全 False。

> [!question]- 15. 两个合法状态是否保证连接它们的边合法？
> 连接中间可能碰撞，需要生成局部轨迹并检测中间配置。

> [!question]- 16. 使用 Halton 是否保证发现狭窄通道？
> 有限样本下没有这种保证。通道几何、覆盖、顶点数量和连接规则都会影响结果。

> [!question]- 17. Random sampling 能否复现？
> 固定随机种子及相关运行条件后可以。Halton 的主要特点还包括其低差异覆盖结构。

> [!question]- 18. 图要求 100 个无碰撞点，为何候选可能超过 100？
> 碰撞候选被丢弃，需要继续从序列取样，直到保留足够多合法点。

### 14.1 60 秒口头讲解练习

尝试不看代码讲清楚：

> Lab 7 如何把连续地图变成可以构建 PRM 的一批点？

参考组织方式：先定义配置空间边界，用不同互质进制生成各维 Halton 数值，把单位区间样本线性缩放到地图范围。随后批量检查 x、y 的半开边界，在有地图信息时转成像素坐标，仅对边界内的点按 [y,x] 查询可通行数组。保留合法点，丢弃碰撞点并继续采样。后续 Lab 再验证这些顶点之间的局部连接并做图搜索。

## 15. 最终记忆清单

- [ ] 能区分 R2 配置、SE2 配置、C-space 和自由空间。
- [ ] 能解释随机均匀采样与低差异 Halton 序列。
- [ ] 能手算 n=5 在 base 2、base 3 下的 radical inverse。
- [ ] 能记住本项目实际计算的是 phi(index+1)。
- [ ] 能解释二维采样器第一个样本为什么使用 n=6。
- [ ] 能不看答案写出取最低位、累加、整除和更新权重的循环。
- [ ] 能写出 lower+u*(upper-lower)，并解释 broadcasting。
- [ ] 能解释 yield 的暂停与恢复、批次间序列连续性。
- [ ] 能写出半开边界的布尔 mask。
- [ ] 能解释先过滤越界点再访问地图的必要性。
- [ ] 能解释世界坐标、分辨率、地图原点和像素坐标的关系。
- [ ] 能解释视图为什么会跟着 world_to_map 原地变化。
- [ ] 能逐步推演 valid[valid] 的赋值结果。
- [ ] 能区分状态合法性与边合法性，以及离散检测的分辨率。
- [ ] 能解释为什么 100 个合法顶点可能需要更多候选样本。

## 16. 来源与关联资料

- 课程 Lab 7 作业说明，已提供的 PDF 内容，课程页面为 [CS 6983 Lab 7](https://sniyaz.github.io/comp-robo/lab7/)。
- 对话中完整贴出的 `samplers.py`、`problems.py`，以及实际填入的四处实现。
- 本次测试日志、两张绘图截图、图片保存确认及 Git 标签核验输出。
- 已保存的 Lab 9 学习笔记用于对齐笔记结构和前后 Lab 关联。

公式推导、小地图算例、复杂度和自测题属于学习补充。课程代码与运行结果的说明以本次提供的版本和日志为准。
