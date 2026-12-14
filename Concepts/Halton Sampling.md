---
title: Halton Sampling
aliases:
  - Halton Sequence
  - Halton 采样
  - Halton 序列
tags:
  - robotics
  - sampling
  - low-discrepancy
  - motion-planning
course: CS6983 Computational Robotics
related:
  - "[[Configuration Space]]"
  - "[[PRM]]"
  - "[[Collision Checking]]"
  - "[[Graph Search]]"
---

# Halton Sampling

> [!abstract] 一句话理解
> **Halton 用不同进制的“数字反转”序列生成多维点，按确定的顺序逐步覆盖空间，常用于给 PRM 提供候选配置。**

[[Lecture 07 - Roadmap Generation]] 第 26–44 页介绍网格、均匀随机和 Halton 的比较。本篇进一步补充 radical inverse 的推导、手算与 Python 实现；这些实现细节超出该讲课件展开范围。

## 1. 为什么需要一种特别的采样方法？

[[PRM]] 不可能枚举连续 [[Configuration Space]] 中的所有点，只能在有限预算里选择候选配置。采样质量影响图能否覆盖不同区域、进入窄通道，以及后续是否有机会建立连通路线。

### 固定网格的问题

网格规则、间距明确，但分辨率固定时，窄通道可能落在格点之间。每个维度放 $m$ 个点，$d$ 维就需要 $m^d$ 个点，高维时很快变得昂贵。

### 独立均匀随机的问题

每次抽样来自均匀分布，不表示某一次有限点集就会处处均匀。比如掷 10 次硬币不一定恰好得到 5 次正面；同理，100 个随机点也可能在一侧聚集。

### Halton 的目标

用可以继续扩展的确定性序列，让点集具有较好的整体覆盖，减少普通随机点集中常见的聚集和空洞。

> [!warning] 覆盖更均匀不等于每次都更快
> Halton 不保证任何有限数量的点都能进入指定窄通道，也不保证在每张地图、每个维度都胜过随机采样。

## 2. 它是随机的吗？

标准、未扰乱的 Halton 序列是**确定性的**。指定索引和进制，就唯一确定该点，不需要随机数发生器。

“Quasi-random”通常译为准随机，描述它看起来分散、不规则的性质，不能据此把它当作独立随机样本。

实践中还有 randomized / scrambled Halton。它会对序列进行随机化，以改善某些分布性质。理解课件中“Halton 不是 random”时，主要针对标准、未扰乱的形式。[2]

## 3. 先从一维理解：radical inverse

给定非负整数 $i$ 和进制 $b\ge2$，先把 $i$ 写成 $b$ 进制：

$$
i=a_0+a_1b+a_2b^2+\cdots+a_kb^k,
$$

其中每个数字 $a_j\in\{0,1,\ldots,b-1\}$。

然后把低位数字放到小数点后最靠前的位置：

$$
\phi_b(i)=\frac{a_0}{b}+\frac{a_1}{b^2}
+\cdots+\frac{a_k}{b^{k+1}}.
$$

$\phi_b$ 叫 **radical inverse function**。Lecture 7 用 $H(i,b)$ 表示相应的 Halton coordinate，可以按这里的 $\phi_b(i)$ 理解。[1]

直觉上：整数的低位经常变化；反转之后，这些变化控制了小数的高位，让早期点就能分散到不同大区间。

## 4. 手算例子一：$\phi_2(5)$

先把 5 写成二进制：

$$
5=(101)_2=1\times2^2+0\times2+1.
$$

数字反转并放到小数点后：

$$
\phi_2(5)=(0.101)_2
=\frac12+0+\frac18
=\frac58=0.625.
$$

这个数字恰好是回文，反转前后不容易看出变化。再看 6：

$$
6=(110)_2
\quad\Longrightarrow\quad
\phi_2(6)=(0.011)_2=\frac14+\frac18=0.375.
$$

**不是把十进制字符串倒过来**，而是反转指定进制中的数字。

## 5. 手算例子二：$\phi_3(5)$

三进制下：

$$
5=(12)_3=1\times3+2.
$$

低位 $2$ 放到小数第一位，高位 $1$ 放到第二位：

$$
\phi_3(5)=(0.21)_3
=\frac23+\frac19
=\frac79\approx0.777778.
$$

同一个索引 5，用 base 2 和 base 3 得到不同坐标：

$$
\phi_2(5)=\frac58,\qquad\phi_3(5)=\frac79.
$$

## 6. 多维 Halton：同一个索引，不同的进制

$d$ 维点可以定义为：

$$
u_i=\big(\phi_{b_1}(i),\phi_{b_2}(i),\ldots,\phi_{b_d}(i)\big).
$$

各个 $b_j$ 要**两两互质**，最常见的选择是前 $d$ 个质数。例如：

- 二维：$(2,3)$。
- 三维：$(2,3,5)$。
- 四维：$(2,3,5,7)$。

如果二维都选 base 2，每个点都会满足 $u_x=u_y$，全部落在对角线上，无法覆盖整个正方形。选择不同且两两互质的进制，是避免这种明显关联的基本条件。

> [!note] 两两互质的意思
> 任意一对进制的最大公约数都是 1。仅仅“所有数合在一起的最大公约数为 1”不够；例如 $(2,3,6)$ 并非两两互质。

二维标准序列的前 8 个非零索引点如下：

| 索引 $i$ | $\phi_2(i)$ | $\phi_3(i)$ | 近似坐标 |
| --- | --- | --- | --- |
| 1 | $1/2$ | $1/3$ | $(0.5000,0.3333)$ |
| 2 | $1/4$ | $2/3$ | $(0.2500,0.6667)$ |
| 3 | $3/4$ | $1/9$ | $(0.7500,0.1111)$ |
| 4 | $1/8$ | $4/9$ | $(0.1250,0.4444)$ |
| 5 | $5/8$ | $7/9$ | $(0.6250,0.7778)$ |
| 6 | $3/8$ | $2/9$ | $(0.3750,0.2222)$ |
| 7 | $7/8$ | $5/9$ | $(0.8750,0.5556)$ |
| 8 | $1/16$ | $8/9$ | $(0.0625,0.8889)$ |

数学上可以从 $i=0$ 开始，此时标准未扰乱序列给出全零点。本篇演示从 $i=1$ 开始，避免总把第一个候选点放在所有维度的下界。

## 7. 从单位区间缩放到实际配置范围

Halton coordinate 位于 $[0,1)$，实际机器人坐标可能具有不同上下界。第 $j$ 维的缩放公式是：

$$
q_{i,j}=l_j+(u_j-l_j)\phi_{b_j}(i),
$$

这里 $l_j$、$u_j$ 分别是该维度的下界和上界。注意本节 $u_j$ 是上界，而 $u_i$ 是上一节定义的单位空间采样点，含义不同。

例如只平移的机器人：

$$
x\in[0,10],\qquad y\in[0,8].
$$

索引 $i=1$ 的单位点是 $(1/2,1/3)$，缩放后：

$$
q_1=(5,8/3)\approx(5,2.6667).
$$

## 8. MuSHR 的三维算例

使用：

$$
x\in[0,10],\qquad y\in[0,8],\qquad\theta\in[-\pi,\pi),
$$

分别选择 bases $(2,3,5)$。索引 $i=3$ 时：

$$
\phi_2(3)=\frac34,\quad
\phi_3(3)=\frac19,\quad
\phi_5(3)=\frac35.
$$

于是：

$$
\begin{aligned}
x&=10\times\frac34=7.5,\\
y&=8\times\frac19=\frac89,\\
\theta&=-\pi+2\pi\times\frac35=\frac\pi5.
\end{aligned}
$$

最终得到：

$$
q_3\approx(7.5,0.888889,0.628319).
$$

3 个坐标共用同一个索引 3，只是进制和实际范围不同。采到这个点以后，仍然要运行 [[Collision Checking]]。

## 9. 简单 Python 实现

下面使用 Python 标准库即可运行。`halton_point` 要求每一维都有一组上下界，并显式检查进制是否两两互质。

```python
from math import gcd, pi

def radical_inverse(index, base):
    if index < 0 or base < 2:
        raise ValueError("index >= 0 and base >= 2 required")
    value = 0.0
    factor = 1.0 / base
    while index > 0:
        index, digit = divmod(index, base)
        value += digit * factor
        factor /= base
    return value

def halton_point(index, bases, bounds):
    if not bases or len(bases) != len(bounds):
        raise ValueError("one base is required per dimension")
    for j, base in enumerate(bases):
        if base < 2:
            raise ValueError("base must be >= 2")
        if any(gcd(base, other) != 1 for other in bases[:j]):
            raise ValueError("bases must be pairwise coprime")
    if any(low >= high for low, high in bounds):
        raise ValueError("each lower bound must be below its upper bound")
    return tuple(
        low + (high - low) * radical_inverse(index, base)
        for base, (low, high) in zip(bases, bounds)
    )

bases = (2, 3, 5)
bounds = ((0, 10), (0, 8), (-pi, pi))
print(tuple(round(value, 6) for value in halton_point(3, bases, bounds)))
# (7.5, 0.888889, 0.628319)
```

核心循环中，`divmod(index, base)` 每次取出最低位；`factor` 依次等于 $b^{-1},b^{-2},\ldots$。这正好实现 radical inverse 公式。

这里假设传入的是整数索引和整数进制。实际项目还应按接口需要增加类型检查。

## 10. 放进 PRM 时怎样处理被拒绝的点？

```text
accepted = empty list
index = 1

while accepted count < target and index <= attempt_budget:
    q = HALTON_POINT(index)
    index = index + 1
    if STATE_VALID(q):
        append q to accepted
```

必须区分：

- **原始索引**：已经尝试到序列的第几个点。
- **有效数量**：已经收集了多少个可用配置。

拒绝无效点后，保留的子集受障碍物形状影响。它不能简单视为在不规则自由空间上仍保有原单位立方体序列的全部低差异结论。

## 11. Low discrepancy 到底是什么意思？

可以把单位正方形中的一个矩形区域当成“检查窗口”。如果它占整个空间面积的 20%，一个覆盖较均匀的点集，理想情况下也会有接近 20% 的点落入其中。

Discrepancy 衡量“区域内样本比例”与“区域体积比例”的偏离；对一类矩形取最坏情况，就得到整体均匀性指标。[3]

这与“任意 2 个点都等距”不同。Halton 并不是规则网格，也不要求每一对邻点具有相同间距。

另外，dispersion 关注的是最大的未覆盖空洞，和 discrepancy 相关但不是同一个概念。运动规划既关心覆盖，也关心能否形成有用连接。

## 12. 使用限制与常见误区

| 误区 | 正确理解 |
| --- | --- |
| Halton 是独立均匀随机点 | 标准 Halton 是确定性、存在结构关联的序列 |
| 选择不同进制就行 | 通常要求两两互质，常用不同质数 |
| 对每个坐标用不同索引 | 标准多维点使用同一个索引、不同进制 |
| Halton 直接输出真实地图坐标 | 需要从单位区间缩放到实际上下界 |
| 覆盖好就一定无碰撞 | 候选配置仍需验证 |
| Halton 点会自动形成路线 | [[PRM]] 还要选择邻居、建立和检查边，再用 [[Graph Search]] |

标准 Halton 在维度增加时可能出现明显条纹和相关性；scrambling 可以缓解部分问题。[2] 它也不会自动适应障碍物分布，所以很狭窄的可行区域仍可能需要更多样本或专门的偏置策略。

## 13. 自测

> [!question]- $\phi_2(3)$ 是多少？
> $3=(11)_2$，所以 $\phi_2(3)=1/2+1/4=3/4$。

> [!question]- 单位采样值为 0.25，坐标范围为 $[-2,6]$，实际坐标是多少？
> $-2+(6-(-2))\times0.25=0$。

> [!question]- 为什么不为 $(x,y)$ 都使用 base 2？
> 同索引会得到相同坐标，所有点落在对角线上，无法覆盖二维区域。

> [!question]- 拒绝第 10 个点后，下一次生成第几个？
> 第 11 个。被拒绝不代表应重复原始序列索引。

> [!summary] 复习抓手
> 进制展开 → radical inverse → 各维使用两两互质进制 → 同索引组合 → 缩放坐标 → 验证配置。

## 参考与继续阅读

1. LaValle, *Planning Algorithms*, [Low-discrepancy sampling methods](https://lavalle.pl/planning/node210.html)。用于 radical inverse 与多维 Halton 定义。
2. SciPy 官方文档：[scipy.stats.qmc.Halton](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.qmc.Halton.html)。用于 scrambling、标准序列与高维条纹问题。
3. LaValle, *Planning Algorithms*, [5.2.4 Low-Discrepancy Sampling](https://lavalle.pl/planning/node207.html)。用于 discrepancy 的直观含义。
4. 课程衔接：[[Lecture 07 - Roadmap Generation]] 第 26–44 页。表格、手算和纯 Python 实现为补充教学内容。
