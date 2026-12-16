---
title: "Lab 09 - Lazy PRM、Path Shortcutting 与 LazySP"
aliases:
  - Lab 9
  - Lab9 知识点总结
  - Motion Planning Optimization
  - Lazy PRM and LazySP
tags:
  - robotics
  - motion-planning
  - algorithms
  - cs6983
  - python
  - LazyPRM
  - LazySP
type: study-note
course: CS 6983
lab: 9
status: completed
---

# Lab 09：Lazy PRM、Path Shortcutting 与 LazySP

> [!abstract] 本 Lab 的核心
> 在 Lab 7 的采样与碰撞检测、Lab 8 的 Roadmap 与 Dijkstra 基础上，优化运动规划的计算成本及路径质量。Lazy PRM 和 LazySP 改变的是**何时、对哪些边执行碰撞检测**；Path Shortcutting 改变的是**已找到路径的几何形状**。
>
> 最重要的实验结论：碰撞检测次数最少的算法，不一定是总体运行时间最短的算法。

本笔记依据课程 Lab 9 PDF、你提供的 `search.py`、`roadmap.py`、`lazysp.py` skeleton、实际实现、测试日志与 `lab9.md` 实验报告整理。延续 Lab 8 学习笔记的结构，重点理解算法而非仅复制作业步骤。示例图、推导与自测题是复习补充；未重新运行 ROS 环境。

## 阅读顺序

1. 第 1～4 节：复习 PRM、C-space、碰撞检测与 Dijkstra。
2. 第 5～7 节：逐行理解三道编程题，重点理解候选路径与缓存。
3. 第 8～10 节：掌握正确性、复杂度与真实实验中的性能权衡。
4. 第 11～16 节：复习 Python、易错点、实验命令、自测与记忆清单。

## 1. 知识地图：Lab 7 → Lab 8 → Lab 9

```mermaid
graph TD
    A[Configuration Space] --> B[Halton Sampling]
    B --> C[State Collision Checking]
    C --> D[Roadmap Construction]
    D --> E[Candidate Edges and Weights]
    E --> F[Standard PRM]
    F --> G[Dijkstra]
    E --> H[Lazy PRM]
    H --> I[Lazy Collision Checking during Search]
    E --> J[LazySP]
    J --> K[Candidate Path Search and Edge Evaluation]
    G --> L[Collision-free Roadmap Path]
    I --> L
    K --> L
    L --> M[Path Shortcutting]
    M --> N[Shorter Collision-free Path]
```

前一份学习笔记：[[CS6983_Lab8_PRM_Dijkstra_Obsidian|Lab 8：PRM 与 Dijkstra]]。

关联笔记：[[Configuration Space]]、[[PRM]]、[[Halton Sampling]]、[[Collision Checking]]、[[Graph Search]]、[[Dijkstra]]、[[A Star]]、[[Priority Queue]]、[[Lazy PRM]]、[[Path Shortcutting]]、[[LazySP]]、[[Memoization]]。

这些是 Obsidian 双向链接；尚未创建的独立笔记会显示为未解析链接，不影响本文件阅读。

| Lab | 主要任务 | 需要记住的内容 |
| --- | --- | --- |
| Lab 7 | 采样及状态合法性检测 | C-space、Halton 序列、障碍物检测 |
| Lab 8 | 构建加权 Roadmap 与最短路径搜索 | 候选边、边合法性、Priority Queue、Dijkstra、路径回溯 |
| Lab 9 | 优化规划效率及路径质量 | Lazy PRM、Shortcutting、LazySP、缓存、重复搜索的代价 |

### 1.1 本 Lab 的输入与输出

| 输入 | Map1 绘图实验 | Map2 对比实验 |
| --- | --- | --- |
| 地图 | `test/share/map1.txt` | `test/share/map2.txt` |
| 起点 | `(1, 1)` | `(252, 115)` |
| 终点 | `(7, 8)` | `(350, 350)` |
| 采样顶点数 N | 25 | 600 |
| 连接半径 R | 3.0 | 100 |
| 采样器 | Halton | Halton |
| Configuration space | R2 | R2 |

`dijkstra(rm, start, goal)` 和 `LazySP.solve(start, goal)` 接收节点编号（不是坐标），返回 `(vpath, parents)`。`shortcut(rm, vpath)` 接收已经找到的合法节点路径，返回优化后的节点列表。绘图可以通过 `rm.compute_qpath(vpath)` 把节点序列转换为局部轨迹的配置序列。

### 1.2 作业与知识点的对应关系

| 题目 | 修改文件 | 核心任务 | 分值 |
| --- | --- | --- | ---: |
| Q1 | `search.py` | 在 Dijkstra 弹出候选条目时检测入边 | 25 |
| Q2 | `search.py` | 随机选择非相邻节点并尝试缩短路径 | 20 |
| Q3 | `lazysp.py` | 缓存边状态、反复搜索与删除碰撞边 | 25 |
| Write-up | `writeup/lab9.md` | 三种 planner 比较、shortcutting、检测异常 | 20 |
| Plots | `writeup/` | 三张 Map1 路径图 | 15 |

只修改 `BEGIN Lab 9` 与 `END Lab 9` 之间的源代码，保留 Lab 7、Lab 8 及其余 skeleton。

## 2. 前置知识：Configuration Space 与 Roadmap

### 2.1 Configuration Space（C-space）

Configuration 是描述机器人状态的一组变量。所有可能 configuration 构成 C-space。

- R2：$q=(x,y)$，本 Lab 的二维点机器人实验。
- SE(2)：$q=(x,y,\theta)$，包含朝向；MuSHR 的局部运动连接可能具有方向性。
- $C_{free}$：无碰撞的配置集合。
- $C_{obs}$：发生碰撞的配置集合。

运动规划需要找到从 $q_{start}$ 到 $q_{goal}$ 的可行路径，使路径沿途配置合法。实际代码使用有限分辨率的碰撞检测，不能把采样检测通过等同于对任意连续几何条件的绝对证明。

### 2.2 Roadmap 是什么？

Roadmap 将连续运动规划近似为离散图搜索：$G=(V,E)$。

- Vertex：一个采样得到的合法 configuration。
- Edge：两个 configuration 之间的候选局部运动连接。
- Weight：边的代价；本 Lab 中由 `problem.compute_heuristic` 提供，用于图搜索和路径长度计算。
- Connection radius：决定候选节点是否建立连接，不代表连接一定无碰撞。

R2 中通常是欧氏距离：

$$d(u,v)=\sqrt{(x_u-x_v)^2+(y_u-y_v)^2}$$

SE2 的代价及局部轨迹由相应的 problem 实现决定，不能直接照搬二维欧氏距离或假设反向运动必然等价。

### 2.3 State validity 与 Edge validity 的区别

两个端点都是合法状态，并不意味着连接两点的整条轨迹合法。边检测还要检查局部轨迹上的中间状态。

```text
A (free) -------- [obstacle] -------- B (free)
```

- `check_state_validity`：检查状态是否处于合法区域。
- `check_edge_validity`：检查局部连接轨迹是否无碰撞。
- `steer`：生成局部连接轨迹，供检测或可视化等用途使用。

边检测通常比单个状态检测昂贵，因为它可能涉及多个中间状态和机器人几何计算。这正是 Lazy 方法的优化目标。

## 3. Standard PRM 回顾

PRM（Probabilistic Roadmap）典型过程：采样合法状态 → 连接半径内的候选节点 → 碰撞检测、保留合法边 → 添加起点和终点（也验证相关候选边）→ Dijkstra 搜索。

当前 Roadmap 在构建时的关键逻辑：

```python
self.vertices = self.sample_vertices()
self.weighted_edges = self.connect_vertices(self.vertices)
if not self.lazy:
    self.weighted_edges = self.check_weighted_edges_validity(
        self.weighted_edges
    )
```

- `lazy=False`：构图时逐一验证候选边。
- `lazy=True`：构图时暂不验证候选边；合法状态采样仍然执行。

Standard PRM 的优势是构建后图中的边已经验证，适合在静态环境下复用同一个 roadmap 处理多次查询。缺点是可能检查大量最终不会使用的边。

> [!important] 最短路径的含义
> Dijkstra 求的是已构建图上的最短路径。有限采样、连接半径以及局部规划器都会限制可选路径，因此不保证连续自由空间的全局最短路径。

## 4. Dijkstra 与 Priority Queue：Lab 9 的基础

### 4.1 当前 search.py 的设计

```python
QueueEntry = collections.namedtuple(
    "QueueEntry",
    ["cost", "counter", "node", "parent", "cost_to_come"],
)
NULL = -1
```

| 字段 | 含义 |
| --- | --- |
| cost | 当前候选路径的优先级；Dijkstra 中是累计路径代价 |
| counter | 唯一递增值，用于相同 cost 时的 tie-breaking |
| node | 当前候选节点 |
| parent | 到达当前节点的候选父节点 |
| cost_to_come | 从起点到当前节点的累计代价 |

`itertools.count()` 配合 `next(c)` 产生递增编号。优先队列按 cost 优先，再按 counter 打破平局。`expanded` 标识已经确认并展开的节点；`parents` 用于最终路径回溯。

初始化：

```python
expanded = np.zeros(rm.num_vertices, dtype=bool)
parents = NULL * np.ones(rm.num_vertices, dtype=int)
c = count()
queue = PriorityQueue()
queue.push(QueueEntry(0, next(c), start, NULL, 0))
```

扩展邻居：

```python
for neighbor, w in rm.graph[entry.node].items():
    weight = w.get("weight")
    if expanded[neighbor]:
        continue
    cost_to_neighbor = entry.cost + weight
    queue.push(QueueEntry(
        cost_to_neighbor, next(c), neighbor,
        entry.node, cost_to_neighbor,
    ))
```

路径回溯：

```python
def extract_path(parents, goal):
    path = []
    node = goal
    while node != NULL:
        path.append(node)
        node = parents[node]
    path.reverse()
    return path
```

### 4.2 为什么同一个节点可能在队列中出现多次？

当前实现保存的是候选路径条目，而不只是节点本身。Lazy PRM 中，更便宜的候选父边可能尚未检测且实际发生碰撞；不能仅凭它更便宜就丢弃其他候选父边。当前实现会保留未 expanded 邻居的候选条目，直到某条合法的最小代价候选路径使该节点正式 expanded。

例如 S→B 代价 2（碰撞），S→A→B 代价 5（合法），如果只保留代价 2 的候选，就可能丢失合法路径。

### 4.3 复杂度与正确性前提

Dijkstra 要求边权非负。经典二叉堆实现常用 $O((V+E)\log V)$ 描述；本 Lab 使用可重复入队的条目，单次搜索最坏可有 $O(E)$ 次入队，堆操作可按 $O(E\log(E+1))$ 估计，另有初始化和遍历开销。碰撞检测代价需单独考虑。LazySP 还会重复调用该搜索。

## 5. Q1 — Lazy PRM（Lazy Dijkstra）

### 5.1 核心思想

Lazy Evaluation（惰性求值）并非取消计算，而是把昂贵计算延迟到确实需要时。

本 Lab 的 Lazy PRM 在从 Priority Queue 取出候选节点时，才检查其 parent→node 连接；不是在构图时检查所有边，也不是只在最终路径上检查。

### 5.2 本次实际实现

文件：`planning/src/planning/search.py`，仅 Lab 9 Q1 标记区域。

```python
# 上下文（原 skeleton 已有）
entry = queue.pop()
if expanded[entry.node]:
    continue

if rm.lazy:
    # BEGIN Lab 9, Q1
    if entry.parent != NULL:
        if not rm.check_edge_validity(entry.parent, entry.node):
            continue
    # END Lab 9, Q1

expanded[entry.node] = True
parents[entry.node] = entry.parent

if entry.node == goal:
    path = extract_path(parents, goal)
    return path, parents
```

上面是函数内部关键片段，不是完整的 `dijkstra` 函数。

### 5.3 每一行为什么这样写？

1. `expanded[entry.node]`：已确认的节点无需再次处理，也不必再次检测候选边。
2. `rm.lazy`：Standard PRM 的边已在构图时检测，不应在搜索时重复检查。
3. `entry.parent != NULL`：起点没有父节点，必须跳过；Python 的 `-1` 还可能意外索引到最后一个顶点。
4. `check_edge_validity(parent, node)`：检查候选运动边，返回真假值。
5. `continue`：当前候选边不合法，丢弃这个 queue entry，不代表目标节点本身非法。
6. 只有候选连接有效后才设置 `expanded`、记录 parent，并判断是否到达 goal。

```mermaid
graph TD
    A[Pop queue entry] --> B{Already expanded?}
    B -->|Yes| X[Skip entry]
    B -->|No| C{Lazy and has parent?}
    C -->|Yes| D{Edge collision-free?}
    C -->|No| E[Mark expanded and record parent]
    D -->|No| X
    D -->|Yes| E
    E --> F{Goal reached?}
    F -->|Yes| G[Return path and parents]
    F -->|No| H[Push candidates for unexpanded neighbors]
    H --> A
    X --> A
```

### 5.4 为什么不能先设置 expanded？

假设从 S 到 B 的最便宜候选边穿过障碍物。如果先将 B 标记为 expanded，再检测发现碰撞，后续通过 A 到 B 的合法候选路径也会因 B 已 expanded 而被跳过。正确做法是只在候选边通过检测后确认节点。

同理，不应在确认 goal 的入边之前直接返回路径，否则返回的最后一条边可能碰撞。

### 5.5 手动推演：最便宜的候选边发生碰撞

以下是为了理解算法构造的小图，不是实际测试地图。S→B 代价 2 但碰撞，S→A 代价 3 且合法，A→B 代价 2 且合法，B→G 代价 1 且合法。

| 步骤 | 弹出的候选条目 `(node, parent, cost)` | 处理结果 |
| --- | --- | --- |
| 1 | `(S, NULL, 0)` | 起点直接确认，插入 B(2)、A(3) |
| 2 | `(B, S, 2)` | 碰撞，跳过，B 仍未 expanded |
| 3 | `(A, S, 3)` | 合法，确认 A，插入 B(5) |
| 4 | `(B, A, 5)` | 合法，确认 B，插入 G(6) |
| 5 | `(G, B, 6)` | 合法，确认 G，返回 S→A→B→G |

若把 B 在第 2 步就设为 expanded，正确路径会被错误剪枝。若采用传统的 `dist[B] = 2` 并把所有更贵的候选无条件丢弃，第 4 步也可能永远无法发生。

### 5.6 为什么该实现仍然能找到最短合法路径？

在静态图、非负边权以及可靠的边有效性判断下，只有已经合法到达的节点才产生新的候选条目。因此队列中每个候选路径的前缀已经通过验证，只剩最后一条候选入边未知。弹出时若该边合法，则该候选路径是合法的；若不合法则跳过。保留其他候选父节点使更贵但合法的连接仍可被考虑。

利用 Dijkstra 的最小代价弹出顺序，可知首次通过检查并确认一个节点时，不存在代价更小却尚未被确认的合法到达路径。这就是 Lab 8 的 Dijkstra 正确性在 Lazy PRM 下得以保留的原因。它保证的是 roadmap 内的最短合法路径，而非整个连续空间的全局最优。

### 5.7 测试要求

```bash
python3 test/dijkstra.py
```

- `test_dijkstra_r2problem`：Standard PRM 的 R2 回归测试。
- `test_dijkstra_se2problem`：Standard PRM 的 SE2 回归测试。
- `test_lazy_prm`：正确路径、起终点、parent 数组以及检测次数（提供的测试允许 10–51 次）。
- 测试中的 R2 路径为 `[start_id, 9, 2, 7, goal_id]`；它使用的是 10 个采样顶点、半径 5.0、终点 (8,8)，与后续 Map1 绘图实验参数不同。

## 6. Q2 — Path Shortcutting

### 6.1 核心思想

图上最短路径可能包含许多不必要的中间节点，因为原始图不允许半径外的直接连接。Shortcutting 是路径后处理（post-processing）：在已有合法路径中随机选择两个非相邻顶点，尝试直接连接它们。

设路径为 $P=[v_0,\ldots,v_k]$，选择 $i<j$，直接连接的代价为 $d(v_i,v_j)$，原子路径代价为：

$$L_{old}=\sum_{t=i}^{j-1}d(v_t,v_{t+1})$$

仅当以下条件都成立才接受：

$$d(v_i,v_j)<L_{old}$$

且该局部连接通过 `check_edge_validity(v_i, v_j)`。

### 6.2 本次实际实现

`search.py` 中的 `shortcut()`，仅修改 Lab 9 Q2 区域。保留老师提供的外层代码，包括 `if len(vpath) == 2`。

```python
def shortcut(rm, vpath, num_trials=100):
    for _ in range(num_trials):
        if len(vpath) == 2:
            break

        indices = np.random.choice(len(vpath), size=2, replace=False)
        i, j = np.sort(indices)
        # BEGIN Lab 9, Q2
        if j - i <= 1:
            continue

        old_length = rm.compute_path_length(vpath[i:j + 1])
        new_length = rm.heuristic(vpath[i], vpath[j])

        if new_length < old_length:
            if rm.check_edge_validity(vpath[i], vpath[j]):
                vpath = vpath[:i + 1] + vpath[j:]
        # END Lab 9, Q2
    return vpath
```

这里的 `vpath` 为 Dijkstra 返回的 Python list，`+` 是列表拼接，不是 NumPy 数组逐元素加法。

### 6.3 Python 知识点

- `range(num_trials)`：限制随机尝试次数；100 次不代表一定成功进行 100 次 shortcut。
- `np.random.choice(len(vpath), size=2, replace=False)`：选择两个不同的索引，而不是两个不同的坐标。
- `np.sort(indices)`：保证 `i < j`。
- `j - i <= 1`：相邻节点之间没有中间节点可删除。
- `vpath[i:j + 1]`：包含两端，用于计算原子路径长度。
- `vpath[:i + 1] + vpath[j:]`：保留左端点及之前路径、右端点及之后路径，删除中间节点。

例子：

```python
vpath = [0, 1, 2, 3, 4, 5]
i, j = 1, 4
old_subpath = vpath[i:j + 1]  # [1, 2, 3, 4]
new_path = vpath[:i + 1] + vpath[j:]  # [0, 1, 4, 5]
```

### 6.4 为什么先比较长度，再检测碰撞？

几何代价计算一般比碰撞检测便宜。若新连接不比原路径短，就无需检查其碰撞合法性，节省昂贵操作。对于 R2，三角不等式意味着直线距离不会大于原折线路径，但可能相等，因此仍然需要严格缩短判断。

### 6.5 Shortcutting 的性质与限制

- 保持原始起点和终点。
- 每次接受的 shortcut 都严格缩短当前路径，路径顶点数减少。
- 可以使用原 roadmap 中不存在的边，不受原 connection radius 的限制，但必须检测合法性。
- 不需要把 shortcut 边插回原图。
- 是随机、有限次数的局部优化，不保证全局最优，也不保证所有轨迹达到曲率或速度连续意义上的平滑。
- 当前 skeleton 假设路径至少有两个节点；通用实现可考虑起终点相同、空路径、浮点容差等边界情况。本次按老师要求不修改标记区域以外的代码。

测试：`python3 test/shortcut.py`。

## 7. Q3 — LazySP（Lazy Shortest Path）

### 7.1 与 Lazy PRM 的区别

Lazy PRM 在搜索展开候选节点时检查边；LazySP 先假设尚未验证的边合法，求一条候选最短路径，然后只检查这条路径上的边。

本 Lab 使用 Forward Edge Selector：从起点向终点检查，遇到第一条碰撞边后立即删除并重新搜索，不继续检查已经失效的路径。

```mermaid
graph TD
    A[Optimistic roadmap graph] --> B[Dijkstra candidate shortest path]
    B --> C[Check path edges from start to goal]
    C --> D{Invalid edge found?}
    D -->|Yes| E[Remove first invalid edge from graph copy]
    E --> B
    D -->|No| F[Return verified shortest path and parents]
```

### 7.2 LazySP 的类设计

老师已提供：

```python
self.rm = rm
self.graph = rm.graph.copy()
self.lazy = False
self.edge_status = {}
```

| 属性 | 含义 |
| --- | --- |
| `self.rm` | 原始 lazy roadmap，构建时未验证边 |
| `self.graph` | 独立的工作图，用于删除发现的碰撞边 |
| `self.lazy = False` | 让内部 Dijkstra 不再自行进行碰撞检测 |
| `self.edge_status` | 缓存边的验证结果，包括 True 和 False |

`self.lazy=False` 不代表原始 roadmap 是 Standard PRM；只是控制内部搜索的行为。真正的碰撞检测由 LazySP 自己负责。

```python
def __getattr__(self, name):
    return getattr(self.rm, name)
```

属性转发使 LazySP 对象能够像 Roadmap 一样传给原有 `search.dijkstra()`。例如自身没有 `num_vertices` 时，从 `self.rm` 获取。这是 Python duck typing 和 delegation 的实际案例。

### 7.3 Memoization（记忆化）与 edge_key

```python
def edge_key(self, u, v):
    u, v = int(u), int(v)
    if self.rm.directed:
        return (u, v)
    return (min(u, v), max(u, v))
```

- R2 无向图：`(3,5)` 与 `(5,3)` 表示同一条边，使用同一个 canonical key。
- SE2 有向图：两个方向可能对应不同轨迹，必须分别缓存。
- 不能只缓存合法边；已知碰撞的边也应该保存 `False`。
- 缓存仅在环境、机器人及局部连接几何条件不变时可复用；环境变化时需要失效或重新验证。

### 7.4 实现 check_edge()

文件：`planning/src/planning/lazysp.py`。

```python
def check_edge(self, u, v):
    # BEGIN Lab 9, Q3
    key = self.edge_key(u, v)
    if key not in self.edge_status:
        self.edge_status[key] = self.rm.check_edge_validity(u, v)
    return self.edge_status[key]
    # END Lab 9, Q3
```

这里使用 `key not in dict` 而不是 `if not dict.get(key)`，因为后者会把已缓存的 `False` 当成没有缓存。字典查找平均为 O(1)。

### 7.5 实现 solve()

```python
def solve(self, start, goal):
    # BEGIN Lab 9, Q3
    while True:
        vpath, parents = search.dijkstra(self, start, goal)

        for u, v in zip(vpath[:-1], vpath[1:]):
            if not self.check_edge(u, v):
                self.graph.remove_edge(u, v)
                break
        else:
            return vpath, parents
    # END Lab 9, Q3
```

关键点：

- `search.dijkstra(self, ...)`：搜索工作图，不传 `self.rm`，否则可能搜索到已经删除的碰撞边且触发内部 Lazy PRM 检测。
- `zip(vpath[:-1], vpath[1:])`：生成所有连续顶点对，例如 `[0,3,5,8]` → `(0,3),(3,5),(5,8)`。
- `self.graph.remove_edge(u, v)`：只修改工作图，不修改原始 roadmap。
- `break`：跳出当前 `for`，继续下一轮 `while` 搜索。
- `else` 与 `for` 对齐：仅在 `for` 正常结束且没有 `break` 时执行。
- 返回最终搜索的 `(vpath, parents)`，不是只返回路径。
- 若无路径，Dijkstra 抛出的 `nx.NetworkXNoPath` 自然向调用者传播，无需捕获并继续死循环。

### 7.6 例子：候选路径重新搜索

假设第一条候选路径为 S→A→B→G，代价为 6。检查 S→A 合法（缓存 True），A→B 碰撞（缓存 False），立即删除 A→B，暂时不检测 B→G。第二轮发现 S→A→C→G，代价为 8。S→A 已经检测过，直接使用缓存；若 A→C 和 C→G 都合法，返回第二条路径。

将上面的例子展开成缓存变化表：

| 搜索轮次 | 候选边 | 结果 | 新增真实检测次数 | 行为 |
| --- | --- | --- | ---: | --- |
| 1 | S→A | True | 1 | 缓存，继续 |
| 1 | A→B | False | 1 | 缓存，删边，立即重搜 |
| 1 | B→G | 未检测 | 0 | 当前路径失效，不必检查 |
| 2 | S→A | True（缓存） | 0 | 直接复用 |
| 2 | A→C | True | 1 | 缓存，继续 |
| 2 | C→G | True | 1 | 缓存，返回 |

该示例中 Dijkstra 执行两次，调用 `check_edge()` 五次，但真正调用底层 `rm.check_edge_validity()` 只有四次。区别在于 `check_edge()` 可能命中缓存，而 `edges_evaluated` 只统计底层真实检测。

### 7.7 为什么 LazySP 能保证 Roadmap 上的最短合法路径？

在静态环境、非负且正确的边权、准确的边合法性判断、Dijkstra 正确求最短路径等前提下：

1. 工作图初始包含所有候选边，因此包含所有实际合法路径。
2. 每轮只删除已确认碰撞的边，不会删除合法路径。
3. Dijkstra 在当前图上找到最短候选路径，它的长度不大于任意实际合法路径。
4. 当这条候选路径的所有边都合法时，它本身也是合法路径，因此就是原 roadmap 上的最短合法路径。

有限图中，每次失败至少删除一条边，因此在成功返回或者确认无路径前，失败重搜次数最多为候选边数。最坏情形下会有大量重复搜索；这解释了为什么碰撞检测次数少不意味着总运行时间短。

### 7.8 测试要求

```bash
python3 test/lazysp.py
```

- `test_lazysp_r2problem`：正确最短路径、全部路径边合法、恰好 10 次碰撞检测。
- `test_lazysp_memoization`：每条边最多检测一次、合法和碰撞结果均正确缓存、原图保持完整、只从工作图移除碰撞边、无向图反向访问命中缓存。

注意：10 次是单元测试参数下的要求；Map1 绘图实验中实际为 14 次，两者不是同一个实验。

## 8. 三种 planner 的对比与复杂度直觉

| 特性 | Standard PRM | Lazy PRM | LazySP |
| --- | --- | --- | --- |
| 何时检查边 | 构图及添加起终点时 | 搜索弹出候选条目时 | 获得候选最短路径后 |
| 检测对象 | 所有候选边 | 搜索需要考虑的候选边 | 候选路径上的边 |
| 搜索次数（单次查询） | 一次 | 一次 | 可能多次 |
| 初始图是否有碰撞边 | 否（按检测结果） | 可能有 | 可能有 |
| 如何处理碰撞 | 不加入非法边 | 跳过对应候选条目 | 删除工作图中的非法边并重新搜索 |
| 本 Lab 是否显式缓存 | 无 | 无 | 有，True/False 都保存 |
| 最短路径含义 | Roadmap 最短合法路径 | 同左 | 同左 |
| 主要代价 | 大量前置碰撞检测 | 队列处理与按需检测 | 重复图搜索与按需检测 |

设 $M$ 为候选边数，$c$ 为平均单边碰撞检测代价，$S$ 为一次图搜索的开销，$K$ 为碰撞检测调用次数，$R$ 为 LazySP 的搜索轮数。忽略共同的采样与候选图构建开销，可用以下粗略模型理解：

- Standard PRM：$Mc+S$。
- Lazy PRM：$Kc+S_{lazy}$。
- LazySP：$Kc+\sum_{i=1}^{R}S_i$。

这是分析模型，不是实际 profiling 结果。LazySP 借助缓存使每条候选边最多检测一次，空间上需要工作图副本和最多 O(M) 的边缓存。它在碰撞检测昂贵、重搜开销相对低时可能更有优势；Standard PRM 的前置成本可被静态地图中的重复查询摊薄。

### 8.1 渐近复杂度（补充复习）

令 $V$ 为节点数，$M$ 为初始候选边数，$C$ 为一次边检测的上界代价，$S=O(V+M\log(M+1))$ 为本 Lab 重复条目式堆搜索的开销上界（忽略共同构图）。

| 方法 | 查询及相关检测时间上界 | 额外主要空间 |
| --- | --- | --- |
| Standard PRM | $O(MC+S)$，包括前置检测 | 图、队列与 parent 数组 |
| Lazy PRM | $O(KC+S)$，$K$ 为实际检测次数 | 图、队列与 parent 数组 |
| LazySP | $O(RS+KC)$，$R\le M+1$，$K\le M$ | 额外图副本和边缓存 $O(V+M)$ |
| Shortcutting | $O(T(L+C))$ 的粗略上界，$T$ 为 trials，$L$ 为初始路径顶点数 | 路径切片与拼接 $O(L)$ |

LazySP 每次失败至少移除一条边，所以最多有 $M$ 次失败搜索，另外至多一次终止搜索。上述复杂度仅用于理解取舍，不含不同采样实现的共同成本；实际 `connect_vertices` 会构造 $V\times V$ 的距离矩阵，因此也有二次规模的候选构建时间和空间成本。

## 9. Roadmap API 与实验计数

| API / 属性 | 用途 |
| --- | --- |
| `rm.graph` | NetworkX 加权图 |
| `rm.vertices` | 节点 configuration 数组 |
| `rm.num_vertices` | 当前节点数，包含添加后的起终点 |
| `rm.lazy` | 是否延迟碰撞检测 |
| `rm.directed` | 是否有向图 |
| `rm.heuristic(u, v)` | 两节点间的代价估计/本 Lab 连接代价 |
| `rm.check_edge_validity(u, v)` | 根据节点 ID 检查局部轨迹 |
| `rm.compute_path_length(vpath)` | 对相邻顶点的代价求和 |
| `rm.compute_qpath(vpath)` | 将顶点 ID 序列转为局部轨迹状态序列 |
| `rm.edges_evaluated` | 碰撞检测函数的调用次数 |

```python
def check_edge_validity(self, n1, n2):
    self.edges_evaluated += 1
    return self.problem.check_edge_validity(
        self.vertices[n1, :], self.vertices[n2, :],
    )
```

> [!warning] Edges 与 Edges evaluated 不同
> `Edges` 是某个阶段图中存在的边数；`Edges evaluated` 是检测调用次数，包含被拒绝的碰撞边和可能的重复调用，不是仅统计合法边，也不必然等于不同边的数量。

## 10. 本次真实实验数据与结论

### 10.1 Map2：三种算法比较

固定参数：Halton sampling、600 个采样顶点、连接半径 100、起点 (252,115)、终点 (350,350)，不执行 shortcutting。实际总顶点数 602。

| Planner | Initial graph edges | Path length | Edges evaluated | Planning time (s) |
| --- | ---: | ---: | ---: | ---: |
| Standard PRM | 19972 | 362.886927 | 23016 | 0.667093 |
| Lazy PRM | 23016 | 362.886927 | 2355 | 0.141099 |
| LazySP | 23016 | 362.886927 | 769 | 15.664734 |

- Standard PRM 共检测 23016 条候选边，保留 19972 条合法边。
- Lazy PRM 相比 Standard PRM 减少约 89.77% 的检测调用，本次运行时间最短。
- LazySP 相比 Standard PRM 减少约 96.66% 的检测调用，本次运行时间反而最长。
- 三种算法均得到相同的路径长度；相同长度本身不证明节点序列一定相同。

检测调用减少率：$1-K_{new}/K_{baseline}$。

LazySP 可能慢在反复执行 Dijkstra，特别是候选图大、碰撞边需要逐条删除时。这是根据实现和实验结果作出的合理解释，而非单独测量得到的性能瓶颈结论。运行时间是单次测量，不是多次重复实验的均值；Lab 8 中记载规划计时覆盖构图、起终点插入及搜索，本次没有另行对各阶段 profiling。

### 10.2 Map1：Shortcutting

固定参数：25 个采样顶点、连接半径 3.0、起点 (1,1)、终点 (7,8)。

| Metric | Before | After |
| --- | ---: | ---: |
| Path length | 12.960450 | 12.591492 |
| Path vertices | 7 | 3 |
| Path segments | 6 | 2 |

路径长度减少约 0.368958，约 2.85%；中间节点从 5 个减少为 1 个。原路径沿障碍物底部和右侧有多个转折，优化后只有两段直线和一个中间顶点。结果由碰撞检测器验证。Shortcutting 耗时 0.030075 秒。

实验显示两个窗口是正常的：第一张是原 Lazy PRM 路径，第二张是后处理路径。命令中的 `Edges evaluated: 24` 在 shortcutting 之前打印，不含后处理碰撞检测次数。

### 10.3 Map1：Edge evaluation anomaly

| Planner | Path length | Edges evaluated |
| --- | ---: | ---: |
| Standard PRM | 12.960450 | 60 |
| Lazy PRM | 12.960450 | 24 |
| LazySP | 12.960450 | 14 |

本次 Lazy PRM 没有出现比 Standard PRM 检测更多的异常。Map1 上 LazySP 相比 Lazy PRM 减少 41.67% 的检测调用，符合老师的 14 次预期。

**为什么某些实现仍可能出现异常？**

- 在 `expanded` 判断之前检测边，会对已经确认的节点产生无用的检测。
- 无向图的同一条边可能在相反方向被重复检测（例如在遍历邻居时不做过滤）。
- 多次候选处理或多次查询中未复用之前的边验证结果。
- 计数器统计的是函数调用，而不是唯一的边。

> [!note] 对本次实现的进一步区分
> 在当前单次搜索中，父节点在确认后才扩展，且已 expanded 的邻居不入队；每个节点仅扩展一次。因此，对简单无向图，一条边通常至多沿一个方向入队并被检测，不能把其他实现的重复检测问题当成本次实际发生的错误。缓存是更一般的解决方法，尤其适用于反复搜索的 LazySP。

**解决方法：**先跳过已 expanded 节点，不给已 expanded 的邻居入队，并在需要时缓存合法和非法边；无向图使用 canonical key，有向图保留方向。当前 Q1 已采用前两种过滤方法，Q3 实现了显式缓存。本次没有为了复现异常而修改代码。

## 11. Python 与软件工程知识点速查

| 概念 | 本次实际用途 |
| --- | --- |
| `collections.namedtuple` | 有字段名的优先队列条目 |
| `itertools.count()` | 唯一 tie-breaker |
| `np.zeros` / `np.ones` | 初始化 expanded 与 parents |
| `continue` | 跳过当前无效候选或无意义的 shortcut |
| `break` | 停止当前候选路径检查并触发重搜 |
| `for ... else` | 所有边通过检查时返回路径 |
| `zip` | 遍历路径相邻节点对 |
| List slicing | 截取子路径、移除中间顶点 |
| `np.random.choice` | 无放回随机索引采样 |
| Tuple / Dictionary | 用可哈希的边 key 保存检测结果 |
| `__getattr__` | 属性缺失时代理到原 Roadmap |
| `nx.Graph` / `nx.DiGraph` | 无向/有向 Roadmap |
| `graph.copy()` | 保持原始图不受删除操作影响 |
| `nx.NetworkXNoPath` | 不存在图上可行路径时的异常 |
| Regression test | 验证新优化没有破坏 Lab 8 功能 |

## 12. 常见错误与排查

| 错误 | 后果 / 正确做法 |
| --- | --- |
| 不判断 `parent != NULL` | 错误检测起点的入边，甚至负索引误访问 |
| 先设置 expanded，再检测碰撞 | 合法候选父节点以后也无法被采用 |
| 一看到较短的未验证候选就丢弃其他条目 | 较短候选碰撞时可能找不到合法路径 |
| 把 `if rm.lazy` 放到错误位置 | Standard PRM 重复检测或 Lazy PRM 漏检测 |
| Shortcutting 只比较距离 | 可能穿过障碍物 |
| Shortcutting 只检测碰撞、不比较长度 | 可能接受没有缩短甚至更长的连接 |
| 切片使用 `vpath[i:j]` 计算原子路径 | 漏掉右端点及最后一段 |
| LazySP 调用 `search.dijkstra(self.rm, ...)` | 搜索错误的图并可能重复使用碰撞边 |
| `if not self.edge_status.get(key)` | 把缓存的 False 当成未缓存 |
| 删除 `self.rm.graph` 中的边 | 破坏原始 roadmap |
| 发现非法边后继续检查旧路径 | 浪费碰撞检测，违反 forward selector 要求 |
| `for...else` 缩进错误 | 可能在没有验证全部边时返回 |
| 只返回 `vpath` | 不符合要求的 `(vpath, parents)` 接口 |
| 把绘图参数 `(7,8)` 与测试参数 `(8,8)` 混淆 | 图片和检测次数与参考值不一致 |

## 13. 实验与测试命令（复现）

在 ROS 环境下：

```bash
cd ~/mushr_ws/src/mushr478
# 获取老师最新 skeleton；更新前先检查 git status
# git pull skeleton main
cd ~/mushr_ws
catkin build
source ~/mushr_ws/devel/setup.bash
roscd planning
```

测试：

```bash
python3 test/dijkstra.py
python3 test/shortcut.py
python3 test/lazysp.py
```

实际结果：Dijkstra R2、Dijkstra SE2、Lazy PRM、Shortcutting、LazySP R2、LazySP memoization，共六个测试全部通过。Lab 8 的 `roadmap.py` 未修改；本次最后一次独立 roadmap 回归测试未在对话中确认。

Map1：

```bash
python3 scripts/run_search -m test/share/map1.txt -n 25 -r 3.0 r2 -s 1 1 -g 7 8
python3 scripts/run_search -m test/share/map1.txt -n 25 -r 3.0 --lazy --show-edges r2 -s 1 1 -g 7 8
python3 scripts/run_search -m test/share/map1.txt -n 25 -r 3.0 --lazy --shortcut --show-edges r2 -s 1 1 -g 7 8
python3 scripts/run_search -m test/share/map1.txt -n 25 -r 3.0 --algorithm lazysp --show-edges r2 -s 1 1 -g 7 8
```

Map2：

```bash
python3 scripts/run_search -m test/share/map2.txt -n 600 -r 100 r2 -s 252 115 -g 350 350
python3 scripts/run_search -m test/share/map2.txt -n 600 -r 100 --lazy r2 -s 252 115 -g 350 350
python3 scripts/run_search -m test/share/map2.txt -n 600 -r 100 --algorithm lazysp r2 -s 252 115 -g 350 350
```

原作业图片存放在 Git 仓库 `planning/writeup/`，文件名：`halton_map1_lazy_prm_path.png`、`halton_map1_shortcut_path.png`、`halton_map1_lazysp_path.png`。本复习笔记为独立 Markdown，不依赖图片附件即可阅读。

提交记录：`1070b9b`，tag `submit-lab9` 已成功推送并验证。老师要求只修改 Lab 标记内的代码；本次编程修改位于 `search.py` 与 `lazysp.py` 中。报告与三张图片另行提交。

## 14. 复习自测（考试 / 面试）

> [!question]- 1. Lazy PRM 为什么比 Standard PRM 可能更高效？
> 它延迟验证候选边，只检查搜索所需要的连接，避免在构图时检查大量不会用到的边。

> [!question]- 2. Lazy PRM 和 LazySP 有什么本质区别？
> Lazy PRM 在一次图搜索中按候选节点检查入边；LazySP 先求候选最短路径，只检查该路径上的边，发现碰撞就删除并重新搜索，同时缓存验证结果。

> [!question]- 3. 为什么必须在碰撞检测之后设置 expanded？
> 因为当前候选父边碰撞不代表节点不可达。先标记会阻止后续合法候选连接该节点。

> [!question]- 4. 为什么 Lazy PRM 允许多个 QueueEntry 指向相同节点？
> 尚未验证的低代价候选可能碰撞，需要保留其他候选父节点，直到合法连接被确认。

> [!question]- 5. 起点为什么不检测 parent edge？
> 它没有父节点，parent 为 NULL (-1)，没有需要检测的入边。

> [!question]- 6. 为什么 Shortcutting 可以使用 Roadmap 中原本不存在的边？
> 它是对已找到路径的后处理，可以直接尝试连接原路径上的两个状态，只需局部连接合法且代价更小，不受原构图半径约束。

> [!question]- 7. Shortcutting 是否保证得到连续空间全局最短路径？
> 不保证。它是基于已有路径的有限随机局部优化，只能保证接受的操作缩短并保持检测意义上的合法性。

> [!question]- 8. 为什么 R2 与 SE2 的 edge key 不一样？
> R2 的边在本实现中是无向的，可以归一化端点顺序；SE2 为有向连接，反向运动可能不等价。

> [!question]- 9. 为什么缓存 False 与缓存 True 同样重要？
> 失败也是已完成的昂贵计算结果。若把 False 当成缓存缺失，碰撞边会被重复检测。

> [!question]- 10. LazySP 为什么在发现第一个碰撞后立即重新搜索？
> 当前候选路径已经非法，继续检查其余边可能浪费工作。先删除已知碰撞边，再选择新的候选最短路径。

> [!question]- 11. 为什么 Map2 中 LazySP 检测最少但运行最慢？
> 可能因为反复执行 Dijkstra 的开销超过了节省的碰撞检测开销。该解释符合算法结构，但本次没有单独 profiling 验证。

> [!question]- 12. LazySP 没有可行路径时应该怎样处理？
> 允许内部 Dijkstra 抛出 NetworkXNoPath 并向调用者传播；不要无限重试。

> [!question]- 13. Python for...else 什么时候执行 else？
> 当 for 循环正常结束、没有执行 break 时执行。LazySP 用它表示候选路径所有边都通过检查。

> [!question]- 14. 为什么 edges_evaluated 有可能大于图的边数？
> 计数器记录检测函数调用，包含被拒绝的候选边和潜在重复检测，而图边数可能只包含已保留的边。

> [!question]- 15. 如何证明 LazySP 返回的是图上最短合法路径？
> 工作图始终保留所有实际合法边，最短候选代价不大于任何合法路径。候选路径全部通过验证时，它同时是合法路径，因此达到图上最优。

### 14.1 考前口头讲解练习

试着在 60 秒内不看代码回答：

> 为什么 LazySP 在理论上可以显著减少昂贵的碰撞检测，却在我的 Map2 实验中比 Lazy PRM 慢？

参考回答：Standard PRM 在构图时检查所有候选边；Lazy PRM 在搜索期间检查候选入边；LazySP 则只检查候选最短路径，遇到第一条碰撞边即删边重搜，同时缓存已经检查的边。因此，在 Map2 的同一配置下，LazySP 只检测 769 次，远少于 Lazy PRM 的 2,355 次和 Standard PRM 的 23,016 次，但它的规划时间为 15.664734 秒，可能是重复 Dijkstra 的成本超过了减少碰撞检测的收益。我们没有单独 profiling，因此不能断言唯一瓶颈。这说明算法选择必须考虑检测与图搜索的相对成本，而不是只看碰撞检测数量。

## 15. 最终记忆清单

- [ ] 能解释状态合法与边合法的区别。
- [ ] 能写出 Standard PRM / Lazy PRM / LazySP 的算法流程并比较检测时机。
- [ ] 能解释 Dijkstra 中 queue entry、expanded、parents 的关系。
- [ ] 能解释为何保留多个候选父节点，且只在合法后 expanded。
- [ ] 能不看答案实现 Lazy PRM 的三行核心逻辑。
- [ ] 能用 Python 切片实现 Shortcutting，并检查长度和碰撞。
- [ ] 能独立实现 `check_edge` 和 `solve` 两个 LazySP 方法。
- [ ] 能解释 `for...else`、`zip`、`__getattr__` 和有向/无向缓存 key。
- [ ] 能区分图上最短路径与连续空间最短路径。
- [ ] 能解释碰撞检测次数与运行时间不一定正相关，以及 Map2 的实验结果。
- [ ] 能解释如何用缓存和 expanded 过滤减少重复检测。

> [!tip] 一句话记忆
> Standard PRM：先验边，再找路。Lazy PRM：边找路，边验候选入边。LazySP：先找候选最短路，只验这条路，遇到碰撞就删边重搜。Shortcutting：找到合法路后，尝试安全抄近路。

## 16. 参考资料与来源说明

- 课程作业： [CS 6983 — Lab 9](https://sniyaz.github.io/comp-robo/lab9/)（本笔记依据已提供的 Lab 9 PDF、代码 skeleton 与作业要求整理）。
- 本次实际提交：`planning/src/planning/search.py`、`planning/src/planning/lazysp.py` 的对话中提供的实现与测试日志，以及本次 `planning/writeup/lab9.md`。
- Lab 8 报告及实验数据：用于复用 Map2 配置及理解规划计时背景。
- LazySP 原论文（课程 skeleton 引用）：Dellin & Srinivasa, *A Unifying Formalism for Shortest Path Problems with Expensive Edge Evaluations via Lazy Best-First Search over Paths with Edge Selectors*, ICRA 2016. [arXiv:1603.03490](https://arxiv.org/abs/1603.03490)。本笔记未另行研读该论文全文。

补充的正确性论证、复杂度直觉、Python 边界情况与自测题为学习用扩展，不是老师要求额外提交的代码。实验数据均来自本次实际运行记录。
