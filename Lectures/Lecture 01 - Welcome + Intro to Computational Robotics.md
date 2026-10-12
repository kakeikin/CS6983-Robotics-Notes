---
course: CS6983 Computational Robotics
semester: Fall 2026
lecture: 1
topic: Welcome + Intro to Computational Robotics
tags:
  - robotics
  - perception
  - planning
  - control
  - mushr
  - course-logistics
status: reviewing
---

# Lecture 01 - Welcome + Intro to Computational Robotics

## 1. Big Picture

Lecture 1 主要介绍三件事：

1. 这门课在学什么、如何组织。
2. 一个机器人系统从 hardware 到 computation 的基本结构。
3. 这学期会使用的 MuSHR 平台、课程要求、作业和评分规则。

这节课最重要的技术主线是：

```text
Sensors
   ↓
Perception
   ↓
Planning
   ↓
Control
   ↓
Actuators
```

这也是后续 [[Lecture 02 - Sense, Plan, Act + Intro to Perception]] 的起点。

---

# Part I - How Does a Robot Work?

## 2. Hardware Layer

机器人最底层首先是硬件：

### Sensors

Sensors 是让机器人感知周围世界的硬件。

Slides 举例：

- LiDAR
- cameras
- radar

可以把它理解成：

> Sensors = robot “sees” the world.

---

### Actuators

Actuators 是让机器人真正发生物理运动的硬件。

例如：

- motors
- steering mechanisms
- drive systems

可以把它理解成：

> Actuators = robot physically acts on the world.

---

## 3. What Happens Between Sensors and Actuators?

课程提出一个核心问题：

> Sensors 获取信息以后，到 Actuators 执行动作之前，中间到底发生了什么？

答案是：

### Computational Layer

```text
Sensors
   ↓
Perception
   ↓
Planning
   ↓
Control
   ↓
Actuators
```

其中：

- [[Perception]]
- [[Motion Planning]]
- [[Control]]

共同构成机器人系统中的主要 computational pipeline。

---

## 4. Perception

Perception 负责：

> 从传感器数据中理解当前世界。

在 slides 的示意图中，Perception 会利用 sensor input 去理解：

- robot 在哪里
- obstacles 在哪里
- 周围环境是什么样

后续 Lecture 2 会把这一部分正式叫作：

[[Sense, Plan, Act]]

其中：

- Perception = Sense

---

## 5. Planning

Planning 负责：

> 根据当前 world model 决定机器人应该怎么走。

在 slides 的图里，Planning 会生成一条：

- path
- trajectory 轨道
- route

让机器人绕过障碍并到达目标。

后续会进一步学习：

[[Motion Planning]]

---

## 6. Control

Control 负责：

> 把规划好的 path 转换成实际 actuator commands。

也就是说：

Planning 告诉机器人：

> “你应该走这条路径。”

Control 决定：

> “电机、转向和其他 actuator 应该具体怎么动，才能跟上这条路径。”

---

## 7. Computational Robotics Pipeline

因此，Lecture 1 的核心架构可以写成：

```text
HARDWARE LAYER
Sensors
   ↓

COMPUTATIONAL LAYER
Perception
   ↓
Planning
   ↓
Control

HARDWARE LAYER
   ↓
Actuators
```

> [!important]
> 这门课主要关注的不是硬件设计，而是从 sensor data 到 actuator commands 之间的 computational reasoning。

---

# Part II - Course Focus

## 8. What Does CS6983 Focus On?

Slides 展示的 computational layer 是：

- Perception
- Planning
- Control

课程总体上涉及这三块，但重点更多放在：

- Perception
- Planning

Control 也会涉及，但不是课程最主要的部分。

这正好对应后续课程内容：

- Lecture 2: [[State Estimation]]
- Lecture 3: [[Motion Model]]
- 后续：planning / graph search / robotics algorithms

---

# Part III - Robotics Platform

## 9. MuSHR

课程使用的平台是：

**MuSHR**

全称：

**Multi-Agent System for Non-Holonomic Racing**

这是一个小型赛车机器人平台。

---

## 10. Why MuSHR?

MuSHR 的特点：

- 面向 robotics education / research
- 适合研究 non-holonomic vehicle motion
- 可以用于 multi-agent racing
- 硬件成本较低

但这门课是：

> **Computational Robotics**

因此：

> 不要求学生必须实际操作硬件机器人。

课程主要通过 simulation / VM 完成实验。

---

## 11. Computational Course

Slides 强调：

> Since this is a Computational course, you aren’t required to work with hardware.

所以课程重点是：

- algorithms
- modeling
- probability
- planning
- state estimation
- software implementation

而不是：

- soldering
- mechanical design
- circuit construction

---

# Part IV - Why Study Computational Robotics?

## 12. It Combines Many Areas

Slides 给出的例子包括：

- math
- probability theory
- graphs
- Dijkstra
- algorithms

所以 Computational Robotics 是很多 CS / math topic 的结合。

可以把它理解成：

```text
Robotics
=
Algorithms
+ Probability
+ Geometry
+ Optimization
+ Software
+ Real-World Systems
```

> [!note]
> 上面的组合是对 slides 中 “Cool math / Probability theory / Graphs / Dijkstra / and more” 的整理。

---

## 13. Robotics Can Affect Real People

Slides 强调：

> Your work can change lives.

机器人可以用于：

- assistive robotics
- autonomous systems
- transportation
- safety-critical applications

---

## 14. Robotics = Great Responsibility

课程用 2018 年 Uber ATG fatal collision 作为反例，强调：

> Robotics systems can directly affect human safety.

Slides 的核心提醒：

> **Your work affects real people. Always remember that.**

因此在机器人系统中，算法错误可能不只是：

```text
wrong output
```

而可能造成：

```text
physical consequence
```

> [!warning]
> Robotics 是 safety-critical field。
>
> 算法、perception、planning 和 control 的错误可能影响真实的人。

---

# Part V - Course Structure

## 15. Prerequisites

Slides 列出的推荐先修内容：

- CS 5100 - Foundations of AI
- CS 5800 - Algorithms
- Basic Linear Algebra

Linear Algebra 需要熟悉：

- matrices
- vectors
- coordinate transformations

这些 prerequisite 虽然不是硬性退课条件，但老师强调：

> **STRONGLY recommended**

如果缺少这些背景，需要边上课边补。

---

## 16. Class Format

课程时间：

**Wednesday 5:00 PM - 8:20 PM**

课堂分成两部分：

### First Half

Lecture

### Second Half

Lab

可以理解为：

```text
Lecture
  ↓
Break
  ↓
Lab
```

---

## 17. Class Website

课程网站是这门课的 “home base”。

需要重点查看：

- syllabus
- calendar
- assignment release dates
- assignment due dates
- lab materials

---

## 18. Piazza

Piazza 用于：

- asking questions
- getting help
- helping classmates

老师倾向于让：

> non-personal questions

优先发到 Piazza，因为这样其他同学也可以看到答案。

---

## 19. Required Materials

课程不要求 textbook。

主要需要：

- 一台可以运行 class VM 的 laptop

而且：

> Lab 时必须带 laptop。

---

# Part VI - Assignments and Grading

## 20. Lab Assignments

每个 lecture 都有对应的：

**Lab coding assignment**

通常：

- in class 开始做
- release 后的下一个 Tuesday 截止

Slides 特别提醒：

> extra time after Saturday office hours should be treated as emergency time.

---

## 21. Late Submission Policy

Lab deadline：

**11:59 PM**

Late penalty：

- 每迟一天：扣原始满分的 10%
- 超过 3 天：不能再提交

如果发生特殊情况：

> email the instructor

---

## 22. Grade Breakdown

课程成绩：

| Component | Weight |
| --- | ---: |
| Labs | 30% |
| Midterm Exam | 30% |
| Final Exam | 40% |

老师希望：

> 学生在 Labs 上应该尽量接近 100%。

---

## 23. Why Is the Course Exam-Heavy?

Slides 给出两个原因：

1. LLMs exist, so exams provide a controlled way to measure understanding.
2. Exams also help prepare students for Robotics Engineer interviews.

课程会提供：

- Midterm practice exam
- Final practice exam

---

## 24. Grade Cutoffs

Slides 给出的 cutoff：

| Grade | Minimum |
| --- | ---: |
| A | 90% |
| B | 80% |
| C | 70% |
| D | 60% |
| F | < 60% |

老师保留 curve 的权利，但：

> curve 只会帮助学生，不会让成绩变差。

---

# Part VII - Academic Honesty and LLM Policy

## 25. Allowed LLM Use

Slides 明确允许使用 LLM：

> 用于 high-level conceptual questions。

例如：

- 解释 course material
- 作为 study buddy
- 帮助理解概念

---

## 26. Not Allowed LLM Use

Slides 明确禁止：

- 用 LLM 生成 assignment code
- 让 LLM 直接回答 lab write-up questions

课程的总结规则是：

> Treat an LLM like another student in the class.

也就是说：

### Allowed

- conceptual guidance
- explanation
- high-level questions

### Not Allowed

- sharing answers
- generating assignment code
- directly answering lab write-ups

> [!warning]
> 做 Lab 时，要严格区分：
>
> **conceptual explanation** 和 **direct assignment solution**。

---

## 27. Collaboration Policy

Lab assignment 可以：

- 最多 3 人一组
- 每个 assignment 可以换组

但是：

> 每个人都必须提交到自己的 repo。

Write-up 中也需要写：

- group member names
- NEU emails

---

## 28. What Is Not Allowed in Collaboration?

如果对方不是你的 lab group member：

不应该：

- 看他们的 assignment code
- 看他们的 write-up
- 给他们看你的 code / write-up
- 使用 online solutions
- 使用 previous students' solutions

但：

> conceptual questions are fine.

---

## 29. Cheating Detection

Slides 说明会使用：

- GitHub Classroom cheating-detection tools
- MOSS

来检查代码相似度。

---

## 30. Possible Penalties

可能包括：

- assignment 记 0 分
- 更严重的 penalty
- referral to Northeastern

所以最重要的策略是：

> Start early and ask for help before falling too far behind.

---

# Part VIII - Lab Workflow

## 31. Lab 1

Lecture 1 对应：

**Lab 1: Setting Up Your Machine**

主要是：

- setup class VM
- prepare development environment
- connect GitHub
- get repo ready

---

## 32. GitHub Requirement

开始 Lab 前需要：

- 完成 GitHub linking
- 把 instructor 和 TA 加到 repo

课程使用 GitHub repo 进行 assignment submission。

---

## 33. Partner Work

Lab 可以小组合作，但：

> 每个学生仍然必须提交自己的 repo。

而且：

- Lab 1 的组员
- Lab 2 的组员

可以不同。

---

# Part IX - Connections to Later Lectures

## 34. Lecture 1 → Lecture 2

Lecture 1 建立整体 pipeline：

```text
Sensors
  ↓
Perception
  ↓
Planning
  ↓
Control
  ↓
Actuators
```

Lecture 2 会正式把它命名为：

$$
\boxed{Sense \rightarrow Plan \rightarrow Act}
$$

并重点进入：

[[Perception]]

和：

[[State Estimation]]

---

## 35. Lecture 2 → Lecture 3

Lecture 2 会进一步得到 HMM state estimator：

$$
Bel(x_t)
=
\eta P(z_t|x_t)
\sum_{x_{t-1}}
P(x_t|x_{t-1},u_t)
Bel(x_{t-1})
$$

Lecture 3 再专门解释其中的：

$$
P(x_t|x_{t-1},u_t)
$$

也就是：

[[Motion Model]]

所以前三节课的关系可以记成：

```text
Lecture 1
Robot Architecture
      ↓
Lecture 2
Sense-Plan-Act + State Estimation
      ↓
Lecture 3
Motion Model
```

---

# Key Takeaways

> [!summary]
> 1. 一个机器人系统包含 hardware layer 和 computational layer。
> 2. Hardware layer 主要包括 Sensors 和 Actuators。
> 3. Computational layer 主要包括 Perception、Planning、Control。
> 4. Perception 把 sensor data 转化成对世界的理解。
> 5. Planning 决定机器人应该采取什么 path。
> 6. Control 把 path 转换成 actuator commands。
> 7. CS6983 是一门 Computational Robotics 课程，不要求必须操作实体硬件。
> 8. 课程使用 MuSHR 作为主要 robotics platform。
> 9. Robotics 是 safety-critical field，系统错误可能影响真实的人。
> 10. Labs 占 30%，Midterm 30%，Final 40%。
> 11. LLM 可以用于概念解释，但不能用于生成 assignment code 或直接回答 lab write-up。
> 12. Lecture 1 的 robot architecture 是 Lecture 2 的 Sense-Plan-Act 的基础。

---

# Review Questions

### Q1. What are the two main hardware components introduced in Lecture 1?

- Sensors
- Actuators

---

### Q2. What is the role of sensors?

Sensors let the robot observe the world around it.

---

### Q3. What is the role of actuators?

Actuators physically move or affect the robot.

---

### Q4. What are the three major computational components?

- Perception
- Planning
- Control

---

### Q5. What does Perception do?

It interprets sensor data to understand the current world.

---

### Q6. What does Planning do?

It determines a path or sequence of actions for the robot.

---

### Q7. What does Control do?

It sends actuator commands so the robot follows the desired path.

---

### Q8. What platform does the course use?

MuSHR.

---

### Q9. Is physical robot hardware required?

No. The course is computational and does not require students to work with hardware.

---

### Q10. What is the grade breakdown?

- Labs: 30%
- Midterm: 30%
- Final: 40%

---

### Q11. How may LLMs be used?

For high-level conceptual help and explanations.

---

### Q12. What LLM use is prohibited?

- generating assignment code
- directly answering lab write-up questions

---

# Connections

- [[Perception]]
- [[Motion Planning]]
- [[Control]]
- [[Sense, Plan, Act]]
- [[State Estimation]]
- [[Motion Model]]
- [[MuSHR]]
- [[Lecture 02 - Sense, Plan, Act + Intro to Perception]]
- [[Lecture 03 - Motion Models]]
