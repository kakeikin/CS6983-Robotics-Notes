# CS 6983 Lab 1 — ROS, MuSHR, Git & Fibonacci Publisher

> Course: CS 6983 / MuSHR Computational Robotics  
> Lab: Lab 1  
> Main goals: set up the robotics VM, understand ROS basics, run the MuSHR simulator, implement a Fibonacci ROS publisher, write a launch file, test the code, and submit correctly with Git/GitHub.

---

## 1. What This Lab Was Really Teaching

Lab 1 is not only about writing Fibonacci code. The main purpose is to make sure the entire robotics development workflow works end to end:

1. Set up the course VM on Apple Silicon using UTM.
2. Configure Git and GitHub SSH authentication inside the VM.
3. Clone the private class repository and connect it to the instructor skeleton repository.
4. Understand ROS workspace layering.
5. Build ROS workspaces with `catkin`.
6. Launch the MuSHR simulator.
7. Use RViz to visualize ROS data.
8. Understand ROS nodes, topics, publishers, subscribers, parameters, and launch files.
9. Implement and test a ROS Python node.
10. Submit the work correctly using Git and the required submission tag.

The important takeaway is that robotics software development is a combination of:

- Linux
- Git
- Python/C++
- ROS
- simulation
- testing
- debugging

---

# 2. Environment Architecture

## 2.1 Mac Host vs Ubuntu VM

The physical machine is a MacBook with Apple Silicon M3.

ROS Noetic and the course simulator run inside an Ubuntu virtual machine using **UTM**.

Important distinction:

```text
Mac host
└── UTM
    └── Ubuntu VM
        ├── ROS Noetic
        ├── dependencies_ws
        ├── mushr_ws
        └── course code
```

Most course commands must be run **inside the Ubuntu VM**, not in the macOS terminal.

You can recognize the environments by the terminal prompt.

Mac example:

```bash
jiaxin@Jiaxins-MacBook-Pro %
```

VM example:

```bash
robot@mushr-vm:~$
```

---

# 3. GitHub and Git Setup

## 3.1 Course Repository Requirements

The course repository must be:

```text
Repository name: mushr478
Visibility: Private
```

Instructor and TA collaborators must be added.

The repository is used for all labs during the semester.

---

## 3.2 Git Configuration

Inside the VM:

```bash
git config --global user.name "Jiaxin Jia"
git config --global user.email "jia.jiax@northeastern.edu"
```

These values are stored globally for commits made in the VM.

Check configuration:

```bash
git config --global --list
```

---

## 3.3 SSH Authentication

Generate an SSH key:

```bash
ssh-keygen -t ed25519
```

View the public key:

```bash
cat ~/.ssh/id_ed25519.pub
```

Add the public key to GitHub under:

```text
GitHub → Settings → SSH and GPG keys
```

Test authentication:

```bash
ssh -T git@github.com
```

Successful output looks like:

```text
Hi <username>! You've successfully authenticated...
```

### Why SSH matters

SSH allows the VM to authenticate with GitHub without repeatedly entering credentials.

---

# 4. Git Remotes: `origin` vs `skeleton`

The course uses two important remotes.

## `origin`

Your private repository:

```text
git@github.com:<your-username>/mushr478.git
```

You push your completed work here.

## `skeleton`

Instructor starter repository:

```text
git@github.com:sniyaz/mushr478.git
```

You pull starter code and future lab updates from here.

Add the skeleton remote:

```bash
git remote add skeleton git@github.com:sniyaz/mushr478.git
```

Verify remotes:

```bash
git remote -v
```

Expected conceptually:

```text
origin    -> your private repo
skeleton  -> instructor repo
```

### Mental model

```text
Instructor skeleton repo
        ↓ pull
Local VM repository
        ↓ push
Your private GitHub repo
```

---

# 5. ROS Workspaces

The course uses two custom workspaces plus the ROS installation itself.

```text
/opt/ros/noetic
      ↑
~/dependencies_ws
      ↑
~/mushr_ws
```

This is called a **workspace overlay**.

---

## 5.1 Root ROS Workspace

ROS Noetic is installed under:

```text
/opt/ros/noetic
```

Activate it with:

```bash
source /opt/ros/noetic/setup.bash
```

---

## 5.2 Dependencies Workspace

Location:

```text
~/dependencies_ws
```

Contains simulator and hardware dependencies.

Important rule:

> Do not modify files inside `dependencies_ws`.

Build commands:

```bash
source /opt/ros/noetic/setup.bash
cd ~/dependencies_ws/src
rosdep install --from-paths . --ignore-src -y -r
cd ~/dependencies_ws
catkin clean
catkin build
source ~/dependencies_ws/devel/setup.bash
```

Successful build output:

```text
Summary: All ... packages succeeded!
Failed: None
```

---

## 5.3 Project Workspace

Location:

```text
~/mushr_ws
```

This is where the course repository lives:

```text
~/mushr_ws/src/mushr478
```

Build it after the dependencies workspace:

```bash
source /opt/ros/noetic/setup.bash
source ~/dependencies_ws/devel/setup.bash
cd ~/mushr_ws
catkin build
source ~/mushr_ws/devel/setup.bash
```

Verify overlay:

```bash
catkin config
```

Important line:

```text
Extending: /home/robot/dependencies_ws/devel:/opt/ros/noetic
```

This means `mushr_ws` can see packages from both `dependencies_ws` and ROS Noetic.

---

# 6. Why `source` Matters

A ROS workspace must be sourced before ROS can find its packages and executables.

Example:

```bash
source ~/mushr_ws/devel/setup.bash
```

This updates environment variables such as:

```text
PATH
PYTHONPATH
ROS_PACKAGE_PATH
```

If you open a new terminal, the environment may not be loaded automatically.

Common symptom:

```text
Command 'roslaunch' not found
```

or:

```text
Command 'rostopic' not found
```

Fix:

```bash
source /opt/ros/noetic/setup.bash
source ~/dependencies_ws/devel/setup.bash
source ~/mushr_ws/devel/setup.bash
```

---

# 7. Core ROS Concepts

## 7.1 ROS Node

A **node** is an individual process performing one job.

Examples:

```text
fibonacci node
simulator node
RViz node
teleop node
```

A robotics system is usually made of many small nodes instead of one giant program.

---

## 7.2 Topic

A **topic** is a named communication channel.

Example:

```text
/introduction/fib_output
/car/odom
```

Nodes communicate by publishing and subscribing to topics.

---

## 7.3 Publisher

A publisher sends messages to a topic.

Python example:

```python
publisher = rospy.Publisher(topic_name, Int64, queue_size=1)
```

Publish a value:

```python
publisher.publish(value)
```

Mental model:

```text
Publisher → Topic → Subscriber
```

---

## 7.4 Subscriber

A subscriber listens to a topic and reacts whenever a new message arrives.

Generic structure:

```python
rospy.Subscriber(topic_name, MessageType, callback)
```

When a message arrives, ROS calls the callback function.

---

## 7.5 Message Type

ROS topics carry structured messages.

Lab 1 used:

```python
from std_msgs.msg import Int64, String
```

Examples:

```text
String → text data
Int64  → integer data
```

Publisher and subscriber must agree on message type.

---

# 8. ROS Parameters

ROS parameters are configuration values available at runtime.

Example:

```python
fibonacci_index = int(
    rospy.get_param("~fibonacci_index", 10)
)
```

Meaning:

```text
Try to read parameter ~fibonacci_index.
If it does not exist, use 10.
Convert the result to int.
```

---

## 8.1 Private Parameters and `~`

A parameter beginning with `~` is private to the current node.

Example:

```python
rospy.get_param("~fibonacci_index", 10)
```

If the node is named `fibonacci`, it corresponds conceptually to:

```text
/fibonacci/fibonacci_index
```

---

# 9. ROS Launch Files

A launch file is an XML file used to start nodes and configure parameters.

Lab file:

```text
introduction/launch/fibonacci.launch
```

Important tags:

```xml
<launch>
```

Contains the complete launch configuration.

### Argument

```xml
<arg name="index" default="10" />
```

An argument exists only inside the launch system.

It can be overridden from the command line:

```bash
roslaunch introduction fibonacci.launch index:=20
```

### Node

```xml
<node pkg="introduction"
      type="fibonacci"
      name="fibonacci"
      output="screen">
```

Meaning:

```text
pkg  → ROS package
 type → executable/script
 name → ROS node name
```

### Parameter

```xml
<param name="fibonacci_index" value="$(arg index)" />
```

This converts the launch argument into a ROS parameter.

Flow:

```text
Command line
index:=20
   ↓
launch argument
index = 20
   ↓
ROS parameter
fibonacci_index = 20
   ↓
rospy.get_param(...)
   ↓
Python code receives 20
```

---

# 10. Fibonacci Implementation

Lab requirement: **O(n)** time complexity.

Implementation:

```python
def compute_fibonacci(n):
    a, b = 0, 1

    for _ in range(n):
        a, b = b, a + b

    return a
```

Time complexity:

```text
O(n)
```

Space complexity:

```text
O(1)
```

---

## 10.1 Simultaneous Assignment

This line is important:

```python
a, b = b, a + b
```

Python evaluates the right side first using the old values.

Example:

```text
old a = 0
old b = 1
```

Right side becomes:

```text
b     = 1
a + b = 1
```

Then assignment happens:

```text
a = 1
b = 1
```

This is different from:

```python
a = b
b = a + b
```

because in sequential assignment, `a` is already changed before the second line runs.

Equivalent explicit version:

```python
old_a = a
old_b = b

a = old_b
b = old_a + old_b
```

---

# 11. Fibonacci ROS Publisher

Important structure:

```python
rospy.init_node("fibonacci")
```

Registers the node with ROS.

Read topic name:

```python
fib_topic = rospy.get_param(
    "~output_topic",
    "/introduction/fib_output"
)
```

Read Fibonacci index:

```python
fibonacci_index = int(
    rospy.get_param("~fibonacci_index", 10)
)
```

Create publisher:

```python
fibonacci_publisher = rospy.Publisher(
    fib_topic,
    Int64,
    queue_size=1
)
```

Calculate:

```python
fibonacci_number = compute_fibonacci(fibonacci_index)
```

Publish:

```python
fibonacci_publisher.publish(fibonacci_number)
```

Complete data flow:

```text
ROS parameter
   ↓
Python node
   ↓
compute_fibonacci()
   ↓
Int64 message
   ↓
/introduction/fib_output
```

---

# 12. ROS Master (`roscore`)

ROS 1 nodes use a central coordinator called the ROS Master.

Start it manually with:

```bash
roscore
```

The master allows nodes to discover each other.

For manual Fibonacci testing:

### Terminal 1

```bash
roscore
```

### Terminal 2

```bash
rostopic echo /introduction/fib_output
```

### Terminal 3

```bash
roslaunch introduction fibonacci.launch index:=20
```

Expected Fibonacci value:

```text
6765
```

---

# 13. Useful ROS CLI Commands

## List running nodes

```bash
rosnode list
```

## List topics

```bash
rostopic list
```

## Inspect messages on a topic

```bash
rostopic echo /car/odom
```

## Find a ROS package

```bash
rospack find introduction
```

## Move directly to a ROS package

```bash
roscd cse478
```

## Launch a ROS launch file

```bash
roslaunch <package> <file.launch>
```

Example:

```bash
roslaunch cse478 teleop.launch
```

## Run an executable from a package

```bash
rosrun <package> <executable>
```

Example:

```bash
rosrun rviz rviz
```

---

# 14. MuSHR Simulator

Start the simulator:

```bash
cd ~/mushr_ws
source ~/mushr_ws/devel/setup.bash
roslaunch cse478 teleop.launch
```

This starts multiple ROS nodes through a launch file.

The simulator implements a simplified kinematic car model.

---

# 15. Teleoperation

A small gray teleop window receives keyboard input.

Typical controls observed in Lab 1:

```text
W → forward
S → backward
A → steering
D → steering
```

Important concept:

A car model does not move sideways directly.

`A` and `D` change steering angle, so the effect becomes visible while the car is moving forward/backward.

---

# 16. RViz

RViz is a **visualization tool**, not a simulator.

Launch it with:

```bash
rosrun rviz rviz -d ~/mushr_ws/src/mushr478/cse478/config/default.rviz
```

RViz subscribes to ROS topics and visualizes their data.

Important distinction:

```text
Simulator → produces data
RViz      → visualizes data
```

Closing RViz does not stop the simulator.

---

# 17. RViz Views and Tools

Useful RViz features:

### Target Frame

Controls what the camera follows.

Examples:

```text
base_link → follow the car
map       → fixed map view
```

### Publish Point

Allows you to click a point on the map and publish coordinates.

In this lab, the simulator uses this to relocate the car to a valid open area.

If the car starts inside a wall, use Publish Point to place it in an open hallway.

---

# 18. Changing Maps

Launch with a specific map:

```bash
roslaunch cse478 teleop.launch map:='$(find cse478)/maps/cse2_2.yaml'
```

Important shell detail:

```text
single quotes matter
```

The command:

```bash
$(find cse478)
```

is ROS launch substitution syntax inside the launch argument string.

---

# 19. Testing

Automated tests are a major part of the course.

## Q1.1 — Pure Python test

```bash
python3 $(rospack find introduction)/test/fibonacci.py
```

Passed tests:

```text
test_fibonacci_property
test_large
test_small
```

---

## Q1.2 — ROS integration test

```bash
rostest introduction fibonacci_small.test
```

This test starts ROS components and verifies node behavior.

---

## Q1.3 — Launch file test

```bash
rostest introduction fibonacci_launch.test
```

This verifies that the launch file correctly passes arguments and parameters.

---

# 20. `catkin test` vs `rostest`

Run all workspace tests:

```bash
catkin test
```

Run tests for one package:

```bash
catkin test introduction
```

Run a specific ROS integration test:

```bash
rostest introduction fibonacci_small.test
```

Run pure Python test directly:

```bash
python3 $(rospack find introduction)/test/fibonacci.py
```

---

# 21. Write-Up Structure

The Lab 1 write-up included:

1. Group member names and Northeastern emails.
2. Explanation of nodes, topics, publishers, and subscribers.
3. Explanation of launch files.
4. RViz screenshot using `cse2_2.yaml`.

Screenshot location:

```text
introduction/writeup/map.png
```

Markdown image syntax:

```markdown
![RViz with cse2_2 map](map.png)
```

---

# 22. Git Workflow for Submission

Check changes:

```bash
git status
```

Stage files:

```bash
git add <file>
```

or:

```bash
git add .
```

Commit:

```bash
git commit -m "Complete Lab 1"
```

Push:

```bash
git push origin main
```

---

# 23. Submission Tag

This is extremely important.

The instructor's grading script looks for the exact tag:

```text
submit-lab1
```

Create tag:

```bash
git tag submit-lab1
```

Push tag:

```bash
git push origin submit-lab1
```

Verify:

```bash
git tag
```

Expected:

```text
submit-lab1
```

---

# 24. Re-Submitting

If changes are needed after submission:

Delete local tag:

```bash
git tag -d submit-lab1
```

Delete remote tag:

```bash
git push origin :refs/tags/submit-lab1
```

Create new tag at latest commit:

```bash
git tag submit-lab1
```

Push again:

```bash
git push origin submit-lab1
```

---

# 25. `__pycache__`

Python automatically creates cache directories such as:

```text
__pycache__/
```

These contain compiled Python bytecode.

They should generally **not be committed**.

Remove manually:

```bash
rm -rf introduction/src/introduction/__pycache__/
```

Ideally they should also be ignored using `.gitignore`.

---

# 26. Common Problems and Fixes

## Problem: `roslaunch: command not found`

Cause: ROS environment not sourced.

Fix:

```bash
source /opt/ros/noetic/setup.bash
source ~/dependencies_ws/devel/setup.bash
source ~/mushr_ws/devel/setup.bash
```

---

## Problem: `rostopic: command not found`

Same cause: new terminal does not have ROS environment loaded.

---

## Problem: Git push says refspec `main` does not exist

Typical cause: empty repository and no local `main` branch yet.

Possible fix:

```bash
git checkout -b main skeleton/main
```

Then:

```bash
git push -u origin main
```

---

## Problem: Car does not move with A/D

A/D may control steering rather than direct sideways motion.

Move forward/backward while steering.

---

## Problem: Publish Point does not seem to work

Make sure:

- the simulator is running,
- RViz is connected to the same ROS master,
- Publish Point is selected,
- the point is actually in an open area.

---

## Problem: VM becomes very slow or freezes

RViz + VS Code + simulator can consume significant RAM/CPU.

Possible fixes:

- close RViz when not needed,
- avoid keeping unnecessary applications open,
- pause/resume VM,
- restart VM if necessary.

---

# 27. Linux Commands Worth Remembering

List files:

```bash
ls
```

Change directory:

```bash
cd <directory>
```

Home directory:

```bash
cd ~
```

Current directory:

```bash
pwd
```

Print file contents:

```bash
cat <file>
```

Find files:

```bash
find <directory> -type f
```

Remove directory recursively:

```bash
rm -rf <directory>
```

Move/rename file:

```bash
mv source destination
```

Copy file:

```bash
cp source destination
```

Stop a running terminal process:

```text
Ctrl + C
```

---

# 28. Important Directory Layout

```text
~/mushr_ws/
├── build/
├── devel/
├── logs/
└── src/
    └── mushr478/
        ├── control/
        ├── cse478/
        ├── introduction/
        │   ├── launch/
        │   │   └── fibonacci.launch
        │   ├── scripts/
        │   │   └── fibonacci
        │   ├── src/
        │   │   └── introduction/
        │   │       └── fibonacci.py
        │   ├── test/
        │   └── writeup/
        │       ├── README.md
        │       └── map.png
        ├── localization/
        └── planning/
```

---

# 29. Mental Model of the Fibonacci Assignment

```text
roslaunch introduction fibonacci.launch index:=20
                    │
                    ▼
             launch argument
                index=20
                    │
                    ▼
          ROS private parameter
         fibonacci_index=20
                    │
                    ▼
         rospy.get_param(...)
                    │
                    ▼
          compute_fibonacci(20)
                    │
                    ▼
                  6765
                    │
                    ▼
        rospy.Publisher(...)
                    │
                    ▼
       /introduction/fib_output
                    │
                    ▼
              Subscriber
```

This diagram captures most of the ROS concepts introduced in Lab 1.

---

# 30. Key Takeaways to Remember for Future Labs

## ROS

- A node is a process.
- A topic is a communication channel.
- Publishers send messages.
- Subscribers receive messages.
- Message types must match.
- Parameters configure nodes at runtime.
- Launch files start and configure multiple ROS components.
- `roscore` provides the ROS Master in ROS 1.
- RViz visualizes ROS data; it does not simulate the robot.

## Workspaces

Always remember the overlay order:

```bash
source /opt/ros/noetic/setup.bash
source ~/dependencies_ws/devel/setup.bash
source ~/mushr_ws/devel/setup.bash
```

## Development workflow

Typical workflow:

```text
Edit
  ↓
Build if necessary
  ↓
Source workspace
  ↓
Run tests
  ↓
Debug
  ↓
Git add
  ↓
Commit
  ↓
Push
  ↓
Submission tag
```

## Git

Know the difference between:

```text
origin   → your repository
skeleton → instructor repository
```

## Testing

Do not rely only on manual testing.

Always run the provided automated tests before submission.

## Submission

A successful `git push` alone does **not** necessarily mean the assignment is submitted.

For this course, the required tag is part of the submission mechanism.

---

# 31. Lab 1 Final Checklist

- [x] GitHub private repo created
- [x] Instructor/TA added as collaborators
- [x] GitHub SSH configured inside VM
- [x] Skeleton repo linked
- [x] `dependencies_ws` built
- [x] `mushr_ws` built
- [x] Simulator launched
- [x] RViz launched
- [x] `cse2_2.yaml` map loaded
- [x] Vehicle moved with Publish Point
- [x] Vehicle controlled with teleop
- [x] RViz screenshot saved
- [x] `compute_fibonacci()` implemented
- [x] ROS Fibonacci publisher implemented
- [x] Fibonacci launch file completed
- [x] Python tests passed
- [x] ROS node test passed
- [x] Launch test passed
- [x] Write-up completed
- [x] Changes committed
- [x] `main` pushed
- [x] `submit-lab1` tag pushed

---

# 32. Useful Commands Cheat Sheet

```bash
# Activate ROS
source /opt/ros/noetic/setup.bash
source ~/dependencies_ws/devel/setup.bash
source ~/mushr_ws/devel/setup.bash

# Build project workspace
cd ~/mushr_ws
catkin build

# Launch simulator
roslaunch cse478 teleop.launch

# Launch simulator with cse2_2 map
roslaunch cse478 teleop.launch map:='$(find cse478)/maps/cse2_2.yaml'

# Launch RViz
rosrun rviz rviz -d ~/mushr_ws/src/mushr478/cse478/config/default.rviz

# ROS inspection
rosnode list
rostopic list
rostopic echo /car/odom

# Fibonacci tests
python3 $(rospack find introduction)/test/fibonacci.py
rostest introduction fibonacci_small.test
rostest introduction fibonacci_launch.test

# Git status
git status

# Commit
 git add .
git commit -m "Complete Lab 1"
git push origin main

# Submit
git tag submit-lab1
git push origin submit-lab1
```

---

# 33. Suggested Obsidian Links

If you build a larger robotics knowledge base in Obsidian, useful related notes would be:

```text
[[ROS Basics]]
[[ROS Nodes and Topics]]
[[ROS Publishers and Subscribers]]
[[ROS Launch Files]]
[[ROS Parameters]]
[[Catkin Workspaces]]
[[RViz]]
[[MuSHR Simulator]]
[[Git for Robotics Projects]]
[[Python Simultaneous Assignment]]
[[ROS Testing]]
```

---

# 34. One-Sentence Summary

> Lab 1 established the full ROS development workflow: configure the VM and GitHub, build layered catkin workspaces, run and visualize a MuSHR simulation, implement a parameterized ROS publisher, validate it with automated tests, and submit the correct Git commit using the required tag.
