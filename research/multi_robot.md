# Multi-Robot Systems — Comprehensive Research

A detailed technical reference covering swarm robotics, formation control, multi-agent coordination, communication protocols, task allocation, and distributed systems.

---

## Table of Contents

1. [Introduction to Multi-Robot Systems](#1-introduction-to-multi-robot-systems)
   - [1.1 Why Multi-Robot?](#11-why-multi-robot)
   - [1.2 Classification](#12-classification)
   - [1.3 Key Challenges](#13-key-challenges)
2. [Swarm Robotics](#2-swarm-robotics)
   - [2.1 Swarm Principles](#21-swarm-principles)
   - [2.2 Bio-Inspired Algorithms](#22-bio-inspired-algorithms)
   - [2.3 Collective Behaviors](#23-collective-behaviors)
3. [Formation Control](#3-formation-control)
   - [3.1 Leader-Follower](#31-leader-follower)
   - [3.2 Virtual Structure](#32-virtual-structure)
   - [3.3 Behavior-Based](#33-behavior-based)
   - [3.4 Graph-Based Methods](#34-graph-based-methods)
4. [Multi-Agent Coordination](#4-multi-agent-coordination)
   - [4.1 Task Allocation](#41-task-allocation)
   - [4.2 Consensus Algorithms](#42-consensus-algorithms)
   - [4.3 Distributed Optimization](#43-distributed-optimization)
5. [Communication & Networking](#5-communication--networking)
   - [5.1 Communication Architectures](#51-communication-architectures)
   - [5.2 Protocols](#52-protocols)
   - [5.3 Network Models](#53-network-models)
6. [Perception & State Estimation](#6-perception--state-estimation)
   - [6.1 Distributed Localization](#61-distributed-localization)
   - [6.2 Cooperative Mapping](#62-cooperative-mapping)
   - [6.3 Collaborative Perception](#63-collaborative-perception)
7. [Motion Planning](#7-motion-planning)
   - [7.1 Multi-Robot Path Planning](#71-multi-robot-path-planning)
   - [7.2 Collision Avoidance](#72-collision-avoidance)
   - [7.3 Coordination Spaces](#73-coordination-spaces)
8. [Key Platforms & Formations](#8-key-platforms--formations)
9. [Simulation Tools](#9-simulation-tools)
10. [Applications](#10-applications)
11. [Key Papers & GitHub Repositories](#11-key-papers--github-repositories)

---

## 1. Introduction to Multi-Robot Systems

### 1.1 Why Multi-Robot?

**Advantages over Single-Robot**:

| Advantage | Description |
|-----------|-------------|
| **Scalability** | Add more robots for larger tasks |
| **Parallelism** | Multiple tasks simultaneously |
| **Robustness** | Fault tolerance via redundancy |
| **Coverage** | Larger area with same sensors |
| **Heterogeneity** | Different capabilities per robot |
| **Speed** | Collective completion faster |
| **Cost** | Many cheap robots vs one expensive |

**Challenges**:
| Challenge | Description |
|-----------|-------------|
| **Coordination** | Avoiding interference |
| **Communication** | Reliable data exchange |
| **Localization** | Where is each robot? |
| **Planning** | Exponential complexity |
| **Emergent Behavior** | Hard to predict |

### 1.2 Classification

**By Organization**:

| Type | Description | Examples |
|------|-------------|----------|
| **Swarm** | Large numbers, homogeneous, emergent | Kilobot, drones |
| **Collective** | Moderate, specialized roles | Warehouse robots |
| **Cooperative** | Task-specific teams | Manufacturing |
| **Competitive** | Optimize individually | Path planning |

**By Mobility**:

| Type | Description |
|------|-------------|
| **Aerial** | Drone swarms |
| **Ground** | Wheeled robots |
| **Underwater** | AUV fleets |
| **Heterogeneous** | Multi-domain |

### 1.3 Key Challenges

| Challenge | Description |
|-----------|-------------|
| **Scalability** | O(n²) communication |
| **Uncertainty** | Sensor noise, occlusion |
| **Coordination** | Temporal/spatial sync |
| **Communication** | Bandwidth, latency, range |
| **Fault Tolerance** | Robot/communication failure |
| **Decision Making** | Centralized vs distributed |
| **Verification** | Correctness proofs |

---

## 2. Swarm Robotics

### 2.1 Swarm Principles

** swarm intelligence** emerges from simple local rules:

| Principle | Description |
|-----------|-------------|
| **Autonomy** | Robots act independently |
| **Local Sensing** | No global knowledge |
| **Local Communication** | Nearest neighbors only |
| **Self-Organization** | Global order from local rules |
| **Emergence** | Complex behavior from simple rules |

**Scalability Requirements**:
- Performance maintained as robots added
- No central controller
- Local sensing scales naturally

### 2.2 Bio-Inspired Algorithms

**Ant Colony Optimization (ACO)**:
```
1. Ants deposit pheromone on paths
2. Short paths get more pheromone (faster)
3. Other ants follow high pheromone trails
4. Evaporation prevents stagnation
5. Positive feedback loop

Applications: TSP, routing, scheduling
```

**Particle Swarm Optimization (PSO)**:
```python
# Each particle has:
#   position: x_i
#   velocity: v_i
#   personal best: pbest_i
#   global best: gbest

# Update rules:
v_i = w * v_i + c1*r1*(pbest_i - x_i) + c2*r2*(gbest - x_i)
x_i = x_i + v_i

# where:
# w = inertia weight
# c1, c2 = acceleration constants
# r1, r2 = random [0,1]
```

**Boids (Flocking)**:
```python
# Three rules for each agent:
separation = steer_away_from_neighborS()    # Avoid crowding
alignment = steer_toward_average_heading()   # Match velocity
cohesion = steer_toward_average_position()  # Stay together

# Weighted sum:
velocity = separation * w1 + alignment * w2 + cohesion * w3
```

### 2.3 Collective Behaviors

| Behavior | Description | Applications |
|---------|-------------|-------------|
| **Aggregation** | Collect at point | Foraging |
| **Dispersion** | Spread out | Area coverage |
| **Chain Formation** | Line formation | Bridging |
| **Clustering** | Group by type | Sorting |
| **Consensus** | Agree on value | Decision making |
| **Synchronization** | Align phases | Phase transition |

**Stigmergy** (Indirect Communication):
| Mechanism | Description |
|-----------|-------------|
| **Pheromone trails** | Chemical marks (ants) |
| **Nests** | Physical structures |
| **Objects** | Move objects to mark |
| **Environment** | Modify local environment |

---

## 3. Formation Control

### 3.1 Leader-Follower

**Architecture**:
```
       [Leader]
          │
          ↓
    ┌─────┴─────┐
    ↓     ↓     ↓
  [F1]  [F2]  [F3]
```

**Control Law**:
```python
# Follower i tracks leader with offset d_i
u_i = k1*(pos_leader + offset_i - pos_i) + k2*(vel_leader - vel_i)

# For formation:
offset_i = R(θ) * [dx, dy]  # rotate offset by formation angle
```

**Pros**: Simple, intuitive
**Cons**: Leader failure = system failure, leader is bottleneck

### 3.2 Virtual Structure

**Concept**: Treat formation as rigid body

```python
# Virtual center tracks desired trajectory
x_center, y_center, θ_center = desired_trajectory(t)

# Each robot position:
x_i = x_center + dx_i*cos(θ_center) - dy_i*sin(θ_center)
y_i = y_center + dx_i*sin(θ_center) + dy_i*cos(θ_center)

# where [dx_i, dy_i] = desired offset from center
```

**Pros**: Easy coordination, rigid formation
**Cons**: Less flexible, requires global info

### 3.3 Behavior-Based

**Behaviors** (weighted combination):
| Behavior | Goal |
|----------|------|
| **Goal Attraction** | Move toward goal |
| **Obstacle Avoidance** | Avoid obstacles |
| **Robot Avoidance** | Avoid other robots |
| **Formation** | Maintain relative positions |
| **Leader Following** | Follow designated leader |

**Motor Schema**:
```python
# Each behavior produces a vector
v_goal = direction_to_goal * w_goal
v_obs = obstacle_avoidance() * w_obs
v_form = formation_vector() * w_form

# Sum vectors
v_total = v_goal + v_obs + v_form

# Apply to motors
motor_cmd = v_total
```

**Pros**: Robust, flexible, reactive
**Cons**: Hard to guarantee formation, emergent behavior unpredictable

### 3.4 Graph-Based Methods

**Graph Theory Fundamentals**:
```python
# Graph G = (V, E)
# V = vertices (robots)
# E = edges (communication/connection)

# Adjacency matrix A:
# A[i,j] = 1 if edge between i,j

# Degree matrix D:
# D[i,i] = sum of row i in A

# Laplacian matrix L = D - A

# For consensus:
# dx/dt = -L * x
# robots converge to average of initial states
```

**Consensus Protocol**:
```python
# Discrete-time consensus
x_i[k+1] = x_i[k] + ε * Σⱼ∈Nᵢ (x_j[k] - x_i[k])

# Continuous-time
ẋ_i = Σⱼ∈Nᵢ (x_j - x_i)

# Convergence if:
# - Graph is connected
# - ε < 1/degree_max
```

**Formation Control via Graph**:
```python
# Desired formation defined by distances
# d_ij = desired distance between i and j

# Control law (distance-based):
u_i = Σⱼ∈Nᵢ (x_j - x_i - d_ij * (x_j - x_i)/||x_j - x_i||)

# Rigidity matrix R:
# Related to constraints
# Formation is rigid if minimally rigid (2n-3 edges in 2D)
```

**Formation Types**:

| Type | Edges | Description |
|------|-------|-------------|
| **Rigid** | 2n-3 | Preserves shape (2D) |
| **MinimuRigid** | 2n-3 | Fewest edges |
| **Flexible** | > 2n-3 | Extra edges allow motion |
| **Leader-Follower** | Star | One leader, n-1 followers |

---

## 4. Multi-Agent Coordination

### 4.1 Task Allocation

**Problem Definition**:
- n robots
- m tasks
- C[i,j] = cost for robot i to do task j
- Minimize total cost or makespan

**Centralized Approaches**:

| Algorithm | Complexity | Optimal |
|-----------|------------|---------|
| **Hungarian** | O(n³) | Yes |
| **Auction** | O(n²m) | Near-optimal |
| **CSP** | Exponential | Yes |
| **MILP** | Polynomial* | Yes (relaxed) |

**Hungarian Algorithm**:
```python
# Assignment problem
# Minimize sum of assignment costs
# Input: n×n cost matrix C

# Steps:
# 1. Subtract row minimums
# 2. Subtract column minimums
# 3. Cover all zeros with minimum lines
# 4. If n lines: optimal assignment found
# 5. Else: adjust matrix and repeat

# Output: Optimal assignment
```

**Distributed Approaches**:

| Algorithm | Description | Convergence |
|-----------|-------------|-------------|
| **Market-Based** | Robots bid on tasks | Near-optimal |
| **Threshold** | Respond if cost < threshold | Fast |
| **Consensus** | Negotiate until agree | Depends |
| **Swarm** | Emergent allocation | Variable |

**Market-Based Allocation**:
```python
# Each robot bids for tasks:
bid[i,t] = cost_to_robot_i(task_t) - synergy_bonus

# Winner determination:
# Robot with highest bid wins task
# Payment = second-highest bid (Vickrey)

# Advantages:
# - Distributed
# - Scalable
# - Handles dynamic tasks
```

### 4.2 Consensus Algorithms

**Consensus Types**:

| Type | Goal | Application |
|------|------|-------------|
| **Value** | Agree on scalar | Formation center |
| **Heading** | Align directions | Flocking |
| **Position** | Form formation | Distributed localization |
| **Phase** | Synchronize | Oscillators |

**Kalman Consensus**:
```python
# State: x_i
# Measurement: z_i = x_i + v_i

# Consensus + measurement update:
x_i[k+1] = x_i[k] + K_i[k] * (z_i[k] - x_i[k])
           + ε * Σⱼ∈Nᵢ (x_j[k] - x_i[k])

# where:
# K_i = Kalman gain
# ε = consensus gain
```

**Finite-Time Consensus**:
```python
# Achieve exact consensus in finite steps
# Use nonlinear protocols:

x_i[k+1] = x_i[k] + sign(Σⱼ∈Nᵢ α_ij * (x_j[k] - x_i[k]))
# where sign is signum function
```

### 4.3 Distributed Optimization

**Consensus-Based Distributed Optimization**:
```python
# Minimize: Σᵢ f_i(x_i)
# Subject to: x_i = x_j for all i,j (consensus)

# Algorithm (consensus + gradient):
x_i[k+1] = Σⱼ∈Nᵢ w_ij * x_j[k] - α * ∇f_i(x_i[k])

# where:
# w_ij = mixing weights (row-stochastic)
# α = step size
# ∇f_i = gradient of local objective
```

**ADMM (Alternating Direction Method of Multipliers)**:
```python
# Solve: min Σᵢ f_i(x_i) + g(z)
#        s.t. A_i x_i + B_i z = c

# Iterations:
# x_i^{k+1} = argmin_x (f_i(x) + (ρ/2)||A_i x + B_i z^k - c + u_i^k||²)
# z^{k+1} = argmin_z (g(z) + (ρ/2)||Σᵢ A_i x_i^{k+1} + m*B_i z - c + ū^k||²)
# u_i^{k+1} = u_i^k + A_i x_i^{k+1} + B_i z^{k+1} - c
```

---

## 5. Communication & Networking

### 5.1 Communication Architectures

| Architecture | Description | Pros/Cons |
|-------------|-------------|-----------|
| **Centralized** | All to single base | Simple / Single point of failure |
| **Decentralized** | Robot-to-robot | Robust / Complex |
| **Hierarchical** | Cluster heads | Balanced / Rigid |
| **Mesh** | Multi-hop | Flexible / Overhead |

**Network Topologies**:

| Topology | Description | Properties |
|----------|-------------|------------|
| **Star** | All connect to hub | Simple / Hub critical |
| **Ring** | Each to neighbors | Balanced / Slow propagation |
| **Mesh** | Nearest neighbors | Robust / Many links |
| **Tree** | Hierarchical | Efficient / Root critical |
| **Fully Connected** | All to all | Fast / O(n²) links |

### 5.2 Protocols

| Protocol | Layer | Range | Bandwidth | Latency | Use Case |
|----------|-------|-------|-----------|---------|----------|
| **MAVLink** | Application | LOS | Low | Low | Drone control |
| **UDP** | Transport | Local | Medium | Low | Real-time |
| **TCP** | Transport | Local | Medium | Higher | Reliable |
| **DDS** | Application | LAN | High | Low | ROS 2 |
| **MQTT** | Application | WAN | Low | Medium | IoT |
| **5G/LTE** | Cellular | Wide | High | Low | V2X |
| **WiFi** | 802.11 | 100m | High | Low | Local swarm |
| **UWB** | Physical | 100m | Low | Low | Ranging |
| **LoRa** | Physical | 10km | Very low | High | Long range |

**MAVLink for Multi-Robot**:
```bash
# Multi-vehicle MAVLink
# Each robot has unique system ID
# Messages include source/target IDs

# Example: Arm all robots
for robot_id in [1, 2, 3]:
    send_mavlink(robot_id, MAV_CMD_COMPONENT_ARM_DISARM, arm=True)

# Monitor all
subscribe_to_all(lambda msg: print(msg))
```

### 5.3 Network Models

**Communication Channels**:

| Model | Description |
|-------|-------------|
| **Disk graph** | Connect if within range r |
| **Unit disk graph** | Binary: connected or not |
| **Probabilistic** | P(connected) based on distance |
| **Interference** | SIR (Signal to Interference Ratio) |
| **Packet loss** | Stochastic based on conditions |

**Network Properties**:
```python
# Connectivity check
def is_connected(graph):
    return len(bfs(start_node)) == num_robots

# k-connectivity (fault tolerance)
def is_k_connected(graph, k):
    # Remove k-1 nodes, still connected
    # Graph min-cut >= k

# Clustering coefficient
C = 2 * |edges| / (|V| * (|V|-1))
```

---

## 6. Perception & State Estimation

### 6.1 Distributed Localization

**Centralized vs Distributed**:

| Approach | Description | Pros/Cons |
|----------|-------------|-----------|
| **Centralized** | All to base, compute there | Simple / Not robust |
| **Distributed** | Each robot local + neighbor info | Robust / Approximate |

**Consensus-Based Localization**:
```python
# Each robot maintains estimate x_i
# Fuses local measurement + neighbor consensus

# Measurement update:
x_i = x_i + K * (z_i - x_i)

# Consensus step:
x_i_new = (1/|N_i|) * Σⱼ∈Nᵢ∪{i} x_j

# Iterate until convergence
```

**Relative Localization**:
```python
# Know relative position to neighbors
# Use graph constraints to infer absolute

# Constraints:
# ||p_i - p_j|| = d_ij  (measured distance)
# Robot i measures d_ij to robot j

# Solve via optimization (SLAM-like)
min Σ ||p_i - p_j||² subject to known distances
```

### 6.2 Cooperative Mapping

**Multi-Robot SLAM (MR-SLAM)**:

| Approach | Description |
|----------|-------------|
| **Merge maps** | Each robot maps, merge later |
| **Consensus** | Agree on map continuously |
| **Distribute** | Divide map regions |
| **Centralized** | Single node processes all |

**Map Merging**:
```python
# Each robot builds local map M_i
# Find transformation T between maps
# Merge: M_merged = T(M_1) ∪ M_2

# Transform estimation:
# 1. Extract features (ICP, SuperPoint)
# 2. Match features between maps
# 3. Estimate rigid transform (RANSAC)
# 4. Verify (overlap ratio)
```

**Distributed Mapping**:
```python
# Divide space into regions
# Each robot responsible for region

# Periodic consensus on:
# - Robot poses
# - Feature positions
# - Map boundaries

# Use pose graph optimization
```

### 6.3 Collaborative Perception

**Sharing Perception Data**:

| Data | Bandwidth | Use |
|------|-----------|-----|
| **Raw images** | Very high | Low |
| **Detections** | Medium | Medium |
| **Tracks** | Low | High |
| **Features** | Medium | Medium |
| **Occupancy** | Medium | Various |

**Collaborative Detection**:
```python
# Robot A sees partial scene
# Robot B sees other part
# Share detections, merge

# Merge rules:
# - Same object if IoU > threshold
# - Average confidence
# - Extend bounding boxes
```

**Perception Trade-offs**:
- More robots = better coverage
- More communication = bandwidth, latency
- Fusion complexity increases
- Sensor noise may cancel

---

## 7. Motion Planning

### 7.1 Multi-Robot Path Planning

**Problem Definition**:
- Find paths for n robots
- No collisions between robots
- Reach goal configurations
- Minimize makespan/total distance

**Complexity**:
| Problem | Complexity |
|---------|------------|
| **Single robot** | PSPACE-complete |
| **Multi-robot** | NP-hard |
| **General (multi-robot)** | EXPSPACE-complete |

**Centralized Methods**:

| Method | Description | Complexity |
|--------|-------------|------------|
| **A*** | Multi-dimensional A* | O(b^d) |
| **CBS** | Conflict-based search | Exponential |
| **Priority** | Fixed order, decouple | Fast |
| **ILP** | Integer linear programming | Polynomial* |
| **M*** | Multi-agent A* | Polynomial |

**Conflict-Based Search (CBS)**:
```python
# High-level: Resolve conflicts
# Low-level: Single-robot pathfinding

# Algorithm:
1. Each robot finds path independently
2. While conflicts exist:
   a. Find first conflict between robots A,B at time t
   b. Create two new nodes:
      - Node 1: A constrained to avoid conflict
      - Node 2: B constrained to avoid conflict
   c. Recurse on both nodes
3. Return first conflict-free solution

# Optimal by construction
```

**Decentralized Methods**:

| Method | Description |
|--------|-------------|
| **HRVO** | Hybrid reciprocal velocity obstacles |
| **ORCA** | Optimal reciprocal collision avoidance |
| **SFCM** | Social force-based |
| **RL** | Learn coordination |

### 7.2 Collision Avoidance

**Velocity Obstacles (VO)**:
```python
# For robot A, robot B:
# VO_A = {v | v would cause collision in future}

# A chooses velocity v_A outside VO_A
# VO_A = {v | t < t_coll(v_A - v_B, p_B - p_A)}

# Reciprocal: both robots adjust
# ORCA: half-plane constraint
```

**ORCA (Optimal Reciprocal Collision Avoidance)**:
```python
# Each robot computes ORCA half-plane:
# VO = velocity obstacle
# ORCA = set of allowed velocities

# For robot i:
orca_i = {v | (v - v_pref_i) · n ≥ 0}

# where n = outward normal of VO boundary

# Linear program to find allowed velocity closest to preferred
v_new = argmin ||v - v_pref_i|| subject to v ∈ ORCA_i
```

**Social Force Model (Pedestrian)**:
```python
# For each robot:
F_total = F_attraction + F_repulsion_obstacles + F_repulsion_robots

F_attraction = (v_desired - v) / τ  # Move toward goal
F_repulsion = Σⱼ exp(-d_ij / d_0) * (x_i - x_j) / d_ij  # Avoid others
F_obs = Σₖ exp(-d_ik / d_0) * (x_i - x_k) / d_ik  # Avoid obstacles
```

### 7.3 Coordination Spaces

**Time-Space Coordination**:
| Space | Description |
|-------|-------------|
| **Configuration space** | Robot configurations |
| **Phase space** | Configuration + time |
| **Velocity space** | Velocities |
| **S-T graph** | Space-time paths |

**S-T Graph (Multi-Agent)**:
```
      Time →
S  ┌────────┐
p  │ Robot1│████████
a  ├────────┼────────┐
c  │ Robot2 │████████│Robot2
e  ├────────┼────────┼────────┐
   │ Robot3 │████████│████████│Robot3
   └────────┴────────┴────────┘
      s=0     s=L     s=L
```

**Coupling Multi-Robot Planning**:
```python
# Fully coupled: All robots together
# O((nm)^k) complexity

# Decouple:
# 1. Plan each robot independently
# 2. Resolve conflicts
# 3. If conflict, replan or prioritize

# Prioritized planning:
for robot in priority_order:
    path = plan_single(robot, static_others)
    # If infeasible, adjust or fail
```

---

## 8. Key Platforms & Formations

### 8.1 Commercial Platforms

| Platform | Type | Use Case | Swarm Size | GitHub |
|----------|------|----------|------------|--------|
| **Kiva Systems (Amazon)** | Ground | Warehouse | 100s | - |
| **Boston Dynamics Spot** | Quadruped | Research | 1-10 | SDK |
| **DJI Tello** | Aerial | Education | 10s | SDK |
| **Crazyflie 2.1** | Aerial | Research | 10-100 | Yes |
| **Kilobot** | Ground | Research | 1000s | - |
| **e-puck** | Ground | Research | 10s | Yes |
| **Khepera** | Ground | Research | 10s | Yes |
| **Swarm-bot** | Ground | Research | 10s | Yes |

### 8.2 Formation Types

| Formation | Diagram | Use Case |
|-----------|---------|----------|
| **Line** | ● ● ● ● | Patrol, transport |
| **Column** | ● ● ● / ● ● | Narrow passage |
| **V-Shape** | ● / ● ● / ● ● ● | Search, surveillance |
| **Diamond** | ● / ● ● / ● | Tight formation |
| **Circle** | ● ● ● ● | Encirclement |
| **Grid** | ● ● / ● ● | Coverage |
| **Star** | Leader + followers | Leader-follower |

---

## 9. Simulation Tools

### 9.1 Multi-Robot Simulators

| Simulator | Type | Scale | ROS | Language |
|-----------|------|-------|-----|----------|
| **Gazebo** | Physics | 10-100 | Yes | C++/Python |
| **Morse** | Academic | 10-50 | Yes | Python |
| **Stage** | 2D | 100+ | Yes | C++ |
| **Webots** | General | 10-50 | Yes | C++/Python |
| **CoppeliaSim** | General | 10-100 | Yes | C++/Lua |
| **AirSim** | Aerial | 10-100 | Yes | C++/Python |
| **SwarmSim** | Abstract | 1000+ | No | Python |

### 9.2 ROS 2 Multi-Robot

**Multi-robot Packages**:
```bash
# Install
sudo apt install ros-humble-multirobot-*

# Example: ROS 2 navigation for multiple robots
ros2 launch nav2_bringup multi_robot_launch.py

# Use namespace per robot
ros2 run robot_controller controller --ros-args -r __ns:=/robot1
```

**Spawn Multiple Robots**:
```bash
# Spawn robot 1
ros2 run gazebo_ros spawn_entity.py \
  -entity robot1 \
  -x 0 -y 0 -z 0 \
  -namespace robot1

# Spawn robot 2
ros2 run gazebo_ros spawn_entity.py \
  -entity robot2 \
  -x 2 -y 0 -z 0 \
  -namespace robot2
```

### 9.3 Drone Swarm Simulation

**CrazySwarm**:
```bash
# For Crazyflie 2.0
git clone https://github.com/uzh-rpg/crazyswarm.git
cd crazyswarm
./install.sh

# Launch swarm
roslaunch crazyswarm hover_swarm.launch

# Python API
from pycrazyswarm import Crazyswarm
swarm = Crazyswarm()
timeHelper = swarm.timeHelper
allcfs = swarm.allcfs

# Takeoff
allcfs.takeoff(targetHeight=0.5, duration=2.0)
timeHelper.sleep(3)

# Formation
for i, cf in enumerate(allcfs):
    cf.goTo([i*0.5, 0, 0.5], 0, 2.0)
```

---

## 10. Applications

### 10.1 Warehouse & Logistics

| Company | System | Robots | Description |
|---------|--------|--------|-------------|
| **Amazon (Kiva)** | Kiva Systems | 10,000+ | Shelf delivery |
| **Geek+** | AMR | 10,000+ | Goods-to-person |
| **Fetch Robotics** | AMRs | 100s | Warehouse automation |
| ** OTTO Motors** | AMR | 100s | Material handling |

### 10.2 Aerial Swarms

| Application | Scale | Use Case |
|-------------|-------|----------|
| **Light Shows** | 100-1000 | Entertainment |
| **Agriculture** | 10-50 | Crop monitoring/spraying |
| **Search & Rescue** | 10-50 | Disaster response |
| **Surveillance** | 10-100 | Perimeter security |
| **Construction** | 10-20 | 3D printing, assembly |

### 10.3 Ground Swarm

| Application | Scale | Use Case |
|-------------|-------|----------|
| **Patrol** | 10-50 | Security |
| **Cleaning** | 10-100 | Floor cleaning |
| **Agriculture** | 10-100 | Harvesting |
| **Disaster** | 10-50 | Search & rescue |

### 10.4 Underwater

| Application | Scale | Use Case |
|-------------|-------|----------|
| **Ocean Mapping** | 5-20 | Bathymetry |
| **Pipeline Inspection** | 3-10 | Oil & gas |
| **Reef Monitoring** | 5-20 | Environmental |
| **Mine Countermeasures** | 5-10 | Naval |

---

## 11. Key Papers & GitHub Repositories

### Swarm Robotics

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **Boids** | Reynolds 1987 | Flocking simulation |
| **Ant Colony** | Dorigo 1992 | ACO algorithm |
| **Swarm Robotics Review** | Şahin 2004 | Fundamental concepts |
| **Self-Assembly** | Groß 2006 | Kilobot |

### Formation Control

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **Leader-Follower** | Desai 1998 | Graph-based |
| **Virtual Structure** | Ren 2004 | Consensus |
| **Behavior-Based** | Balch 1998 | Reward functions |
| **Graph Rigid** | Anderson 2008 | Distance-based |

### Multi-Agent Path Planning

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **CBS** | Sharon 2012 | Conflict-based search |
| **M*** | Sturtevant 2012 | Multi-agent A* |
| **ORCA** | Van den Berg 2011 | Velocity obstacles |
| **HRVO** | Snape 2010 | Hybrid VO |

### Consensus

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **Consensus** | Olfati-Saber 2004 | Flocking protocols |
| **Kalman Consensus** | Olfati-Saber 2005 | Distributed estimation |
| **Finite-Time** | Wang 2010 | Fast convergence |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/uzh-rpg/crazyswarm | Crazyflie drone swarm |
| https://github.com/uzh-rpg/rovio | Multi-agent VIO |
| https://github.com/ethz-asl/kalibr | Calibration |
| https://github.com/StanfordMSL/agent-sim | Multi-agent sim |
| https://github.com/IMRCLab/libMultiRobotPlanning | MRS planning |
| https://github.com/IRS-group/CAMS | Consensus-based MRS |
| https://github.com/kits-3/paper | Kilobot code |

### Datasets

| Dataset | Description | Link |
|---------|-------------|------|
| **Rutgers MAST** | Multi-agent simulation | Lab dataset |
| **MR-SLAM** | Multi-robot SLAM | Various |
| **Crowd simulation** | Pedestrian data | ETHZ |

### Key Conferences

| Conference | Focus |
|------------|-------|
| **ICRA** | Robotics |
| **IROS** | Robotics |
| **AAMAS** | Agents & Multi-agent |
| **Distributed Autonomous** | Swarm-specific |
| **Robotics: Science and Systems** | RSS |

---

## Quick Reference Tables

### Formation Control Comparison

| Method | Robustness | Scalability | Complexity | Optimality |
|--------|------------|-------------|------------|------------|
| **Leader-Follower** | Low | Medium | Low | No |
| **Virtual Structure** | Low | Medium | Low | Yes |
| **Behavior-Based** | High | High | Low | No |
| **Graph-Based** | Medium | High | High | Yes |

### Communication Trade-offs

| Protocol | Range | Bandwidth | Latency | Power |
|----------|-------|-----------|---------|-------|
| **WiFi** | 100m | High | Low | High |
| **Bluetooth** | 10m | Medium | Low | Low |
| **LoRa** | 10km | Very low | High | Low |
| **UWB** | 100m | Low | Very low | Low |
| **5G** | Wide | High | Low | Medium |

### Multi-Agent Algorithms Summary

| Problem | Best Algorithm |
|---------|----------------|
| **Formation** | Graph-based consensus |
| **Path Planning** | CBS, M* |
| **Collision Avoidance** | ORCA, VO |
| **Task Allocation** | Hungarian, auction |
| **Mapping** | Distributed pose graph |
| **Localization** | Kalman consensus |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: aerial_robotics.md, control_theory.md, planning.md, simulations.md, ros_2.md*
