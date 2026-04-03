# Legged Robotics — Comprehensive Research

A detailed technical reference covering quadruped and humanoid robots, locomotion control, dynamics, key platforms, and research frontiers.

---

## Table of Contents

1. [Introduction to Legged Robotics](#1-introduction-to-legged-robotics)
   - [1.1 Why Legged Robots?](#11-why-legged-robots)
   - [1.2 Classification](#12-classification)
2. [Bipedal Locomotion Fundamentals](#2-bipedal-locomotion-fundamentals)
   - [2.1 Walking Dynamics](#21-walking-dynamics)
   - [2.2 Inverted Pendulum Models](#22-inverted-pendulum-models)
   - [2.3 Zero-Moment Point (ZMP)](#23-zero-moment-point-zmp)
   - [2.4 Capture Point](#24-capture-point)
3. [Quadruped Robotics](#3-quadruped-robotics)
   - [3.1 Gait Patterns](#31-gait-patterns)
   - [3.2 Trotting Dynamics](#32-trotting-dynamics)
   - [3.3爬行与 Galloping](#33-crawling-and-galloping)
4. [Control Approaches](#4-control-approaches)
   - [4.1 Trajectory-Based Control](#41-trajectory-based-control)
   - [4.2 Hybrid Zero Dynamics (HZD)](#42-hybrid-zero-dynamics-hzd)
   - [4.3 Reinforcement Learning](#43-reinforcement-learning)
   - [4.4 Whole-Body Control](#44-whole-body-control)
5. [Hardware & Platforms](#5-hardware--platforms)
   - [5.1 Quadruped Platforms](#51-quadruped-platforms)
   - [5.2 Humanoid Platforms](#52-humanoid-platforms)
   - [5.3 Hydraulic vs Electric Actuation](#53-hydraulic-vs-electric-actuation)
6. [Perception for Legged Robots](#6-perception-for-legged-robots)
   - [6.1 Terrain Estimation](#61-terrain-estimation)
   - [6.2 Proprioception](#62-proprioception)
7. [Key Research Labs & Papers](#7-key-research-labs--papers)
8. [Simulation Tools](#8-simulation-tools)
9. [Applications](#9-applications)
10. [Key Papers & GitHub Repositories](#10-key-papers--github-repositories)

---

## 1. Introduction to Legged Robotics

### 1.1 Why Legged Robots?

**Advantages over wheeled**:
| Advantage | Description |
|-----------|-------------|
| **Terrain Adaptability** | Navigate stairs, rubble, rough terrain |
| **Mobility** | Step over obstacles, climb |
| **Human Environments** | Use stairs, doors designed for humans |
| **Energy Efficiency** | Selective foot placement on uneven ground |

**Challenges**:
| Challenge | Description |
|-----------|-------------|
| **Complexity** | Many DOF, contact dynamics |
| **Control Difficulty** | Underactuated, hybrid dynamics |
| **Hardware Cost** | Actuators, sensors, structure |
| **Energy Consumption** | High compared to rolling |

### 1.2 Classification

**By Number of Legs**:

| Type | Examples | DOF/Leg | Total DOF |
|------|----------|---------|----------|
| **Monopod** | MIT Cheetah (one leg) | 3-5 | 3-5 |
| **Biped** | Atlas, Digit, Figure | 6 | 12+ |
| **Quadruped** | Spot, ANYmal, Cheetah 3 | 3-4 | 12-16 |
| **Hexapod** | R-Hex, Lauron | 3 | 18 |
| **Octopod** | T готов | 3 | 24 |

**By Environment**:

| Environment | Suitability | Examples |
|-------------|-------------|----------|
| **Indoor** | Flat, low obstacles | Spot, Digit |
| **Outdoor** | Rough terrain | ANYmal, Spot |
| **Confined Spaces** | Tight areas | Mini cheetah |
| **Extreme** | Disaster, space | Spot, Centauro |

---

## 2. Bipedal Locomotion Fundamentals

### 2.1 Walking Dynamics

**Walking Cycle Phases**:
```
        Single Support          Double Support
            │                       │
     ┌──────┴──────┐         ┌──────┴──────┐
     │             │         │             │
  Heel Strike ────── Toe Off ────── Heel Strike
```

**Phase Duration**:
| Phase | Duration (% of stride) |
|-------|------------------------|
| Single Support | ~40% |
| Double Support | ~20% |
| Swing (aerial) | ~40% |

**Gait Metrics**:
| Metric | Definition | Typical Value |
|--------|------------|----------------|
| **Stride Length** | Distance per step | 0.3-0.7 m |
| **Step Height** | Swing foot clearance | 0.05-0.15 m |
| **Walking Speed** | Center velocity | 0.5-1.5 m/s |
| **Step Frequency** | Steps per second | 1-2 Hz |

### 2.2 Inverted Pendulum Models

**Linear Inverted Pendulum (LIP)**:
```
             ┌─── m (COM)
             │
           d │θ
      ●──────○──────●  (ground contact point)
            │
           g

Dynamics: ẍ = g/L · x
         where x = horizontal displacement
               L = pendulum length
```

**Capture Point** (critical point where robot can step to stop):
```
x_capture = x_com + ẋ_com · √(h/g)
```
where h = COM height, g = gravity

**Walking as Inverted Pendulum**:
- COM follows arc of circle centered at ground contact
- Energy is conserved (no actuator work in ideal model)
- Powered by ankle torque or foot placement

**Walking Constraint** (3D LIP):
```
ẍ = g/h · x
```
Center of mass must stay within support polygon.

### 2.3 Zero-Moment Point (ZMP)

**Definition**: Point on ground where moment about horizontal axes = 0.

**ZMP Criterion**: For stable walking, ZMP must be within support polygon.

**ZMP Equation**:
```
x_zmp = Σ m_i (ẍ_i + g) x_i / Σ m_i (ẍ_i + g)
```

**Applications**:
| Method | Use | Robot |
|--------|-----|-------|
| **ZMP Walking** | Generate stable gaits | ASIMO, HRP |
| **Preview Control** | Future ZMP planning | HRP-2 |
| **Foot Pressure** | Real-time balance | Multiple |

**ZMP vs CoP**:
- **Center of Pressure (CoP)**: Actual measured pressure center
- **Zero-Moment Point (ZMP)**: Where moment = 0 (computed)

### 2.4 Capture Point

**Capture Region**: Set of points where stepping can stop the robot.

**Angular Momentum Consideration**:
```
x* = x + ẋ · √(h/g) + (h/g·L) · ω
```
where L = angular momentum

**LIP with Angular Momentum**:
```
x* = x_capture + (h/g) · ω
```

**Capture Point Control**:
1. Compute desired capture point
2. Plan foot placement to reach it
3. Adjust swing foot trajectory

---

## 3. Quadruped Robotics

### 3.1 Gait Patterns

**Common Gaits**:

| Gait | Phase Offset | Duty Factor | Description | Speed |
|------|-------------|-------------|-------------|-------|
| **Walk** | 25% | 0.75 | One foot always ground | Slow |
| **Trot** | 50% | 0.5 | Diagonal pairs | Medium |
| **Pace** | 50% | 0.5 | Same-side pairs | Medium |
| **Gallop** | 25% | ~0.35 | Bound-like | Fast |
| **Pronk** | 0% | 0.35 | All feet together | Jump |

**Gait Diagrams** (LF = Left Front, RF = Right Front, LH = Left Hind, RH = Right Hind):

```
WALK (later phases):
LF ████████░░░░
RH     ████████░░░░
RF ░░░░███████░░░
LH       ░░░░███████░░░

TROT:
LF ████████░░░░
RF ░░░░████████
LH ░░░░████████
RH ████████░░░░
(Diagonal pairs: LF+RH, RF+LH)
```

### 3.2 Trotting Dynamics

**Trot Characteristics**:
- 50% duty factor (50% ground, 50% swing)
- Diagonal pairs in phase
- Flight phase possible (running trot)
- Most energy-efficient for moderate speeds

**Virtual Model Control** (Trot):
```
Contact Force = spring_rate · penetration
             + damping_coeff · velocity

Example (Raibert):
F_vertical = k · (L - L_target) + c · v_vertical
```

**Running Trot** (Flight Phases):
```
      Ground ←→ Flight ←→ Ground
       ████        ░░░░        ████
```

### 3.3 Crawling and Galloping

**Crawling (High Speed)**:
- Body flexion for obstacle clearance
- Spine degrees of freedom
- seen in MIT Cheetah 3

**Galloping**:
- Asymmetric gait
- Lead leg initiates
- Stored elastic energy
- Fastest quadruped gait

**Bounding**:
- Similar to gallop
- Front-back pairs in phase
- Characteristic of dog-like running

---

## 4. Control Approaches

### 4.1 Trajectory-Based Control

**Joint Space Trajectories**:
```python
# Generate joint trajectory
q_des(t) = q_start + (q_end - q_start) * s(t)
# where s(t) is trajectory profile (cubic, quintic, trapezoidal)

# Compute feedforward torques
τ_ff = M(q)q̈_des + C(q,q̇)q̇_des + g(q)

# Add feedback
τ = τ_ff + Kp(q_des - q) + Kd(q̇_des - q̇)
```

**Operational Space Trajectories**:
```python
# End-effector trajectory
x_des(t), ẋ_des(t), ẍ_des(t)

# Inverse kinematics
q̇_des = J⁻¹(q)ẋ_des

# Force control
F = M_x ẍ_des + F_bias  # operational space inertia
τ = JᵀF + τ_null
```

### 4.2 Hybrid Zero Dynamics (HZD)

**Concept**: Embed desired dynamics in zero dynamics submanifold.

**Design Procedure**:
1. Define holonomic constraints (foot on ground)
2. Compute constraint consistency conditions
3. Parametrize zero dynamics via virtual constraints
4. Design controller to enforce constraints

**Virtual Constraints**:
```python
h(q) = q - q_d(θ) = 0
# h(q) = 0 defines desired configuration as function of phase θ
```

**Periodically Invariant Zero Dynamics**:
- Walking is periodic
- Zero dynamics must be exponentially stable
- Achieved via proper phase coordination

### 4.3 Reinforcement Learning

**Deep RL for Locomotion**:

| Paper | Method | Key Result |
|-------|--------|------------|
| **Haarnoja et al. (2018)** | SAC | Learning quadruped locomotion |
| **Lee et al. (2020)** | RL | MIT Cheetah diverse terrain |
| **Peng et al. (2020)** | RL | Sim-to-real quadruped |
| **Makoviychuk et al. (2021)** | RL | Isaac Gym training |

**Reward Functions**:
```python
# Example locomotion reward
r = w1 * forward_velocity      # Move forward
    + w2 * orientation_reward   # Stay upright
    + w3 * smooth_torque        # Low motor effort
    + w4 * collision_penalty     # Avoid falls
    + w5 * target_joint_angle   # Track pose
```

**Domain Randomization**:
- Randomize friction, payload, delay
- Randomized initial conditions
- Add sensor noise

**Sim-to-Real Transfer**:
1. Train in simulation (Isaac Gym, MuJoCo)
2. Apply domain randomization
3. Fine-tune on real robot (if needed)

### 4.4 Whole-Body Control

**Hierarchical QP**:
```
Priority 1: Contact constraints (balance)
Priority 2: Joint limits, collision avoidance
Priority 3: Task objectives
```

**Contact Force Optimization**:
```python
min Σᵢ ||Fᵢ - F_des||²
s.t. ΣFᵢ = m(g - ẍ_cmd)
     Σ(rᵢ × Fᵢ) = τ_cmd
     μ|Fᵢ_normal| ≥ |Fᵢ_tangential|  # friction cone
     F_min ≤ Fᵢ ≤ F_max
```

**Whole-Body Impedance**:
```python
τ = Jᵀ(K_x(x_des - x) - D_x ẋ) + τ_null
# J = task Jacobian
# K_x, D_x = task stiffness, damping
```

**Operational Space Control** (Khatib):
```python
Λ = (J M⁻¹ Jᵀ)⁻¹  # task inertia matrix
η = Λ⁻¹(J M⁻¹h - Λ̇ẋ)  # bias forces
F = Λ(ẍ_des + η)
τ = JᵀF + (I - JᵀJ*ᵀ)τ_null
```

---

## 5. Hardware & Platforms

### 5.1 Quadruped Platforms

| Platform | Developer | Weight | Payload | DOF | Speed | Runtime | Price | GitHub |
|----------|-----------|--------|---------|-----|-------|---------|-------|--------|
| **Spot** | Boston Dynamics | 32kg | 14kg | 16 | 1.6 m/s | 90 min | $74.5K | SDK |
| **Spot Core** | Boston Dynamics | 32kg | 14kg | 16 | 1.6 m/s | 90 min | $74.5K | SDK |
| **ANYmal C** | ANYbotics | 33kg | 10kg | 12 | 1.5 m/s | 2-4h | €100K+ | - |
| **ANYmal X** | ANYbotics | 33kg | 10kg | 12 | 1.5 m/s | 2-4h | €120K+ | - |
| **MIT Cheetah 3** | MIT | 40kg | - | 12 | 3.0 m/s | N/A | Research | Partial |
| **Mini Cheetah** | MIT | 9kg | 1kg | 12 | 2.5 m/s | N/A | Research | Partial |
| **Unitree A1** | Unitree | 12kg | 5kg | 12 | 3.3 m/s | 1-2h | $2K | SDK |
| **Unitree Go2** | Unitree | 15kg | 8kg | 12 | 3.7 m/s | 1-2h | $1.6K | SDK |
| **Go1** | Unitree | 12kg | 5kg | 12 | 3.7 m/s | 1-2h | $2.7K | SDK |
| **Aliengo** | Unitree | 20kg | 10kg | 12 | 1.5 m/s | 2h | €5K | SDK |
| **XGO** |小狗 | 2.4kg | 0.5kg | 12 | 0.5 m/s | 1h | $2K | SDK |
| **R Hex** | U. Pennsylvania | 12kg | 2kg | 6 | 2 m/s | 1h | Research | Yes |
| **StarlETH** | ETH Zurich | 25kg | 10kg | 12 | 1.5 m/s | 1h | Research | Yes |

### 5.2 Humanoid Platforms

| Platform | Developer | Height | Weight | DOF | Actuation | Price | Status |
|----------|-----------|--------|--------|-----|-----------|-------|--------|
| **Atlas** | Boston Dynamics | 1.5m | 89kg | 28 | Hydraulic | N/A | Research |
| **Digit** | Agility Robotics | 1.7m | 65kg | 20 | Electric | $250K | Commercial |
| **Figure 01** | Figure AI | 1.7m | - | - | Electric | - | Dev |
| **Optimus** | Tesla | 1.7m | 57kg | 48 | Electric | TBD | Dev |
| **Phoenix** | Sanctuary AI | 1.7m | - | - | Electric | - | Dev |
| **NEO** | 1X Technologies | 1.65m | 30kg | - | Electric | - | Dev |
| **HRP-5P** | AIST | 1.8m | 101kg | 34 | Electric | - | Research |
| **JR3** | Kawada | 1.8m | 110kg | 36 | Hydraulic | - | Research |
| **Torobo** | Tokyo Robotics | 1.8m | 80kg | 32 | Electric | - | Research |
| **Walkman** | IIT | 1.85m | 120kg | 32 | Electric | - | Research |
| **Centauro** | IIT | 1.5m | 90kg | 32 | Hybrid | - | Research |
| **Apollo** | Apptronik | 1.7m | 70kg | 32 | Electric | - | Dev |
| **GR-1** | Fourier | 1.65m | 55kg | 32 | Electric | $40K | Commercial |
| **ARMAR-6** | KIT | 1.8m | - | 42 | Electric | - | Research |

### 5.3 Hydraulic vs Electric Actuation

**Hydraulic Actuators**:

| Advantage | Disadvantage |
|-----------|--------------|
| High power density | Complex (pumps, valves, hoses) |
| High torque capacity | Oil leaks, maintenance |
| Good for heavy payloads | Higher cost |
| Excellent force control | Noise |

**Electric Actuators**:

| Advantage | Disadvantage |
|-----------|--------------|
| Clean, simple | Lower power density |
| High efficiency | More complex gearing |
| Low maintenance | Heat management |
| Lower cost | Gear backlash |

**Series Elastic Actuators (SEA)**:
```
Motor → Spring → Load
        ↓
   Force measurement
```

**Benefits**:
- Shock tolerance
- Energy storage (spring)
- Better force estimation
- Stable force control

**Variable Impedance Actuators (VIA)**:
- Adjustable stiffness
- Morphologically similar to muscle
- Examples: DLR Hand, WHIP, WAM

---

## 6. Perception for Legged Robots

### 6.1 Terrain Estimation

**Vision-Based Methods**:

| Method | Sensor | Output | Accuracy |
|--------|--------|--------|----------|
| **Depth Completion** | RGB + Depth | Filled depth | Good |
| **Semantic Segmentation** | RGB | Terrain class | Variable |
| **Height Map** | LiDAR, RGB-D | Grid elevation | ±5cm |
| **Contact Detection** | Tactile, IMU | Contact yes/no | High |

**Proprioceptive Estimation**:
```python
# Terrain angle from IMU during swing
terrain_pitch = atan2(acc_z, acc_x) during flight

# Foot reaction for terrain classification
contact_force > threshold → flat terrain
contact_force spikes → rough terrain
```

**Learning-Based**:
- Train CNN on depth images
- Predict terrain class (rock, grass, stairs)
- Estimate footholds

### 6.2 Proprioception

**State Estimation**:

| State | Sensor | Method |
|-------|--------|--------|
| **Body orientation** | IMU | Complementary filter, EKF |
| **Angular velocity** | Gyroscope | Direct |
| **Linear velocity** | Contact + IMU | Integration, EKF |
| **Foot position** | Encoders + FK | Direct |
| **Center of pressure** | F/T sensors | Direct |

**Contact Detection**:
```python
# Threshold-based
contact = F_normal > threshold

# Disturbance-based
disturbance = |ẍ_body - g| > threshold

# Learning-based
contact_prob = ML_model(sensor_data)
```

**Floating Base Estimation**:
- Robot is underactuated during flight
- Use IMU + kinematics
- Fused in EKF or UKF

---

## 7. Key Research Labs & Papers

### MIT Leg Lab

- **PI**: Sangbae Kim
- **Website**: https://biomimetics.mit.edu
- **Key Work**:
  - MIT Cheetah 1, 2, 3
  - Mini Cheetah
  - Force-sensitive ankle
  - Efficient running controller

**Key Papers**:
- [MIT Cheetah 3](https://arxiv.org/abs/1805.02732)
- [Mini Cheetah](https://arxiv.org/abs/1908.08621)
- [Force-Sensitive Ankle](https://ieeexplore.ieee.org/document/8968948)

### ETH Zurich ANYbotics

- **Website**: https://www.anybotics.com
- **Key Work**:
  - ANYmal series
  - Whole-body control
  - Rough terrain locomotion

**Key Papers**:
- [ANYmal on Rough Terrain](https://www.anybotics.com/anymal/)
- [Learning Locomotion](https://arxiv.org/abs/1804.10340)

### Boston Dynamics

- **Products**: Spot, Atlas (legacy hydraulic)
- **Key Work**:
  - Dynamic locomotion
  - Parkour
  - Balance recovery

**Key Papers**:
- [Atlas](https://www.bostondynamics.com/atlas)
- [Spot](https://www.bostondynamics.com/spot)

### Stanford P歩き (Cheng)

- **PI**: Giusebbe P
- **Key Work**:
  - LIP models
  - Capture point control
  - Whole-body planning

### IIT (Italian Institute of Technology)

- **Key Platforms**: Walkman, Centauro, COMAN
- **Key Work**:
  - Humanoid control
  - Whole-body momentum control
- **GitHub**: https://github.com/robotology

### CMU Humanoid Lab

- **Key Work**: Humanoid locomotion, ATRIAS

---

## 8. Simulation Tools

### Isaac Gym

**NVIDIA Isaac Gym**:
- GPU-accelerated physics
- Training on GPU
- Fast sim-to-real

```python
# Isaac Gym RL training
import torch
from RLGames import A2C

# Create env
env = isaacgym.create_vec_env(task_name, num_envs, cfg)

# Train
model = A2C(env, cfg)
model.learn(total_timesteps=1e9)
```

### MuJoCo

**Common for Legged Locomotion**:
```xml
<!-- MuJoCo model for quadruped -->
<worldbody>
  <light diffuse=".5 .5 .5" pos="0 0 3"/>
  <floor/>
  <body name="torso" pos="0 0 0.5">
    <freejoint/>
    <geom type="box" size="0.3 0.15 0.1" rgba="1 1 0 1"/>
    <body name="FL_hip" pos="0.2 0.1 0">
      <joint name="FL_hip" type="hinge" axis="0 1 0"/>
      <body name="FL_upper" pos="0 0 -0.2">
        <joint name="FL_thigh" type="hinge" axis="0 1 0"/>
        <body name="FL_lower" pos="0 0 -0.2">
          <joint name="FL_knee" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.02" rgba="1 0 0 1"/>
        </body>
      </body>
    </body>
    <!-- Repeat for other legs -->
  </body>
</worldbody>
```

### Other Simulators

| Simulator | Pros | Cons |
|-----------|------|------|
| **Gazebo** | ROS native, good models | Slow |
| **PyBullet** | Easy, Python | Less accurate |
| ** Rai** | Fast, research | Limited contact |
| **Webots** | Good models | Less flexible |

---

## 9. Applications

### Inspection & Surveillance

| Application | Platform | Environment |
|-------------|----------|-------------|
| **Industrial Inspection** | Spot, ANYmal | Plants, mines |
| **Perimeter Security** | Spot | Facilities |
| **Construction Monitoring** | Spot | Building sites |
| **Oil & Gas** | ANYmal X | Hazardous |

### Search & Rescue

| Application | Platform | Capability |
|-------------|----------|------------|
| **Disaster Response** | Spot | Traverse rubble |
| **Building Collapse** | Legged | Navigate voids |
| **Firefighting** | - | TBD |

### Research Platforms

| Platform | Research Use |
|----------|-------------|
| **MIT Cheetah** | Dynamic running |
| **SToK** | Stochastic policies |
| **Cassie** | Bipedal walking |

---

## 10. Key Papers & GitHub Repositories

### Fundamental Papers

| Topic | Paper | Citation |
|-------|-------|----------|
| **ZMP Walking** | Vukobratović & Stepânenko | 1970s Yugoslav |
| **LIP Walking** | Kajita et al. | 1991 |
| **HZD Walking** | Westervelt et al. | 2007 |
| **Capture Point** | Pratt et al. | 2006 |
| **Raibert Controllers** | Raibert | 1986-1990 |
| **Virtual Model Control** | Pratt et al. | 2001 |

### Reinforcement Learning Papers

| Paper | Method | Result |
|-------|--------|--------|
| **Soft Actor-Critic** | Haarnoja 2018 | Quadruped RL |
| **Learning Quadruped** | Peng 2020 | Sim-to-real |
| **MIT Cheetah RL** | Lee 2020 | Diverse terrain |
| **Isaac Gym RL** | Makoviychuk 2021 | GPU training |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/bdai-mc-l thrusting/anydrive | ANYbotics actuator |
| https://github.com/mit-biped-robotics/cheetah_common | MIT Cheetah SW |
| https://github.com/robotology/whole-body-controllers | IIT controllers |
| https://github.com/stanford-ipd/codesign | Stanford locomotion |
| https://github.com/leggedrobotics/legged_gym | Legged RL training |
| https://github.com/danfergo/gym-footstep | Footstep planning |

### Key Books

| Book | Author | Description |
|------|--------|-------------|
| *Exoskeletons and Walking Robots* | Andrzej O | Exoskeletons |
| *Humanoid Robots* | Goffredo | Comprehensive |
| *Legged Robots* | Raibert | Classic |

---

## Quick Reference Tables

### Gait Comparison

| Gait | Speed | Efficiency | Stability | Complexity |
|------|-------|------------|-----------|------------|
| **Walk** | Slow | Medium | High | Low |
| **Trot** | Medium | High | Medium | Medium |
| **Pace** | Medium | Medium | Medium | Medium |
| **Gallop** | Fast | Low | Low | High |
| **Pronk** | Fast | Low | Low | Low |

### Actuator Comparison

| Type | Power Density | Efficiency | Compliance | Cost |
|------|---------------|------------|------------|------|
| **Hydraulic** | High | Medium | Low | High |
| **Electric** | Medium | High | Medium | Low |
| **SEA** | Medium | High | High | Medium |
| **Pneumatic** | Medium | Low | High | Medium |

### Control Parameters

| Parameter | Typical Value | Description |
|-----------|--------------|-------------|
| **Walking speed** | 0.3-1.0 m/s | COM forward velocity |
| **Step height** | 0.05-0.15 m | Swing foot clearance |
| **Step length** | 0.2-0.5 m | Forward step distance |
| **Swing time** | 0.2-0.4 s | Time foot in air |
| **Duty factor** | 0.5-0.8 | % time foot on ground |
| **Support polygon** | Foot area | Stability margin |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: control_theory.md, aerial_robotics.md, planning.md, simulations.md*
