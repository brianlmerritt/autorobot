# Control Theory Fundamentals for Robotics — Comprehensive Research

A detailed technical reference covering classical control, state-space methods, optimal control, nonlinear control, and robotic-specific control strategies.

---

## Table of Contents

1. [Introduction](#1-introduction)
   - [1.1 What is Control Theory?](#11-what-is-control-theory)
   - [1.2 Control in Robotics](#12-control-in-robotics)
2. [Classical Control Theory](#2-classical-control-theory)
   - [2.1 PID Control](#21-pid-control)
   - [2.2 Root Locus Analysis](#22-root-locus-analysis)
   - [2.3 Frequency Domain Methods](#23-frequency-domain-methods)
3. [State-Space Control](#3-state-space-control)
   - [3.1 State Feedback & Pole Placement](#31-state-feedback--pole-placement)
   - [3.2 Controllability & Observability](#32-controllability--observability)
   - [3.3 Luenberger Observers](#33-luenberger-observers)
   - [3.4 Kalman Filter](#34-kalman-filter)
4. [Optimal Control](#4-optimal-control)
   - [4.1 Linear Quadratic Regulator (LQR)](#41-linear-quadratic-regulator-lqr)
   - [4.2 Riccati Equations](#42-riccati-equations)
   - [4.3 Model Predictive Control (MPC)](#43-model-predictive-control-mpc)
   - [4.4 Dynamic Programming](#44-dynamic-programming)
5. [Nonlinear Control](#5-nonlinear-control)
   - [5.1 Lyapunov Stability](#51-lyapunov-stability)
   - [5.2 Backstepping Control](#52-backstepping-control)
   - [5.3 Sliding Mode Control](#53-sliding-mode-control)
   - [5.4 Feedback Linearization](#54-feedback-linearization)
6. [Robotic Control Systems](#6-robotic-control-systems)
   - [6.1 Joint Position Control](#61-joint-position-control)
   - [6.2 Impedance & Admittance Control](#62-impedance--admittance-control)
   - [6.3 Force Control](#63-force-control)
   - [6.4 Operational Space Control](#64-operational-space-control)
   - [6.5 Whole-Body Control](#65-whole-body-control)
7. [Motion Control](#7-motion-control)
   - [7.1 Trajectory Generation](#71-trajectory-generation)
   - [7.2 Joint Space vs Task Space](#72-joint-space-vs-task-space)
   - [7.3 Redundancy Resolution](#73-redundancy-resolution)
   - [7.4 Singularity Handling](#74-singularity-handling)
8. [Estimation & Filtering](#8-estimation--filtering)
   - [8.1 Extended Kalman Filter (EKF)](#81-extended-kalman-filter-ekf)
   - [8.2 Unscented Kalman Filter (UKF)](#82-unscented-kalman-filter-ukf)
   - [8.3 Particle Filters](#83-particle-filters)
   - [8.4 Sensor Fusion](#84-sensor-fusion)
9. [Software Tools & Libraries](#9-software-tools--libraries)
10. [Key Papers & References](#10-key-papers--references)

---

## 1. Introduction

### 1.1 What is Control Theory?

Control theory is the mathematical framework for designing systems that regulate their own behavior. A **control system** takes a desired reference input, compares it with the current system output (via **feedback**), and generates a control input to reduce the error.

**Key Concepts**:
- **Open-loop**: No feedback, relies on model accuracy
- **Closed-loop (Feedback)**: Uses sensor feedback to correct errors
- **Stability**: System output remains bounded
- **Tracking**: System follows desired reference
- **Disturbance Rejection**: System resists external perturbations

### 1.2 Control in Robotics

Robotic systems require precise control of:
- **Position** (where is the end-effector?)
- **Velocity** (how fast is it moving?)
- **Acceleration** (how is motion changing?)
- **Force/Torque** (how much force is being exerted?)

**Control Hierarchy in Robots**:
```
Mission Planning
       ↓
Task Planning (trajectory generation)
       ↓
Motion Control (trajectory tracking)
       ↓
Torque Control (actuator commands)
       ↓
Current Control (PWM to motors)
```

---

## 2. Classical Control Theory

### 2.1 PID Control

**PID** (Proportional-Integral-Derivative) is the most widely used control algorithm.

**Control Law**:
```
u(t) = Kp * e(t) + Ki * ∫e(τ)dτ + Kd * de(t)/dt
```

| Term | Effect | Use Case |
|------|--------|----------|
| **P (Proportional)** | Responds to current error | Basic tracking |
| **I (Integral)** | Eliminates steady-state error | Offset removal |
| **D (Derivative)** | Predicts future error, dampens oscillation | Stability, overshoot |

**Variants**:
| Type | Description | Application |
|------|-------------|-------------|
| **P** | Proportional only | Simple systems |
| **PI** | No derivative | Systems without overshoot |
| **PD** | No integral | Position control with damping |
| **PID** | Full PID | General purpose |
| **PD+F** | PID with feedforward | Trajectory following |

**Tuning Methods**:

| Method | Description | Pros/Cons |
|--------|-------------|-----------|
| **Ziegler-Nichols** | Ultimate gain method | Good starting point, may be aggressive |
| **Cohen-Coon** | Model-based | Good for dead-time processes |
| **Tyreus-Luyben** | Modified Z-N | More conservative |
| **Auto-tune** | Software-based | Convenient, varies by implementation |
| **IMC** | Internal Model Control | Systematic, stable |

**Discrete PID**:
```python
# Velocity form (incremental)
delta_u = Kp * (e[k] - e[k-1]) + Ki * e[k] + Kd * (e[k] - 2*e[k-1] + e[k-2])

# Position form
u[k] = u[k-1] + delta_u
```

### 2.2 Root Locus Analysis

Root locus plots how system poles move in the complex plane as a gain parameter varies.

**Key Concepts**:
- **Poles**: Roots of denominator (closed-loop eigenvalues)
- **Zeros**: Roots of numerator
- **Stability**: System stable if all poles in left half-plane
- **Damping**: ζ = cos(θ) where θ is angle from negative real axis

**Design via Root Locus**:
1. Place desired poles for transient response
2. Add compensator zeros to pull轨迹 toward desired region
3. Adjust gain for desired damping

### 2.3 Frequency Domain Methods

**Bode Plot**: Magnitude (dB) and phase (°) vs frequency (rad/s)

| Region | Behavior | Design Focus |
|--------|----------|-------------|
| **Low frequency** | High gain (tracking) | Type number, steady-state error |
| **Crossover** | 0 dB crossing | Phase margin, bandwidth |
| **High frequency** | Attenuation (noise) | Roll-off rate |

**Nyquist Criterion**: Encircle -1 point for instability assessment

**Stability Margins**:

| Margin | Definition | Typical Target |
|--------|------------|----------------|
| **Phase Margin (PM)** | 180° + phase at \|G(jω)\|=1 | > 45° |
| **Gain Margin (GM)** | Gain at phase=-180° | > 6 dB |

**Compensators**:
| Type | Effect | Design Method |
|------|--------|---------------|
| **Lead** | Increases phase, raises crossover | Phase lead compensator |
| **Lag** | Increases low-freq gain | Phase lag compensator |
| **Lead-Lag** | Combined benefits | Lead-lag compensator |

---

## 3. State-Space Control

### 3.1 State Feedback & Pole Placement

**State-Space Model**:
```
ẋ = Ax + Bu      (State equation)
y  = Cx + Du     (Output equation)
```

**State Feedback Law**: u = -Kx + r
**Closed-loop**: ẋ = (A - BK)x + Br

**Pole Placement**:
- Choose desired closed-loop poles (eigenvalues)
- Compute K using Ackermann's formula, place(), or LQR

**Design Steps**:
1. Verify system is controllable
2. Select desired poles (transient requirements)
3. Compute K = place(A, B, desired_poles)

### 3.2 Controllability & Observability

**Controllability Matrix**: C = [B, AB, A²B, ..., Aⁿ⁻¹B]
- Rank(C) = n → Controllable (all states can be reached)

**Observability Matrix**: O = [C; CA; CA²; ...; CAⁿ⁻¹]
- Rank(O) = n → Observable (all states can be estimated)

**Duality**: (A, B) controllable ↔ (A', C') observable

### 3.3 Luenberger Observers

**Full-Order Observer**: Estimates all n states
```
x̂˙ = A x̂ + Bu + L(y - C x̂ - Du)
    = (A - LC) x̂ + Bu + Ly
```

**Observer Dynamics**: Eigenvalues of (A - LC) chosen faster than closed-loop

**Reduced-Order Observer**: Estimates only unmeasured states (more efficient)

**Separation Principle**: Observer and state feedback can be designed independently

### 3.4 Kalman Filter

**Linear Kalman Filter** (for linear systems with Gaussian noise):

**Predict Step**:
```
x̂ₖ₋ = A x̂ₖ₋₁ + Buₖ₋₁
Pₖ₋ = A Pₖ₋₁ A' + Q
```

**Update Step**:
```
Kₖ = Pₖ₋ C' (CPₖ₋ C' + R)⁻¹
x̂ₖ = x̂ₖ₋ + Kₖ (yₖ - C x̂ₖ₋ - Duₖ)
Pₖ = (I - Kₖ C) Pₖ₋
```

| Parameter | Source | Meaning |
|-----------|--------|---------|
| **Q** | Process noise covariance | Trust in model |
| **R** | Measurement noise covariance | Trust in sensor |
| **P** | Error covariance | State estimate uncertainty |

---

## 4. Optimal Control

### 4.1 Linear Quadratic Regulator (LQR)

**Problem**: Minimize quadratic cost while stabilizing the system.

**Cost Function**:
```
J = ∫(x'Qx + u'Ru) dt  (infinite horizon)
J = ∫(x'Qx + u'Ru + xTfTf x) dt  (finite horizon)
```

**Solution**: u* = -K x where K = R⁻¹ B' P
P satisfies the **Algebraic Riccati Equation** (ARE):
```
A'P + PA - PBR⁻¹B'P + Q = 0
```

**Properties**:
- Provides stabilizing feedback (if (A,B) stabilizable, (A,Q¹ᐟ²) detectable)
- Optimal trade-off between state error and control effort
- Closed-form solution via solving ARE

### 4.2 Riccati Equations

| Type | Equation | Use Case |
|------|----------|----------|
| **Continuous-time ARE** | A'P + PA - PBR⁻¹B'P + Q = 0 | LQR |
| **Discrete-time ARE** | P = A'PA - A'PBR⁻¹B'PA + Q | DLQR |
| **Forward-backward sweep** | ∂V/∂x = ... | Trajectory optimization |

**Solution Methods**:
- Schur decomposition (MATLAB: care, dare)
- Iterative (Kleinman, Newton-based)
- Hamiltonian matrix eigenvalues

### 4.3 Model Predictive Control (MPC)

**Core Idea**: Solve finite-horizon optimal control at each timestep, use first control input, repeat.

**Algorithm**:
```
At each timestep k:
  1. Measure/s estimate state x(k)
  2. Solve OCP over horizon N:
     min Σᵢ (x'Qx + u'Ru)
     s.t. xᵢ₊₁ = Axᵢ + Buᵢ
          x_min ≤ xᵢ ≤ x_max
          u_min ≤ uᵢ ≤ u_max
  3. Apply u(k) = u*₀
```

**Advantages**:
- Handles constraints (state, input, collision)
- Handles multi-variable systems
- Preview/feedforward capability

**Types**:
| Type | Horizon | Computation |
|------|---------|-------------|
| **Linear MPC** | Any | QP (fast) |
| **Nonlinear MPC (NMPC)** | Any | NLP (slow) |
| **Explicit MPC** | Short | Lookup table |
| **Tube MPC** | Robust | Sets |

**Key Parameters**:
| Parameter | Effect | Trade-off |
|-----------|--------|----------|
| **Horizon N** | Look-ahead time | Accuracy vs computation |
| **Q (state weight)** | State error penalty | Tracking vs effort |
| **R (input weight)** | Control effort penalty | Smoothness vs tracking |
| **dt** | Sampling time | Bandwidth vs computation |

### 4.4 Dynamic Programming

**Bellman Equation**:
```
V(x) = min_u [g(x,u) + γ V(f(x,u))]
V*(x) = optimal value function
```

**Optimal Policy**: π*(x) = argmin_u [g(x,u) + γ V*(f(x,u))]

**Algorithms**:
| Algorithm | Domain | Key Feature |
|-----------|--------|-------------|
| **Value Iteration** | Discrete | Model-free (DPW) |
| **Policy Iteration** | Discrete | Faster convergence |
| **iLQR** | Continuous | Iterative LQR |
| **DDP (Hamilton-Jacobi-Bellman)** | Continuous | Differential DP |
| **MPPI** | Continuous | Sampling-based |

---

## 5. Nonlinear Control

### 5.1 Lyapunov Stability

**Lyapunov's Direct Method**: Find V(x) such that:
- V(0) = 0
- V(x) > 0 for x ≠ 0 (positive definite)
- V̇(x) < 0 for x ≠ 0 (negative definite)

→ System asymptotically stable

**Lyapunov Function Candidates**:
- Quadratic: V = x'Px
- Energy functions
- Custom (problem-specific)

**Types of Stability**:
| Type | Condition |
|------|-----------|
| **Stable** | V̇ ≤ 0 |
| **Asymptotically stable** | V̇ < 0 |
| **Exponentially stable** | V̇ ≤ -αV |
| **Unstable** | V̇ > 0 somewhere |

**LaSalle's Invariance Principle**: If V̇ ≤ 0 and no other invariant sets, system converges to largest invariant set where V̇ = 0.

### 5.2 Backstepping Control

**Recursive design** for strict-feedback systems.

**Example (Second-order system)**:
```
System: ẋ₁ = x₂
        ẋ₂ = f(x) + g(x)u
```

**Step 1**: Treat x₂ as virtual control for x₁
- Define e₁ = x₁ - x₁d
- Choose x₂ = α₁(e₁) = -k₁e₁ + ẋ₁d

**Step 2**: Define e₂ = x₂ - α₁
- Choose u from ẋ₂ = f + gu
- ė₂ = f + gu - ∂α₁/∂x₁·ẋ₁ - ∂α₁/∂t
- Choose u = g⁻¹(-f + ∂α₁/∂x₁·ẋ₁ + ∂α₁/∂t - k₂e₂ - e₁)

**Properties**:
- Systematic, modular design
- Handles chain-of-integrators
- Can combine with adaptive control

### 5.3 Sliding Mode Control

**Idea**: Drive system to a predefined sliding surface, then maintain it.

**Sliding Surface**: s = (d/dt + λ)ⁿ⁻¹ e = 0

**Control Law**:
```
u = u_eq + k·sign(s)
u_eq = equivalent control (maintains s = 0)
k = switching gain
```

**Properties**:
- Robust to matched disturbances
- Finite-time convergence to surface
- Chattering (high-frequency switching) → mitigate with:
  - Boundary layer (saturation instead of sign)
  - Higher-order sliding modes (super-twisting)

### 5.4 Feedback Linearization

**Exact Feedback Linearization**: Find transformation that makes system linear.

**Procedure**:
1. Check relative degree
2. Find Lie derivatives
3. Define new input: v = f(x) + g(x)u
4. Original system becomes: z̈ = v (if relative degree = n)

**Input-Output Linearization**:
```
y = h(x)
L_f h = ∂h/∂x·f(x)  (Lie derivative)
u = (1/L_g L_fⁿ⁻¹h)[-L_fⁿh + v]
```

**Limitations**:
- Requires exact model knowledge
- Internal dynamics must be stable (zero dynamics)

---

## 6. Robotic Control Systems

### 6.1 Joint Position Control

**Standard architecture**:
```
Trajectory (q_d, q̇_d, q̈_d)
       ↓
PID Controller: τ = Kp(q_d - q) + Ki∫(q_d - q)dt + Kd(q̇_d - q̇)
       ↓
Gravity Compensation: τ_g = g(q)
       ↓
Motor Driver (PWM/Current)
       ↓
Robot Dynamics: M(q)q̈ + C(q,q̇)q̇ + g(q) = τ
```

**PID Tuning per Joint**:
| Parameter | Effect |
|-----------|--------|
| **Kp** | Stiffness, tracking speed |
| **Ki** | Steady-state error elimination |
| **Kd** | Damping, overshoot reduction |

**Advanced**: Add feedforward terms (inertia, Coriolis, gravity)

### 6.2 Impedance & Admittance Control

**Concept**: Rather than controlling position OR force, control the **relationship** between them.

#### Impedance Control
**Target Impedance**: M_d ë + B_d ė + K_de = F_ext
- Controls robot motion in response to external force
- High K_d → stiff, position-like
- Low K_d → compliant, force-like

**Implementation** (in task space):
```
F = M_d(ë_d - ë_des) + B_d(ė_d - ė_des) + K_d(e)
τ = J'F + τ_null
```

#### Admittance Control
- Dual to impedance: robot perceives force, outputs motion
- Use when robot contacts environment
```
q̈ = A_d⁻¹(F_ext - B_dq̇ - K_dq)
```

#### Stiffness Control
| Type | Description |
|------|-------------|
| **Position Control** | K → ∞, B → ∞ |
| **Impedance** | Tunable M, B, K |
| **Compliance** | K → 0, passive |
| **Freezes** | K large, no motion |

### 6.3 Force Control

**Hybrid Position/Force Control** (Raibert & Craig):
```
τ = J_T[K_pe_pe + K_ve_v] + J_NᵀF_N
```
- T = tangent space (force-controlled)
- N = normal space (position-controlled)

**Explicit Force Control**:
```
F = Kp(F_d - F) + Ki∫(F_d - F)dt
```

**Implicit Force Control**:
- Use admittance to convert desired force to motion
- Then track motion with position control

### 6.4 Operational Space Control

**Task-space dynamics** (Khatib 1987):
```
Λ_x = (J M⁻¹ Jᵀ)⁻¹  (Task-space inertia)
η_x = Λ_x⁻¹[J M⁻¹h - Λ̇_x ẋ]  (Bias forces)
τ = JᵀF + (I - JᵀJ*ᵀ)τ_null
```
- F = desired task-space force
- J* = augmented Jacobian for redundancy
- τ_null = null-space torque (secondary objectives)

**Properties**:
- Decoupled task/whole-body control
- Resolves redundancy via null space
- Extends to multiple tasks with priority

### 6.5 Whole-Body Control

**Hierarchy of Tasks**:
```
Priority 1: Safety (collision avoidance, joint limits)
Priority 2: Balance (CoM, ZMP, contact forces)
Priority 3: Operational tasks (reach, grasp, walk)
Priority 4: Postural tasks (posture maintenance)
```

**QP-based WBC**:
```
min ẋᵀHẋ + fᵀẋ
s.t. J₁ẋ = v₁ (task 1)
     J₂ẋ = v₂ (task 2)
     Ĵẋ = v̂ (dynamic consistency)
     F_min ≤ F ≤ F_max (actuator limits)
```

**常用 Libraries**:
- ROS Control: ros-controls/ros_controllers
- Drake: WholeBodyController
- Centauro: QP solver

---

## 7. Motion Control

### 7.1 Trajectory Generation

#### Polynomial Trajectories

| Degree | Continuity | Use Case |
|--------|------------|-----------|
| **3rd (cubic)** | C² (pos, vel continuous) | Point-to-point |
| **5th (quintic)** | C⁴ (pos, vel, acc, jerk continuous) | Smooth motion |
| **7th** | Jerk-limited | Human-friendly |

**Cubic Spline**:
```
q(t) = a₀ + a₁t + a₂t² + a₃t³
q̇(t) = a₁ + 2a₂t + 3a₃t²
q̈(t) = 2a₂ + 6a₃t
```

**Boundary conditions**:
- q(0) = q_start, q(T) = q_end
- q̇(0) = v_start, q̇(T) = v_end

#### Trapezoidal Velocity Profile
```
     v_max
    /─────\      (constant velocity)
   /       \
──/         \────
  t₀  t₁    t₂
```
- Acceleration/deceleration phases
- Good for point-to-point with bounded accel

#### S-Curve ( trapezoidal acceleration)
- Smoothed acceleration
- Reduced vibration
- Used in industrial robots

### 7.2 Joint Space vs Task Space

| Aspect | Joint Space | Task Space |
|--------|-------------|------------|
| **Control** | q_d(t) | x_d(t) |
| **Jacobian** | Not needed | Required (J, J⁻¹, J†) |
| **Singularities** | None | At Jacobian rank drops |
| **Computation** | Simpler | More complex |
| **Collision** | Harder | Easier |

**Resolved Motion Rate Control (RMRC)**:
```
q̇ = J⁺ẋ_d + (I - J⁺J)q̇_null
```
- J⁺ = Jᵀ(JJᵀ)⁻¹ (pseudo-inverse)
- Handles kinematic constraints

### 7.3 Redundancy Resolution

**Redundant Robot**: DoF > task dimensionality
- Humanoid: 30+ DoF, 6-DOF task

**Resolution Methods**:

| Method | Formula | Objective |
|--------|---------|----------|
| **Pseudo-inverse** | q̇ = J†ẋ + (I-J†J)q̇_null | Minimum norm |
| **Weighted pseudo-inverse** | q̇ = W⁻¹Jᵀ(JW⁻¹Jᵀ)⁻¹ẋ | Weighted norm |
| **Task priority** |分层 QP | Hard/soft constraints |
| **Gradient projection** | q̇ = J†ẋ + α(I-J†J)∇H(q) | Optimize H(q) |

**Null Space Objectives**:
- Joint limit avoidance: H = Σ(q_i - q_mid)²
- manipulability: H = det(JJᵀ)
- Potential fields: H = Σ(1/dist_to_obstacle)

### 7.4 Singularity Handling

**Singularities** (det(JJᵀ) ≈ 0):
| Type | Description | Example |
|------|-------------|---------|
| **Boundary** | Wrist aligned, reach max/min | Fully extended |
| **Internal** | Elbow coplanar with base-shoulder | Certain poses |
| **Wrist** | Axes aligned | Gimbal lock |

**Problems at Singularities**:
- Infinite joint velocities required
- Loss of dexterity
- Control authority loss

**Handling Strategies**:
| Method | Description |
|--------|-------------|
| **Damped least-squares** | q̇ = Jᵀ(JJᵀ + λ²I)⁻¹ẋ |
| **Singular value filtering** | Clamp σ_min |
| **Task relaxation** | Blend to lower-DOF task |
| **逍遥** | Move away from singularity |

---

## 8. Estimation & Filtering

### 8.1 Extended Kalman Filter (EKF)

**Apply Kalman filter to nonlinear systems via linearization**.

**Predict Step**:
```
x̂ₖ₋ = f(x̂ₖ₋₁, uₖ₋₁)
Pₖ₋ = Fₖ₋₁ Pₖ₋₁ Fₖ₋₁' + Q
```
where F = ∂f/∂x evaluated at (x̂ₖ₋₁, uₖ₋₁)

**Update Step**:
```
Kₖ = Pₖ₋ Hₖ' (Hₖ Pₖ₋ Hₖ' + R)⁻¹
x̂ₖ = x̂ₖ₋ + Kₖ (yₖ - h(x̂ₖ₋))
Pₖ = (I - Kₖ Hₖ) Pₖ₋
```
where h(x) is measurement model, H = ∂h/∂x

**Limitations**:
- Linearization errors accumulate
- Poor for highly nonlinear systems
- Sensitive to initial conditions

### 8.2 Unscented Kalman Filter (UKF)

**Use sigma points to capture mean/covariance more accurately**.

**Sigma Point Selection**:
```
x̄ ± (√(n+λ)P)ₓ, ..., (2n+1 points total)
```

**Algorithm**:
1. Generate sigma points
2. Propagate through nonlinear f(x)
3. Compute mean/covariance of predicted points
4. Update with measurement (like EKF)

**Advantages over EKF**:
- Captures nonlinearities better (2nd+ order)
- Easier to implement (no Jacobian needed)
- Similar computation

### 8.3 Particle Filters

**Monte Carlo method using weighted samples**.

**Algorithm (Sequential Importance Sampling)**:
```
1. Initialize particles: {x⁽ⁱ⁾₀, w⁽ⁱ⁾₀} for i=1..N
2. Predict: x⁽ⁱ⁾ₖ ~ p(xₖ | x⁽ⁱ⁾ₖ₋₁, uₖ₋₁)
3. Update: w⁽ⁱ⁾ₖ = w⁽ⁱ⁾ₖ₋₁ · p(yₖ | x⁽ⁱ⁾ₖ)
4. Resample: Multiply/kill particles based on weights
5. Normalize: Σw = 1
6. Estimate: x̂ₖ = Σw⁽ⁱ⁾ₖ x⁽ⁱ⁾ₖ
```

**Variants**:
| Filter | Description |
|--------|-------------|
| **SIS** | Basic particle filter |
| **SIR** | Resampling at each step |
| **PF** | Generic particle filter |
| **FastSLAM** | Particle filter + EKF for landmarks |

**Advantages**:
- Handles arbitrary nonlinearities
- Multimodal distributions
- Non-Gaussian noise

**Disadvantages**:
- Particle degeneracy
- Computational cost (N particles)
- Requires good proposal

### 8.4 Sensor Fusion

**Multi-sensor state estimation**.

| Approach | Description | Example |
|----------|-------------|---------|
| **Weighted averaging** | Simple mean with weights | GPS + IMU |
| **Kalman filter** | Optimal for linear/Gaussian | Extended KF |
| **Complementary filter** | High-pass + low-pass | IMU orientation |
| **Factor graphs** | Graphical model | GTSAM, G2O |
| **Factor graphs + iSAM** | Incremental optimization | iSAM2 |

**IMU Orientation (Complementary Filter)**:
```
θ = α · (θ + ω·dt) + (1-α) · θ_accelmag
```
- High-pass filter on gyroscope
- Low-pass filter on accelerometer/magnetometer

---

## 9. Software Tools & Libraries

### Control Design

| Tool | Language | Description |
|------|----------|-------------|
| **MATLAB/Simulink** | M/C | Industry standard, Control System Toolbox |
| **Drake** | C++/Python | MIT: dynamics, control, optimization |
| **CasADi** | C++/Python | Symbolic optimization, MPC |
| **acados** | C/Python | Fast ACADOS solver for OCP |
| **OSQP** | C/Python | QP solver (used in WBC) |
| ** qpSWIFT** | C | QP solver for robotics |

### Robotics-Specific

| Library | Language | Description |
|---------|----------|-------------|
| **ROS control** | C++ | ros-controls/ros_controllers |
| **MoveIt** | C++/Python | Motion planning + control |
| ** Drake** | C++/Python | Whole-body control |
| **ROS 2 controllers** | C++ | ros2_control framework |
| **Webots** | Python/C++ | Simulator with control |

### Python Control

```python
# python-control
import control as ct
sys = ct.ss(A, B, C, D)  # State-space
K = ct.place(A, B, p)     # Pole placement
L, P, E = ct.lqr(A, B, Q, R)  # LQR

# Control system analysis
ct.bode_plot(sys)
ct.root_locus(sys)
```

### Drake Example

```cpp
// Drake WBC
systems::DiagramBuilder builder;
auto plant = builder.AddSystem<multibody::MultibodyPlant<double>>(
    MakeSnoptProblem());
auto wbc = builder.AddSystem<systems::controllers::WholeBodyController>(
    plant, hand_models);
builder.Connect(wbc->get_output_port(),
                plant->get_input_port());
auto diagram = builder.Build();
```

---

## 10. Key Papers & References

### Foundational Control Theory

| Paper | Citation | Link |
|-------|----------|------|
| **PID Control** | Ziegler & Nichols (1942) | ASME Transactions |
| **Kalman Filter** | Kalman (1960) | https://doi.org/10.1063/1.3037764 |
| **LQR** | Kalman's original work | ASME/CRC early control |
| **Controllability/Observability** | Kalman (1960) | Foundational |
| **Lyapunov Stability** | Lyapunov (1892) | Original work in Russian |

### Robotics-Specific Control

| Topic | Paper | Citation |
|-------|-------|----------|
| **Operational Space Control** | Khatib (1987) | IJRR |
| **Impedance Control** | Hogan (1985) | ASME JDSMC |
| **Hybrid Position/Force** | Raibert & Craig (1981) | J. of Robotic Systems |
| **Resolved Motion Rate** | Whitney (1972) | IJRR |
| **Dynamic Walk** | Vukobratović (1970s) | Yugoslav robotics |
| **Whole-Body Control** | Sentis & Khatib (2005) | IJRR |

### Modern Optimal Control

| Topic | Paper | Link |
|-------|-------|------|
| **iLQR** | Todorov & Li (2005) | https://homes.cs.washington.edu/~todorov/papers/LiICINN05.pdf |
| **CFC (Control-Limited)** | Tassa et al. (2014) | ICRA |
| **H眨** | Schulman et al. (2014) | RSS |

### Key References

**Books**:
1. Franklin, G., et al. *Feedback Control of Dynamic Systems* (Classic)
2. Åström & Murray *Feedback Systems* (Free online: http://fbswiki.org)
3. Spong, Hutchinson, Vidyasagar *Robot Modeling and Control* (Robotics)
4. Featherstone *Rigid Body Dynamics Algorithms* (Dynamics)
5. Siciliano et al. *Robotics: Modelling, Planning and Control* (Comprehensive)

**Online Resources**:
- http://fbswiki.org - FBS Wiki (Åström & Murray)
- https://drake.mit.edu - Drake documentation
- https://controlbook.com - Control textbook companion

---

## Quick Reference Tables

### Stability Criteria

| Method | Condition |
|--------|-----------|
| **Routh-Hurwitz** | All coefficients positive, no sign changes |
| **Nyquist** | No encirclements of -1 |
| **Bode** | PM > 0, GM > 0 |
| **Lyapunov** | V̇ < 0 (except at equilibrium) |
| **Popov** | For nonlinear (circle criterion) |

### Control Types Summary

| Type | Input | Output | Application |
|------|-------|--------|-------------|
| **PID** | Error | Control signal | General |
| **LQR** | State | Optimal u | Linear systems |
| **MPC** | State + refs | Constrained u | With constraints |
| **Impedance** | Position + force | Motion | Interaction |
| **Adaptive** | Parameter est. | Adaptive u | Varying systems |
| **Robust** | Uncertainty bounds | Guaranteed perf. | Model errors |

### Robotics Control References

| Concept | Key Paper |
|---------|----------|
| Operational Space | Khatib 1987 |
| Null Space | Nakamura 1987 |
| Whole-Body QP | de Lasa et al. 2010 |
| Contact IMPC | Herzog et al. 2016 |
| Trajectory Opt | Kelly 2017 |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, planning.md, ros_2.md*
