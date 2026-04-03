# Robot Calibration and State Estimation — Comprehensive Research

A detailed technical reference covering robot calibration, sensor calibration, hand-eye calibration, system identification, state estimation, and sensor fusion.

---

## Table of Contents

1. [Introduction](#1-introduction)
2. [Robot Calibration](#2-robot-calibration)
   - [2.1 Kinematic Calibration](#21-kinematic-calibration)
   - [2.2 Dynamic Calibration](#22-dynamic-calibration)
   - [2.3 Joint Level Calibration](#23-joint-level-calibration)
3. [Hand-Eye Calibration](#3-hand-eye-calibration)
   - [3.1 AX=XB Problem](#31-axxb-problem)
   - [3.2 AX=YC Problem](#32-axyc-problem)
4. [Sensor Calibration](#4-sensor-calibration)
   - [4.1 Camera Calibration](#41-camera-calibration)
   - [4.2 LiDAR Calibration](#42-lidar-calibration)
   - [4.3 IMU Calibration](#43-imu-calibration)
   - [4.4 Camera-LiDAR Calibration](#44-camera-lidar-calibration)
5. [System Identification](#5-system-identification)
   - [5.1 Linear System ID](#51-linear-system-id)
   - [5.2 Nonlinear System ID](#52-nonlinear-system-id)
   - [5.3 Friction Models](#53-friction-models)
6. [State Estimation](#6-state-estimation)
   - [6.1 Kalman Filter](#61-kalman-filter)
   - [6.2 Extended Kalman Filter](#62-extended-kalman-filter)
   - [6.3 Unscented Kalman Filter](#63-unscented-kalman-filter)
   - [6.4 Particle Filter](#64-particle-filter)
7. [Sensor Fusion](#7-sensor-fusion)
   - [7.1 Multi-Sensor Fusion](#71-multi-sensor-fusion)
   - [7.2 Visual-Inertial Odometry](#72-visual-inertial-odometry)
   - [7.3 LiDAR-Inertial Fusion](#73-lidar-inertial-fusion)
8. [Uncertainty Quantification](#8-uncertainty-quantification)
9. [Key Libraries and Tools](#9-key-libraries-and-tools)
10. [Key Papers and GitHub Repositories](#10-key-papers-and-github-repositories)

---

## 1. Introduction

**Calibration** determines the actual parameters of a robot or sensor system to improve accuracy. **State Estimation** uses sensor measurements to estimate the true system state.

**Why Calibration Matters**:
| Uncalibrated Error | Typical Magnitude | After Calibration |
|-------------------|-------------------|------------------|
| Joint offset | 1-5 degrees | < 0.1 degree |
| Camera intrinsics | 5-20 pixels | < 0.5 pixel |
| Hand-eye transform | 5-20 mm | < 1 mm |
| Extrinsic calibration | 5-30 cm | < 2 cm |

**Types of Calibration**:
| Type | Parameters | Application |
|------|------------|-------------|
| **Kinematic** | DH parameters, joint offsets | Position accuracy |
| **Dynamic** | Mass, inertia, friction | Trajectory tracking |
| **Sensor intrinsic** | Focal length, distortion | Perception |
| **Sensor extrinsic** | Transform between sensors | Fusion, localization |
| **Hand-eye** | Robot-to-camera transform | Visual servoing |

---

## 2. Robot Calibration

### 2.1 Kinematic Calibration

**Goal**: Improve absolute positioning accuracy by identifying kinematic model errors.

**Common Kinematic Errors**:
| Error Type | Source | Effect |
|------------|--------|--------|
| **Joint offset** | Encoder zero position | Position offset |
| **Link length** | Manufacturing | Scale error |
| **Joint axis** | Assembly misalignment | Angular error |
| **Compliance** | Elastic deformation | Error under load |
| **Backlash** | Gear play | Hysteresis |

**Calibration Approaches**:

| Method | Description | Accuracy |
|--------|-------------|----------|
| **Serial calibration** | Identify parameters sequentially | Moderate |
| **Global optimization** | Optimize all parameters together | High |
| **Base calibration** | Include base frame | Very high |

**Calibration Procedure**:
```python
# 1. Measure robot poses with external measurement device
measurements = []

# 2. For each measurement, compute forward kinematics using current params
for pose_measured, q_measured in measurements:
    T_measured = measurement_device.get_pose()
    T_estimated = forward_kinematics(q_measured, params)
    error = T_measured - T_estimated

# 3. Optimize parameters to minimize error
result = optimize.least_squares(
    residual,           # error function
    initial_params,    # starting guess
    bounds=param_bounds,
    method='trf'
)
```

**Identification Jacobian**:
```python
# Error w.r.t. parameters
J = ∂error/∂params

# Solve: J^T J Δparams = -J^T error
# Using pseudoinverse or QR decomposition
```

### 2.2 Dynamic Calibration

**Dynamic Parameters**:
| Parameter | Symbol | Units |
|-----------|--------|-------|
| **Link mass** | m_i | kg |
| **Center of mass** | r_i | m |
| **Inertia tensor** | I_i | kg·m² |
| **Friction coefficients** | f_v, f_c | various |

**Equations of Motion**:
```python
# Lagrangian dynamics
M(q)q̈ + C(q,q̇)q̇ + g(q) + F(q̇) = τ

# Where:
# M = inertia matrix
# C = Coriolis/centrifugal
# g = gravity
# F = friction
# τ = joint torques
```

**Excitation Trajectories**:
```python
# Fourier series excitation
q(t) = q0 + Σᵢ Aᵢ sin(iωt + φᵢ)

# Properties:
# - Rich frequency content
# - Persistently exciting
# - Within joint limits
# - Reasonable velocities
```

### 2.3 Joint Level Calibration

**Encoder Calibration**:
```python
# Absolute position: θ_abs = θ_encoder + offset

# Offset determination:
# 1. Move to reference position (home switch)
# 2. Record encoder value
# 3. Set offset so position reads 0
```

**Temperature Compensation**:
```python
# Encoder reading affected by temperature
θ_corrected = θ_raw + α * (T - T_ref)

# α = thermal expansion coefficient
# Typically 10-20 arcsec per degree C for encoders
```

---

## 3. Hand-Eye Calibration

Hand-eye calibration determines the transformation between the robot base and the camera (or other sensor).

### 3.1 AX=XB Problem

**Classic Hand-Eye Problem**:
```
AX = XB

Where:
A = robot motion (known from joint encoders)
B = camera motion (unknown)
X = hand-eye transform (to solve)
```

**Problem Setup**:
```python
# Robot moves from pose 1 to pose 2:
A12 = T_base_1^-1 * T_base_2  # known

# Camera observes static calibration object at poses 1, 2:
B12 = T_cam_1^-1 * T_cam_2    # computed from observation

# Find X such that: A12 * X = X * B12
# This is the hand-eye transform
```

**Solution Methods**:

| Method | Description | Robustness |
|--------|-------------|------------|
| **Tsai-Lenz** | Analytical + least squares | Medium |
| **Horaud** | Quaternions | Medium |
| **Andreff** | Straddling | High |
| **Park-Bryan** | Kronecker product | Medium |
| **Daniilidis** | Dual quaternion | High |

**Tsai-Lenz Algorithm**:
```python
# 1. Compute rotation from A and B
# R_A = rotation(A12), R_B = rotation(B12)

# 2. Solve for rotation: R_X
# S = log(R_A * R_B^-1)  # skew-symmetric
# θ = ||S||_F  # rotation angle
# R_X = exp(1/2θ * S)

# 3. Solve for translation: t_X
# t_A = translation(A12), t_B = translation(B12)
# (R_X - I) * t_X = t_A - R_X * t_B

# 4. Stack multiple measurements, solve least squares
```

### 3.2 AX=YC Problem

**Variant for Eye-to-Hand with Moving Object**:
```
AX = YC

Where:
A = robot motion
C = object motion in camera
X = hand-to-camera transform
Y = object-to-base transform
```

**Use Cases**:
- Eye-in-hand calibration
- Eye-to-hand calibration
- Eye-to-base (external camera)

---

## 4. Sensor Calibration

### 4.1 Camera Calibration

**Pinhole Camera Model**:
```python
# 2D image point to 3D ray
u = fx * X/Z + cx
v = fy * Y/Z + cy

# In matrix form:
# [u]   [fx  0  cx] [X]
# [v] = [ 0 fy  cy] [Y]
# [1]   [ 0  0   1] [Z]
#                [1]

# Or: p_2d = K * [R|t] * P_3d
```

**Distortion Models**:

| Type | Description | Parameters |
|------|-------------|------------|
| **Radial** | Barrel/pincushion | k1, k2, k3 |
| **Tangential** | Lens tilt | p1, p2 |
| **Thin-prism** | Manufacturing | s1, s2 |

**Brown-Conrady Model**:
```python
# Radial distortion
x_dist = x * (1 + k1*r² + k2*r⁴ + k3*r⁶)
y_dist = y * (1 + k1*r² + k2*r⁴ + k3*r⁶)

# Tangential distortion
x_dist += 2*p1*x*y + p2*(r² + 2*x²)
y_dist += p1*(r² + 2*y²) + 2*p2*x*y

# r² = x² + y² (distance from optical center)
```

**Calibration Targets**:

| Target | Pros | Cons |
|--------|------|------|
| **Checkerboard** | Easy, accurate | Requires planar surface |
| **Charuco** | Partial visibility OK | Needs detector |
| **AprilTag** | Robust, high accuracy | Limited patterns |
| **Circular grid** | Subpixel accuracy | Sensitive to blur |
| **Random dots** | Any surface | Complex detector |

**OpenCV Calibration**:
```python
import cv2

# Prepare calibration object points
objp = np.zeros((9*6, 3), np.float32)
objp[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2)

# Collect observations
objpoints = []  # 3D points
imgpoints = []  # 2D points

for img in calibration_images:
    ret, corners = cv2.findChessboardCorners(img, (9, 6))
    if ret:
        objpoints.append(objp)
        imgpoints.append(cv2.cornerSubPix(img, corners, (11, 11), (-1, -1),
                                          criteria=(cv2.TERM_CRITERIA_EPS, 30, 0.001)))

# Calibrate
ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)

# Save results
np.savez('calibration.npz', mtx=mtx, dist=dist, rvecs=rvecs, tvecs=tvecs)
```

**Stereo Calibration**:
```python
# Calibrate each camera individually first
# Then calibrate stereo pair

ret, mtx1, dist1, mtx2, dist2, R, T, E, F = cv2.stereoCalibrate(
    objpoints, imgpoints1, imgpoints2,
    mtx1, dist1, mtx2, dist2, img_size
)

# R, T = relative rotation and translation
# E = essential matrix
# F = fundamental matrix
```

### 4.2 LiDAR Calibration

**Intrinsic Calibration**:
| Parameter | Description | Typical Range |
|-----------|-------------|---------------|
| **Range offset** | Time-of-flight bias | -5 to +5 cm |
| **Channel offset** | Per-channel timing | -1 to +1 cm |
| **Azimuth offset** | Angular encoder accuracy | -0.1 to +0.1 deg |

**Extrinsic Calibration**:
```python
# LiDAR to robot base transform
T_lidar_base = T_base_lidar ^ -1

# Usually specified by manufacturer
# Can be refined with calibration
```

### 4.3 IMU Calibration

**IMU Error Sources**:

| Error Type | Description | Stability |
|------------|-------------|-----------|
| **Bias** | Offset when at rest | Drift over time |
| **Scale factor** | Gain error | Stable |
| **Misalignment** | Axes not orthogonal | Stable |
| **Noise** | Random measurement noise | Random |
| **g-sensitivity** | Bias depends on g | Varies |

**Static Calibration Model**:
```python
# Accelerometer
a_measured = (I + S_a) * R_a * a_true + b_a + n_a

# Gyroscope
ω_measured = (I + S_g) * R_g * ω_true + b_g + n_g

# Where:
# S = scale factor matrix (3x3)
# R = misalignment matrix (3x3, near-identity)
# b = bias (3x1)
# n = noise (3x1)
```

**Calibration Procedure**:
```python
# 1. Static measurements at multiple orientations
# 2. Gravity should be 9.81 m/s² at all poses
# 3. Solve for scale, misalignment, bias

# Gyroscope calibration:
# At rest: |ω_measured| = |b_g| (noise)
# Rotate to known orientations, solve for S_g, R_g, b_g
```

**Temperature Calibration**:
```python
# Bias varies with temperature
b(T) = b_ref + α * (T - T_ref)

# α = temperature coefficient
# For MEMS: typical 0.1-1 deg/s per degree C
```

### 4.4 Camera-LiDAR Calibration

**Extrinsic Calibration Methods**:

| Method | Description | Accuracy |
|--------|-------------|----------|
| **Manual** | User clicks correspondences | 1-5 cm |
| **Automatic** | Feature matching | 1-3 cm |
| **Calibration target** | Known geometry observed by both | < 1 cm |

**Automatic Calibration Pipeline**:
```python
# 1. Detect edges/planes in LiDAR
# 2. Detect same features in camera image
# 3. Establish correspondences
# 4. Optimize transform

# Using AprilTag + LiDAR:
# 1. Detect tag in image -> 3D tag pose
# 2. Extract tag corners in LiDAR point cloud
# 3. Solve PnP with known tag geometry
# 4. Optimize T_cam_lidar
```

**Kalibr Tool**:
- **GitHub**: https://github.com/ethz-asl/kalibr
- **Description**: ROS package for camera-IMU and stereo calibration
- **Features**: Rolling shutter, distortion, temporal calibration

**LiDAR-Camera Calibration API**:
```bash
# Using Autoware calibration
rosrun points_image_calibration points2image

# Using livox_camera_calib
rosrun livox_camera_calib calib
```

---

## 5. System Identification

System identification determines model parameters from measured data.

### 5.1 Linear System ID

**Linear Dynamic Model**:
```python
# Discrete-time state space
x[k+1] = A * x[k] + B * u[k]
y[k] = C * x[k] + D * u[k]

# Or ARX model (AutoRegressive with eXogenous input)
y[k] = a1*y[k-1] + ... + an*y[k-n] + b1*u[k-1] + ... + bm*u[k-m] + e[k]
```

**Identification Methods**:

| Method | Description | Pros/Cons |
|--------|-------------|-----------|
| **Least Squares** | Minimize prediction error | Simple / biased with noise |
| **Prediction Error** | Minimize one-step-ahead error | Consistent / complex |
| **Subspace** | N4SID, MOESP | Non-iterative / many data |
| **ARX** | Closed-form solution | Fast / limited order |

**Least Squares for ARX**:
```python
# y[k] = φ[k]^T * θ + e[k]
# φ = [y[k-1], ..., y[k-n], u[k-1], ..., u[k-m]]

# Stack all data:
# Y = Φ * θ + E

# Solve: θ = (Φ^T Φ)^-1 * Φ^T Y
```

### 5.2 Nonlinear System ID

**Nonlinear Model Structures**:

| Structure | Description | Example |
|-----------|-------------|---------|
| **NARMAX** | Nonlinear ARMAX | Polynomial terms |
| **Hammerstein** | Static + dynamic | Static nonlinearity + LTI |
| **Wiener** | Dynamic + static | LTI + static nonlinearity |
| **Neural network** | Black box | MLP, RNN |

**NARMAX Model**:
```python
y[k] = Σ f_i(y[k-i], u[k-i]) + e[k]

# Polynomial NARMAX:
y[k] = a1*y[k-1] + a2*y[k-1]^2 + b1*u[k-1]
     + c1*y[k-1]*u[k-1] + ...
```

**Neural Network ID**:
```python
# Feedforward network for dynamics
class DynamicsNet(nn.Module):
    def __init__(self, nx, nu):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(nx + nu, 64),
            nn.ReLU(),
            nn.Linear(64, 64),
            nn.ReLU(),
            nn.Linear(64, nx)
        )
    
    def forward(self, x, u):
        concat = torch.cat([x, u], dim=-1)
        dx = self.net(concat)
        return x + dx  # discrete: x[k+1] = x[k] + dx
```

### 5.3 Friction Models

**Static Friction Models**:

| Model | Equation | Parameters |
|-------|----------|------------|
| **Coulomb** | F = Fc * sign(v) | Fc |
| **Viscous** | F = Fv * v | Fv |
| **Stiction** | F = Fs * sign(v) for small v | Fs, vs |
| **Klingauf** | Combined | Fc, Fv, Fs, vs |

**Stribeck Model**:
```python
# Stribeck friction
if abs(v) < vs:
    F = Fs * v / vs  # near-zero velocity
else:
    F = (Fc + (Fs - Fc) * exp(-abs(v)/vs)) * sign(v) + Fv * v

# Parameters:
# Fs = static friction (stiction)
# Fc = Coulomb friction
# Fv = viscous coefficient
# vs = Stribeck velocity
```

**Dynamic Friction (LuGre)**:
```python
# LuGre model
z = internal_state  # bristle deflection

# Friction force:
g = Fc + (Fs - Fc) * exp(-(v/vs)²)
F = σ0 * z + σ1 * dz/dt + σ2 * v
dz/dt = v - |z|/g * v

# Parameters:
# σ0 = bristle stiffness
# σ1 = bristle damping
# σ2 = viscous coefficient
```

---

## 6. State Estimation

### 6.1 Kalman Filter

**Linear Kalman Filter Equations**:

**Predict Step**:
```python
# State prediction
x_pred = A * x_est
P_pred = A * P_est * A.T + Q

# Where:
# A = state transition matrix
# Q = process noise covariance
# P = estimate covariance
```

**Update Step**:
```python
# Innovation
y_innov = z - H * x_pred
S = H * P_pred * H.T + R

# Kalman gain
K = P_pred * H.T * S^-1

# State update
x_est = x_pred + K * y_innov
P_est = (I - K * H) * P_pred

# Where:
# H = measurement matrix
# R = measurement noise covariance
# z = measurement
```

**Kalman Filter Properties**:
| Property | Description |
|----------|-------------|
| **Optimal** | Minimizes MSE for linear/Gaussian |
| **Unbiased** | E[est - true] = 0 |
| **Consistent** | P_est = Cov(est - true) |
| **Recursive** | O(n²) per step |

### 6.2 Extended Kalman Filter

**EKF applies Kalman filter to nonlinear systems via linearization**.

**Algorithm**:
```python
# Predict step (with nonlinear f)
x_pred = f(x_est, u)
F = Jacobian of f w.r.t. x
P_pred = F * P_est * F.T + Q

# Update step (with nonlinear h)
y_innov = z - h(x_pred)
H = Jacobian of h w.r.t. x
S = H * P_pred * H.T + R
K = P_pred * H.T * S^-1
x_est = x_pred + K * y_innov
P_est = (I - K * H) * P_pred
```

**Jacobian Computation**:
```python
# Numerical Jacobian (central differences)
F[i,j] ≈ (f(x + ε_j) - f(x - ε_j)) / (2 * ε)

# Where ε_j = small perturbation in direction j
```

### 6.3 Unscented Kalman Filter

**UKF uses sigma points to capture mean/covariance better than linearization**.

**Sigma Point Selection**:
```python
# For state dimension n:
# 2n + 1 sigma points

# Mean and covariance:
x̄ = Σ w_i^m * χ_i
P = Σ w_i^c * (χ_i - x̄)(χ_i - x̄)^T

# Weights:
w_0^m = λ / (n + λ)    # mean weight for 0
w_0^c = λ / (n + λ) + (1 - α² + β)  # cov weight for 0
w_i^m = w_i^c = 1 / (2(n + λ))  # for i = 1..2n

# Where:
# α = spread (typically 1e-3 to 1)
# β = prior knowledge (2 for Gaussian)
# κ = secondary scaling (typically 0)
# λ = α²(n + κ) - n
```

**UKF Algorithm**:
```python
# 1. Generate sigma points
chi_0 = x_est
for i in range(n):
    chi_{i+1} = x_est + sqrt(n+λ) * P[i]
    chi_{n+i+1} = x_est - sqrt(n+λ) * P[i]

# 2. Propagate through nonlinear function
for i in range(2n+1):
    chi_pred_i = f(chi_i, u)

# 3. Compute predicted mean and covariance
x_pred = Σ w_i^m * chi_pred_i
P_pred = Σ w_i^c * (chi_pred_i - x_pred)(chi_pred_i - x_pred)^T + Q

# 4. Update like EKF
```

**UKF vs EKF**:

| Aspect | EKF | UKF |
|--------|-----|-----|
| **Jacobobians** | Required | Not needed |
| **Accuracy** | 1st order | 2nd+ order |
| **Computation** | Lower | ~3x higher |
| **Implementation** | Manual | Automatic |

### 6.4 Particle Filter

**Particle filter represents distribution with weighted samples**.

**Algorithm (Sequential Importance Sampling)**:
```python
# 1. Initialize particles
particles = sample_from_prior(N)
weights = [1/N] * N

# 2. For each timestep:
for t in range(T):
    # Predict: sample from motion model
    for i in range(N):
        particles[i] = sample_motion(particles[i], u[t])
    
    # Update: weight by measurement likelihood
    for i in range(N):
        weights[i] *= likelihood(z[t], particles[i])
    
    # Normalize weights
    weights = weights / sum(weights)
    
    # Resample if effective sample size too low
    N_eff = 1 / sum(weights²)
    if N_eff < N_threshold:
        particles, weights = resample(particles, weights)
```

**Resampling Methods**:

| Method | Description |
|--------|-------------|
| **Multinomial** | Random sampling according to weights |
| **Systematic** | Deterministic + noise |
| **Stratified** | Uniform within intervals |
| **Residual** | Round(ni) copies + remainder |

---

## 7. Sensor Fusion

### 7.1 Multi-Sensor Fusion

**Fusion Architectures**:

| Architecture | Description | Use Case |
|-------------|-------------|----------|
| **Centralized** | All to single node | Low latency |
| **Distributed** | Each sensor has local estimate | Scalable |
| **Hierarchical** | Multi-level fusion | Large systems |

**State Representation**:
```python
# State vector (example for robot with IMU + GPS + encoder)
state = {
    'position': [x, y, z],
    'velocity': [vx, vy, vz],
    'orientation': [roll, pitch, yaw],
    'bias_gyro': [bx, by, bz],
    'bias_accel': [ax, ay, az]
}

# With more sensors, state grows
```

### 7.2 Visual-Inertial Odometry

**VIO Pipeline**:
```
IMU → Preintegration → Factor Graph
                            ↓
Camera → Feature Tracking → Measurement Update
```

**IMU Preintegration**:
```python
# Preintegrate IMU measurements between keyframes
# Avoids reprocessing full history

# Propagation:
R_Δ = R_i * exp( (ω - b_gyro) * Δt )
v_Δ = v_i + (R_i * (a - b_accel) - g) * Δt
p_Δ = p_i + v_i*Δt + 0.5 * (R_i*(a - b_accel) - g) * Δt²

# Covariance propagation
P_Δ = F * P_Δ * F^T + G * Q * G^T
```

**Factor Graph Optimization**:
```python
# Variables: pose, velocity, bias
# Factors: IMU preintegration, visual landmarks, prior

# Cost function:
min Σ ||r_IMU||² + Σ ||r_visual||² + ||r_prior||²

# Solve with Gauss-Newton or iSAM2
```

**OpenVINS**:
- **GitHub**: https://github.com/rpng/open_vins
- **Features**: Multi-camera, extensible, EKF-based

**VINS-Mono**:
- **GitHub**: https://github.com/HKUST-VIP/VINS-Mono
- **Features**: Monocular + IMU, loop closure

### 7.3 LiDAR-Inertial Fusion

**LIO-SAM**:
- **GitHub**: https://github.com/TixiaoShan/LIO-SAM
- **Paper**: Shan et al. (2020)
- **Features**: Factor graph, IMU preintegration, loop closure

**FAST-LIO2**:
- **GitHub**: https://github.com/hku-mars/FAST_LIO
- **Paper**: Xu et al. (2021)
- **Features**: Efficient IK-F, directly processes points

**LiDAR Odometry Pipeline**:
```python
# 1. Extract features (edges, planes)
extract_features(point_cloud)

# 2. Find correspondences
# Edge points -> edge features in map
# Planar points -> planar features in map

# 3. Solve for transform
# Use point-to-line / point-to-plane ICP

# 4. Refine with IMU prediction
# Fuse IMU orientation for initial guess
```

---

## 8. Uncertainty Quantification

**Why Uncertainty Matters**:
| Application | Impact of Uncertainty |
|-------------|----------------------|
| **Safety** | Know when NOT to trust estimates |
| **Sensor fusion** | Weight by confidence |
| **Planning** | Confidence-aware decisions |
| **Communication** | Know what to share |

**Sources of Uncertainty**:

| Source | Type | Description |
|--------|------|-------------|
| **Measurement noise** | Aleatoric | Irreducible |
| **Model error** | Epistemic | Reducible with more data |
| **Calibration error** | Epistemic | Reducible with calibration |
| **Ambiguity** | Aleatoric | Information content |

**Covariance Propagation**:
```python
# If y = f(x), and x has covariance P_x
# Then P_y ≈ J * P_x * J^T

# Where J = Jacobian of f w.r.t. x

# For nonlinear: Use Monte Carlo or Unscented
```

**Monte Carlo Propagation**:
```python
# Sample N times from x distribution
samples = sample_multivariate_normal(x_est, P_x, N=1000)

# Propagate each through model
y_samples = [f(x_i) for x_i in samples]

# Compute statistics
y_mean = mean(y_samples)
y_cov = covariance(y_samples)
```

---

## 9. Key Libraries and Tools

### Calibration

| Library | Language | Description | GitHub |
|---------|----------|-------------|--------|
| **Kalibr** | C++/Python | Camera-IMU calibration | https://github.com/ethz-asl/kalibr |
| **EasyCalib** | Python | Multiple view calibration | https://github.com/ Investigating/EasyCalib |
| **livox_camera_calib** | C++ | LiDAR-camera calibration | https://github.com/Livox-SDK/livox_camera_calib |
| **autoware_calibration** | C++ | Full sensor calibration | https://github.com/autowarefoundation/autoware |
| **UR_calibration** | Python | UR robot calibration | https://github.com/UniversalRobots/Universal_Robots_Client_Library |

### State Estimation

| Library | Language | Description | GitHub |
|---------|----------|-------------|--------|
| **EKF** | Python/C++ | Basic EKF | Various implementations |
| **UKF** | Python/C++ | Basic UKF | Various implementations |
| **robot_localization** | C++/ROS | Multi-sensor EKF | https://github.com/cra-ros-pkg/robot_localization |
| **imap_filter** | C++/ROS | Inertial navigation | https://github.com/KumarRobotics/imap_filter |
| **msckf_vio** | C++ | Multi-State Constraint KF | https://github.com/daniilidis-group/msckf_vio |
| **ROVIO** | C++ | Robust Visual-Inertial | https://github.com/ethz-asl/rovio |
| **VINS-Mono** | C++ | Visual-Inertial | https://github.com/HKUST-VIP/VINS-Mono |
| **OpenVINS** | C++ | Visual-Inertial | https://github.com/rpng/open_vins |
| **LIO-SAM** | C++/ROS | LiDAR-Inertial | https://github.com/TixiaoShan/LIO-SAM |
| **FAST-LIO2** | C++/ROS | Fast LiDAR-IMU | https://github.com/hku-mars/FAST_LIO |

### System ID

| Library | Language | Description | GitHub |
|---------|----------|-------------|--------|
| **CASADI** | Python/C++ | Symbolic optimization | https://github.com/casadi/casadi |
| **Drake** | C++/Python | Dynamics + optimization | https://github.com/RobotLocomotion/drake |
| **PyDy** | Python | Multibody dynamics | https://github.com/pydy/pydy |
| **SymPy** | Python | Symbolic computation | https://github.com/sympy/sympy |

---

## 10. Key Papers and GitHub Repositories

### Calibration

| Paper | Citation | Topic |
|-------|----------|-------|
| Tsai-Lenz | Tsai & Lenz 1989 | Hand-eye calibration |
| Hand-Eye Survey | Shah 2013 | Comprehensive review |
| Camera Calibration | Zhang 2000 | Plumb bob model |
| ATAN | Heikkila 2000 | Radial+tangential |

### State Estimation

| Paper | Citation | Topic |
|-------|----------|-------|
| Kalman Filter | Kalman 1960 | Original |
| EKF | Sorenson 1970 | Extended KF |
| UKF | Julier & Uhlmann 1997 | Unscented KF |
| Particle Filter | Arulampalam 2002 | Tutorial |

### Visual-Inertial

| Paper | Citation | Topic |
|-------|----------|-------|
| MSCKF | Mourikis et al. 2007 | Multi-State KF |
| VINS-Mono | Qin et al. 2018 | Monocular VI |
| OKVIS | Leutenegger et al. 2015 | Keyframe VI |
| ROVIO | Bloesch et al. 2015 | Filter-based VI |

### Key Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/ethz-asl/kalibr | Camera-IMU calibration |
| https://github.com/cra-ros-pkg/robot_localization | EKF fusion |
| https://github.com/HKUST-VIP/VINS-Mono | VIO |
| https://github.com/rpng/open_vins | VIO research platform |
| https://github.com/TixiaoShan/LIO-SAM | LiDAR-IMU SLAM |
| https://github.com/hku-mars/FAST_LIO | Fast LiDAR-IMU |
| https://github.com/RobotLocomotion/drake | Dynamics & control |

---

## Quick Reference Tables

### Calibration Accuracy

| Calibration Type | Typical Accuracy | Method |
|-----------------|-----------------|--------|
| **Joint zero** | 0.01-0.1 deg | Home switch |
| **DH parameters** | 0.1-1 mm, 0.1 deg | External measurement |
| **Camera intrinsics** | 0.1-0.5 pixel | Checkerboard |
| **Stereo baseline** | 0.1-1 mm | Checkerboard |
| **Hand-eye** | 0.5-2 mm | AX=XB |
| **Camera-LiDAR** | 1-5 cm | Target observation |

### Filter Comparison

| Filter | Linear? | Gaussian? | Complexity |
|--------|---------|-----------|------------|
| **KF** | Yes | Yes | O(n²) |
| **EKF** | No (linearized) | Yes | O(n²) + Jacobian |
| **UKF** | No (sigma pts) | Yes | O(n²) |
| **PF** | No | Any | O(N) |

### Common Noise Parameters

| Sensor | Process Noise Q | Measurement Noise R |
|--------|-----------------|---------------------|
| **Position (GPS)** | N/A | 1-5 m |
| **Velocity (encoder)** | 0.01-0.1 m/s | 0.01 m/s |
| **Orientation (IMU gyro)** | 0.01-0.1 deg/s | 0.01 deg/s |
| **Depth (LiDAR)** | N/A | 0.01-0.05 m |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: planning.md, control_theory.md, aerial_robotics.md*
