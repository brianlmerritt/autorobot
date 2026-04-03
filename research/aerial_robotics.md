# Aerial & Drone Robotics — Comprehensive Research

A detailed technical reference covering UAV systems, flight dynamics, flight stacks (PX4, ArduPilot), perception, navigation, planning, and applications.

---

## Table of Contents

1. [Introduction to Aerial Robotics](#1-introduction-to-aerial-robotics)
   - [1.1 UAV Classification](#11-uav-classification)
   - [1.2 Key Terminology](#12-key-terminology)
2. [Flight Dynamics & Modeling](#2-flight-dynamics--modeling)
   - [2.1 Multirotor Dynamics](#21-multirotor-dynamics)
   - [2.2 Fixed-Wing Aerodynamics](#22-fixed-wing-aerodynamics)
   - [2.3 Coordinate Frames](#23-coordinate-frames)
3. [Flight Control Systems](#3-flight-control-systems)
   - [3.1 Flight Controller Hardware](#31-flight-controller-hardware)
   - [3.2 PX4 Flight Stack](#32-px4-flight-stack)
   - [3.3 ArduPilot Flight Stack](#33-ardupilot-flight-stack)
   - [3.4 Flight Modes](#34-flight-modes)
4. [State Estimation](#4-state-estimation)
   - [4.1 Sensor Suite](#41-sensor-suite)
   - [4.2 Extended Kalman Filter](#42-extended-kalman-filter)
   - [4.3 GPS-Denied Navigation](#43-gps-denied-navigation)
5. [Perception & Computer Vision](#5-perception--computer-vision)
   - [5.1 Visual Odometry](#51-visual-odometry)
   - [5.2 SLAM for UAVs](#52-slam-for-uavs)
   - [5.3 Obstacle Detection](#53-obstacle-detection)
6. [Path Planning & Navigation](#6-path-planning--navigation)
   - [6.1 Trajectory Generation](#61-trajectory-generation)
   - [6.2 Obstacle Avoidance](#62-obstacle-avoidance)
   - [6.3 Mission Planning](#63-mission-planning)
7. [Multi-Robot Systems](#7-multi-robot-systems)
   - [7.1 Swarm Robotics](#71-swarm-robotics)
   - [7.2 Formation Control](#72-formation-control)
   - [7.3 Communication Protocols](#73-communication-protocols)
8. [Key Platforms & Hardware](#8-key-platforms--hardware)
   - [8.1 Multirotor Platforms](#81-multirotor-platforms)
   - [8.2 Fixed-Wing UAVs](#82-fixed-wing-uavs)
   - [8.3 VTOL Aircraft](#83-vtol-aircraft)
9. [Simulation Tools](#9-simulation-tools)
10. [Applications](#10-applications)
    - [10.1 Commercial Applications](#101-commercial-applications)
    - [10.2 Research Applications](#102-research-applications)
11. [Key Papers & GitHub Repositories](#11-key-papers--github-repositories)

---

## 1. Introduction to Aerial Robotics

### 1.1 UAV Classification

| Category | Description | Examples | Max Altitude | Range |
|----------|-------------|----------|--------------|-------|
| **Class 1 (>150kg)** | Large military/commercial | Predator, Global Hawk | 25km+ | 1000+ km |
| **Class 2 (15-150kg)** | Medium industrial | ScanEagle, Hermes | 5-10km | 100-500km |
| **Class 3 (<25kg)** | Small tactical/SVUAV | Raven, Black Hornet | 3-5km | 5-50km |
| **Micro (<250g)** | MAV, nano-UAV | Crazyflie, Perimeter | 100m | 1-2km |
| **Handheld** | Soldier-portable | DJI Mavic, Autel | 500m | 5-10km |

**By Airframe Type**:

| Type | Description | VTOL | Advantages | Disadvantages |
|------|-------------|------|------------|---------------|
| **Multirotor** | 4+ rotors | Yes | Simple, agile, hover | Short endurance |
| **Fixed-Wing** | Airplane | No | Efficient, long range | Need runway |
| **VTOL** | Hybrid | Yes | Vertical takeoff + efficient cruise | Complex |
| **Helicopter** | Single rotor | Yes | Variable pitch | Mechanical complexity |
| **Tiltrotor** | Rotors tilt | Yes | VTOL + speed | Complex |
| **Flapping Wing** | Ornithopter | Yes | Efficient, agile | Low payload |

### 1.2 Key Terminology

| Term | Definition |
|------|------------|
| **UAV** | Unmanned Aerial Vehicle |
| ** UAS** | Unmanned Aerial System (UAV + ground control + comms) |
| **MAV** | Micro Air Vehicle (< 15cm) |
| **UAV** | Unmanned Aerial Vehicle |
| **VTOL** | Vertical Takeoff and Landing |
| **Loiter** | Circle in air waiting |
| **Waypoint** | GPS coordinate for navigation |
| **Geofence** | Virtual boundary |
| **RTL** | Return to Launch |
| **POI** | Point of Interest |

---

## 2. Flight Dynamics & Modeling

### 2.1 Multirotor Dynamics

**Rotor Configuration**:

| Configuration | Props | Motors | Description |
|---------------|-------|--------|-------------|
| **Quadrotor X** | 4 | 4 | Standard "X" configuration |
| **Quadrotor +** | 4 | 4 | Plus configuration (front indicators) |
| **Hexarotor** | 6 | 6 | Higher payload, redundancy |
| **Octarotor** | 8 | 8 | Heavy lift |
| **Y6** | 6 | 3 | Coaxial props, Y frame |
| **Hexadrone** | 8 | 8 | Variable pitch |

**Force & Torque Equations**:

For a quadrotor in X configuration:
```
Total Thrust: F_t = Σᵢ Tᵢ = C_T · ρ · ωᵢ² · r⁴
Where: C_T = thrust coefficient, ρ = air density, ω = angular velocity, r = prop radius

Torques:
τ_x (Roll) = d · (T₂ + T₃ - T₁ - T₄) · sin(45°)  [or appropriate geometry]
τ_y (Pitch) = d · (T₁ + T₂ - T₃ - T₄) · sin(45°)
τ_z (Yaw) = Σᵢ (-1)ᵢ · Qᵢ · cos(45°)

Motor mixing example (quadrotor X):
[ω₁]   [ 1  1  1  1] [F]
[ω₂] = [ 1 -1 -1  1] [τ_x]
[ω₃]   [ 1  1 -1 -1] [τ_y]
[ω₄]   [ 1 -1  1 -1] [τ_z]
```

**Dynamics Model**:
```
ẋ = v
m v̇ = R · F_T · e₃ - mg · e₃ - D · v

İ = ω × İ
J ω̇ = τ - ω × J ω

Where:
- R = rotation matrix (body → world)
- m = mass
- g = gravity (9.81 m/s²)
- D = drag coefficient
- J = inertia matrix
- τ = control torques
```

### 2.2 Fixed-Wing Aerodynamics

**Lift Equation**:
```
L = ½ · ρ · v² · S · C_L
Where:
- L = lift force
- ρ = air density
- v = airspeed
- S = wing area
- C_L = lift coefficient (function of AoA)
```

**Drag Equation**:
```
D = ½ · ρ · v² · S · C_D
C_D = C_D₀ + C_Dα · α + C_Dδ · δ
```

**Cruise Performance**:
| Parameter | Equation |
|-----------|----------|
| Thrust Required | T_R = D = ½ρv²SC_D |
| Power Required | P_R = T_R · v |
| Endurance | E = (η_g · q₀ · b)/(c · W) · ln(W₁/W₂) |
| Range | R = (η_g/c) · (L/D) · ln(W₁/W₂) |

### 2.3 Coordinate Frames

| Frame | Symbol | Origin | Description |
|-------|--------|--------|-------------|
| **Earth-Centered Earth-Fixed** | ECEF | Earth's center | Global coordinates |
| **North-East-Down** | NED | Local tangent plane | Local navigation |
| **ENU** | ENU | Local | East-North-Up (common in robotics) |
| **Body Frame** | B | CG of vehicle | Vehicle-centric |
| **Wind Frame** | W | Vehicle CG | Aligned with velocity |
| **Camera Frame** | C | Camera origin | Image coordinates |

**Rotation Representations**:
- Euler Angles (roll, pitch, yaw) - singularities at ±90°
- Quaternion (q = [q_w, q_x, q_y, q_z]) - singularity-free
- Direction Cosine Matrix (DCM) - 9 parameters, orthonormal
- Axis-Angle (rotation vector) - compact representation

---

## 3. Flight Control Systems

### 3.1 Flight Controller Hardware

**Popular Flight Controllers**:

| Controller | Processor | Sensors | Use Case |
|------------|-----------|---------|----------|
| **Pixhawk 1** | STM32F427 | IMU, baro, mag | General research |
| **Pixhawk 2 (Cube)** | STM32F765 | Triple IMU, redundant | Professional |
| **Pixhawk 4** | STM32F765 | IMU, baro, mag, GPS | M600, industrial |
| **Pixhawk 5** | STM32H7 | High performance | Advanced research |
| **CUAV V5+** | STM32F7 | IMU, baro, mag | Industrial |
| **Holybro Kakute** | STM32F7 | IMU, OSD | Racing, FPV |
| **Betaflight F4** | STM32F4 | Basic IMU | Racing |
| **Crazyflie** | STM32F4 | IMU | Nano research |

**Essential Sensors**:

| Sensor | Function | Accuracy | Update Rate |
|--------|----------|----------|-------------|
| **IMU (Accel + Gyro)** | Attitude estimation | ±2mg, ±0.2°/s | 1-8 kHz |
| **Barometer** | Altitude | ±0.5m | 50-200 Hz |
| **Magnetometer** | Heading | ±1° | 50-100 Hz |
| **GPS/GNSS** | Position (world) | ±0.5-2m | 5-20 Hz |
| **GPS + RTK** | Position (precise) | ±2cm | 5-20 Hz |
| **Optical Flow** | Velocity (local) | ±0.1m/s | 30-100 Hz |
| **LiDAR** | Altitude/obstacle | ±0.5m-±3cm | 10-40 Hz |
| **Vision** | Position (local) | ±1-10cm | 10-60 Hz |

### 3.2 PX4 Flight Stack

**Overview**:
- **Website**: https://px4.io
- **GitHub**: https://github.com/PX4/PX4-Autopilot
- **License**: BSD-3
- **Language**: C++

**Architecture**:

```
┌─────────────────────────────────────────────────────┐
│                  Commander (state machine)           │
├─────────────────────────────────────────────────────┤
│  Navigator    │  EKF2 / LPE  │  uORB (publish/subscribe) │
├─────────────────────────────────────────────────────┤
│  Attitude Control │ Position Control │ Rate Control  │
├─────────────────────────────────────────────────────┤
│          Mixer      │    Actuator Output      │
├─────────────────────────────────────────────────────┤
│             Hardware (PWM, UART, CAN, I2C)          │
└─────────────────────────────────────────────────────┘
```

**Flight Modes**:

| Mode | Description | Requirements |
|------|-------------|--------------|
| **Manual** | Pilot direct control | RC link |
| **Stabilized** | Level horizon, pilot controls tilt | RC |
| **Altitude** | Maintains altitude, pilot controls XY | Barometer |
| **Position** | Maintains position, pilot controls velocity | GPS |
| **Offboard** | External computer control | MAVLink |
| **Mission** | Waypoint-based autonomous | GPS |
| **Hold** | Loiter at current position | GPS |
| **Return** | RTL or land | GPS |

**MAVLink Communication**:
```bash
# Connect to QGroundControl
mavlink start -d /dev/ttyACM0 -b 921600

# MAVLink messages
# HEARTBEAT - system status
# ATTITUDE - roll, pitch, yaw
# GLOBAL_POSITION_INT - lat, lon, alt, vx, vy, vz
# COMMAND_LONG - send commands
# SET_POSITION_TARGET_LOCAL_NED - setpoint for offboard
```

**ROS 2 Integration**:
```bash
# Install ROS 2 MAVLink
sudo apt install ros-humble-mavlink ros-humble-mavros

# Launch offboard control
ros2 launch px4_ros_com offboard_control.launch.py
```

### 3.3 ArduPilot Flight Stack

**Overview**:
- **Website**: https://ardupilot.org
- **GitHub**: https://github.com/ArduPilot/ardupilot
- **License**: GPLv3
- **Languages**: C++, Python (SITL)

**Supported Platforms**:

| Vehicle | Parameters | Description |
|---------|------------|-------------|
| **ArduCopter** | -copter | Multirotor |
| **ArduPlane** | -plane | Fixed-wing |
| **ArduRover** | -rover | Ground vehicles |
| **ArduSub** | -sub | Underwater ROV |
| **AntennaTracker** | -antenna | Moving antenna |

**Flight Modes (Copter)**:

| Mode | Description |
|------|-------------|
| **Stabilize** | Manual with self-level |
| **Acro** | Manual rate control |
| **AltHold** | Holds altitude |
| **Loiter** | Holds position (GPS) |
| **RTL** | Return to launch |
| **Auto** | Mission waypoints |
| **Guided** | External navigation |
| **Guided_NoGPS** | Vision-based position hold |

**SITL (Software in the Loop)**:
```bash
# Install
git clone https://github.com/ArduPilot/ardupilot
cd ardupilot
./Tools/environment_install/install-prereqs-ubuntu.sh
./waf configure --board=sitl
./waf build

# Run Copter SITL
cd ArduCopter
../build/sitl/bin/arducopter --model=quad --speedup=1

# Connect with MAVProxy
mavproxy.py --master=127.0.0.1:14550
```

### 3.4 Flight Modes

**Attitude Control (Inner Loop)**:
```
Rate Control (Fastest - 100-400 Hz):
  - Input: desired angular rates (p, q, r)
  - Output: motor PWM commands
  - Algorithm: PID or cascaded PI

Attitude Control (Medium - 50-200 Hz):
  - Input: desired Euler angles (φ, θ, ψ)
  - Output: desired angular rates
  - Algorithm: P controller + rate limiter
```

**Position Control (Outer Loop)**:
```
Velocity Control (20-100 Hz):
  - Input: desired velocity (vx, vy, vz)
  - Output: desired attitude, thrust
  - Algorithm: P or PID controller

Position Control (5-50 Hz):
  - Input: desired position (x, y, z)
  - Output: desired velocity
  - Algorithm: P or PID controller
```

---

## 4. State Estimation

### 4.1 Sensor Suite

**IMU (Inertial Measurement Unit)**:
| Component | Error Source | Mitigation |
|-----------|--------------|------------|
| **Accelerometer** | Bias, scale factor, noise | Temperature calibration, filtering |
| **Gyroscope** | Bias drift, g-sensitivity | Sensor fusion |
| **Magnetometer** | Soft/hard iron distortion | Calibration, tilt compensation |

**GNSS Systems**:

| System | Constellation | Accuracy | Availability |
|--------|---------------|----------|--------------|
| **GPS** | USA | 2-5m | Global |
| **GLONASS** | Russia | 2-5m | Global |
| **Galileo** | EU | 1-3m | Global |
| **BeiDou** | China | 1-3m | Global |
| **GPS + RTK** | Any | 2cm | Local base station |
| **GPS + PPP** | Any | 4cm | No base needed |

### 4.2 Extended Kalman Filter

**State Vector (15-state EKF)**:
```
x = [position, velocity, quaternion, gyro_bias, accel_bias, wind]
   = [p_n, p_e, p_d, v_n, v_e, v_d, q_w, q_x, q_y, q_z, b_gx, b_gy, b_gz, b_ax, b_ay, b_az, v_wx, v_wy]
```

**Process Model**:
```
ẋ = f(x, u) = [v, g(R(q)·a - b_a - g) - w, ½Ω(ω - b_g)·q, b_g·dt, b_a·dt, 0]
```

**Update Sources**:
| Sensor | Measurement | Update Rate |
|--------|-------------|-------------|
| **GPS** | Position, velocity | 5-20 Hz |
| **Baro** | Altitude | 50-200 Hz |
| **Magnetometer** | Heading | 50-100 Hz |
| **Optical Flow** | Velocity | 30-100 Hz |
| **Vision** | Position | 10-60 Hz |
| **Range Finder** | Altitude | 10-40 Hz |

**PX4 EKF2 Parameters**:
```bash
# EKF2 configuration
EKF2_AID_MASK = GPS + VISION (bitmask)
EKF2_HGT_MODE = BARO (or GPS, VISION)
EKF2_GPS_POS_X/Y/Z = lever arm to IMU
EKF2_MAG_DEC = local magnetic declination
```

### 4.3 GPS-Denied Navigation

**Approaches**:

| Method | Sensors | Accuracy | Limitations |
|--------|---------|----------|-------------|
| **Visual Odometry** | Cameras | ±1-5% drift | Illumination, texture |
| **LiDAR Odometry** | LiDAR | ±0.5-2% drift | Range, moving objects |
| **IMU Integration** | IMU only | Drift accumulates | Unbounded error |
| **UWB Ranging** | UWB beacons | ±10-30cm | Infrastructure |
| **WiFi RTT** | WiFi | ±1-3m | Infrastructure |
| **Magnetic Map** | Magnetometer | ±1-2m | Magnetic anomalies |
| **Optic Flow + Range** | Flow + sonar | ±0.5m | Near surfaces |

**Tag-Based Localization**:
```bash
# AprilTag detection
ros2 run apriltag_ros tag_detection

# Tags used: 16h5 (large), 25h9 (medium), 36h11 (small)
# Pose estimate from tag
# Use as position measurement in EKF
```

**VIO (Visual-Inertial Odometry)**:

| System | Description | ROS Package |
|--------|-------------|-------------|
| **VINS-Mono** | Monocular + IMU | https://github.com/HKUST-VIP/VINS-Mono |
| **OKVIS** | Multi-camera + IMU | https://github.com/ethz-asl/okvis |
| **ROVIO** | Filter-based | https://github.com/ethz-asl/rovio |
| **MSCKF** | Multi-State KF | https://github.com/daniilidis-group/msckf_vio |
| **OpenVINS** | Filter-based, extensible | https://github.com/rpng/open_vins |

---

## 5. Perception & Computer Vision

### 5.1 Visual Odometry

**Monocular VO Pipeline**:
```
Image → Feature Detection (ORB, FAST, Shi-Tomasi)
      → Feature Matching (BF, FLANN)
      → Motion Estimation (5-point, 8-point RANSAC)
      → Triangulation (if stereo)
      → Bundle Adjustment
      → Pose Output
```

**Stereo VO**:
```
Left Image ─┬─ Feature Detection → Matching
Right Image ┘                            ↓
                               Disparity → Depth
                                        ↓
                              Motion Estimation (scale known)
                                        ↓
                                    Pose Output
```

**VO vs SLAM**:
| Aspect | Visual Odometry | SLAM |
|--------|-----------------|------|
| Loop closure | No | Yes |
| Map building | Optional | Required |
| Drift | Accumulated | Corrected |
| Complexity | Lower | Higher |

### 5.2 SLAM for UAVs

**3D Mapping Quadtrees**:
| Library | Description | GitHub |
|---------|-------------|--------|
| **OctoMap** | 3D occupancy grid | https://github.com/OctoMap/octomap |
| **VoxHash** | Octree-based | - |
| **PGM** | Probabilistic volumetric | - |

**UAV-Specific SLAM**:

| System | Sensors | Features |
|--------|---------|----------|
| **LIO-SAM** | LiDAR + IMU | iSAM2 optimization |
| **LIO-Mapping** | LiDAR + IMU | Incremental |
| **Fast-LIO2** | LiDAR + IMU | Fast, efficient |
| **R3LIVE** | LiDAR + IMU + Camera | RGB integration |
| **VINS-Fusion** | Camera + IMU | Multi-sensor |

### 5.3 Obstacle Detection

**Depth Sensors**:

| Sensor | Range | Accuracy | FPS | Limitations |
|--------|-------|----------|-----|-------------|
| **RealSense D435** | 0.3-10m | ±2mm | 90 | Sunlight |
| **RealSense L515** | 0.25-9m | ±1cm | 30 | Indoors |
| **Azure Kinect** | 0.5-3.5m | ±1cm | 30 | Indoors |
| **ZED 2** | 0.5-20m | ±1cm | 100 | Sunlight |
| **Ouster OS1** | 0.5-100m | ±3cm | 10-20 | Expensive |
| **Livox Avia** | 0.1-240m | ±2cm | 10-30 | Non-repeating |

**Perception Pipeline**:
```bash
# PointCloud to obstacles
ros2 run pointcloud_to_laserscan cloud_to_scan

# Obstacle detection
ros2 run obstacle_detection obstacle_node

# Semantic segmentation for obstacles
ros2 run semantic_segmentation yolo_node
```

**Obstacle Avoidance Algorithms**:

| Algorithm | Description | ROS Package |
|-----------|-------------|-------------|
| **EWOK** | Quadratic programming | https://github.com/ethz-asl/ewok |
| **Cavoid** | Convex safe corridor | Custom |
| **Fast Planner** | Dynamic re-planning | https://github.com/HKUST-VIP/fast-planner |
| **RRT* + Replanning** | Global + local | OMPL |

---

## 6. Path Planning & Navigation

### 6.1 Trajectory Generation

**Minimum Snap Trajectories**:
```python
# Compute smooth polynomial trajectory
# Order: position (3), velocity (2), acceleration (1), jerk (0)
# Solve QP with constraints at waypoints
# Minimize jerk: J = ∫|p⁽⁴⁾(t)|² dt

def minimum_snap(traj_points, dt):
    # 8 constraints per segment:
    # pos @ start, vel @ start, acc @ start
    # pos @ end, vel @ end, acc @ end
    # (plus snap continuity @ intermediate)
    # Solve using QP (quadratic programming)
    return jerk_minimized_trajectory
```

**UAV Trajectory Formats**:

| Format | Description | ROS Type |
|--------|-------------|----------|
| **Polynomial** | Coeffs of tⁿ | `trajectory_msgs/MultiDOFJointTrajectory` |
| **Waypoints** | Sequence of SE(3) poses | `geographic_msgs/Route` |
| **Grid** | 3D grid of free/occupied | `nav_msgs/OccupancyGrid3D` |
| **Sparse** | Voronoi graph | Custom |

### 6.2 Obstacle Avoidance

**2D vs 3D Planning**:

| Approach | Dimension | Algorithms |
|----------|-----------|------------|
| **2D Projection** | Height map | D*, RRT, potential fields |
| **2.5D** | Top-down + obstacles | RRT*, A* |
| **Full 3D** | Volumetric | RRT* 3D, BIT*, FMT* |

**Local vs Global Planning**:

| Planner | Horizon | Speed | Optimality |
|---------|---------|-------|------------|
| **DWA** | Local (2-5m) | Fast | Suboptimal |
| **TEB** | Local | Medium | Suboptimal |
| **RRT*** | Global | Slow | Asymptotically optimal |
| **BIT*** | Global | Medium | Heuristic-guided |
| **Informed RRT*** | Global | Medium | Same as RRT* |

### 6.3 Mission Planning

**Waypoint Mission**:
```bash
# QGroundControl waypoint format (MAVLink)
0 MAV_CMD_NAV_TAKEOFF
1 MAV_CMD_NAV_WAYPOINT (lat, lon, alt)
2 MAV_CMD_NAV_LAND
```

**Geofencing**:
```bash
# Simple geofence (circle)
geo_fence add circle 47.3977 8.5426 500  # center_lat, center_lon, radius_m

# Polygon geofence
geo_fence add polygon 47.3977,8.5426 47.3980,8.5430 47.3980,8.5426
```

---

## 7. Multi-Robot Systems

### 7.1 Swarm Robotics

**Swarm Principles**:
- **Scalability**: Performance maintained with increasing numbers
- **Robustness**: Fault tolerance through redundancy
- **Flexibility**: Adapt to different tasks
- **Emergence**: Complex behavior from simple rules

**Swarm Algorithms**:

| Algorithm | Inspiration | Key Feature |
|-----------|-------------|-------------|
| **Boids** | Flocking birds | Separation, alignment, cohesion |
| **Particle Swarm** | Particle physics | Velocity-based optimization |
| **Ant Colony** | Ant pheromones | Path optimization |
| **Bee Colony** | Honeybee foraging | Global search |
| **Stochastic Diffusion** | Brownian motion | Decentralized |

### 7.2 Formation Control

**Control Architectures**:

| Architecture | Description | Pros/Cons |
|-------------|-------------|-----------|
| **Leader-Follower** | One leads, others follow | Simple / Centralized |
| **Virtual Structure** | Formation as rigid body | Easy coordination / Inflexible |
| **Behavior-Based** | Multiple behaviors | Flexible / Hard to predict |
| **Graph-Based** | Formation as graph | Distributed / Complex |

**Formation Control Laws**:
```python
# Leader-follower
u_follower = k1*(pos_leader - pos_follower) + k2*(vel_leader - vel_follower)

# Graph-based (Laplacian)
u_i = Σ a_ij * (x_j - x_i - d_ij)
# where a_ij is adjacency, d_ij is desired offset
```

### 7.3 Communication Protocols

| Protocol | Range | Bandwidth | Latency | Use Case |
|----------|-------|-----------|---------|----------|
| **MAVLink** | Point-to-point | Low | Low | Control |
| **UDP Broadcast** | Local network | Medium | Low | Multi-UAV |
| **5G/LTE** | Wide area | High | Medium | Beyond LOS |
| **LoRa** | 5-20km | Very low | High | Long range |
| **WiFi Mesh** | 1-2km | Medium | Low | Local swarm |
| **UWB** | 0.1-1km | Low | Low | Ranging |

**MAVLink Router**:
```bash
# Multi-vehicle setup
mavlink routerd -e 0.0.0.0:14550 -t 127.0.0.1:14551
# Route between UDP ports
```

---

## 8. Key Platforms & Hardware

### 8.1 Multirotor Platforms

| Platform | Weight | Payload | Flight Time | Use Case |
|----------|--------|---------|-------------|----------|
| **DJI Mavic 3** | 895g | 950g | 46 min | Professional |
| **DJI Inspire 3** | 3.99kg | 4kg | 25 min | Cinema |
| **DJI Matrice 300 RTK** | 6.3kg | 2.7kg | 55 min | Industrial |
| **Holybro QAV250** | 250g | 200g | 10-15 min | Racing/FPV |
| **CUAV X7** | 1.2kg | 2kg | 25 min | Industrial |
| **Sky-Drones AIRLink** | 1.5kg | 1kg | 30 min | Research |

### 8.2 Fixed-Wing UAVs

| Platform | Wing Span | Weight | Payload | Range | Use Case |
|----------|-----------|--------|---------|-------|----------|
| **SenseFly eBee X** | 1.16m | 1.1kg | 500g | 90 min | Surveying |
| **Parrot Disco** | 1.15m | 750g | - | 45 min | Consumer |
| **senseFly Albris** | 1m | 1kg | 200g | 40 min | Inspection |
| **Quantum Systems Trinity** | 1.8m | 2.5kg | 1kg | 150 min | Surveying |
| **UVify IFO** | 0.6m | 1.5kg | 500g | 60 min | Delivery |

### 8.3 VTOL Aircraft

| Platform | Type | Weight | Payload | Range | Use Case |
|----------|------|--------|---------|-------|----------|
| **DJI M600 Pro** | Hex + VTOL | 9.5kg | 6kg | 35 min | Industrial |
| **Wingtra One** | Tiltrotor | 4.4kg | 800g | 55 min | Surveying |
| **Joby S4** | Lift+cruise | 2100kg | 450kg | 240 km | Air taxi |
| **Lilium Jet** | Vectored thrust | 1400kg | 300kg | 250 km | Air taxi |
| **Volocopter 2X** | Multi-rotor | 900kg | 200kg | 35 km | Air taxi |

### 8.4 Nano/Micro UAVs

| Platform | Weight | Size | Flight Time | Use Case |
|----------|--------|------|-------------|----------|
| **Crazyflie 2.1** | 27g | 92mm | 7 min | Research |
| **Bitcraze Flow** | 27g | 92mm | 7 min | With flow deck |
| **Parrot Mambo** | 63g | 140mm | 10 min | Education |
| **Snaptain A15H** | 150g | 220mm | 15 min | Consumer |
| **Aerix VARID 3X** | 85g | 138mm | 8 min | Racing |

---

## 9. Simulation Tools

### 9.1 High-Fidelity Simulators

| Simulator | Physics | Rendering | ROS | Use Case |
|-----------|---------|-----------|-----|----------|
| **Gazebo (with Rotors)** | High | Good | Native | Professional |
| **AirSim** | High | Photo-real | Python | Research |
| **JSBSim** | Aerodynamics | None | Via wrapper | Fixed-wing |
| **X-Plane** | High | Photo-real | Plugin | Fixed-wing |
| **RealFlight** | High | Good | - | RC modeling |
| **Ignition Gazebo** | High | Good | ROS2 | Next-gen |

### 9.2 PX4 Simulation

**SITL (Software in the Loop)**:
```bash
# Build PX4
cd PX4-Autopilot
make px4_sitl_default gazebo

# Run with ROS 2
source /opt/ros/humble/setup.bash
ros2 launch px4_ros_com sensor_combined.launch.py

# Run without ROS
make px4_sitl_default gazebo_typhoon_h480
```

**HITL (Hardware in the Loop)**:
```bash
# Connect flight controller via USB
# Enable HITL mode in QGroundControl
# Firmware uploads special HITL build
```

### 9.3 ArduPilot Simulation

**SITL with MAVProxy**:
```bash
# Install
pip install MAVProxy

# Run Copter SITL
sim_vehicle.py --vehicle=ArduCopter --frame=quad --sitl=127.0.0.1:14550

# Run Plane SITL
sim_vehicle.py --vehicle=ArduPlane --frame=plane --sitl=127.0.0.1:14550
```

### 9.4 Fast Simulation

| Simulator | Speed | Fidelity | Use Case |
|-----------|-------|----------|----------|
| **RotorS** | Real-time | Medium | Testing |
| **CrazyS** | Real-time | Medium | Crazyflie sim |
| **FlightGoggles** | Real-time | High | Racing |
| **MJCF-exported** | Fast | Medium | Training RL |

---

## 10. Applications

### 10.1 Commercial Applications

| Industry | Application | Value | Key Players |
|----------|-------------|-------|-------------|
| **Aerial Photography** | Cinematic, real estate | $5B+ | DJI, Autel |
| **Surveying/Mapping** | Photogrammetry, LiDAR | $8B+ | Wingtra, senseFly |
| **Agriculture** | Crop monitoring, spraying | $5B+ | DJI Agriculture |
| **Infrastructure** | Inspection (power, wind) | $10B+ | SkySpecs, Fuse |
| **Logistics** | Last-mile delivery | Emerging | Wing, Amazon |
| **Public Safety** | Search & rescue, fire | Growing | First responders |
| **Security** | Perimeter patrol | Growing | Security firms |

### 10.2 Research Applications

| Application | Institution | Key Work |
|-------------|-------------|----------|
| **Autonomous Flight** | ETH ASL | Autonomous mountain flight |
| **Aggressive Maneuvers** | MIT | Acrobot, Agile flight |
| **Swarm** | UPenn GRASP | Swarm formation control |
| **SLAM** |UZH Robotics | ROVIO, SVO |
| **Delivery** | Amazon Prime Air | Prime Air |
| **Air Taxis** | Joby, Lilium, Volocopter | eVTOL certification |

---

## 11. Key Papers & GitHub Repositories

### Foundational Papers

| Topic | Paper | Citation |
|-------|-------|----------|
| **Multirotor Control** | [1] Quaternion Control of Multirotor | J. Cutler et al. |
| **Minimum Snap** | [2] Minimum Snap Trajectory Generation | Mellinger & Kumar |
| **LQG Control** | [3] LQG Control for Multirotor | Beard, McLain |
| **EKF for UAVs** | [4] EKF-based UAV Navigation | Thesis |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/PX4/PX4-Autopilot | PX4 flight stack |
| https://github.com/ArduPilot/ardupilot | ArduPilot flight stack |
| https://github.com/ethz-asl/rotors_simulator | RotorS Gazebo sim |
| https://github.com/Microsoft/AirSim | Microsoft AirSim |
| https://github.com/ethz-asl/rovio | ROVIO VIO |
| https://github.com/HKUST-VIP/VINS-Mono | VINS-Mono |
| https://github.com/ethz-asl/livox_ros_driver | Livox LiDAR driver |
| https://github.com/bitcraze/crazyflie-firmware | Crazyflie firmware |
| https://github.com/ros-planning/mav_ros | MAVLink-ROS bridge |
| https://github.com/PX4/PX4-Avoidance | Obstacle avoidance |

### Key Conferences & Journals

| Venue | Focus |
|-------|-------|
| **ICUAS** | Unmanned Aircraft Systems |
| **AUVSI SUAS** | Unmanned Systems |
| **IROS** | Intelligent Robots (UAV track) |
| **ICRA** | Robotics (UAV track) |
| **JINT** | Journal of Intelligent & Robotic Systems |

### Reference Books

| Book | Author | Description |
|------|--------|-------------|
| *Small Unmanned Aircraft* | Beard & McLain | Theory and practice |
| *Introduction to Autonomous Flight* | Kou et al. | Practical guide |
| *Multi-Rotor Aircraft* | Various | Design and build |

---

## Quick Reference Tables

### Flight Controller Comparison

| Controller | Processor | Price | ROS Support | Best For |
|------------|-----------|-------|-------------|----------|
| **Pixhawk 1** | STM32F427 | $150 | Full | Research |
| **Pixhawk 2 Cube** | STM32F765 | $400 | Full | Professional |
| **CUAV V5+** | STM32F7 | $200 | Full | Industrial |
| **Pixhawk 4** | STM32F765 | $200 | Full | Industrial |
| **Crazyflie 2.1** | STM32F4 | $120 | Partial | Nano research |

### MAVLink Common Messages

| Message | Frequency | Content |
|---------|-----------|---------|
| **HEARTBEAT** | 1 Hz | System type, mode, armed |
| **ATTITUDE** | 50 Hz | Roll, pitch, yaw rates |
| **LOCAL_POSITION_NED** | 50 Hz | Position, velocity (local) |
| **GLOBAL_POSITION_INT** | 50 Hz | Lat, lon, alt (global) |
| **RC_CHANNELS** | 50 Hz | PWM values |
| **SERVO_OUTPUT_RAW** | 50 Hz | Motor commands |
| **COMMAND_ACK** | On demand | Command response |

### Sensor Specifications

| Sensor | Cost | Weight | Power | Accuracy |
|--------|------|--------|-------|----------|
| **Pixhawk + GPS** | $250 | 50g | 5W | ±2m |
| **RTK GPS** | $800 | 100g | 5W | ±2cm |
| **RealSense D435** | $180 | 72g | 2.5W | ±2mm |
| **RealSense L515** | $350 | 100g | 3W | ±1cm |
| **Livox Avia** | $1200 | 480g | 12W | ±2cm |
| **Optical Flow** | $50 | 5g | 0.5W | ±0.1m/s |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: control_theory.md, planning.md, simulations.md, ros_2.md*
