# Autonomous Vehicles — Comprehensive Research

A detailed technical reference covering self-driving architectures, perception-prediction-planning stacks, sensor suites, simulation, key players, and the state of the art.

---

## Table of Contents

1. [Introduction to Autonomous Vehicles](#1-introduction-to-autonomous-vehicles)
   - [1.1 Levels of Autonomy](#11-levels-of-autonomy)
   - [1.2 Key Terminology](#12-key-terminology)
2. [Architecture & Stack Overview](#2-architecture--stack-overview)
   - [2.1 Modular Architecture](#21-modular-architecture)
   - [2.2 End-to-End Architecture](#22-end-to-end-architecture)
   - [2.3 Intermediate Approaches](#23-intermediate-approaches)
3. [Perception Systems](#3-perception-systems)
   - [3.1 Camera Systems](#31-camera-systems)
   - [3.2 LiDAR Processing](#32-lidar-processing)
   - [3.3 Radar Processing](#33-radar-processing)
   - [3.4 Sensor Fusion](#34-sensor-fusion)
4. [Prediction & Intent Estimation](#4-prediction--intent-estimation)
   - [4.1 Object Trajectory Prediction](#41-object-trajectory-prediction)
   - [4.2 Behavior Prediction](#42-behavior-prediction)
   - [4.3 Intention Models](#43-intention-models)
5. [Planning & Decision Making](#5-planning--decision-making)
   - [5.1 Route Planning](#51-route-planning)
   - [5.2 Behavior Planning](#52-behavior-planning)
   - [5.3 Motion Planning](#53-motion-planning)
6. [Control & Vehicle Dynamics](#6-control--vehicle-dynamics)
   - [6.1 Lateral Control](#61-lateral-control)
   - [6.2 Longitudinal Control](#62-longitudinal-control)
   - [6.3 Integrated Control](#63-integrated-control)
7. [Localization & Mapping](#7-localization--mapping)
   - [7.1 GNSS/RTK Localization](#71-gnssrtk-localization)
   - [7.2 LiDAR Localization](#72-lidar-localization)
   - [7.3 Visual Localization](#73-visual-localization)
   - [7.4 HD Maps](#74-hd-maps)
8. [Simulation & Testing](#8-simulation--testing)
   - [8.1 Simulation Platforms](#81-simulation-platforms)
   - [8.2 Scenario-Based Testing](#82-scenario-based-testing)
   - [8.3 Safety Validation](#83-safety-validation)
9. [Key Platforms & Companies](#9-key-platforms--companies)
   - [9.1 Commercial Systems](#91-commercial-systems)
   - [9.2 Research Platforms](#92-research-platforms)
10. [Regulations & Safety](#10-regulations--safety)
11. [Key Papers & GitHub Repositories](#11-key-papers--github-repositories)

---

## 1. Introduction to Autonomous Vehicles

### 1.1 Levels of Autonomy

**SAE J3016 Levels of Driving Automation**:

| Level | Name | Description | Driver Role | Example |
|-------|------|-------------|-------------|---------|
| **0** | No Automation | Human does everything | Full | Human-driven |
| **1** | Driver Assistance | One automated feature | Human monitors | ACC, lane keep |
| **2** | Partial Automation | Combined features | Human monitors | Tesla AP, Super Cruise |
| **3** | Conditional Automation | System drives, human ready | System alerts human | Waymo One (limited) |
| **4** | High Automation | System drives in ODD | No human needed | Waymo One (Geo-fenced) |
| **5** | Full Automation | Anywhere, any conditions | No driver | Robotaxi (future) |

**Key Concepts**:
- **ODD (Operational Design Domain)**: Conditions where AV operates (geofence, weather, speed)
- **Fallback Ready User**: Human must be available to intervene (Level 3)
- **Dynamic Driving Task (DDT)**: Real-time sensing, planning, control

### 1.2 Key Terminology

| Term | Definition |
|------|------------|
| **AV** | Autonomous Vehicle |
| **SDV** | Self-Driving Vehicle |
| **AD** | Autonomous Driving |
| **AD stack** | Software/hardware for autonomy |
| **Perception** | Sensing and understanding environment |
| **Prediction** | Forecasting future trajectories |
| **Planning** | Decision-making and path generation |
| **Control** | Actuator commands to vehicle |
| **HD Map** | High-Definition map with lane geometry |
| **Localization** | Determining precise vehicle position |
| **Routing** | High-level path from A to B |

---

## 2. Architecture & Stack Overview

### 2.1 Modular Architecture

**Classical (Modular) Pipeline**:

```
┌─────────────┐
│  Perception  │ ← Cameras, LiDAR, Radar
└──────┬──────┘
       ↓
┌─────────────┐
│ Prediction   │ ← Trajectories of agents
└──────┬──────┘
       ↓
┌─────────────┐
│  Planning   │ ← Route, Behavior, Motion
└──────┬──────┘
       ↓
┌─────────────┐
│   Control   │ ← Throttle, Steer, Brake
└─────────────┘
```

**Advantages**:
- Interpretable
- Modular development/testing
- Engineers can debug specific components
- Known failure modes

**Disadvantages**:
- Error propagation between modules
- May miss subtle cues important for decisions
- Feature engineering can be brittle

### 2.2 End-to-End Architecture

**End-to-End (E2E) Learning**:

```
┌────────────────────────────────────────────────────┐
│              Neural Network                          │
│  Camera → Features → Planning → Control Commands    │
└────────────────────────────────────────────────────┘
```

**Approaches**:

| Approach | Description | Example |
|----------|-------------|---------|
| **Direct E2E** | Raw sensor → control | NVIDIA DAVE-2 |
| **E2E with Auxiliary** | E2E + intermediate supervision | InterPred |
| **E2E Planning** | E2E for planning only | NMP |

**Advantages**:
- Learns directly from data
- No manual feature engineering
- Potentially learns subtle cues

**Disadvantages**:
- Black box - hard to debug
- Requires massive data
- Safety guarantees difficult

### 2.3 Intermediate Approaches

**Hybrid: Learning + Classical**:

| Approach | Description |
|----------|-------------|
| **Neuro-symbolic** | Neural perception + symbolic planning |
| **Imitation with planning** | Learn planning from expert + safety checks |
| **Learning-based prediction** | Neural nets for prediction + rule-based planning |
| **ML for affordances** | Learn scene features, classical planning on top |

**Apollo Architecture** (Baidu):
```
┌──────────────────────────────────────────────┐
│              Planning (Data-Driven)           │
├──────────────────────────────────────────────┤
│ Prediction │ Localization │ Perception (AI) │
├──────────────────────────────────────────────┤
│          CAN Bus │ HD Map │ V2X              │
└──────────────────────────────────────────────┘
```

---

## 3. Perception Systems

### 3.1 Camera Systems

**Camera Types**:

| Type | FOV | Resolution | Use Case |
|------|-----|------------|----------|
| **Forward-facing long** | 30-45° | 4K+ | Detection at distance |
| **Forward-facing wide** | 120°+ | 2K | Intersection, crosswalk |
| **Side cameras** | 120-180° | 2K | Lane change, merging |
| **Rear cameras** | 120-180° | 1-2K | Backup, lane change |
| **Fisheye** | 180°+ | 2-4K | Parking, low-speed |
| **Telephoto** | 10-20° | 4K+ | Long-range detection |

**Deep Learning for Camera**:

| Task | Networks | Output |
|------|----------|--------|
| **Object Detection** | YOLO, Faster R-CNN, CenterPoint | Boxes, classes |
| **Semantic Segmentation** | DeepLabV3, UNet | Per-pixel class |
| **Instance Segmentation** | Mask R-CNN, SOLO | Per-instance masks |
| **Depth Estimation** | Monodepth, StereoNet | Depth map |
| **Lane Detection** | SCNN, LaneNet | Lane lines |
| **3D Detection** | Pseudo-LiDAR, CaDDN | 3D boxes |

**Camera-Centric Approaches**:
| Method | Description | Papers |
|--------|-------------|--------|
| **BEV Perception** | Bird's Eye View transform | BEVFormer |
| **Lift-Splat** | 3D from single image | Lift, Splat, Shoot |
| **Pseudo-LiDAR** | Convert depth to point cloud | Pseudo-LiDAR |

### 3.2 LiDAR Processing

**LiDAR Types**:

| Type | Channels | Range | Points/sec | Use |
|------|----------|-------|------------|-----|
| **Mechanical旋转** | 16-128 | 100-300m | 1-2M | Primary sensor |
| **Solid-state** | 1-12 | 50-200m | 100K-1M | ADAS |
| **MEMS** | 1-16 | 50-300m | 100K-1M | ADAS |
| **FMCW** | 1-16 | 100-300m | 1-3M | Velocity (Doppler) |

**LiDAR Point Cloud Processing**:

| Task | Methods | Output |
|------|---------|--------|
| **Detection** | PointPillars, PointRCNN, SECOND | 3D boxes |
| **Segmentation** | RangeNet++, SqueezeSeg | Semantic labels |
| **Tracking** | AB3DMOT, PointPillars+Kalman | Trajectories |
| **Object Classification** | PointNet++, PointRCNN | Object class |

**Key Networks**:

| Network | Description | GitHub |
|---------|-------------|--------|
| **PointPillars** | Fast, encodes to pillars | OpenSpace |
| **PointRCNN** | Two-stage detection | GitHub |
| **SECOND** | Sparse convolution | GitHub |
| **CenterPoint** | Anchor-free, center-based | GitHub |
| **PV-RCNN** | Combine voxel + point | GitHub |

### 3.3 Radar Processing

**Radar Types**:

| Type | Range | Resolution | Velocity | Use |
|------|-------|------------|----------|-----|
| **Long-range (77GHz)** | 200-300m | ~1° | Doppler | Highway |
| **Short-range (24GHz)** | 50-100m | ~5° | Doppler | Urban |
| **4D Imaging Radar** | 100-300m | ~1° | Doppler | High-res |

**Radar Advantages**:
- Works in rain, fog, snow
- Direct velocity measurement (Doppler)
- Long range
- Low cost

**Radar Limitations**:
- Sparse detections
- Poor angular resolution
- Multipath artifacts
- Static objects hard to detect

**Radar Processing**:
| Task | Methods |
|------|---------|
| **Detection** | CFAR (Constant False Alarm Rate) |
| **Tracking** | Kalman Filter, JPDA |
| **Classification** | Deep learning (RadarNet) |

### 3.4 Sensor Fusion

**Fusion Levels**:

| Level | Description | Example |
|-------|-------------|---------|
| **Early fusion** | Raw data combine | Point cloud + image features |
| **Feature fusion** | Intermediate features | BEV features + image features |
| **Late fusion** | Object-level combine | Boxes from each sensor |
| **Decision fusion** | Final decision | Voting, Bayesian |

**Late Fusion (Common in Industry)**:
```
Camera → Detector → [Box1, Box2, ...]
LiDAR  → Detector → [Box1, Box2, ...]
Radar  → Detector → [Box1, Box2, ...]
              ↓
         Fusion/Tracking
              ↓
         [Final boxes with class, velocity]
```

**Deep Learning Fusion**:

| Architecture | Description |
|--------------|-------------|
| **MV3D** | Multi-view 3D detection |
| **PointPillars** | Point cloud encoding |
| **TransFusion** | Transformer-based fusion |
| **FocalLoss** | Detection with fusion |

**Sensor Calibration**:
- **Intrinsic**: Camera focal length, distortion
- **Extrinsic**: Transform between sensors (R, t)
- **Temporal**: Sync timestamps (<10ms)

---

## 4. Prediction & Intent Estimation

### 4.1 Object Trajectory Prediction

**Physics-Based Models**:

| Model | Description | Use |
|-------|-------------|-----|
| **Constant Velocity (CV)** | Linear extrapolation | Baseline |
| **Constant Acceleration (CA)** | Linear with accel | Short-term |
| **Constant Turn Rate (CTR/CTRV)** | Bicycle model | Vehicles |
| **Intelligent Driver Model (IDM)** | Car-following | Highway |

### 4.2 Behavior Prediction

**Learning-Based Approaches**:

| Method | Description | GitHub |
|--------|-------------|--------|
| **Social LSTM** | LSTM with social pooling | GitHub |
| **Trajectron++** | Graph-based, multi-modal | GitHub |
| **VectorNet** | Graph neural network | GitHub |
| **LaneGCN** | Lane-aware graph | GitHub |
| **HOME** | Human motion prediction | GitHub |
| **MultiPath** | Anchor-based multi-modal | GitHub |
| **Coverage** | Ensemble of trajectories | GitHub |

**Multi-Agent Prediction**:
```python
# Social pooling (Social LSTM)
h_i = LSTM(obs_i)  # Own trajectory
h_social = Σⱼ Pool(h_i, h_j)  # Aggregate neighbors
pred = LSTM(h_social)  # Generate future
```

**Interaction Modeling**:
| Method | Description |
|--------|-------------|
| **Graph-based** | Model as node/edge graph |
| **Attention** | Attention over agents |
| **Game theory** | Rational agents |
| **Inverse RL** | Learn cost function |

### 4.3 Intention Models

**Driver Intention**:
| Behavior | Cues |
|----------|------|
| **Lane change** | Turn signal, wheel angle, velocity |
| **Turning** | Turn signal, deceleration |
| **Merging** | Gap acceptance, acceleration |
| **Pedestrian crossing** | Gaze, pose, distance |

**Pedestrian Intention**:
| Cues | Detection |
|------|-----------|
| **Gaze** | Eye tracking, head pose |
| **Posture** | Body orientation, pose |
| **Gesture** | Hand waves, beckoning |
| **Path history** | Where they've been |

---

## 5. Planning & Decision Making

### 5.1 Route Planning

**Graph-Based Methods**:

| Algorithm | Description | Complexity |
|-----------|-------------|------------|
| **Dijkstra** | Shortest path | O(V²) |
| **A*** | Heuristic-guided Dijkstra | O(E log V) |
| **Contraction Hierarchies** | Preprocess shortcuts | Fast query |
| **ALT** | A* + landmarks | Fast query |

**Road Network Representation**:
```python
# Graph representation
graph = {
    'node_id': (lat, lon),
    'edges': [(from, to, cost, lane_type, speed_limit)]
}

# HD Map lanes
lane = {
    'id': 'lane_123',
    'centerline': [(x,y,z), ...],
    'left_bound': [...],
    'right_bound': [...],
    'predecessors': ['lane_122'],
    'successors': ['lane_124'],
    'type': 'driving|turning|bike|pedestrian'
}
```

### 5.2 Behavior Planning

**State Machines**:

| Framework | Description |
|-----------|-------------|
| **Finite State Machine (FSM)** | Discrete states, transitions |
| **Decision Tree** | Hierarchical decisions |
| **Behavior Tree** | Modular, reactive |
| **HTN (Hierarchical Task Network)** | Task decomposition |

**IDM for Highway**:
```python
def idm(v, v0, a, b, s0, delta, d):
    # v = ego velocity
    # v0 = desired velocity
    # a = max acceleration
    # b = comfortable braking
    # s0 = minimum gap
    # delta = acceleration exponent
    # d = distance to lead vehicle

    s_star = s0 + v*T + v*(v-v_lead)/(2*sqrt(a*b))
    a_desired = a * (1 - (v/v0)^delta - (s_star/d)^2)
    return a_desired
```

**MDP/RL for Decision Making**:
| Method | Description |
|--------|-------------|
| **Value Iteration** | Solve MDP exactly |
| **Policy Gradient** | Learn policy directly |
| **Q-Learning** | Learn Q-values |
| **POMDP** | Partial observability |

### 5.3 Motion Planning

**Sampling-Based Methods**:

| Algorithm | Description | Properties |
|-----------|-------------|------------|
| **RRT** | Rapidly-exploring random tree | Fast, not optimal |
| **RRT*** | Asymptotically optimal RRT | Optimal, slower |
| **PRM** | Probabilistic roadmap | Multi-query |
| **Informed RRT*** | Informed by ellipse | Faster optimal |
| **BIT*** | Bidirectional heuristic | Good for narrow spaces |

**Optimization-Based Methods**:

| Method | Description |
|--------|-------------|
| **CHOMP** | Covariant Hamiltonian optimization |
| **STOMP** | Stochastic trajectory optimization |
| **TrajOpt** | Sequential convex optimization |
| **iLQR** | Iterative LQR for trajectory |
| **MPC** | Model predictive control |

**Graph-Based Lane-Level Planning**:
```python
# Lane sequence planning
lane_seq = find_lane_sequence(start, end)
for lane in lane_seq:
    # Compute SPAT for lane
    spat = compute_spat(lane, t)

    # Optimize speed profile
    v_optim = optimize_speed(spat, constraints)

    # Generate trajectory
    traj = follow_lane(lane, v_optim)
```

**Speed Planning**:
```python
# S-T graph (Space-Time)
# s = distance along route
# t = time

# Constraints:
# - Max speed (road limit)
# - Max accel
# - Max decel
# - Red light (stop at s,t)
# - Lead vehicle (avoid collision)
```

---

## 6. Control & Vehicle Dynamics

### 6.1 Lateral Control

**Steering Models**:

| Model | Description |
|-------|-------------|
| **Bicycle model** | Simplified 2-wheel vehicle |
| **Kinematic** | No slip, Ackermann steering |
| **Dynamic** | Includes slip, forces |

**Kinematic Bicycle Model**:
```python
# State: [x, y, theta, delta]
# u = [v, steer_rate]

x_dot = v * cos(theta)
y_dot = v * sin(theta)
theta_dot = v * tan(delta) / L
delta_dot = steer_rate

# L = wheelbase
# delta = steering angle
```

**Lateral Control Methods**:

| Method | Description |
|--------|-------------|
| **Pure Pursuit** | Track point ahead on path |
| **Stanley** | Cross-track + heading error |
| **MPC** | Optimize over horizon |
| **LQR** | Linear quadratic regulator |

**Pure Pursuit Algorithm**:
```python
# Pure Pursuit
L = wheelbase
ld = lookahead_distance  # function of velocity

# Find lookahead point on trajectory
# within distance ld of ego vehicle

# Compute steering
delta = arctan(2*L*sin(alpha) / ld)
# alpha = angle to lookahead point
```

### 6.2 Longitudinal Control

**Cruise Control**:
```python
# PID longitudinal control
v_error = v_setpoint - v_actual
throttle = Kp * v_error + Ki * integral(v_error) + Kd * derivative(v_error)
```

**Adaptive Cruise Control (ACC)**:
```python
# Follow distance control
d_star = t_gap * v_ego + d_min  # desired gap
a_desired = k1 * (d - d_star) + k2 * (v_lead - v_ego)
```

### 6.3 Integrated Control

**Canonical Controller Architecture**:
```
┌─────────────────────────────────────────┐
│             Trajectory Tracking          │
├──────────────┬──────────────────────────┤
│  Longitudinal │      Lateral            │
│  (speed)      │     (steering)         │
├──────────────┴──────────────────────────┤
│          Vehicle Command (throttle,     │
│          steering, brake)                │
└─────────────────────────────────────────┘
```

---

## 7. Localization & Mapping

### 7.1 GNSS/RTK Localization

**GNSS Systems**:

| System | Constellation | Accuracy | Availability |
|--------|---------------|----------|--------------|
| **GPS** | USA | 2-5m | Global |
| **GLONASS** | Russia | 2-5m | Global |
| **Galileo** | EU | 1-3m | Global |
| **BeiDou** | China | 1-3m | Global |
| **QZSS** | Japan | 1-2m | Asia |
| **SBAS** | WAAS, EGNOS | 1-2m | Regional |

**Differential GNSS (DGPS)**:
- Base station with known position
- Computes correction
- 1-2m accuracy

**Real-Time Kinematic (RTK)**:
- Carrier-phase GNSS
- Uses L1/L2 phase measurements
- 2-5cm accuracy (baseline < 30km)

**RTK/PPP-RTK**:
| Method | Convergence | Accuracy |
|--------|-------------|----------|
| **RTK** | Seconds | 2cm |
| **PPP-RTK** | Minutes | 2-5cm |
| **PPP** | 20-30 min | 5-10cm |

### 7.2 LiDAR Localization

**Scan Matching Methods**:

| Method | Description | Complexity |
|--------|-------------|------------|
| **ICP** | Iterative closest point | O(n²) |
| **NDT** | Normal distributions transform | O(n) |
| **Correlation** | Grid-based correlation | Fast |

**LiDAR Odometry**:
```python
# LOAM / LeGO-LOAM pipeline
# 1. Extract features (edge, planar points)
# 2. Find correspondences between scans
# 3. Optimize pose (point-to-line, point-to-plane)
# 4. Integrate into map
```

**Map-Based Localization**:
```
┌──────────────────────────────────────┐
│        LiDAR Scan (current)          │
└──────────────┬───────────────────────┘
               ↓
        Scan-to-Map Matching
               ↓
        Pose Estimate (x, y, z, roll, pitch, yaw)
```

### 7.3 Visual Localization

**Visual Odometry**:
| Method | Sensors | Accuracy |
|--------|---------|----------|
| **Monocular VO** | Single camera | Scale unknown |
| **Stereo VO** | Two cameras | Scale known |
| **RGB-D VO** | RGB + Depth | Metric |

**Place Recognition**:
| Method | Description |
|--------|-------------|
| **FAB-MAP** | Probabilistic bag-of-words |
| **NetVLAD** | Learned place descriptors |
| **SuperPoint/SuperGlue** | Keypoint matching |
| **Semantic** | Lane/building matching |

### 7.4 HD Maps

**HD Map Layers**:

| Layer | Content | Accuracy |
|-------|---------|----------|
| **Base map** | Road geometry, GPS | 1-5m |
| **Geometric map** | Point cloud, images | 1-10cm |
| **Semantic map** | Lanes, signs, lights | 1-10cm |
| **Map HD** | All above + topology | < 10cm |

**HD Map Elements**:
```python
hd_map = {
    'roads': [
        {
            'id': 'road_1',
            'centerline': [...],
            'lanes': ['lane_1', 'lane_2'],
            'speed_limit': 25,  # m/s
            'type': 'highway|urban|residential'
        }
    ],
    'lanes': [
        {
            'id': 'lane_1',
            'type': 'driving|turning|bike|pedestrian',
            'centerline': [...],
            'predecessors': [...],
            'successors': [...],
            'left_marking': 'solid|dashed',
            'right_marking': 'solid|dashed'
        }
    ],
    'signals': [
        {'type': 'traffic_light', 'position': (x,y,z), 'lanes': [...]},
        {'type': 'stop_sign', 'position': (x,y,z), 'lanes': [...]}
    ]
}
```

**HD Map Suppliers**:

| Company | Coverage | Format |
|---------|----------|--------|
| **TomTom** | Global | ADASIS v3 |
| **HERE** | Global | HERE HD Map |
| **Waymo** | Limited | Proprietary |
| **Mobileye** | Global | REM |
| **NDS** | Standard | NDS format |
| **OpenStreetMap** | Global | Vector |

---

## 8. Simulation & Testing

### 8.1 Simulation Platforms

| Simulator | Type | Physics | Rendering | ROS | Use Case |
|-----------|------|---------|-----------|-----|----------|
| **CARLA** | Open-source | High | Good | Yes | Research |
| **LGSVL** | LG Open | High | Good | Yes | Research |
| **AirSim** | Microsoft | High | Photo | Yes | Research |
| **Apollo** | Baidu | Medium | Good | Native | Research |
| **NVIDIA DRIVE Sim** | Commercial | High | Photo | Yes | OEM |
| **GTA V (mod)** | Research | Medium | Photo | No | Data |
| **Metropolis** | NVIDIA | - | - | - | V2X |

**CARLA Simulator**:
```bash
# Install
pip install carla

# Run
cd /path/to/CARLA_0.9.x
./CarlaUE4.sh

# Python API
import carla
client = carla.Client('localhost', 2000)
world = client.get_world()
blueprint = world.get_blueprint_library()
vehicle_bp = blueprint.filter('vehicle.*')[0]
spawn_point = world.get_map().get_spawn_points()[0]
vehicle = world.spawn_actor(vehicle_bp, spawn_point)
```

**LGSVL** (LG Silicon Valley Lab):
```bash
# Launch
./simulator --scene=SanFrancisco --headless=false

# ROS bridge
roslaunch lgsvl_bridge lgsvl_bridge.launch
```

### 8.2 Scenario-Based Testing

**Scenarios**:

| Category | Examples |
|----------|----------|
| **Lane changes** | Normal, blocked, aggressive |
| **Intersections** | Signal, stop, yield |
| **Highway** | Merge, exit, cut-in |
| **Pedestrian** | Crosswalk, jaywalking |
| **Emergency** | Braking, swerving |
| **Edge cases** | Edge cases, long tail |

**Scenario Definition** (OpenSCENARIO):
```xml
<Scenario name="LaneChange">
  <Actions>
    <GlobalAction>
      <EnvironmentAction>
        <Weather cloudState="overcast"/>
      </EnvironmentAction>
    </GlobalAction>
  </Actions>
  <Story>
    <Act>
      <ManeuverGroup maximumExecutionCount="1">
        <Actors>
          <EntityRef entity="Ego"/>
        </Actors>
        <Maneuver name="LaneChange">
          <Event>
            <Action name="LaneChange">
              <Private Action>
                <RoutingAction>
                  <AcquirePositionAction route="Route_1" 
                    targetSpeed="30"/>
                </RoutingAction>
              </Private>
            </Action>
          </Event>
        </Maneuver>
      </ManeuverGroup>
    </Act>
  </Story>
</Scenario>
```

### 8.3 Safety Validation

**Safety Metrics**:

| Metric | Definition |
|--------|------------|
| **SOTIF** | Safety of the Intended Functionality |
| **MRC** | Minimum Risk Condition |
| **MRM** | Minimum Risk Maneuver |
| **TTF** | Time to Collision |
| **THW** | Time Headway |

**Safety Standards**:

| Standard | Description |
|----------|-------------|
| **ISO 26262** | Functional safety (road vehicles) |
| **ISO/PAS 21448** | SOTIF (Safety of AI) |
| **ISO 22737** | Low-speed AV (valet parking) |
| **UL 4600** | Autonomous vehicle safety |
| **NHTSA AV Policy** | US guidelines |

**Testing Approaches**:

| Method | Description | Pros/Cons |
|--------|-------------|-----------|
| **On-road testing** | Real world | Expensive, slow |
| **Closed-course** | Test track | Safe, limited scenarios |
| **Simulation** | Virtual testing | Fast, scalable |
| **Shadow mode** | Run on real vehicle | Realistic, no risk |
| **SOTIF analysis** | Systematic hazard | Comprehensive |

---

## 9. Key Platforms & Companies

### 9.1 Commercial Systems

| Company | System | Vehicles | Status | ODD |
|---------|--------|----------|--------|-----|
| **Waymo** | Waymo Driver | Ioniq 5, Jaguar I-PACE | Robotaxi | Phoenix, SF, LA |
| **Cruise** | Cruise AV | Origin | Robotaxi | SF |
| **Baidu** | Apollo | Various | Robotaxi | China cities |
| **Zoox** | Zoox AV | Custom | Robotaxi | Vegas, SF |
| **Mobileye** | EyeQ | Various OEMs | ADAS | Global |
| **Tesla** | FSD | Tesla fleet | L2+ | Global |
| **Argo AI** | Argo Drive | Various | Robotaxi | US, EU |
| **Motional** | Motional | Ioniq 5 | Robotaxi | SG, US |
| **Pony.ai** | PonyPilot | Various | Robotaxi | China, US |
| **WeRide** | WeRide | Various | Robotaxi | China |

### 9.2 Research Platforms

| Platform | Institution | Focus |
|----------|-------------|-------|
| **Apollo** | Baidu | Open-source AD stack |
| **Autoware** | Tier IV | Open-source AD stack |
| **NGSIM** | FHWA | Traffic data |
| **Argoverse** | Argo AI | Dataset |
| **nuScenes** | Motional | Dataset |
| **Waymo Open** | Waymo | Dataset |
| **Lyft Level 5** | Lyft | Dataset |

**Autoware** (Open-source):
```bash
# Install
git clone https://github.com/autowarefoundation/autoware.git
./setup/install.sh

# Launch
ros2 launch autoware_launch planning.launch.xml
```

---

## 10. Regulations & Safety

### Key Regulations

| Region | Regulation | Description |
|--------|------------|-------------|
| **USA** | NHTSA AV Policy | Guidelines, voluntary reports |
| **USA** | State laws | CA, AZ, TX, FL regulations |
| **EU** | UNECE ALKS | Automated lane keeping |
| **EU** | GDPR | Data protection |
| **China** | NHC guidelines | AD testing, data |
| **Japan** | Road Transport Vehicle Act | AV permits |

### Safety Frameworks

| Framework | Description |
|-----------|-------------|
| **ISO 26262** | Functional safety for road vehicles |
| **ISO/PAS 21448** | Safety of AI (SOTIF) |
| **UL 4600** | Autonomous vehicle safety |
| **IEEE 2846** | Safety-related motion planning |

---

## 11. Key Papers & GitHub Repositories

### Perception

| Paper | Topic | Citation |
|-------|-------|----------|
| **PointPillars** | LiDAR detection | CVPR 2019 |
| **CenterPoint** | Anchor-free detection | CVPR 2021 |
| **BEVFormer** | BEV perception | ECCV 2022 |
| **Lift Splat Shoot** | Monocular 3D | ECCV 2020 |

### Prediction

| Paper | Topic | Citation |
|-------|-------|----------|
| **Trajectron++** | Multi-agent prediction | RAL 2020 |
| **VectorNet** | Graph prediction | AAAI 2020 |
| **HOME** | Human motion | CVPR 2021 |

### Planning

| Paper | Topic | Citation |
|-------|-------|----------|
| **DenseTraj** | Learning to plan | CoRL 2019 |
| **CIRL** | Conditional IRL | CoRL 2020 |
| **PlanT** | Planning transformer | arXiv |

### Localization

| Paper | Topic | Citation |
|-------|-------|----------|
| **Loam_Livox** | LiDAR odometry | IROS 2020 |
| **LIO-SAM** | LiDAR-IMU | IROS 2021 |
| **FastLIO2** | Fast LiDAR-IMU | RAL 2022 |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/ApolloAuto/apollo | Baidu Apollo |
| https://github.com/autowarefoundation/autoware | Autoware |
| https://github.com/carla-simulator/carla | CARLA simulator |
| https://github.com/lgsriclas/lsgv_simulator | LGSVL |
| https://github.com/nutonomy/nuplan | Planning benchmark |
| https://github.com/waymo-research/waymo-open-dataset | Dataset |
| https://github.com/argoverse/argoverse-api | Dataset API |
| https://github.com/TUMFTM/global_planner | Global planner |

### Key Datasets

| Dataset | Sensors | Size | Link |
|---------|---------|------|------|
| **nuScenes** | Camera, LiDAR, Radar | 1000 scenes | nuscenes.org |
| **Waymo Open** | Camera, LiDAR | 2030 scenes | waymo.com/open |
| **Argoverse** | Camera, LiDAR | 1132 scenes | argoverse.org |
| **KITTI** | Camera, LiDAR | 22 scenes | cvlibs.net |
| **Lyft Level 5** | Camera, LiDAR | 1000 scenes | level5.lyft.com |
| **ONCE** | LiDAR | 1M frames | once-3dlanes.github.io |

### Key Conferences

| Conference | Focus |
|------------|-------|
| **CVPR** | Computer vision |
| **ICRA** | Robotics |
| **IROS** | Intelligent robots |
| **RSS** | Robotics science |
| **NeurIPS** | Machine learning |
| **ITSC** | Transportation |
| **AVS** | Autonomous vehicles |

---

## Quick Reference Tables

### AV Stack Data Rates

| Module | Data Rate | Latency |
|--------|-----------|---------|
| **Cameras** | 500 MB/s | 30-100 ms |
| **LiDAR** | 100 MB/s | 50-100 ms |
| **Radar** | 1 MB/s | 10-50 ms |
| **Perception** | - | 50-100 ms |
| **Prediction** | - | 50-200 ms |
| **Planning** | - | 50-200 ms |
| **Control** | - | 10-50 ms |
| **Total E2E** | - | 100-500 ms |

### Sensor Comparison

| Sensor | Range | Resolution | Weather | Cost |
|--------|-------|------------|---------|------|
| **Camera** | ∞ | 4K | Poor | $100-1000 |
| **LiDAR** | 100-300m | 0.1-0.2° | Moderate | $500-80K |
| **Radar** | 200-300m | 1-5° | Good | $100-1000 |
| **IMU** | Self | - | Good | $10-10K |
| **GNSS** | Global | 2-5m | Good | $100-5K |
| **RTK** | Global | 2cm | Good | $5-15K |

### ODD Conditions

| Condition | Typical ODD |
|-----------|-------------|
| **Weather** | Dry, clear, no heavy rain/snow |
| **Time of day** | Day, lit at night |
| **Speed** | 0-45 mph (urban) |
| **Roads** | Mapped, HD localization |
| **Geography** | Geofenced area |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: aerial_robotics.md, control_theory.md, planning.md, simulations.md*
