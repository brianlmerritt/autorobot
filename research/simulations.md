# Robotic Simulation — Comprehensive Research

A detailed technical reference covering physics engines, robot simulators, sensor simulation, model formats, ROS integration, and sim-to-real transfer methodologies.

---

## Table of Contents

1. [Overview](#1-overview)
2. [Physics Engines](#2-physics-engines)
3. [Robot Simulators](#3-robot-simulators)
   - [3.1 Gazebo (Classic & Sim)](#31-gazebo-classic--sim)
   - [3.2 MuJoCo](#32-mujoco)
   - [3.3 PyBullet](#33-pybullet)
   - [3.4 CoppeliaSim (V-REP)](#34-coppeliasim-v-rep)
   - [3.5 NVIDIA Isaac Sim & Isaac Gym](#35-nvidia-isaac-sim--isaac-gym)
   - [3.6 Webots](#36-webots)
   - [3.7 AirSim](#37-airsim)
   - [3.8 Unity ML Agents](#38-unity-ml-agents)
   - [3.9 Raisim](#39-raisim)
   - [3.10 Other Simulators](#310-other-simulators)
4. [Robot Description Formats](#4-robot-description-formats)
   - [4.1 URDF](#41-urdf-unified-robot-description-format)
   - [4.2 SDF](#42-sdf-simulation-description-format)
   - [4.3 XACRO](#43-xacro)
5. [Sensor Simulation](#5-sensor-simulation)
6. [ROS/ROS2 Integration](#6-rosros2-integration)
7. [Reinforcement Learning Environments](#7-reinforcement-learning-environments)
8. [Sim-to-Real Transfer](#8-sim-to-real-transfer)
9. [Model Databases & Repositories](#9-model-databases--repositories)
10. [Awesome Lists & Resources](#10-awesome-lists--resources)
11. [Benchmarking & Comparison](#11-benchmarking--comparison)
12. [Key Papers & Citations](#12-key-papers--citations)

---

## 1. Overview

Robot simulation is the computational replication of robot physics, sensors, and environments for algorithm development, testing, and validation before deployment on physical hardware.

### Why Simulate?

| Benefit | Description |
|---------|-------------|
| **Safety** | Test dangerous maneuvers without risking hardware |
| **Speed** | Simulate thousands of experiments in parallel |
| **Cost** | Zero marginal cost per experiment |
| **Reproducibility** | Deterministic or seeded randomness |
| **Debugging** | Full state access for introspection |
| **ML Training** | Generate unlimited training data |

### Simulation Stack

```
┌─────────────────────────────────────────────┐
│          High-Level Robot Software          │
│  (Navigation, Planning, ML, Control)         │
├─────────────────────────────────────────────┤
│           Robot Simulator (Gazebo, etc.)     │
│  (Scene Graph, Physics, Sensors)             │
├─────────────────────────────────────────────┤
│           Physics Engine                    │
│  (Bullet, MuJoCo, ODE, PhysX, Simbody)       │
├─────────────────────────────────────────────┤
│           Graphics/Rendering                 │
│  (OGRE, Unreal Engine, Unity, PhysX Render) │
└─────────────────────────────────────────────┘
```

---

## 2. Physics Engines

Physics engines provide the underlying dynamics computation for contact, constraint, and motion.

### Engine Comparison

| Engine | License | Best For | Contact Model | Joint Limits |
|--------|---------|----------|---------------|-------------|
| **ODE** | BSD | Simple robots, collision | Impulse-based | Hard |
| **Bullet** | Zlib | General purpose, RL | Impulse + penalty | Soft |
| **MuJoCo** | Apache 2 | Contact-rich, manipulation | Hick's model | Hard + softness |
| **PhysX** | Proprietary | NVIDIA ecosystem, games | impulse-based | Hard |
| **Simbody** | Apache 2 | Multibody dynamics | Contact constraint | Hard |
| **DART** | BSD | Biomechanics, articulated | Featherstone's ABA | Hard |

### ODE (Open Dynamics Engine)
- **Website**: https://www.ode.org
- **GitHub**: https://github.com/code-iai/ode_robotics (IAI fork)
- **Description**: Lightweight, impulse-based physics. Used in Gazebo Classic.
- **Pros**: Simple, fast, well-tested
- **Cons**: No soft contacts, limited friction models

### Bullet
- **Website**: https://pybullet.org
- **GitHub**: https://github.com/bulletphysics/bullet3
- **Description**: Used in PyBullet, Gazebo (via libbullet). Excellent for reinforcement learning.
- **Pros**: Python bindings, large community, good for RL
- **Cons**: Less accurate than MuJoCo for contacts

### MuJoCo (Multi-Joint Dynamics with Contact)
- **Website**: https://mujoco.org
- **GitHub**: https://github.com/google-deepmind/mujoco
- **Description**: DeepMind's physics engine optimized for contact-rich manipulation. Open-source since 2021.
- **Citation**: Todorov, E., Erez, T., & Tassa, Y. (2012). [MuJoCo: A physics engine for model-based control](https://arxiv.org/abs/1201.9564). IROS 2012.
- **Pros**: Accurate contact, tendons, friction cones, free for everyone
- **Cons**: Limited rigid body features (no fluid, no soft bodies natively)

### PhysX
- **Website**: https://developer.nvidia.com/physx-sdk
- **Description**: NVIDIA's physics engine. Used in Isaac Sim and games.
- **Pros**: GPU acceleration, accurate, well-maintained
- **Cons**: Proprietary, tied to NVIDIA ecosystem

### Simbody
- **Website**: https://simtk.org/home/simbody
- **GitHub**: https://github.com/simbody/simbody
- **Description**: Bioengineering-inspired multibody dynamics. Used in OpenSim.
- **Pros**: Accurate for articulated chains, contact constraints
- **Cons**: Steeper learning curve

### DART (Dynamic Animation and Robotics Toolkit)
- **Website**: https://dartsi.dartmouth.edu
- **GitHub**: https://github.com/dartsim/dart
- **Description**: Featherstone's algorithm implementation for articulated robots.
- **Pros**: Accurate joint dynamics, collision groups
- **Cons**: Smaller community than Bullet/MuJoCo

### Physics Accuracy Comparison

| Engine | Contact Accuracy | Friction Model | Computational Speed |
|--------|-----------------|----------------|---------------------|
| MuJoCo | Highest | Cone (LCP) | Fast |
| PhysX | High | Pyramid | Very Fast (GPU) |
| Bullet | Medium | SDP | Fast |
| ODE | Medium | Cone | Fast |
| Simbody | High | Cone | Medium |
| DART | High | Cone | Medium |

---

## 3. Robot Simulators

### 3.1 Gazebo Classic & Sim

#### Gazebo (Classic)
- **Website**: https://gazebosim.org
- **GitHub**: https://github.com/gazebosim/gazebo
- **Documentation**: https://gazebosim.org/docs
- **Last Version**: Gazebo Citadel (LTS), Gazebo Fortress
- **Physics Engines**: ODE, Bullet, Simbody, DART (swappable)
- **ROS Integration**: `gazebo_ros_pkgs` (ROS 1), `gazebo_ros2_pkg` (ROS 2)

| Package | Description | GitHub |
|---------|-------------|--------|
| `gazebo_ros` | ROS/Gazebo integration core | https://github.com/ros-simulation/gazebo_ros_pkgs |
| `gazebo_ros_control` | Hardware abstraction | https://github.com/ros-simulation/gazebo_ros_control |
| `gazebo_ros_dynamics` | Physics reconfiguration | Community |
| `moveit_visual_tools` | RViz integration | https://github.com/ros-planning/moveit_visual_tools |

- **Citation**: Koenig, N., & Howard, A. (2004). [Design and use paradigms for Gazebo, an open-source multi-robot simulator](https://gazebosim.org/docs). IROS 2004.

#### Gazebo Sim (Ignition → Gazebo)
- **Website**: https://gazebosim.org
- **GitHub**: https://github.com/gazebosim/gz-sim
- **Successor to**: Gazebo Classic and Ignition Gazebo
- **Naming**: Rebranded from "Ignition" to "Gazebo" (Harmonic, Ionic)
- **Physics Engines**: PhysX (default), ODE, Bullet, Simbody, DART
- **Rendering**: OGRE 2 (improved visuals)

| Distribution | Codename | Status |
|-------------|----------|--------|
| Gazebo Garden | 7.x | Stable |
| Gazebo Harmonic | 8.x | LTS |
| Gazebo Ionic | 9.x | Development |

**Key Improvements over Classic**:
- Modular architecture (gz-xxx separate binaries)
- Better physics (PhysX as default)
- Improved sensor plugins
- Cloud simulation support
- Real-time clock support

#### Gazebo Architecture

```
gz <command> [options]
  gz sim           # Run simulation
  gz model          # Model manipulation
  gz service       # Service calls
  gz topic         # Topic introspection
  gz log           # Log playback
```

**Launching Gazebo with ROS 2**:
```bash
# Install
sudo apt install ros-humble-gazebo-*

# Launch
ros2 launch gazebo_ros gazebo.launch.py

# With URDF
ros2 launch robot_state_publisher demo.launch.py
```

#### Gazebo Model Database
- **Repository**: https://github.com/gazebosim/gazebo-classic-models
- **Website**: https://app.gazebosim.org
- **Models**: 1000+ pre-built robots, sensors, obstacles

---

### 3.2 MuJoCo

- **Website**: https://mujoco.org
- **GitHub**: https://github.com/google-deepmind/mujoco
- **Documentation**: https://mujoco.org/documentation
- **Python Binding**: `mujoco` PyPI package
- **Viewer**: https://github.com/google-deepmind/mujoco/blob/main/README.md#interactive-viewer

**Installation**:
```bash
pip install mujoco
```

**Basic Usage**:
```python
import mujoco
import numpy as np

# Load model
model = mujoco.load("humanoid.xml")

# Create viewer
viewer = mujoco.viewer.launch(model)

# Simulation loop
while viewer.is_running():
    step()
    viewer.sync()
```

**Key Features**:
- Hick's contact model with friction cones
- Tendon routing
- Actuator dynamics (spindle, cable)
- Equality constraints
- Free coordinates for floating bodies
- Kinematic tree with joints

**XML Elements**:
```xml
<mujoco model="robot">
  <compiler angle="radian" meshdir="meshes/"/>
  <option timestep="0.002" iterations="50" solver="Newton"/>
  <worldbody>
    <light diffuse=".5 .5 .5" pos="0 0 3" dir="0 0 -1"/>
    <geom type="plane" size="10 10 0.1" rgba="1 1 1 1"/>
    <body name="torso" pos="0 0 1">
      <joint type="free"/>
      <geom type="box" size=".1 .1 .2" rgba="1 0 0 1"/>
      <body name="arm" pos="0 0 -0.2">
        <joint type="ball"/>
        <geom type="cylinder" size=".05 .2" rgba="0 1 0 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor joint="arm:ball" gear="100"/>
  </actuator>
</mujoco>
```

**Citation**: Todorov, E., Erez, T., & Tassa, Y. (2012). [MuJoCo: A physics engine for model-based control](https://arxiv.org/abs/1201.9564). IROS 2012.

---

### 3.3 PyBullet

- **Website**: https://pybullet.org
- **GitHub**: https://github.com/bulletphysics/bullet3
- **Documentation**: https://docs.google.com/document/d/10sDCEtzEC0Oi78PAQ-c7l93nDNcndcouRNgxVE4Fe2x8
- **Python Install**: `pip install pybullet`

**Basic Usage**:
```python
import pybullet as p
import pybullet_data

# Connect
client = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Load robot
robot = p.loadURDF("kuka_iiwa/model.urdf")

# Simulation
while True:
    p.stepSimulation()
    time.sleep(1./240.)
```

**Key Features**:
- Direct Python API
- URDF support
- Visual debugging (GUI, trajectories, forces)
- Camera rendering (rgbd, segmentation)
- Ray tracing for collision
- VR support

**Virtual JT Robot Example**:
```python
# Kuka robot
kuka = p.loadSDF("kuka_iiwa/model.sdf")[0]
joints = [p.getJointInfo(kuka, i) for i in range(p.getNumJoints(kuka))]
```

**Citation**: Coumans, E., & Bai, Y. (2016-2024). [PyBullet, a Python module for physics simulation](https://pybullet.org). GitHub.

---

### 3.4 CoppeliaSim (V-REP)

- **Website**: https://www.coppeliarobotics.com
- **Formerly**: V-REP (Virtual Robot Experimentation Platform)
- **License**: Educational, Professional
- **ROS Support**: `vrep_ros_bridge`, `rosbridge`

**Key Features**:
- Multiple physics engines (Bullet, ODE, Newton, Vortex)
- Built-in robot models (ABB, KUKA, Universal Robots, etc.)
- Scene objects (shapes, joints, sensors)
- Remote API (Python, C++, MATLAB)
- Child scripts for robot behavior
- Path planning (OMPL, RRT)

**CoppeliaSim vs Gazebo**:
| Feature | CoppeliaSim | Gazebo |
|---------|-------------|--------|
| Ease of use | Higher | Lower |
| Physics accuracy | Good | Good |
| ROS integration | Via bridge | Native |
| Customization | Lua scripts | Plugins |
| Cost | Commercial | Free |

---

### 3.5 NVIDIA Isaac Sim & Isaac Gym

#### Isaac Sim
- **Website**: https://developer.nvidia.com/isaac-sim
- **Documentation**: https://docs.omniverse.nvidia.com/isaacsim/
- **Platform**: Omniverse
- **Physics**: PhysX 5
- **Rendering**: RTX ray tracing

**Key Features**:
- Photorealistic rendering
- Sensor simulation (cameras, LiDAR, IMU, GPS)
- ROS/ROS 2 connectors
- Sensor/actor RPC APIs
- CAD import (URDF, USD)
- Multi-robot simulation

**Installation**:
```bash
# Via NVIDIA NGC container
docker pull nvcr.io/nvidia/isaac-sim:latest

# Standalone (after installing NVIDIA Driver)
./NVIDIA-Omniverse-KickStart-IsaacSim-2023.1.1.0.run
```

**ROS 2 Integration**:
```bash
# ROS 2 Humble with Isaac Sim
docker run --name isaac-sim --runtime=nvidia \
    -e ROS_DOMAIN_ID=42 \
    nvcr.io/nvidia/isaac-sim:latest
```

#### Isaac Gym
- **Website**: https://developer.nvidia.com/isaac-gym
- **Description**: GPU-accelerated physics for reinforcement learning
- **Key Feature**: Parallel training on single GPU (thousands of environments)

**Use Cases**:
- Training policies for ANYmal, humanoid, shadow hand
- Domain randomization at scale
- Pre-training before sim-to-real

**Environment Setup**:
```python
import isaacgym
from isaacgym import gymapi
from isaacgym import gymutil

# Create simulation
gym = gymapi.acquire_gym()
sim = gym.create_sim(0, 0, gymapi.SIM_PHYSX)

# Load asset
asset = gym.load_urdf(sim, "/urdf/robot.urdf", pose)
```

---

### 3.6 Webots

- **Website**: https://www.cyberbotics.com
- **GitHub**: https://github.com/cyberbotics/webots
- **Documentation**: https://cyberbotics.com/doc/guide
- **License**: Apache 2 (open-source), Commercial
- **ROS Support**: ROS 2 via `webots_ros2` package

**Key Features**:
- Pre-built robot library (e-puck, Thymio, PR2, TurtleBot, etc.)
- Supervisor mode for programatic control
- Webots API (Python, C++, Java, MATLAB)
- PROTO (parameterized models)
- Cross-platform (Linux, Windows, macOS)
- STEM education focus

**Pre-built Robots**:
| Robot | Type | DOF |
|-------|------|-----|
| e-puck | differential drive | 2 |
| Thymio II | differential drive | 2 |
| PR2 | humanoid arms | 7 |
| TurtleBot 3 | differential drive | 2 |
| Atlas | humanoid | 32 |
| ANYbotics ANYmal | quadruped | 12 |

**Citation**: Michel, O. (2004). [Cyberbotics' Webots: a professional simulation tool formobile robotics](https://www.researchgate.net/publication228867914). SIMPAR 2004.

---

### 3.7 AirSim

- **Website**: https://microsoft.github.io/AirSim/
- **GitHub**: https://github.com/microsoft/AirSim
- **Platform**: Unreal Engine
- **Status**: Archived (maintenance mode since 2021)

**Use Cases**:
- Drone simulation (quadcopter, fixed-wing)
- Self-driving car simulation
- Multi-vehicle coordination

**Key Features**:
- Pixhawk SITL support
- ROS/ROS 2 integration
- Python API for control
- Sensor APIs (camera, IMU, GPS, LiDAR)
- Weather and time-of-day effects

**Note**: Microsoft shifted focus to Project AirSim (now closed) and Drone Warfare. AirSim is in maintenance mode.

---

### 3.8 Unity ML Agents

- **Website**: https://unity.com/machine-learning/unity-ml-agents
- **GitHub**: https://github.com/Unity-Technologies/ml-agents
- **Documentation**: https://unity-technologies.github.io/ml-agents/
- **Platform**: Unity Engine

**Key Features**:
- Reinforcement learning (PPO, SAC, MA-POCA)
- Imitation learning
- Neuroevolution
- Multi-agent training
- Built-in environments (3D ball, crawler, walker, hockey)

**Installation**:
```bash
pip install mlagents==20.0.0
```

**Training**:
```bash
mlagents-learn config/ppo/3DBall.yaml --env=3DBall
```

**ROS 2 Integration**:
- `unity_robotics_demo` packages
- ROS 2 TCP/UDP bridge

---

### 3.9 Raisim

- **Website**: https://raisim.com
- **GitHub**: https://github.com/raisimTech/raisimUnityHelper
- **Description**: High-fidelity contact simulation for legged robots

**Key Features**:
- Async simulation
- GPU support
- RaisoGym wrapper for RL
- Industrial legged robots

**Products**:
| Product | Description |
|---------|-------------|
| RaiSim | Physics engine |
| RaisimUnity | Unity integration |
| RaisimGym | RL training wrapper |

---

### 3.10 Other Simulators

#### MORSE (Modular OpenRobots Simulation Engine)
- **GitHub**: https://github.com/morse-simulator/morse
- **Platform**: Blender Game Engine
- **Status**: Unmaintained since ~2017
- **Note**: Replaced by more active simulators

#### Neuronoids
- **Website**: https://www.neuronh.com
- **Description**: Commercial robot arm simulator

#### RoboDK
- **Website**: https://robodk.com
- **Description**: Commercial robot arm simulation and offline programming

#### KUKA Sim Pro
- **Website**: https://www.kuka.com
- **Description**: KUKA-specific robot simulation

#### ABB RobotStudio
- **Website**: https://new.abb.com/products/robotics/robotstudio
- **Description**: ABB robot simulation and offline programming

#### FANUC ROBOGUIDE
- **Website**: https://www.fanucamerica.com
- **Description**: FANUC robot simulation

---

## 4. Robot Description Formats

### 4.1 URDF (Unified Robot Description Format)

- **Specification**: https://wiki.ros.org/urdf
- **XSD Schema**: https://raw.githubusercontent.com/ros/urdfdom/master/xsd/urdf.xsd
- **Tools**: `xacro` for macro processing

**Basic Structure**:
```xml
<?xml version="1.0"?>
<robot name="my_robot">
  <!-- Links -->
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1 1 1"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <box size="1 1 1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>

  <!-- Joints -->
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="10"/>
  </joint>
</robot>
```

**Joint Types**:
| Type | Description | Axes |
|------|-------------|------|
| `revolute` | Rotation, limited | 1 |
| `continuous` | Rotation, unlimited | 1 |
| `prismatic` | Translation | 1 |
| `fixed` | No motion | 0 |
| `planar` | 2D plane | 3 |
| `floating` | 6DOF free | 6 |

**Tools**:
```bash
# Check URDF for errors
check_urdf robot.urdf

# Use xacro
xacro robot.urdf.xacro > robot.urdf

# View in RViz
ros2 run urdf_tutorial display.launch.py model:=robot.urdf
```

### 4.2 SDF (Simulation Description Format)

- **Specification**: http://sdformat.org
- **Current Version**: SDF 1.9
- **Used by**: Gazebo (classic and sim)

**Basic Structure**:
```xml
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="my_robot">
    <static>false</static>
    <link name="base_link">
      <pose>0 0 0.5 0 0 0</pose>
      <inertial>
        <mass>1.0</mass>
        <inertia>
          <ixx>1</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>1</iyy><iyz>0</iyz>
          <izz>1</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry>
          <box>
            <size>1 1 1</size>
          </box>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <box>
            <size>1 1 1</size>
          </box>
        </geometry>
      </visual>
    </link>
    <joint name="joint1" type="revolute">
      <parent>base_link</parent>
      <child>arm_link</child>
      <axis>
        <xyz>0 0 1</xyz>
      </axis>
    </joint>
  </model>
</sdf>
```

**Key Differences URDF vs SDF**:
| Feature | URDF | SDF |
|---------|------|-----|
| Multi-robot | No | Yes |
| Plugins | Limited | Full |
| World elements | No | Yes |
| Physics | Basic | Full |
| ROS native | Yes | Via conversion |

### 4.3 XACRO

Xacro provides macros and constants for URDF.

**Xacro Features**:
```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- Constants -->
  <xacro:property name="PI" value="3.1415926535897931"/>
  <xacro:property name="width" value="0.2"/>
  <xacro:property name="body_mass" value="1.0"/>

  <!-- Macro -->
  <xacro:macro name="box_inertia" params="m w h d">
    <inertial>
      <mass value="${m}"/>
      <inertia ixx="${m/12*(h*h+d*d)}" ixy="0" ixz="0"
               iyy="${m/12*(w*w+d*d)}" iyz="0"
               izz="${m/12*(w*w+h*h)}"/>
    </inertial>
  </xacro:macro>

  <!-- Usage -->
  <link name="box">
    <visual>
      <geometry>
        <box size="${width} ${2*width} ${3*width}"/>
      </geometry>
    </visual>
    <xacro:box_inertia m="${body_mass}" w="${width}"
                       h="${2*width}" d="${3*width}"/>
  </link>
</robot>
```

**Processing**:
```bash
# Convert xacro to urdf
xacro model.xacro > model.urdf

# In launch files (ROS 2)
from launch_ros.substitutions import FindPackageShare
from xacro import process_file

xacro_file = FindPackageShare('pkg') + '/urdf/robot.xacro'
doc = process_file(xacro_file)
robot_desc = doc.toprettyxml(indent='  ')
```

---

## 5. Sensor Simulation

### Camera Simulation

#### RGB Camera
```xml
<!-- Gazebo sensor -->
<sensor type="camera" name="camera">
  <update_rate>30</update_rate>
  <camera name="head">
    <horizontal_fov>1.39626</horizontal_fov>
    <image>
      <width>640</width>
      <height>480</height>
      <format>R8G8B8</format>
    </image>
    <clip>
      <near>0.02</near>
      <far>300</far>
    </clip>
  </camera>
  <plugin name="camera_plugin" filename="libgazebo_ros_camera.so">
    <frame_name>camera_link</frame_name>
    <ros_topic_name>/camera/image_raw</ros_topic_name>
  </plugin>
</sensor>
```

#### Depth Camera
```xml
<sensor type="depth" name="depth_camera">
  <camera>
    <image>
      <width>640</width>
      <height>480</height>
    </image>
    <clip>
      <near>0.1</near>
      <far>10</far>
    </clip>
  </camera>
  <plugin filename="libgazebo_ros_depth_camera.so">
    <ros_topic_name>/depth/image_raw</ros_topic_name>
  </plugin>
</sensor>
```

#### Stereo Camera
```xml
<sensor type="multicamera" name="stereo">
  <camera name="left">
    <pose>0 -0.1 0 0 0 0</pose>
    <!-- ... -->
  </camera>
  <camera name="right">
    <pose>0 0.1 0 0 0 0</pose>
    <!-- ... -->
  </camera>
</sensor>
```

### LiDAR Simulation

#### 2D LiDAR (Gazebo)
```xml
<sensor type="ray" name="laser">
  <pose>0 0 0 0 0 0</pose>
  <visualize>true</visualize>
  <update_rate>10</update_rate>
  <ray>
    <scan>
      <horizontal>
        <samples>720</samples>
        <resolution>1</resolution>
        <min_angle>-3.14159</min_angle>
        <max_angle>3.14159</max_angle>
      </horizontal>
    </scan>
    <range>
      <min>0.1</min>
      <max>30</max>
      <resolution>0.01</resolution>
    </range>
    <noise>
      <type>gaussian</type>
      <mean>0</mean>
      <stddev>0.01</stddev>
    </noise>
  </ray>
  <plugin name="laser_plugin" filename="libgazebo_ros_ray_sensor.so">
    <ros_topic_name>/scan</ros_topic_name>
    <frame_name>laser_link</frame_name>
  </plugin>
</sensor>
```

#### 3D LiDAR (Gazebo Sim / Isaac Sim)
- Point cloud generation via ray casting
- Intensity return simulation
- Multiple returns for foliage

### IMU Simulation

```xml
<sensor type="imu" name="imu">
  <always_on>true</always_on>
  <update_rate>100</update_rate>
  <imu>
    <angular_velocity>
      <x>
        <noise type="gaussian">
          <mean>0</mean>
          <stddev>0.0002</stddev>
        </noise>
      </x>
      <!-- y, z same -->
    </angular_velocity>
    <linear_acceleration>
      <x>
        <noise type="gaussian">
          <mean>0</mean>
          <stddev>0.017</stddev>
        </noise>
      </x>
      <!-- y, z same -->
    </linear_acceleration>
  </imu>
  <plugin filename="libgazebo_ros_imu_sensor.so">
    <ros_topic_name>/imu</ros_topic_name>
  </plugin>
</sensor>
```

### Force/Torque Sensor

```xml
<sensor type="force_torque" name="ft_sensor">
  <force_torque>
    <frame>child</frame>
    <measure_dir>child_to_parent</measure_dir>
  </force_torque>
  <update_rate>100</update_rate>
</sensor>
```

### Contact Sensor

```xml
<sensor type="contact" name="contact">
  <contact>
    <collision>collision_link_name</collision>
  </contact>
  <plugin filename="libgazebo_ros_bumper.so">
    <ros_topic_name>/contacts</ros_topic_name>
  </plugin>
</sensor>
```

---

## 6. ROS/ROS2 Integration

### Gazebo + ROS (Classic)

```bash
# Install
sudo apt install ros-humble-gazebo-*

# Launch with robot
ros2 launch gazebo_ros gazebo.launch.py

# Or with robot state publisher
ros2 launch robot_state_publisher robot_state_publisher.launch.py
```

**Gazebo ROS Packages**:
| Package | Description |
|---------|-------------|
| `gazebo_ros` | Core integration |
| `gazebo_msgs` | Gazebo messages and services |
| `gazebo_plugins` | Sensor and actuator plugins |
| `gazebo_ros_control` | Hardware interface |
| `gazebo_ros_dynamics` | Dynamic reconfig |

### Gazebo + ROS 2

**Launch File Example**:
```python
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s',
             'libgazebo_ros_factory.so'],
        output='screen')

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'robot',
                   '-topic', 'robot_description'],
        output='screen')

    return LaunchDescription([gazebo, spawn_entity])
```

### Isaac Sim + ROS 2

```bash
# Connect Isaac Sim to ROS 2
# In Isaac Sim, enable "ROS 2 Bridge" plugin

# Or via Docker
docker run --gpus all -it \
    --env ROS_DOMAIN_ID=42 \
    nvcr.io/nvidia/isaac-sim:latest
```

### PyBullet + ROS

```python
# Use PyBullet for physics, ROS for communication
import rospy
from sensor_msgs.msg import JointState

def joint_state_callback(msg):
    # Apply joint commands from ROS
    for i, name in enumerate(msg.name):
        pybullet.setJointMotorControl2(
            robot, joint_idx,
            controlMode=pybullet.POSITION_CONTROL,
            targetPosition=msg.position[i])
```

---

## 7. Reinforcement Learning Environments

### DeepMind Control Suite
- **GitHub**: https://github.com/deepmind/dm_control
- **Physics**: MuJoCo
- **Citation**: Tassa, Y., et al. (2018). [DeepMind Control Suite](https://arxiv.org/abs/1801.00690)

```python
from dm_control import suite

# Load environment
env = suite.load('domain_name', 'task_name')
action_spec = env.action_spec()

# Run
while timesteps < max_timesteps:
    action = policy()
    timestep = env.step(action)
```

### RL Bench
- **GitHub**: https://github.com/stepjam/RLBench
- **Physics**: PyBullet
- **Citation**: James, S., et al. (2020). [RLBench: The Robot Learning Benchmark](https://arxiv.org/abs/1909.12271)
- **Tasks**: 100+ manipulation tasks

### Stable Baselines3
- **GitHub**: https://github.com/DLR-RM/stable-baselines3
- **Physics**: PyBullet, custom environments
- **Algorithms**: PPO, SAC, A2C, TD3, DDPG, HER

```python
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env

# Train
model = PPO("MlpPolicy", env, verbose=1)
model.learn(total_timesteps=100000)

# Evaluate
obs = env.reset()
for _ in range(1000):
    action, _ = model.predict(obs)
    obs, _, _, _ = env.step(action)
```

### PyBullet Gym
- **GitHub**: https://github.com/benelot/pybullet-gym
- **Robots**: Minitaur, Walker, manipulation tasks

### Isaac Gym Environments
- **IsaacGymEnvs**: https://github.com/NVIDIA-Omniverse/IsaacGymEnvs
- **IsaacGymManipulation**: https://github.com/NVIDIA-Omniverse/IsaacGymManipulation

---

## 8. Sim-to-Real Transfer

### Domain Randomization

#### Foundational Paper
**Tobin et al. (2017)** — Domain Randomization
- **Citation**: Tobin, J., et al. (2017). [Domain randomization for transferring deep neural networks to robots](https://arxiv.org/abs/1703.06907). IROS 2017.
- **Link**: https://arxiv.org/abs/1703.06907
- **Key Insight**: Randomize textures, lighting, camera parameters in simulation to train policies that generalize to reality.

#### CAD2RL
- **Citation**: Sadeghi, F., & Levine, S. (2016). [CAD2RL: Real single-image flight without a single real image](https://arxiv.org/abs/1611.04201). arXiv.
- **Key Insight**: Train collision avoidance policy entirely in simulation with randomized rendering.

#### Sim-to-Real with Transporter Networks
- **Citation**: James, S., et al. (2019). [Transferring end-to-end visuomotor control from simulation to real world](https://arxiv.org/abs/1810.01257). CoRL 2017 (Best Paper).

### Key Sim-to-Real Techniques

| Technique | Description | Papers |
|-----------|-------------|--------|
| **Domain Randomization** | Randomize sim parameters | Tobin 2017, Sadeghi 2016 |
| **Domain Adaptation** | Align sim/real feature distributions | Bousmalis 2017 |
| **System Identification** | Tune sim to match real | Mordatch 2015 |
| **Curriculum Learning** | Progressive difficulty | Florensa 2017 |
| **Teacher-Student** | Transfer from sim to real | Rao 2020 |

### Papers & Implementations

| Paper | Venue | Link |
|-------|-------|------|
| Domain Randomization (Tobin 2017) | IROS 2017 | https://arxiv.org/abs/1703.06907 |
| CAD2RL (Sadeghi 2016) | arXiv | https://arxiv.org/abs/1611.04201 |
| Sim-to-Real (James 2019) | CoRL 2017 | https://arxiv.org/abs/1810.01257 |
| PPO (Schulman 2017) | arXiv | https://arxiv.org/abs/1707.06347 |
| SAC (Haarnoja 2018) | ICML 2018 | https://arxiv.org/abs/1801.01290 |
| RL Bench (James 2020) | IROS 2020 | https://github.com/stepjam/RLBench |
| DeepMind Control Suite | arXiv 2018 | https://arxiv.org/abs/1801.00690 |

---

## 9. Model Databases & Repositories

### Gazebo Model Database
- **GitHub**: https://github.com/gazebosim/gazebo-classic-models
- **Website**: https://app.gazebosim.org
- **Models**: 1000+ robots, sensors, buildings

### Robotis Models
- **GitHub**: https://github.com/ROBOTIS-GIT/robotis_xelnetwork
- **Models**: Dynamixel-based robots, OpenCR

### Universal Robots Models
- **GitHub**: https://github.com/ros-industrial/universal_robot
- **Models**: UR3, UR5, UR10, UR16e

### Fetch Robotics
- **GitHub**: https://github.com/ fetchrobotics/fetch_ros
- **Models**: Freight, Fetch

### Rethink Robotics (Sawyer)
- **GitHub**: https://github.com/RethinkRobotics

### Franka Emika (Panda)
- **GitHub**: https://github.com/frankaemika/franka_ros
- **Models**: Panda, Franka Hand

### Husky (Clearpath)
- **GitHub**: https://github.com/husky
- **Models**: Husky UGV, W440

### Jackal (Clearpath)
- **GitHub**: https://github.com/jackal
- **Models**: Jackal UGV

---

## 10. Awesome Lists & Resources

### Awesome Robotics Libraries
- **GitHub**: https://github.com/js-realtime/awesome-robotics-libraries
- **Sections**: Simulation, SLAM, Control, ROS

### Awesome Sim-to-Real
- **GitHub**: https://github.com/厅沧海/awesome-sim-to-real
- **Description**: Papers, code, and resources for sim-to-real transfer

### Awesome Gazebo
- **GitHub**: https://github.com/ RoboticSim/awesome-gazebo
- **Description**: Gazebo plugins, models, tutorials

### Awesome Robot Learning
- **GitHub**: https://github.com/tanyeeeu/awesome-robot-learning
- **Description**: RL for robotics including simulation

### ROS/ROS2 Simulation
- **ROS Wiki Gazebo**: https://wiki.ros.org/gazebo
- **ROS 2 Gazebo**: https://gazebosim.org/docs
- **awesome-ros2**: https://github.com/fkromer/awesome-ros2

---

## 11. Benchmarking & Comparison

### Physics Fidelity

| Simulator | Contact Model | Friction | Joint Limits | Accuracy |
|-----------|--------------|----------|--------------|----------|
| MuJoCo | Hick's (LCP) | Cone | Hard + softness | Highest |
| PhysX | impulse | Pyramid/Cone | Hard | High |
| Bullet | impulse + penalty | Cone | Soft | Medium-High |
| ODE | impulse | Cone | Hard | Medium |
| Simbody | constraint | Cone | Hard | High |

### Real-Time Factor

| Simulator | Typical RTF | GPU Support |
|-----------|-------------|-------------|
| Isaac Sim | ~1.0 (GPU) | Yes |
| Isaac Gym | ~1000 envs/GPU | Yes |
| PyBullet | ~0.5-1.0 | Limited |
| Gazebo | ~0.3-1.0 | Via rendering |
| MuJoCo | ~0.5-2.0 | No |

### Selection Guide

| Use Case | Recommended Simulator |
|----------|---------------------|
| **Manipulation RL** | MuJoCo, Isaac Gym |
| **Legged Locomotion** | Raisim, Isaac Gym, PyBullet |
| **Autonomous Vehicles** | AirSim, CARLA, Isaac Sim |
| **Indoor Navigation** | Gazebo, Webots |
| **Manipulation** | Gazebo, CoppeliaSim |
| **Industrial Arms** | CoppeliaSim, RobotStudio |
| **SLAM** | Gazebo, Isaac Sim |

---

## 12. Key Papers & Citations

1. Koenig, N., & Howard, A. (2004). [Design and use paradigms for Gazebo, an open-source multi-robot simulator](https://gazebosim.org/docs). IROS 2004.

2. Todorov, E., Erez, T., & Tassa, Y. (2012). [MuJoCo: A physics engine for model-based control](https://arxiv.org/abs/1201.9564). IROS 2012.

3. Coumans, E., & Bai, Y. (2016-2024). [PyBullet, a Python module for physics simulation](https://pybullet.org). GitHub.

4. Michel, O. (2004). [Cyberbotics' Webots: a professional simulation tool for mobile robotics](https://www.researchgate.net/publication/228867914_Cyberbotics'_Webots_a_professional_simulation_tool_for_mobile_robotics). SIMPAR 2004.

5. Tobin, J., et al. (2017). [Domain randomization for transferring deep neural networks to robots](https://arxiv.org/abs/1703.06907). IROS 2017.

6. Sadeghi, F., & Levine, S. (2016). [CAD2RL: Real single-image flight without a single real image](https://arxiv.org/abs/1611.04201). arXiv.

7. James, S., et al. (2019). [Transferring end-to-end visuomotor control from simulation to real world](https://arxiv.org/abs/1810.01257). CoRL 2017.

8. Schulman, J., et al. (2017). [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347). arXiv.

9. Haarnoja, T., et al. (2018). [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning](https://arxiv.org/abs/1801.01290). ICML 2018.

10. Tassa, Y., et al. (2018). [DeepMind Control Suite](https://arxiv.org/abs/1801.00690). arXiv.

11. James, S., et al. (2020). [RLBench: The Robot Learning Benchmark](https://arxiv.org/abs/1909.12271). IROS 2020.

12. Zheng, S., et al. (2023). [Nav2 v2: A Centralized Then Distributed Navigation System](https://arxiv.org/abs/2309.16787). arXiv.

---

## Quick Reference

### Command Summary

```bash
# Gazebo
gazebo                              # GUI
gz sim                              # Gazebo Sim
gz model -l                         # List models

# URDF
check_urdf robot.urdf               # Validate URDF
xacro robot.xacro > robot.urdf      # Convert xacro

# MuJoCo
mujoco.viewer.launch(model)         # Python viewer

# PyBullet
python -m pybullet_envs.entry_point   # Gym environments

# Isaac Gym
./../isaacgym/python/rl_games/train.py --env=FrankaCubeStack
```

### Simulator Selection by Platform

| Platform | ROS 1 | ROS 2 | RL | Physics Accuracy |
|----------|-------|-------|----|-----------------|
| **Gazebo** | Native | Native | Via gym | High |
| **MuJoCo** | Via bindings | Via bindings | Best | Highest |
| **PyBullet** | Via bindings | Via bindings | Very Good | Medium |
| **Isaac Sim** | Via bridge | Native | Good | High |
| **Webots** | Via bridge | Via bridge | Limited | High |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, ros_2.md*
