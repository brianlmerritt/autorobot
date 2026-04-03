# Medical Robotics — Comprehensive Research

A detailed technical reference covering surgical robotics, rehabilitation robotics, assistive devices, medical imaging integration, and emerging therapeutic robots.

---

## Table of Contents

1. [Introduction to Medical Robotics](#1-introduction-to-medical-robotics)
   - [1.1 History and Milestones](#11-history-and-milestones)
   - [1.2 Classification](#12-classification)
2. [Surgical Robotics](#2-surgical-robotics)
   - [2.1 Master-Slave Architecture](#21-master-slave-architecture)
   - [2.2 Remote Center of Motion](#22-remote-center-of-motion)
   - [2.3 da Vinci Surgical System](#23-da-vinci-surgical-system)
   - [2.4 Laparoscopic Robots](#24-laparoscopic-robots)
3. [Rehabilitation Robotics](#3-rehabilitation-robotics)
   - [3.1 Exoskeletons](#31-exoskeletons)
   - [3.2 Prosthetic Limbs](#32-prosthetic-limbs)
   - [3.3 Gait Training](#33-gait-training)
   - [3.4 Hand Therapy](#34-hand-therapy)
4. [Assistive Robotics](#4-assistive-robotics)
   - [4.1 Mobility Aids](#41-mobility-aids)
   - [4.2 Social Robots](#42-social-robots)
   - [4.3 Daily Living Aids](#43-daily-living-aids)
5. [Medical Imaging Integration](#5-medical-imaging-integration)
   - [5.1 Image-Guided Robotics](#51-image-guided-robotics)
   - [5.2 MRI-Compatible Robotics](#52-mri-compatible-robotics)
   - [5.3 Ultrasound Robotics](#53-ultrasound-robotics)
6. [Targeted Therapy and Drug Delivery](#6-targeted-therapy-and-drug-delivery)
   - [6.1 Catheter Robotics](#61-catheter-robotics)
   - [6.2 Targeted Ablation](#62-targeted-ablation)
   - [6.3 Nanorobotics](#63-nanorobotics)
7. [Key Platforms and Commercial Systems](#7-key-platforms-and-commercial-systems)
8. [Software and Control](#8-software-and-control)
9. [Safety and Regulations](#9-safety-and-regulations)
10. [Research Labs and Academic Groups](#10-research-labs-and-academic-groups)
11. [Key Papers and GitHub Repositories](#11-key-papers-and-github-repositories)

---

## 1. Introduction to Medical Robotics

### 1.1 History and Milestones

| Year | Milestone | Significance |
|------|-----------|--------------|
| **1985** | PUMA 560 neurosurgery | First robot-assisted surgery |
| **1988** | ROBODOC | First orthopedic hip replacement |
| **1990** | AESOP (Computer Motion) | First FDA-cleared surgical robot |
| **1994** | da Vinci prototype | Telepresence surgery begins |
| **1997** | Cyberknife | Radiosurgery system |
| **2000** | da Vinci FDA clearance | Commercial surgical robotics |
| **2001** | ZEUS system | Remote surgery (Lindbergh) |
| **2004** |RIO (MAKO) | Orthopedic navigation |
| **2010** | Raven | Research surgical robot |
| **2012** | Soft tissue navigation | Image-guided soft tissue |
| **2018** | Versius | CMR Surgical commercial |
| **2020** | Monarch (Auris) | Bronchoscopy robot |
| **2023** | Hugo (Medtronic) | General surgery approval |

### 1.2 Classification

**By Application Domain**:

| Category | Description | Examples |
|----------|-------------|----------|
| **Surgical** | Operator-assisted surgery | da Vinci, Mako |
| **Rehabilitation** | Motor recovery | Exoskeletons, prosthetics |
| **Assistive** | Physical assistance | Wheelchairs, ADL aids |
| **Diagnostic** | Imaging and sampling | Biopsy robots |
| **Therapeutic** | Treatment delivery | Catheter robots |
| **Research** | Laboratory automation | Pipetting, screening |

**By Interaction Mode**:

| Mode | Description | Safety Concern |
|------|-------------|----------------|
| **Supervised autonomy** | Robot executes, surgeon supervises | Medium |
| **Teleoperation** | Surgeon controls remotely | High |
| **Co-manipulation** | Human and robot share control | Medium |
| **Fully autonomous** | Robot operates independently | High (restricted) |

---

## 2. Surgical Robotics

### 2.1 Master-Slave Architecture

**Principle**: Surgeon operates master controls, robot executes motions at patient site.

```
┌─────────────┐         ┌─────────────┐         ┌─────────────┐
│   Master    │────────▶│   Control   │────────▶│    Slave    │
│  (Console)  │         │   System    │         │   (Robot)   │
└─────────────┘         └─────────────┘         └─────────────┘
      │                        │                       │
      │                        ▼                       │
      │                ┌─────────────┐                 │
      │                │   Sensing   │                 │
      │                │  (Haptic)   │                 │
      │                └─────────────┘                 │
      │                        │                       │
      └────────────────────────┴───────────────────────┘
                    Force Feedback
```

**Control Modes**:

| Mode | Description | Latency Tolerance |
|------|-------------|------------------|
| **Position control** | Master Δ = Slave Δ | < 50 ms |
| **Rate control** | Velocity proportional to displacement | < 100 ms |
| **Scale factor** | 1:1 to 5:1 (or 10:1) motion scaling | Variable |

**Motion Scaling**:
```python
# Master input: Δm
# Slave output: Δs = scale_factor * Δm

# Typical scale factors:
SCALE_FACTOR_TREMOR = 0.1   # 10:1 for tremor reduction
SCALE_FACTOR_FINE = 1.0     # 1:1 for gross positioning
SCALE_FACTOR_MACRO = 5.0    # 5:1 for gross positioning
```

### 2.2 Remote Center of Motion

**RCM Constraint**: Tool must pivot about a fixed point in space (entry incision).

```
        ▲
        │ Shaft
        │
    ────┼──── Pivot point (RCM)
        │
        ▼
      Tool
```

**Mechanisms**:

| Mechanism | Description | Pros/Cons |
|-----------|-------------|-----------|
| **Parallel** | 4-bar mechanism | High stiffness / Limited workspace |
| **Serial + constraint** | Serial + remote pivot link | Large workspace / Lower stiffness |
| **Active RCM** | Software-controlled constraint | Flexible / Requires control |

**RCM Kinematics**:
```python
# RCM constraint: Tool tip and shaft satisfy
# ||p_tip - p_rcm|| = L  (constant shaft length)
# Tool always passes through RCM point

# Constraints on motion:
# 1. Translation along shaft axis (constrained)
# 2. Rotation about shaft axis
# 3. Cone angle rotation (limited)

# RCM position feedback from:
# - Direct measurement (if accessible)
# - Derived from joint encoders + geometry
```

### 2.3 da Vinci Surgical System

**Architecture**:
| Component | Description |
|-----------|-------------|
| **Surgeon console** | 3D vision, master controls, pedals |
| **Patient-side cart** | 4 robotic arms, instruments |
| **Vision system** | Dual-channel 3D laparoscope |
| **EndoWrist instruments** | 7 degrees of freedom |

**EndoWrist Instruments**:
```
DOF Breakdown:
- Grasper/cutter: 4 DOF wrist + 1 DOF jaw
- Camera: 4 DOF (camera controller)
- Total: 7 DOF per instrument

EndoWrist types:
- Prograsp (tissue handling)
- Cadiere (fine dissection)
- Bipolar (coagulation)
- Monopolar cautery
- Needle driver
- Scissors
```

**Control System**:
```python
# Intuitive motion ( clutching):
# - Operator hand position maps to instrument tip position
# - Reorientation without repositioning hand

# Tremor filtering:
# F_filtered = F_raw - F_tremor
# F_tremor extracted via bandpass (8-12 Hz)

# Collision avoidance:
# Virtual walls prevent instruments colliding outside patient
```

**da Vinci Models**:

| Model | Year | Arms | Features |
|-------|------|------|----------|
| **Standard** | 1999 | 3 | Original |
| **S** | 2006 | 3 | Dual console, HD |
| **Si** | 2009 | 3 | 3D HD, da Vinci Connect |
| **Xi** | 2014 | 4 | Flexible docking, overhead |
| **X** | 2017 | 4 | Simplified, smaller |
| **SP** | 2018 | 4 | Single-port (SP) |
| **Hugo** | 2022 | 4 | Medtronic (competitor) |

### 2.4 Laparoscopic Robots

**Laparoscopic-Specific Challenges**:

| Challenge | Issue | Solution |
|-----------|-------|---------|
| **RCM constraint** | Tool pivots at incision | RCM mechanisms |
| **Limited port** | Entry through small incision | Articulated instruments |
| **2D-to-3D** | Loss of depth perception | Stereo endoscopy |
| **Tool interference** | Instruments collide outside body | Software constraints |
| **Eye-hand alignment** | Mismatched view and tool | Console positioning |

**Other Surgical Robot Systems**:

| System | Company | Application | GitHub/Link |
|--------|---------|------------|-------------|
| **ZEUS** | formerly Computer Motion | Laparoscopic | Discontinued |
| **AESOP** | Computer Motion | Camera holder | Discontinued |
| **Senhance** | Asensus | Laparoscopic | Commercial |
| **Versius** | CMR Surgical | Laparoscopic | https://cmrsurgical.com |
| **Hugo** | Medtronic | General surgery | Commercial |
| **Mako** | Stryker | Orthopedic | https://www.stryker.com |
| **Rosa** | Zimmer Biomet | Spine/brain | https://www.zimmerbiomet.com |
| **ExcelsiusGPS** | Globus Medical | Spine | https://www.globusmedical.com |
| **Monarch** | Auris/Johnson&Johnson | Bronchoscopy | https://www.aurishealth.com |
| **Ion** | Intuitive | Lung biopsy | https://www.intuitive.com |
| **Dextrus** | Omni | Research | https://www.omnibotics.com |

---

## 3. Rehabilitation Robotics

### 3.1 Exoskeletons

**Exoskeleton Categories**:

| Category | Description | Examples |
|----------|-------------|----------|
| **Lower limb** | Legs, gait assistance | HAL, Ekso, ReWalk |
| **Upper limb** | Arms, shoulder | Armin, Maven |
| **Full body** | Complete body | Hybrid Assistive Limb |
| **Hand** | Fingers, wrist | Hand of SO(3) |

**Lower Limb Exoskeletons**:

| System | Developer | Application | Features |
|--------|-----------|-------------|----------|
| **HAL** | Cyberdyne (Japan) | Gait assistance | EMG-based intent |
| **Ekso GT** | Ekso Bionics | Rehabilitation | Variable assist |
| **ReWalk** | ReWalk Robotics | Paraplegia | FDA approved |
| **Indego** | Parker Hannifin | Paraplegia | Wearable |
| **Walk Again** | Various | Research | Training |
| **ANY exoskeleton** | Various | Research | Modular |

**Control Strategies**:

| Strategy | Description | Sensor Input |
|----------|-------------|--------------|
| **Pre-programmed** | Fixed gait pattern | None |
| **Event-based** | Phase detection triggers | Foot switches |
| **EMG-based** | Muscle activity indicates intent | Surface EMG |
| **IMU-based** | Body tilt/orientation | IMU |
| **Hybrid** | Combines above | Multiple |

**EMG-Driven Control**:
```python
# Surface EMG from leg muscles
emg_features = extract_features(emg_signal)  # RMS, MAV, FFT

# Map EMG to joint torque
torque_command = Σ w_i * emg_features_i

# Or: Use EMG to detect phase
phase = detect_gait_phase(emg, imu)

# Control law:
tau = Kp * (q_desired - q_actual) + Kd * (dq_desired - dq_actual)
torque = assist_level * tau  # assist_level from EMG intent
```

### 3.2 Prosthetic Limbs

**Prosthetic Categories**:

| Level | Description | Challenge |
|-------|-------------|-----------|
| **Transradial** | Below elbow | Wrist + hand function |
| **Transhumeral** | Above elbow | Elbow + wrist + hand |
| **Transfemoral** | Below knee | Knee + ankle |
| **Transtibial** | Above knee | Ankle function |
| **Partial hand** | Fingers | Fine motor |

**Myoelectric Control**:
```python
# Surface EMG from residual limb muscles
# 2-4 electrode pairs

# Control modes:
# Mode 1: Direct proportional
#   amplitude -> joint velocity

# Mode 2: Cooperative (co-contraction switching)
#   channel 1 = wrist rotate
#   channel 2 = grip open/close
#   co-contract = mode switch

# Mode 3: Pattern recognition
#   Train classifier on EMG patterns
#   Recognize intended motion
#   Output: class probabilities

# Pattern recognition:
# Features: RMS, zero crossings, slope sign changes, waveform length
# Classifier: LDA, SVM, NN
# Accuracy: 80-95% in lab, 70-85% in real-world
```

**Commercial Myoelectric Hands**:

| Hand | Company | DOF | Grip Types | GitHub |
|------|---------|-----|------------|--------|
| **Luanovo** | Luanovo | 1 | 2 | - |
| **Michelangelo** | Ottobock | 2 | 4 | - |
| **i-limb** | Össur | 4 | 24+ | - |
| **bebionic** | RSLSteeper | 4 | 14 | - |
| **Dmerov** | Task | 6 | Multiple | - |

### 3.3 Gait Training

**Gait Training Robots**:

| System | Type | Description |
|--------|------|-------------|
| **Lokomat** | End-effector | H reflex, body weight support |
| **AutoAmbulator** | Exoskeleton | Powered leg exoskeleton |
| **ReoAmbulator** | Therapy | Loops gait pattern |
| **Gait Trainer** | Treadmill | Footplate-based |
| **Andago** | Overhead | Mobile body weight support |

**Gait Phase Detection**:
```python
# Gait cycle: 0% to 100%
# Phases: stance (60%), swing (40%)

# Detection from foot sensors:
stance_detected = foot_pressure > threshold
# or
swing_detected = foot_pressure < threshold

# From IMU (gyroscope):
# Heel strike: significant z-rotation rate change
# Toe off: significant negative z-rotation rate

# Phase estimation:
phase = estimate_phase(gyro, accelerometer, foot_switches)
```

**Body Weight Support (BWS)**:
```python
# Unloading percentage
unload_pct = (weight - support_force) / weight * 100

# Typical: 30-100% BWS during training
# Reduce as patient improves

# Force control:
F_desired = unload_pct * weight
F_actual = from load cell
F_error = F_desired - F_actual
u = PID(F_error)  # adjust lift force
```

### 3.4 Hand Therapy

**Hand Rehabilitation Robots**:

| System | Description | DOF |
|--------|-------------|-----|
| **Hand of SO(3)** | Research platform | 4 |
| **Amadeo** | Tyromotion | 1 linear + grasp |
| **Diego** | Tyromotion | 2 arms + gravity |
| **Armin** | Rehastim | 3 arm |
| **Gloreha** | Idrogen | Hand/sensor |

**Therapy Modes**:

| Mode | Description |
|------|-------------|
| **Passive** | Robot moves patient |
| **Active-assisted** | Patient initiates, robot helps |
| **Active-resisted** | Robot provides resistance |
| **Mirror therapy** | Unaffected hand drives affected |

---

## 4. Assistive Robotics

### 4.1 Mobility Aids

**Smart Wheelchairs**:

| System | Features | Autonomy |
|--------|----------|----------|
| **Power wheelchair** | Base platform | Manual |
| **智能 wheelchair** | Obstacle avoidance | Semi |
| **Autonomous** | Nav, mapping | Full |

**Wheelchair Control**:
```python
# Joystick (standard)
velocity = joystick_position * max_speed

# Head control (for limited mobility)
# Use sip-puff or head motion
# sip = forward
# puff = backward
# head tilt = turn

# Eye gaze
# Look at direction to go
# Blink to confirm

# Brain-computer (BCI)
# EEG patterns -> commands
# P300 oddball, SSVEP
```

**Walking Assistants**:

| Aid | Description | Autonomy |
|-----|-------------|----------|
| **Walker** | Frame with wheels | None |
| **Rollator** | 4-wheel walker | None |
| **Smart walker** | Sensing + partial autonomy | Partial |
| **Exoskeleton** | Powered gait | Full |

### 4.2 Social Robots

**Therapeutic Robots**:

| Robot | Application | Features |
|-------|------------|----------|
| **PARO** | Dementia therapy | Seal robot, interaction |
| **Pepper** | Autism, general | Humanoid, speech |
| **NAO** | Autism therapy | Small humanoid |
| **Jibo** | Social companion | Desktop, screen |
| **Aibo** | Companion | Dog robot |

**Robot-Assisted Therapy**:

| Domain | Robots | Evidence |
|--------|--------|----------|
| **Autism** | NAO, KASPAR | Medium |
| **PTSD** | PARO | Medium |
| **Elderly** | PARO, Pepper | Strong |
| **Physical rehab** | Various | Strong |

### 4.3 Daily Living Aids

**Activities of Daily Living (ADL)**:

| Task | Robot Solution |
|------|-----------------|
| **Eating** | Feeding robot (Bestic) |
| **Drinking** | Active cup holder |
| **Dressing** | Dressing assistant (ongoing research) |
| **Grooming** | Robotic arm + mirror |
| **Toileting** | Toilet assistant (research) |

**Feeding Robots**:
```python
# Commercial: Bestic, Obi
# Operation:
# 1. User indicates desired food item (eye gaze, switch)
# 2. Robot scoops food
# 3. Robot brings to mouth level
# 4. User eats

# Interface options:
# - Single switch (scanning menu)
# - Eye gaze
# - Voice
# - App control
```

---

## 5. Medical Imaging Integration

### 5.1 Image-Guided Robotics

**Modalities**:

| Modality | Role | Challenge |
|----------|------|-----------|
| **CT** | Bones, dense tissue | Radiation |
| **MRI** | Soft tissue | Compatibility |
| **Ultrasound** | Real-time, dynamic | Artifacts |
| **X-Ray/ Fluoroscopy** | Real-time, bones | Radiation |
| **PET** | Metabolic activity | Cost |

**Image Registration**:
```python
# Rigid registration (CT, MRI to patient):
# Find T such that: T * p_patient ≈ p_image

# Methods:
# - Point-based (ICP with fiducials)
# - Surface-based (point clouds)
# - Intensity-based (mutual information)

# Similarity metrics:
# SSD = Σ (I_target - I_source(T(p)))²
# MI = -ΣΣ p(I1,I2) log(p(I1,I2) / (p(I1)*p(I2))
# NCC = correlation between images
```

**Navigation System Architecture**:
```
┌─────────────────────────────────────────────┐
│           Preoperative Plan                  │
│      (Segmented anatomy, target)             │
└─────────────────┬───────────────────────────┘
                  │ Registration
                  ▼
┌─────────────────────────────────────────────┐
│          Intraoperative Tracking             │
│    (Optical/electromagnetic trackers)        │
└─────────────────┬───────────────────────────┘
                  │ Transform
                  ▼
┌─────────────────────────────────────────────┐
│           Robot Control                      │
│   (Navigate to target under guidance)        │
└─────────────────────────────────────────────┘
```

### 5.2 MRI-Compatible Robotics

**MRI Environment Challenges**:

| Challenge | Effect | Solution |
|-----------|--------|----------|
| **Magnetic field** | Attracts ferromagnetic | Non-magnetic materials |
| **RF interference** | Noise in imaging | Shielding, optical |
| **Space constraints** | Bore size limits | Compact mechanisms |
| **Gradient fields** | Forces on conductors | No loops, fiber optics |

**Materials**:
| Material | MRI Compatibility | Use |
|----------|-------------------|-----|
| **Titanium** | Safe | Tools, brackets |
| **PEEK** | Safe | Structural |
| **Brass** | Safe | Bearings |
| **Aluminum** | Safe (static) | Non-ferrous |
| **Steel** | Unsafe | Prohibited |
| **NdFeB magnets** | Unsafe | Prohibited |

**MR-Compatible Robots**:

| System | Application | Developer |
|--------|-------------|-----------|
| **NeuroArm** | Brain surgery | U Calgary |
| **CAS-R-2** | Prostate | Northwestern |
| **SPrint** | Shoulder | IMRIS |
| **Stealth** | Spine | Medtronic |

**Control via Imaging**:
```python
# MR feedback control loop:
# 1. Acquire MR image
# 2. Segment anatomy
# 3. Compute error to target
# 4. Send command to robot
# 5. Repeat at MR frame rate (10-30 Hz)

# Challenges:
# - Slow imaging vs fast control
# - Registration drift
# - Visualization delay compensation
```

### 5.3 Ultrasound Robotics

**Ultrasound-Guided Procedures**:

| Application | Procedure |
|-------------|-----------|
| **Biopsy** | Needle guidance to lesion |
| **Ablation** | Focal point targeting |
| **IV access** | Needle insertion |
| **Cardiac** | Echocardiography |

**Ultrasound Robot Control**:
```python
# Probe positioning:
# - 3 linear + 2 rotational (5 DOF)
# - Force control for contact

# Auto-scanning:
# Planar sweep to cover region
# 3D reconstruction from sweep

# Visual servoing:
# Track anatomy motion (respiration)
# Compensate probe position
```

---

## 6. Targeted Therapy and Drug Delivery

### 6.1 Catheter Robotics

**Cardiac Catheterization**:

| Procedure | Challenge | Robot Solution |
|-----------|-----------|----------------|
| **Ablation** | Precision, reach | Magnetic or tendon |
| **EP mapping** | 3D map of heart | Array catheters |
| **Angioplasty** | Stent placement | Steerable sheath |

**Magnetic Navigation Systems**:
```python
# Stereotaxis Niobe:
# External magnets create field
# Catheter has permanent magnet
# Current in coils adjusts field direction

# Magnetic force:
# F = ∇(μ ⋅ B)  # magnetic moment dot field gradient

# Control:
# B_desired from navigation controller
# Solve for coil currents
# Apply via power amplifiers
```

**Steerable Catheters**:
```python
# Tendon-driven catheter:
# 4 tendons -> independent tip bending
# Each tendon ± 90 deg
# Combined: 360 deg articulation

# Kinematics:
# θ_tip = k * (t1 - t2) / (t1 + t2)  # bend direction
# curvature = k * (t1 + t2) / L  # bend amount
```

### 6.2 Targeted Ablation

**Ablation Modalities**:

| Modality | Energy | Application |
|----------|--------|-------------|
| **Radiofrequency** | Electrical | Cardiac, tumors |
| **Cryo** | Thermal (cold) | Cardiac, prostate |
| **Microwave** | EM | Tumors, lung |
| **Laser** | Optical | Neurology |
| **HIFU** | Acoustic | Uterine, prostate |
| **Irreversible electroporation** | Electrical | Prostate, pancreas |

**HIFU (High-Intensity Focused Ultrasound)**:
```python
# Focused acoustic energy raises temperature
# Target: 60-80 C for ablation

# Control parameters:
# - Frequency (0.5-10 MHz)
# - Intensity (W/cm²)
# - Duration (1-30 sec)
# - Focus depth

# Image guidance:
# MR thermometry for feedback
# Real-time temperature map
```

### 6.3 Nanorobotics

**Drug Delivery Nanobots**:

| Component | Function |
|-----------|----------|
| **Core** | Drug payload |
| **Shell** | Targeting ligand |
| **Propulsion** | Flagella, bubble |
| **Sensor** | Environment detection |
| **Logic** | Release control |

**Targeting Strategies**:
```python
# Passive targeting:
# EPR effect (enhanced permeability)
# Accumulate at tumor via vasculature

# Active targeting:
# Surface antibodies bind to receptors
# Internalization via endocytosis

# Stimuli-responsive:
# pH-sensitive (tumor acidic)
# Temperature-sensitive
# Enzyme-sensitive
# Light-activated
```

**Swarm Drug Delivery**:
```python
# Multi-nanorobot coordination:
# - Magnetic field for navigation
# - Gradient following
# - Swarm formation control

# Collective behavior:
# - Disperse in bloodstream
# - Aggregate at target
# - Coordinated release
```

---

## 7. Key Platforms and Commercial Systems

### Surgical Robotics

| System | Company | Application | Status |
|--------|---------|-------------|--------|
| **da Vinci** | Intuitive Surgical | General laparoscopy | Market leader |
| **Hugo** | Medtronic | General surgery | Approved 2022 |
| **Versius** | CMR Surgical | Laparoscopy | Approved |
| **Senhance** | Asensus | Laparoscopy | Approved |
| **Mako** | Stryker | Orthopedics | FDA approved |
| **Rosa** | Zimmer Biomet | Spine, brain | Approved |
| **ExcelsiusGPS** | Globus Medical | Spine | Approved |
| **Monarch** | Auris/ J&J | Bronchoscopy | Approved |
| **Ion** | Intuitive | Lung biopsy | Approved |
| **Sense4Fit** | Others | Various | Research |

### Rehabilitation

| System | Company | Application |
|--------|---------|-------------|
| **HAL** | Cyberdyne | Lower limb exoskeleton |
| **Ekso GT** | Ekso Bionics | Lower limb |
| **ReWalk** | ReWalk | Lower limb (paraplegia) |
| **Indego** | Parker | Lower limb (paraplegia) |
| **Lokomat** | Hocoma | Gait training |
| **Armin** | Rehastim | Upper limb |
| **Amadeo** | Tyromotion | Hand |
| **i-limb** | Ossur | Myoelectric hand |

### Assistive

| System | Company | Application |
|--------|---------|-------------|
| **Pepper** | SoftBank | Social |
| **PARO** | AIST | Therapeutic |
| **NAO** | SoftBank | Therapeutic |
| **Bestic** | AAT | Feeding |
| **Obi** | Obi Healthy Eating | Feeding |

---

## 8. Software and Control

**ROS in Medical Robotics**:
```bash
# ROS packages for medical robotics:
# - ros2_controllers (robot control)
# - navigation2 (autonomous navigation)
# - moveit2 (motion planning)
# - vision (image processing)
# - tf2 (transforms)

# Safety middleware:
# - ros2_control with safety layers
# - state machine for mode transitions
# - Watchdog for fail-safe
```

**Medical Robot Software Stack**:
```
┌─────────────────────────────────────────────┐
│        High-Level Planning/AI               │
│    (Task planning, navigation)               │
├─────────────────────────────────────────────┤
│        Motion Planning                       │
│        (MoveIt, trajectory optimization)     │
├─────────────────────────────────────────────┤
│        Low-Level Control                     │
│        (Joint controllers, force control)    │
├─────────────────────────────────────────────┤
│        Safety System                          │
│        (Limits, supervision, emergency)       │
└─────────────────────────────────────────────┘
```

**Force Control in Surgery**:
```python
# Impedance control for tissue interaction:
# F = M(x_d - x) + B(ṋ_d - ẋ) + K(x_d - x)

# Where:
# M, B, K = desired inertia, damping, stiffness
# x_d, ṋ_d, ẋ_d = desired position, velocity
# x, ẋ = actual position, velocity

# For soft tissue: low stiffness
# For bone: high stiffness
# For cutting: controlled stiffness
```

---

## 9. Safety and Regulations

**Safety Requirements**:

| Standard | Description | Domain |
|----------|-------------|--------|
| **IEC 60601-1** | Medical electrical safety | General |
| **ISO 13482** | Personal care robot safety | Assistive |
| **IEC 61508** | Functional safety (SIL) | Critical |
| **ISO 14971** | Risk management | Medical devices |
| **FDA 21 CFR 820** | Quality system regulation | US FDA |

**Safety Architecture**:
```python
# Layered safety approach:
# 1. Mechanical limits (hard stops)
# 2. Software limits (workspace constraints)
# 3. Force limits (torque monitoring)
# 4. Velocity limits (slow motions)
# 5. Supervision (watchdog timer)
# 6. Emergency stop (hardware cutoff)

# Fail-safe states:
# - Gravity compensation (passive safe)
# - Brakes engaged (locked)
# - Power off (de-energized)
```

**FDA Approval Pathways**:

| Pathway | Description | Timeline |
|---------|-------------|----------|
| **510(k)** | Substantial equivalence | 3-6 months |
| **PMA** | Premarket approval | 1-2 years |
| **De Novo** | Novel device | 6-12 months |
| **IDE** | Investigational device | For clinical trials |

**Risk Assessment**:
| Hazard | Risk | Mitigation |
|--------|------|------------|
| **Collision** | Tissue damage | Force limiting, sensing |
| **Out of bounds** | Organ puncture | Workspace limits |
| **Loss of control** | Unexpected motion | Dead man switch |
| **Software failure** | Undefined behavior | IEC 62304 |
| **Communication loss** | Stall | Timeout, safe state |

---

## 10. Research Labs and Academic Groups

### Surgical Robotics

| Lab | Institution | Focus |
|-----|-------------|-------|
| **CHARM Lab** | Johns Hopkins | Surgical robotics, RCM |
| **RAIL Lab** | Carnegie Mellon | Surgical robotics |
| **Hamlyn Centre** | Imperial College | Medical robotics |
| **CSTAR** | Western University | Surgical training |
| **Robotics Institute** | Carnegie Mellon | Various |

### Rehabilitation

| Lab | Institution | Focus |
|-----|-------------|-------|
| **Neural Engineering** | ETH Zurich | Neuroprosthetics |
| **Biorobotics** | MIT | Soft robotics |
| **Rehabilitation Robotics** | IIT | Exoskeletons |
| **CNBI** | EPFL | Brain-computer |

### Image-Guided

| Lab | Institution | Focus |
|-----|-------------|-------|
| **NAIST** | Nara Institute | MR-compatible |
| **Surgical Planning** | Harvard | Image guidance |
| **Robotic Surgery** | Stanford | Soft tissue |

---

## 11. Key Papers and GitHub Repositories

### Surgical Robotics

| Paper | Citation | Topic |
|-------|----------|-------|
| **da Vinci Survey** | 2018 | Comprehensive |
| **RCM Kinematics** | Taylor 1995 | RCM theory |
| **DARTS** | 2016 | Telerobotic surgery |
| **Raven** | 2012 | Open surgical robot |

### Rehabilitation

| Paper | Citation | Topic |
|-------|----------|-------|
| **HAL Control** | Tsukahara 2014 | EMG-based |
| **Exo Performance** | Jr 2017 | Exosuit |
| **Myoelectric** | scheme 2013 | Prosthetic control |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/ros-medical | ROS medical packages |
| https://github.com/robotology/ robots-medical | iCub medical |
| https://github.com/MicheleVerrardo/ medical-robotics | Research |
| https://github.com/surgical-robotics-ai | Surgical AI |

### Key Conferences

| Conference | Focus |
|------------|-------|
| **ICRA** | Robotics (medical track) |
| **IROS** | Robotics (medical track) |
| **Medical Robotics** | IEEE RAM special issue |
| ** Hamlyn Symposium** | Medical robotics |
| **CURAC** | Computer aided surgery (German) |
| **CARS** | Computer assisted radiology |

### Key Journals

| Journal | Focus |
|---------|-------|
| **IEEE Transactions on Robotics** | General |
| **IEEE Transactions on Medical Robotics** | Medical |
| **International Journal of Robotics Research** | General |
| **Robotics and Computer-Integrated Manufacturing** | Applications |
| **Medical Image Analysis** | Imaging |
| **Journal of NeuroEngineering and Rehabilitation** | Rehabilitation |

---

## Quick Reference Tables

### Surgical Robot DOF Requirements

| Procedure | Minimally Required DOF | Typical Robot DOF |
|-----------|----------------------|-------------------|
| **Laparoscopy** | 4 (2 pitch + 1 rotation + 1 jaw) | 6-7 |
| **Endoscopy** | 4 (2 pitch + 1 rotation + 1 axial) | 5-6 |
| **Needle insertion** | 5 (3 position + 2 orientation) | 6 |
| **Spine screw** | 6 | 7 |

### Rehabilitation Robot Metrics

| Metric | Description |
|--------|-------------|
| **Degrees of Freedom** | Independent joint control |
| **Force capacity** | Max force/torque |
| **Backdrivability** | Ease of manual override |
| **Weight** | Patient burden |
| **Battery life** | Operation duration |
| **Safeness** | Collision response |

### Medical Robot Safety Levels

| Level | Description | Example |
|-------|-------------|---------|
| **Low** | Monitoring only | Exercise robot |
| **Medium** | Co-manipulation | Surgical assistant |
| **High** | Teleoperation | da Vinci |
| **Critical** | Autonomous | Radiation |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: hri.md, control_theory.md, planning.md*
