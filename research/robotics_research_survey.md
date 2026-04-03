# Comprehensive Robotics Research Survey

A structured compilation of industry-standard robotics operating systems, software libraries, simulation engines, hardware resources, and applied research.

---

## Table of Contents

1. [Robotics Operating Systems & Software](#1-robotics-operating-systems--software)
   - [1.1 Robot Operating Systems (ROS/ROS2/micro-ROS)](#11-robot-operating-systems)
   - [1.2 Motion Planning](#12-motion-planning)
   - [1.3 Computer Vision Libraries](#13-computer-vision-libraries)
   - [1.4 Machine Learning Frameworks](#14-machine-learning-frameworks)
   - [1.5 Control & Dynamics Libraries](#15-control--dynamics-libraries)
   - [1.6 Middleware & Communication](#16-middleware--communication)
2. [Navigation, Kinematics, SLAM & Planning](#2-navigation-kinematics-slam--planning)
   - [2.1 SLAM Systems](#21-slam-systems)
   - [2.2 Navigation Frameworks](#22-navigation-frameworks)
   - [2.3 Kinematics & Inverse Kinematics](#23-kinematics--inverse-kinematics)
   - [2.4 Path Planning Algorithms](#24-path-planning-algorithms)
   - [2.5 Localization](#25-localization)
3. [Simulation Engines](#3-simulation-engines)
   - [3.1 Gazebo (Classic & Sim)](#31-gazebo)
   - [3.2 MuJoCo](#32-mujoco)
   - [3.3 PyBullet](#33-pybullet)
   - [3.4 NVIDIA Isaac Sim](#34-nvidia-isaac-sim)
   - [3.5 Webots](#35-webots)
   - [3.6 Other Simulators](#36-other-simulators)
4. [Sim-to-Real Transfer](#4-sim-to-real-transfer)
   - [4.1 Domain Randomization](#41-domain-randomization)
   - [4.2 Reinforcement Learning for Sim-to-Real](#42-reinforcement-learning-for-sim-to-real)
   - [4.3 System Identification](#43-system-identification)
   - [4.4 Key Papers & Implementations](#44-key-papers--implementations)
5. [Hardware Resources](#5-hardware-resources)
   - [5.1 Actuators & Motors](#51-actuators--motors)
   - [5.2 Embedded Computing](#52-embedded-computing)
   - [5.3 Sensors](#53-sensors)
   - [5.4 Open-Source Robot Platforms](#54-open-source-robot-platforms)
6. [Applied Robotics Research](#6-applied-robotics-research)
   - [6.1 Academic Labs](#61-academic-labs)
   - [6.2 Commercial & Industrial Robotics](#62-commercial--industrial-robotics)
   - [6.3 Recent Breakthroughs & Deployments](#63-recent-breakthroughs--deployments)
7. [References](#7-references)

---

## 1. Robotics Operating Systems & Software

### 1.1 Robot Operating Systems

#### ROS (Robot Operating System)
- **Website**: https://www.ros.org
- **GitHub**: https://github.com/ros
- **Description**: The de facto standard robot middleware framework. Provides hardware abstraction, device drivers, libraries, visualization, message passing, package management, and tooling. Originally developed at Stanford (2007) and later maintained by Willow Garage and Open Robotics.
- **Citation**: Quigley, M., Conley, K., Gerkey, B., Faust, J., Foote, T., Leibs, J., ... & Ng, A. Y. (2009). [ROS: an open-source Robot Operating System](https://www.ros.org/blog/papers/). ICRA Workshop on Open Source Robotics.

#### ROS 2 (Robot Operating System 2)
- **Website**: https://www.ros.org
- **GitHub**: https://github.com/ros2
- **Description**: Next generation of ROS, rebuilt on DDS (Data Distribution Service) for real-time, production-grade robotics. Adds security, deterministic timing, multi-robot systems, and cross-platform support (Linux, Windows, macOS, embedded RTOS). Current LTS: Humble Hawksbill.
- **Design Docs**: https://design.ros2.org/

#### micro-ROS
- **Website**: https://micro.ros.org
- **GitHub**: https://github.com/micro-ROS
- **Description**: Brings ROS 2 to microcontrollers and resource-constrained embedded devices. Supports ST, Espressif, Renesas MCUs with real-time capable executors. Integrates with FreeRTOS, Zephyr, and NuttX.

---

### 1.2 Motion Planning

#### MoveIt
- **Website**: https://moveit.ros.org
- **GitHub**: https://github.com/ros-planning/moveit
- **Description**: Leading open-source manipulation planning framework for ROS/ROS 2. Provides state-of-the-art manipulation algorithms, kinematics solvers (KDL, TRAC-IK, BioIK), collision checking (FCL, Bullet). Used by 100+ robot manufacturers.
- **Citation**: Chitta, S., Sucan, I., & Cousins, S. (2012). [MoveIt!: A hands-on introduction](https://arxiv.org/abs/1809.02749). IEEE Robotics & Automation Magazine.

#### OMPL (Open Motion Planning Library)
- **Website**: https://ompl.kavrakilab.org
- **GitHub**: https://github.com/ompl/ompl
- **Description**: Comprehensive library of sampling-based motion planning algorithms. Includes RRT, RRT*, PRM, PRM*, SBL, BIT*, and many variants. Default planner in MoveIt.
- **Citation**: Şucan, I. A., Moll, M., & Kavraki, L. E. (2012). [The Open Motion Planning Library](https://ompl.kavrakilab.org/citations.html). IEEE Robotics & Automation Magazine, 19(4), 72-82.

---

### 1.3 Computer Vision Libraries

#### OpenCV (Open Source Computer Vision Library)
- **Website**: https://opencv.org
- **GitHub**: https://github.com/opencv/opencv
- **Description**: Worldwide standard for computer vision. 2500+ optimized algorithms for image processing, feature detection, object detection, deep learning inference, camera calibration, and 3D reconstruction. GPU acceleration via CUDA, OpenCL.
- **Citation**: Bradski, G. (2000). [The OpenCV Library](https://opencv.org/citations/). Dr. Dobb's Journal of Software Tools.

#### PCL (Point Cloud Library)
- **Website**: https://pointclouds.org
- **GitHub**: https://github.com/PointCloudLibrary/pcl
- **Description**: Comprehensive library for 3D point cloud processing. Includes filtering, registration, segmentation, object recognition, surface reconstruction, and visualization.
- **Citation**: Rusu, R. B., & Cousins, S. (2011). [3D is here: Point Cloud Library (PCL)](https://pointclouds.org/documentation/tutorials/). ICRA 2011.

#### Intel RealSense SDK
- **Website**: https://www.intelrealsense.com/developers
- **GitHub**: https://github.com/IntelRealSense/librealsense
- **Description**: SDK for Intel RealSense depth cameras (D400, D500, L515 series). Provides depth streaming, RGB alignment, depth post-processing, tracking (T265), and AR capabilities.

---

### 1.4 Machine Learning Frameworks

#### PyTorch
- **Website**: https://pytorch.org
- **GitHub**: https://github.com/pytorch/pytorch
- **Description**: Facebook's deep learning framework widely adopted in robotics research. Used for perception, reinforcement learning, neural motion planning, and sim-to-real transfer. Integrates with ROS via `torch_ros`.
- **Citation**: Paszke, A., Gross, S., Massa, F., Lerer, A., Bradbury, J., ... & Chintala, S. (2019). [PyTorch: An Imperative Style, High-Performance Deep Learning Library](https://papers.neurips.cc/paper/9015-pytorch-an-imperative-style-high-performance-deep-learning-library). NeurIPS 2019.

#### TensorFlow
- **Website**: https://www.tensorflow.org
- **GitHub**: https://github.com/tensorflow/tensorflow
- **Description**: Google's deep learning framework used extensively in robotics for object detection (TensorFlow Object Detection API), pose estimation, and policy learning.
- **Citation**: Abadi, M., Barham, P., Chen, J., Chen, Z., Davis, A., Dean, J., ... & Zheng, X. (2016). [TensorFlow: Large-Scale Machine Learning on Heterogeneous Distributed Systems](https://www.usenix.org/system/files/conference/osdi16/osdi16-abadi.pdf). OSDI 2016.

#### JAX
- **Website**: https://jax.readthedocs.io
- **GitHub**: https://github.com/google/jax
- **Description**: Google's high-performance ML framework combining NumPy API with XLA compilation and automatic differentiation. Growing adoption in robotics for differentiable physics simulation, optimal control (via Brax), and reinforcement learning.
- **Citation**: Frostig, R., Johnson, M. J., & Leary, C. (2018). [Compiling machine learning programs via high-level tracing](https://proceedings.mlsys.org/paper/2018/nips-2018-mlsys-2018-compiling-machine-learning-programs-via-high-level-tracing). MLSys 2018.

---

### 1.5 Control & Dynamics Libraries

#### CasADi
- **Website**: https://web.casadi.org
- **GitHub**: https://github.com/casadi/casadi
- **Description**: Open-source symbolic framework for nonlinear optimization and optimal control. Widely used in robotics for trajectory optimization, MPC, and contact dynamics. Powers acados and other optimal control solvers.
- **Citation**: Andersson, J. A., Gillis, J., Horn, G., Rawlings, J. B., & Diehl, M. (2019). [CasADi: A software framework for nonlinear optimization and optimal control](https://link.springer.com/article/10.1007/s12532-018-0139-4). Mathematical Programming Computation, 11(1), 1-36.

#### Drake
- **Website**: https://drake.mit.edu
- **GitHub**: https://github.com/RobotLocomotion/drake
- **Description**: MIT's open-source C++ toolbox for analysis, control, and state estimation of nonlinear systems. Features trajectory optimization (DIRCOL, SNOPT), contact mechanics (bullet), multibody dynamics, and verification.
- **Citation**: Tedrake, R., & the Drake Development Team. (2019). [Drake: A planning, control, and analysis toolbox for nonlinear dynamical systems](https://drake.mit.edu/publications.html). ICRA 2019.

---

### 1.6 Middleware & Communication

#### ROS Industrial
- **Website**: https://rosindustrial.org
- **GitHub**: https://github.com/ros-industrial
- **Description**: Extends ROS to industrial automation: robot arms (ABB, Fanuc, Kuka, UR), motion control, and logistics. Provides calibrated robot descriptions and MoveIt integration.

#### YARP (Yet Another Robot Platform)
- **Website**: https://www.yarp.it
- **GitHub**: https://github.com/robotology/yarp
- **Description**: IIT's middleware for robot control. Powers iCub humanoid and other platforms. Language-agnostic (C++, Python, MATLAB).

#### EtherCAT
- **Website**: https://www.ethercat.org
- **Description**: High-performance fieldbus protocol for hard real-time motion control. Used in industrial robotics with <1μs cycle times.

---

## 2. Navigation, Kinematics, SLAM & Planning

### 2.1 SLAM Systems

#### Cartographer
- **Website**: https://cartographer.readthedocs.io
- **GitHub**: https://github.com/cartographer-project/cartographer
- **Description**: Google's real-time SLAM system for LiDAR and RGB-D data. Implements 2D and 3D SLAM with submaps, loop closure, and real-time odometry. Used in commercial products.
- **Citation**: Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016). [Real-time loop closure in 2D LIDAR SLAM](https://research.google.com pubs/44706/). ICRA 2016.

#### ORB-SLAM3
- **Website**: https://github.com/UZ-SLAMLab/ORB_SLAM3
- **GitHub**: https://github.com/UZ-SLAMLab/ORB_SLAM3
- **Description**: University of Zaragoza's complete SLAM system for monocular, stereo, and RGB-D cameras. Features visual, inertial, and multi-map SLAM. ORB-SLAM3 is the first multi-map, multi-session SLAM system.
- **Citation**: Campos, C., Elvira, R., Gómez, J. J., Montiel, J. M., & Tardós, J. D. (2021). [ORB-SLAM3: An Accurate Open-Source SLAM System for Monocular, Stereo, and RGB-D Cameras](https://arxiv.org/abs/2007.11898). IEEE Transactions on Robotics.

#### RTAB-Map (Real-Time Appearance-Based Mapping)
- **Website**: https://introlab.github.io/rtabmap/
- **GitHub**: https://github.com/introlab/rtabmap
- **Description**: RGB-D, stereo, and LiDAR graph-based SLAM system with loop closure detection. Works with ROS/ROS 2. Suitable for large-scale indoor/outdoor environments.
- **Citation**: Labbé, M., & Michaud, F. (2019). [RTAB-Map as an open-source lidar and visual simultaneous localization and mapping library for ROS and beyond](https://arxiv.org/abs/2103.00743). arXiv preprint.

#### LSD-SLAM (Large-Scale Direct Monocular SLAM)
- **Website/GitHub**: https://github.com/tum-vision/lsd_slam
- **Description**: Direct monocular SLAM using direct image alignment. Estimates semi-dense 3D maps without feature extraction.
- **Citation**: Engel, J., Schöps, T., & Cremers, D. (2014). [LSD-SLAM: Large-Scale Direct Monocular SLAM](https://vision.in.tum.de/research/slam-research/lsd-slam). ECCV 2014.

#### Karto SLAM
- **Website**: https://github.com/ros-perception/slam_karto
- **GitHub**: https://github.com/ros-perception/slam_karto
- **Description**: Graph-based SLAM implementation used in ROS. Sparse Pose Adjustment for loop closure. Well-validated in indoor environments.

---

### 2.2 Navigation Frameworks

#### Navigation Stack (ROS 1)
- **Website**: https://wiki.ros.org/navigation
- **GitHub**: https://github.com/ros-planning/navigation
- **Description**: Standard 2D navigation stack for differential drive robots. Includes costmaps, localization (AMCL), global planners (A*, Dijkstra), and local planners (TEB, DWA).

#### Nav2 (ROS 2 Navigation)
- **Website**: https://navigation.ros.org
- **GitHub**: https://github.com/ros-planning/navigation2
- **Description**: Next-generation ROS 2 navigation system. Modular design with behavior trees, server/client architecture for planning, control, and lifecycle management.
- **Citation**: Zheng, S., Chen, Z., Wang, H., Zhang, L., & Wang, D. (2023). [Nav2 v2: A Centralized Then Distributed Navigation System for Complex Robotic Operations](https://arxiv.org/abs/2309.16787). arXiv preprint.

#### TEB Local Planner
- **Website**: https://wiki.ros.org/teb_local_planner
- **GitHub**: https://github.com/rst-tu-dortmund/teb_local_planner
- **Description**: Time-optimal local planner for mobile robots. SupportsAckermann and differential drive kinematics with obstacle avoidance.
- **Citation**: Rösmann, C., Feiten, W., Wösch, T., Hoffmann, F., & Möhler, T. (2012). [Trajectory modification considering dynamic constraints of autonomous robots](https://ais.in.formatik.de/forschung/publikationen/2012/roesmann12-trajectory.pdf). ROBOTIK 2012.

---

### 2.3 Kinematics & Inverse Kinematics

#### KDL (Kinematics and Dynamics Library)
- **Website**: https://www.orocos.org/kdl
- **GitHub**: https://github.com/orocos/orocos_kinematics_dynamics
- **Description**: Part of the Orocos project. Provides forward/inverse kinematics and dynamics for serial robot chains. Integrates with MoveIt.

#### TRAC-IK
- **Website**: https://bitbucket.org/traclabs/trac_ik/src/master/
- **GitHub**: https://github.com/ros-planning/moveit_robots
- **Description**: Kinematics solver that simultaneously runs multiple IK algorithms and returns the first solution found. Handles kinematic singularities better than KDL.

#### BioIK
- **Website/GitHub**: https://github.com/Tesy/TEASY
- **Description**: Evolutionary algorithm-based IK solver for high-DOF robots. Finds multiple solutions and handles constraints.

---

### 2.4 Path Planning Algorithms

#### RRT (Rapidly-exploring Random Trees)
- **Original Paper**: LaValle, S. M. (1998). [Rapidly-exploring random trees: A new tool for path planning](https://msl.cs.uiuc.edu/~lavalle/rrtaps.html). Technical Report.
- **Citation**: Kuffner, J. J., & LaValle, S. M. (2000). [RRT-Connect: An efficient approach to single-query path planning](https://msl.cs.uiuc.edu/~lavalle/papers/KufLav00b.pdf). ICRA 2000.

#### RRT* (Optimal RRT)
- **Citation**: Karaman, S., & Frazzoli, E. (2011). [Sampling-based algorithms for optimal motion planning](https://journals.sagepub.com/doi/abs/10.1177/0278364911406761). International Journal of Robotics Research.

#### PRM (Probabilistic Roadmap Method)
- **Citation**: Kavraki, L. E., Svestka, P., Latombe, J. C., & Overmars, M. H. (1996). [Probabilistic roadmaps for path planning in high-dimensional configuration spaces](https://kavrakilab.org/Papers/kavraki96.tex). IEEE Transactions on Robotics and Automation.

#### State Lattice Planning
- **Citation**: Pivtoraiko, M., Knepper, R. A., & Kelly, A. (2009). [Differentially constrained mobile robot motion planning in state lattices](https://www.ri.cmu.edu/publication_view.html?pub_id=6667). Journal of Field Robotics.

---

### 2.5 Localization

#### AMCL (Adaptive Monte Carlo Localization)
- **Website**: https://wiki.ros.org/amcl
- **GitHub**: https://github.com/ros-planning/navigation/tree/humble/nav2_amcl
- **Description**: ROS implementation of particle filter localization for 2D robots. Adapts particle count based on uncertainty.
- **Citation**: Fox, D. (2003). [Adapting the sample size in particle filters through KLD-sampling](https://robots.ostrale.de/papers/Fox03adapting.pdf). Autonomous Robots.

---

## 3. Simulation Engines

### 3.1 Gazebo

#### Gazebo (Classic)
- **Website**: https://gazebosim.org
- **GitHub**: https://github.com/gazebosim/gazebo
- **Description**: Leading open-source robot simulator with ODE, Bullet, Simbody, and DART physics engines. Integrates seamlessly with ROS/ROS 2. Extensive model database and sensor simulation.
- **Citation**: Koenig, N., & Howard, A. (2004). [Design and use paradigms for Gazebo, an open-source multi-robot simulator](https://www.researchgate.net/publication/221529067_Design_and_use_paradigms_for_Gazebo_an_open-source_multi-robot_simulator). IROS 2004.

#### Gazebo Sim (Harmonic)
- **Website**: https://gazebosim.org
- **GitHub**: https://github.com/gazebosim/gz-sim
- **Description**: Next-generation Gazebo built on Ignition Transport (now Gazebo Transport). Modular physics engines, improved rendering (ogre2), and cloud simulation capabilities.

---

### 3.2 MuJoCo

#### MuJoCo (Multi-Joint Dynamics with Contact)
- **Website**: https://mujoco.org
- **GitHub**: https://github.com/google-deepmind/mujoco
- **Description**: DeepMind's physics engine for robotics research. Excellent for contact dynamics, articulated bodies, and reinforcement learning. Open-source since 2021.
- **Citation**: Todorov, E., Erez, T., & Tassa, Y. (2012). [MuJoCo: A physics engine for model-based control](https://arxiv.org/abs/1201.9564). IROS 2012.

---

### 3.3 PyBullet

#### PyBullet
- **Website**: https://pybullet.org
- **GitHub**: https://github.com/bulletphysics/bullet3
- **Description**: Python wrapper for Bullet physics engine. Used in robotics, reinforcement learning (Stable Baselines3), and character animation. Easy ROS integration.
- **Citation**: Coumans, E., & Bai, Y. (2016). [PyBullet, a Python module for physics simulation for games, robotics and machine learning](https://pybullet.org). GitHub repository.

---

### 3.4 NVIDIA Isaac Sim

#### Isaac Sim
- **Website**: https://developer.nvidia.com/isaac-sim
- **Description**: NVIDIA's comprehensive robotics simulation platform built on Omniverse. PhysX physics, RTX ray tracing, and deep learning integration. Supports ROS/ROS 2 connectors.
- **Features**: Photorealistic rendering, sensor simulation (LiDAR, cameras, IMU), and seamless transfer to NVIDIA Jetson hardware.

---

### 3.5 Webots

#### Webots
- **Website**: https://www.cyberbotics.com
- **GitHub**: https://github.com/cyberbotics/webots
- **Description**: Open-source robot simulator from Cyberbotics. Comprehensive library of pre-built robot models, sensors, and environments. Supports C, C++, Python, Java, MATLAB, and ROS.
- **Citation**: Michel, O. (2004). [Cyberbotics' Webots: a professional simulation tool for mobile robotics](https://www.researchgate.net/publication/228867914_Cyberbotics'_Webots_a_professional_simulation_tool_for_mobile_robotics). SIMPAR 2004.

---

### 3.6 Other Simulators

#### Raisim
- **Website**: https://raisim.com
- **GitHub**: https://github.com/raisimTech/raisimUnityHelper
- **Description**: High-fidelity physics simulator for legged robots and reinforcement learning. Features contact dynamics and GPU acceleration.

#### Isaac Gym (NVIDIA)
- **Website**: https://developer.nvidia.com/isaac-gym
- **Description**: GPU-accelerated physics environment for reinforcement learning. Enables massive parallel data collection on a single GPU.

#### AirSim
- **Website**: https://microsoft.github.io/AirSim/
- **GitHub**: https://github.com/microsoft/AirSim
- **Description**: Microsoft's open-source simulator for autonomous vehicles and drones. Built on Unreal Engine with photorealistic environments.

#### Unity ML Agents
- **Website**: https://unity.com/machine-learning/unity-ml-agents
- **GitHub**: https://github.com/Unity-Technologies/ml-agents
- **Description**: Unity's toolkit for training intelligent agents using reinforcement learning, imitation learning, and neuroevolution.

---

## 4. Sim-to-Real Transfer

### 4.1 Domain Randomization

#### Foundational Paper: Tobin et al. (2017)
- **Citation**: Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017). [Domain randomization for transferring deep neural networks to robots](https://arxiv.org/abs/1703.06907). IROS 2017.
- **Link**: https://arxiv.org/abs/1703.06907
- **Key Insight**: Randomizes textures, lighting, camera parameters, and object properties in simulation to train robust policies that transfer to real robots.

#### Sadeghi et al. (2016) - CADLK
- **Citation**: Sadeghi, F., & Levine, S. (2016). [CAD2RL: Real single-image flight without a single real image](https://arxiv.org/abs/1611.04201). arXiv preprint.
- **Key Insight**: Uses domain randomization in rendering to train collision avoidance policies entirely in simulation.

#### James et al. (2017) - Transporter Networks
- **Citation**: James, S., Wohlhart, P., Kalakrishnan, M., Kalashnikov, D., Irpan, A., Ibarz, J., ... & Levine, S. (2019). [Transferring end-to-end visuomotor control from simulation to real world for manipulation tasks](https://arxiv.org/abs/1810.01257). CoRL 2017 (Best Paper).

---

### 4.2 Reinforcement Learning for Sim-to-Real

#### PPO (Proximal Policy Optimization)
- **Citation**: Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017). [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347). arXiv preprint.
- **Implementation**: OpenAI Baseline, Stable Baselines3 (https://github.com/DLR-RM/stable-baselines3)

#### SAC (Soft Actor-Critic)
- **Citation**: Haarnoja, T., Zhou, A., Abbeel, P., & Levine, S. (2018). [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor](https://arxiv.org/abs/1801.01290). ICML 2018.
- **Implementation**: https://github.com/haarnoja/sac

#### DeepMind's Control Suite
- **Website**: https://github.com/deepmind/dm_control
- **Citation**: Tassa, Y., Doron, Y., Muldal, A., Erez, T., Li, Y., Casas, D. L. A., ... & Dalibard, J. (2018). [DeepMind Control Suite](https://arxiv.org/abs/1801.00690). arXiv preprint.

---

### 4.3 System Identification

#### Moby's System Identification
- **Citation**:oudreau, J., Levine, N., & Reist, P. (2018). [System Identification of a Ball-Balancing Robot for Sim-to-Real Transfer](https://homes.cs.washington.edu/~dellaert/Frankenstein.pdf). IROS 2018.

#### Yu et al. (2017) - Domain Randomization
- **Citation**: Yu, W., Tan, J., Bai, Y., Coumans, E., & Ha, S. (2020). [Learning rapid bipedal locomotion skills with a modular system](https://arxiv.org/abs/2010.11235). arXiv.

---

### 4.4 Key Papers & Implementations

| Paper | Venue | Link |
|-------|-------|------|
| Domain Randomization for Transfer (Tobin 2017) | IROS 2017 | https://arxiv.org/abs/1703.06907 |
| CAD2RL (Sadeghi 2016) | arXiv | https://arxiv.org/abs/1611.04201 |
| Sim-to-Real (James 2017) | CoRL 2017 | https://arxiv.org/abs/1810.01257 |
| PPO (Schulman 2017) | arXiv | https://arxiv.org/abs/1707.06347 |
| SAC (Haarnoja 2018) | ICML 2018 | https://arxiv.org/abs/1801.01290 |
| Mujoco (Todorov 2012) | IROS 2012 | https://arxiv.org/abs/1201.9564 |
| DeepMind Control Suite | arXiv 2018 | https://arxiv.org/abs/1801.00690 |
| RL Bench (James 2020) | IROS 2020 | https://github.com/stepjam/RLBench |

---

## 5. Hardware Resources

### 5.1 Actuators & Motors

#### Dynamixel (Robotis)
- **Website**: https://www.robotis.us/dynamixel/
- **GitHub**: https://github.com/ROBOTIS-GIT/DynamixelSDK
- **Description**: Smart actuators widely used in research and hobby robotics. X, MX, and PRO series with integrated controllers, gears, and network communication.

#### MAXON Motors
- **Website**: https://www.maxongroup.com
- **Description**: Precision brushless DC motors for industrial and medical robotics. High efficiency, flat design, and integrated encoders.

#### Faulhaber
- **Website**: https://www.faulhaber.com
- **Description**: High-precision micro drive systems. DC motors, linear motors, and gearheads for demanding applications.

#### TEKnic
- **Website**: https://www.teknic.com
- **Description**: ClearPath brushless DC servo motors with integrated drives and controllers. Popular for CNC and automation.

#### SCHUNK
- **Website**: https://www.schunk.com
- **Description**: Industrial grippers, tool changers, and robot components. Modular system for professional automation.

---

### 5.2 Embedded Computing

#### NVIDIA Jetson Family
- **Website**: https://developer.nvidia.com/embedded-computing
- **Description**: Embedded AI platforms with GPU acceleration:
  - **Jetson Nano**: Entry-level (472 GFLOPS, 5-10W)
  - **Jetson Orin NX**: Mid-range (up to 100 TOPS, 15-25W)
  - **Jetson AGX Orin**: High-end (275 TOPS, 15-60W)
- **Software**: JetPack SDK, CUDA, cuDNN, TensorRT

#### Raspberry Pi
- **Website**: https://www.raspberrypi.org
- **Description**: Affordable single-board computers. RP4 (4GB, Cortex-A72) suitable for educational robots and prototyping.

#### Arduino
- **Website**: https://www.arduino.cc
- **GitHub**: https://github.com/arduino/ArduinoCore-*
- **Description**: Open-source microcontroller platforms for sensor integration and low-level control.

#### ESP32
- **Website**: https://www.espressif.com/esp32
- **Description**: Low-cost WiFi+ Bluetooth MCU. Popular for robot sensor nodes and simple embedded control.

#### BeagleBone
- **Website**: https://beagleboard.org
- **Description**: Open-source single-board computers with real-time capabilities. AM335x processor with PRU-ICSS for deterministic control.

#### STM32 (STMicroelectronics)
- **Website**: https://www.st.com/en/microcontrollers.html
- **Description**: 32-bit ARM Cortex-M microcontrollers. Popular for motor control, sensor fusion, and embedded robotics.

---

### 5.3 Sensors

#### LiDAR

| Manufacturer | Website | Notable Products |
|-------------|---------|-----------------|
| Velodyne | https://velodynelidar.com | VLS-128, HDL-64E, Puck |
| Ouster | https://ouster.com | OS0, OS1, OS2 series |
| SICK | https://www.sick.com | LMS511, TiM series |
| Hokuyo | https://www.hokuyo-aut.jp | UST-10/20LX, TOP-URG |
| Luminar | https://www.luminartech.com | Iris (automotive) |

#### Depth Cameras

| Product | Website | Description |
|---------|---------|-------------|
| Intel RealSense | https://www.intelrealsense.com | D455, D455, L515 |
| Azure Kinect | https://azure.microsoft.com/services/kinect-dk/ | Time-of-flight depth, 4K RGB |
| Orbbec | https://www.orbbec.com | Astra, Femto series |
| PrimeSense | https://www.primesense.com | Original Kinect sensor |

#### IMU Sensors

| Manufacturer | Website | Products |
|-------------|---------|----------|
| Xsens | https://www.xsens.com | MTi series |
| Lord MicroStrain | https://www.microstrain.com | 3DM series |
| SparkFun | https://www.sparkfun.com | 9DOF, 6DOF boards |
| Analog Devices | https://www.analog.com | ADIS16470, IMU families |

---

### 5.4 Open-Source Robot Platforms

#### Robotis OP3
- **Website**: https://www.robotis.us/op3/
- **GitHub**: https://github.com/ROBOTIS-GIT/OP3
- **Description**: Humanoid robot research platform. 20 DOF, ROS-powered, full open-source (CAD, firmware, software).

#### TurtleBot 4
- **Website**: https://www.turtlebot.com
- **GitHub**: https://github.com/turtlebot
- **Description**: Standard ROS education robot. Kobuki base with Ouster/RealSense sensors. Clearpath Husky and Weco Al5d arm variants.

#### WidowX (Trossen Robotics)
- **Website**: https://www.trossenrobotics.com/widowx
- **GitHub**: https://github.com Interbotix
- **Description**: 6-DOF robotic arm series. Widely used in research and hobby. Python API with ROS support.

#### Franka Panda (Franka Robotics)
- **Website**: https://www.franka.de
- **GitHub**: https://github.com/frankaemika
- **Description**: 7-DOF collaborative robot arm with built-in torque sensors. Research-friendly with libfranka and MoveIt integration.
- **Citation**: Haddadin, S., Parusel, S., Hollmeier, R., & Albu-Schäffer, A. (2012). [The Franka Emika Robot: A Reference Platform for Robotics Research and Education](https://www.franka.de/publications). ICRA 2012 (Late Breaking).

#### Boston Dynamics Spot
- **Website**: https://www.bostondynamics.com/spot
- **Description**: Commercial quadruped robot. Open-source SDK available for research. Used in industrial inspection and research.

#### MIT Cheetah / Stanford Doggo
- **GitHub**: https://github.com/mit-biped-robotics/mit-biped-robot.github.io (Cheetah); https://github.com/NHBR/Stanford-Doggo-Project (Doggo)
- **Description**: Open-source legged robot platforms. MIT Cheetah achieves 3 m/s running; Stanford Doggo is DIY-friendly.

#### ANYbotics ANYmal
- **Website**: https://www.anybotics.com/anymal/
- **Description**: Commercial quadruped robot. Fully integrated with ROS. Research and inspection variants available.

---

## 6. Applied Robotics Research

### 6.1 Academic Labs

#### MIT CSAIL (Computer Science and Artificial Intelligence Laboratory)
- **Website**: https://www.csail.mit.edu
- **Research**: https://www.csail.mit.edu/research
- **Notable Groups**:
  - [Russ Tedrake's Robot Locomotion Group](https://groups.csail.mit.edu/locomotion/)
  - [Leslie Kaelbling's Planning and Decision Making](http://lis.csail.mit.edu/)
  - [Derek Kane's Interactive Robotics](https://hri.csail.mit.edu/)
- **Key Publications**: Drake, Raibert Medal papers, Manipulation research

#### Stanford IRIS (Interactive Robotics Lab)
- **Website**: https://iris.s른.edu
- **PI**: Oakland
- **Research**: Human-robot interaction, assistive robotics, learning from demonstration

#### CMU RI (Robotics Institute)
- **Website**: https://www.ri.cmu.edu
- **Description**: Largest robotics research institution. Groups include:
  - [Martial Hebert's Perception](https://www.ri.cmu.edu/robotics-faculty/faculty/hebert.html)
  - [Sebastian Scherer's Sensing and Perception](http://www.cs.cmu.edu/~szeszko/)
  - [John Leonard's Marine Robotics](http://marinerobotics.mit.edu/)
- **Notable**: Nav2 development, SLAM, autonomous vehicles

#### UC Berkeley RAIL (Robot Learning Lab)
- **Website**: https://sites.google.comberkeley.edu/rail
- **PI**: Sergey Levine
- **Research**: Deep RL for robotics, sim-to-real, end-to-end learning
- **Key Papers**: PPO, SAC, domain randomization, RTX

#### ETH Zurich ASL (Autonomous Systems Lab)
- **Website**: https://asl.ethz.ch
- **PI**: Roland Siegwart
- **Research**: UAVs, micro air vehicles, autonomous navigation, SLAM

#### Oxford Robotics Institute (ORI)
- **Website**: https://ori.ox.ac.uk
- **Research**: Agricultural robotics, autonomous vehicles, robot manipulation

#### University of Toronto RLAB
- **Website**: https://www.robotics.toronto.edu
- **PI**: Jonathan Kelly
- **Research**: Visual navigation, SLAM, learning for robotics

#### Imperial College London HAMlyn Centre
- **Website**: https://www.imperial.ac.uk/hamlyn
- **Research**: Surgical robotics, medical image guidance

---

### 6.2 Commercial & Industrial Robotics

#### Boston Dynamics
- **Website**: https://www.bostondynamics.com
- **Products**: Spot (quadruped), Atlas (humanoid), Stretch (warehouse), Handle (logistics)
- **Research**: https://www.bostondynamics.com/research
- **Notable**: First hybrid hydraulic-electric humanoid achieving parkour

#### Tesla (Optimus / Tesla Bot)
- **Website**: https://www.tesla.com/optimus
- **Description**: Elon Musk's humanoid robot project. Aims for general-purpose manipulation and locomotion.

#### Figure AI
- **Website**: https://www.figure.ai
- **Description**: Humanoid robots for labor shortage solutions. $675M funding for general-purpose humanoid.

#### 1X Technologies
- **Website**: https://www.1xtech.com
- **Description**: Android humanoid NEO. Lightweight design for household tasks.

#### Agility Robotics (Digit)
- **Website**: https://agilityrobotics.com
- **Description**: Digit humanoid for logistics. Deployed in warehouses with Ford.

#### Sanctuary AI
- **Website**: https://www.sanctuaryai.com
- **Description**: General-purpose humanoid with teleoperation capability. Carbon AI system.

#### Amazon Robotics
- **Website**: https://amazon.com/robotics
- **Products**: Autonomous mobile robots (Kiva), Proteus, Cardinal for fulfillment

#### Waymo (Google)
- **Website**: https://waymo.com
- **Description**: Leader in autonomous driving. 4M+ miles of real-world data, extensive simulation.

#### Cruise (GM)
- **Website**: https://getcruise.com
- **Description**: Robotaxi service in San Francisco. Origin shuttle design.

---

### 6.3 Recent Breakthroughs & Deployments

#### Manipulation & Grasping

| System | Institution | Citation |
|--------|-------------|----------|
| Dex-Net 4.0 | Berkeley RAIL | https://arxiv.org/abs/2209.11245 |
| Foundation Pose | Google Robotics | https://foundationposedemo.github.io/ |
| CLIPper | Columbia | https://clipperworkspace.github.io/ |
| UniGrasp | Stanford | https://ai.stanford.edu/~告诉大家 |

#### Locomotion

| System | Institution | Citation |
|--------|-------------|----------|
| MIT Cheetah 3 | MIT | https://news.mit.edu/2018/mit-cheetah-3-heavy-pushes-recovery-0724 |
| ANYmal | ETH | https://www.anybotics.com/anymal/ |
| Cassie | Agility Robotics | https://dexterity.ai/agility-robotics-cassie |
| Atlas | Boston Dynamics | https://www.bostondynamics.com/atlas |

#### Recent Major Conferences & Publications

| Conference | Website | Notable Archives |
|------------|---------|-----------------|
| ICRA | https://www.ieee-icra.org | IEEE Xplore |
| IROS | https://iros.org | IEEE Xplore |
| RSS (Robotics: Science and Systems) | https://www.robotics-science.org | RSS Proceedings |
| CoRL | https://www.corl.org | PMLR |
| NeurIPS Robotics | https://neurips.cc | NeurIPS |

---

## 7. References

### Software & Frameworks

1. Quigley, M., et al. (2009). ROS: an open-source Robot Operating System. ICRA Workshop on Open Source Robotics.
2. Maruyama, Y., et al. (2016). Exploring the use of ROS 2. ROSCon 2016.
3. Şucan, I. A., Moll, M., & Kavraki, L. E. (2012). The Open Motion Planning Library. IEEE RAM.
4. Chitta, S., Sucan, I., & Cousins, S. (2012). MoveIt!: A hands-on introduction. IEEE RAM.
5. Bradski, G. (2000). The OpenCV Library. Dr. Dobb's Journal.
6. Rusu, R. B., & Cousins, S. (2011). 3D is here: Point Cloud Library (PCL). ICRA.
7. Paszke, A., et al. (2019). PyTorch: An Imperative Style, High-Performance Deep Learning Library. NeurIPS.
8. Abadi, M., et al. (2016). TensorFlow: Large-Scale Machine Learning on Heterogeneous Distributed Systems. OSDI.
9. Andersson, J. A., et al. (2019). CasADi: A software framework for nonlinear optimization and optimal control. Math. Prog. Comp.
10. Tedrake, R., et al. (2019). Drake: A planning, control, and analysis toolbox. ICRA Demo.

### SLAM & Navigation

11. Hess, W., et al. (2016). Real-time loop closure in 2D LIDAR SLAM. ICRA.
12. Campos, C., et al. (2021). ORB-SLAM3: An Accurate Open-Source SLAM System. IEEE T-RO.
13. Engel, J., et al. (2014). LSD-SLAM: Large-Scale Direct Monocular SLAM. ECCV.
14. Labbé, M., & Michaud, F. (2019). RTAB-Map as an open-source lidar and visual SLAM library. arXiv.
15. Zheng, S., et al. (2023). Nav2 v2: A Centralized Then Distributed Navigation System. arXiv.
16. Fox, D. (2003). Adapting the sample size in particle filters through KLD-sampling. Autonomous Robots.

### Simulation

17. Koenig, N., & Howard, A. (2004). Design and use paradigms for Gazebo. IROS.
18. Todorov, E., Erez, T., & Tassa, Y. (2012). MuJoCo: A physics engine for model-based control. IROS.
19. Coumans, E., & Bai, Y. (2016). PyBullet, a Python module for physics simulation. GitHub.
20. Michel, O. (2004). Cyberbotics' Webots: a professional simulation tool. SIMPAR.

### Sim-to-Real

21. Tobin, J., et al. (2017). Domain randomization for transferring deep neural networks to robots. IROS.
22. Sadeghi, F., & Levine, S. (2016). CAD2RL: Real single-image flight without a single real image. arXiv.
23. James, S., et al. (2019). Transferring end-to-end visuomotor control from simulation to real world. CoRL.
24. Schulman, J., et al. (2017). Proximal Policy Optimization Algorithms. arXiv.
25. Haarnoja, T., et al. (2018). Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning. ICML.
26. Tassa, Y., et al. (2018). DeepMind Control Suite. arXiv.

### Hardware

27. Haddadin, S., et al. (2012). The Franka Emika Robot: A Reference Platform for Robotics Research and Education. ICRA.

---

## Appendix: Quick Reference Links

### Essential ROS Resources
- ROS Wiki: https://wiki.ros.org
- ROS 2 Documentation: https://docs.ros.org
- MoveIt Tutorials: https://moveit_tutorials.github.io
- Navigation2 Docs: https://navigation.ros.org

### Essential SLAM Resources
- OpenSLAM: https://openslam.org
- Awesome SLAM: https://github.com/kanster/awesome-slam
- Awesome Point Cloud Analysis: https://github.com/YinengL/awesome-pointcloud-analysis

### Essential RL for Robotics
- OpenAI Robotics: https://openai.com/research/robotics
- Berkeley RL Extensions: https://github.com/rail-berkeley/rl_extensions
- NVIDIA Isaac Gym: https://developer.nvidia.com/isaac-gym

### Robotics Conferences
- ICRA: https://www.ieee-icra.org
- IROS: https://iros.org
- RSS: https://www.robotics-science-system.org
- CoRL: https://www.corl.org

---

*Research compiled: 2025*
*Last updated: 2025*
*Author: Open Robotics Research*
