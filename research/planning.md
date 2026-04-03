# Navigation, Kinematics, SLAM & Motion Planning — Comprehensive Research

A detailed technical reference covering simultaneous localization and mapping, robot navigation, kinematics and inverse kinematics, motion planning algorithms, and control systems.

---

## Table of Contents

1. [SLAM Systems](#1-slam-systems)
   - [1.1 Visual SLAM](#11-visual-slam)
   - [1.2 LiDAR SLAM](#12-lidar-slam)
   - [1.3 RGB-D SLAM](#13-rgb-d-slam)
   - [1.4 Visual-Inertial SLAM](#14-visual-inertial-slam)
   - [1.5 SLAM Libraries & Datasets](#15-slam-libraries--datasets)
2. [Navigation Frameworks](#2-navigation-frameworks)
   - [2.1 ROS Navigation Stack](#21-ros-navigation-stack)
   - [2.2 Nav2 (ROS 2)](#22-nav2-ros-2)
   - [2.3 Local Planners](#23-local-planners)
   - [2.4 Global Planners](#24-global-planners)
3. [Kinematics & Inverse Kinematics](#3-kinematics--inverse-kinematics)
   - [3.1 Forward Kinematics](#31-forward-kinematics)
   - [3.2 Inverse Kinematics](#32-inverse-kinematics)
   - [3.3 Kinematics Libraries](#33-kinematics-libraries)
4. [Motion Planning Algorithms](#4-motion-planning-algorithms)
   - [4.1 Sampling-Based Planning](#41-sampling-based-planning)
   - [4.2 Search-Based Planning](#42-search-based-planning)
   - [4.3 Optimization-Based Planning](#43-optimization-based-planning)
   - [4.4 Kinodynamic Planning](#44-kinodynamic-planning)
5. [Costmaps & Mapping](#5-costmaps--mapping)
6. [Localization](#6-localization)
7. [Control Systems](#7-control-systems)
8. [Awesome References](#8-awesome-references)
9. [Key Papers & Citations](#9-key-papers--citations)

---

## 1. SLAM Systems

SLAM (Simultaneous Localization and Mapping) enables robots to build maps of unknown environments while tracking their position.

### 1.1 Visual SLAM

#### ORB-SLAM3
- **Website**: https://github.com/UZ-SLAMLab/ORB_SLAM3
- **Paper**: Campos, C., et al. (2021). [ORB-SLAM3: An Accurate Open-Source SLAM System for Monocular, Stereo, and RGB-D Cameras](https://arxiv.org/abs/2007.11898). IEEE T-RO.
- **Features**:
  - Visual-inertial SLAM (VI-SLAM)
  - Multi-map support
  - Loop closure detection
  - Map reuse and relocalization
  - Camera re-localization under occlusion

| Version | Features | Cameras |
|---------|----------|---------|
| ORB-SLAM | Monocular | Single |
| ORB-SLAM2 | Stereo, RGB-D | Multiple |
| ORB-SLAM3 | VI-SLAM, multi-map | All + IMU |

#### LSD-SLAM (Large-Scale Direct Monocular)
- **GitHub**: https://github.com/tum-vision/lsd_slam
- **Paper**: Engel, J., Schöps, T., & Cremers, D. (2014). [LSD-SLAM: Large-Scale Direct Monocular SLAM](https://vision.in.tum.de/research/slam-research/lsd-slam). ECCV 2014.
- **Features**:
  - Direct image alignment (no features)
  - Semi-dense 3D reconstruction
  - Loop closure via pose-graph optimization

#### DSO (Direct Sparse Odometry)
- **GitHub**: https://github.com/JakobEngel/dso
- **Paper**: Engel, J., Koltun, V., & Cremers, D. (2016). [Direct Sparse Odometry](https://arxiv.org/abs/1607.02565). IEEE TPAMI.
- **Features**:
  - Direct photometric error
  - Sparse depth estimation
  - Joint optimization of camera parameters

#### DSO variants
- **Stereo DSO**: https://github.com/nilseuropa/SceneLib2
- **LDSO**: https://github.com/TUMFTM/LDSO (with loop closure)

#### PTAM (Parallel Tracking and Mapping)
- **Paper**: Klein, G., & Murray, D. (2007). [Parallel Tracking and Mapping for Small AR Workspaces](https://www.robots.ox.ac.uk/~gk/publications/KleinMurray2007ISMAR.pdf). ISMAR 2007.
- **Features**: First real-time visual SLAM, keyframe-based

#### SVO (Semi-Direct Visual Odometry)
- **GitHub**: https://github.com/uzh-rpg/rpg_svo
- **Paper**: Forster, C., Pizzoli, M., & Scaramuzza, D. (2014). [SVO: Semi-Direct Monocular Visual Odometry](https://arxiv.org/abs/1404.4470). ICRA 2014.
- **Features**: Fast, drone-focused, combines direct and feature-based

#### Maplab
- **GitHub**: https://github.com/ethz-asl/maplab
- **Description**: Google's visual-inertial mapping framework
- **Features**: Multi-session mapping, VI-SLAM, 3D reconstruction

#### OpenVSLAM
- **GitHub**: https://github.com/xdspacelab/openvslam
- **Description**: ROS 2 compatible visual SLAM
- **Features**: Monocular, stereo, RGB-D, re-localization

### 1.2 LiDAR SLAM

#### Cartographer
- **Website**: https://cartographer-docs.readthedocs.io
- **GitHub**: https://github.com/cartographer-project/cartographer
- **Paper**: Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016). [Real-time loop closure in 2D LIDAR SLAM](https://research.google.com pubs/44706/). ICRA 2016.
- **Features**:
  - 2D and 3D SLAM
  - Submaps with scan matching
  - Real-time loop closure
  - Pose extrapolation for timing
  - ROS/ROS 2 integration

#### GMapping (OpenSLAM)
- **GitHub**: https://github.com/ros-perception/slam_gmapping
- **Based on**: Grisetti, G., Stachniss, C., & Burgard, W. (2007). [Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters](https://robotset al.engin.umich.edu/publications/grisetti07a.pdf). IEEE TRO.
- **Features**:
  - Rao-Blackwellized particle filter
  - Grid-based mapping
  - ROS 1 native

#### Karto SLAM
- **GitHub**: https://github.com/ros-perception/slam_karto
- **Paper**: Konolige, K., et al. (2010). [Sparse Pose Adjustment for 2D mapping](http://ais.informatik.de/forschung/publikationen/2010/konolige10-sparse.pdf). IROS 2010.
- **Features**:
  - Graph-based SLAM
  - Sparse Pose Adjustment (SPA)
  - Loop closure detection

#### Hector SLAM
- **GitHub**: https://github.com/tu-darmstadt-ros-pkg/hector_slam
- **Paper**: Kohlbrecher, S., et al. (2011). [A Flexible and Robust SLAM Approach with a Nickel](https://www.researchgate.net/publication/266148152). ICRA 2011.
- **Features**:
  - Scan matching without odometry
  - Multi-resolution grid maps

#### LOAM (Lidar Odometry and Mapping)
- **Original**: Zhang, J., & Singh, S. (2014). [LOAM: Lidar Odometry and Mapping in Real-time](https://www.ros.org/papers/loam/). RSS 2014.
- **GitHub (A-LOAM)**: https://github.com/HKUST-Aerial-Robotics/A-LOAM
- **GitHub (LeGO-LOAM)**: https://github.com/RobustFieldAutonomyLab/LeGO-LOAM
- **Features**:
  - Feature point extraction
  - Odometry and mapping split
  - Real-time performance

#### FAST-LIO / FAST-LIO2
- **GitHub**: https://github.com/hku-mars/FAST_LIO
- **Paper**: FAST-LIO: Xu, W., et al. (2021). [FAST-LIO: A Fast, Robust LiDAR-Inertial Odometry Package](https://arxiv.org/abs/2010.08136)
- **FAST-LIO2**: Xu, W., & Zhang, F. (2021). [FAST-LIO2: Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829)
- **Features**:
  - LiDAR-inertial fusion
  - Efficient iterative error-state Kalman filter (IESKF)
  - 3D SLAM

#### LIO-SAM
- **GitHub**: https://github.com/TixiaoShan/LIO-SAM
- **Paper**: Shan, T., et al. (2020). [LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping](https://arxiv.org/abs/2007.00258)
- **Features**:
  - Factor graph optimization
  - IMU preintegration
  - GPS/loop closure factors

#### LIO-Mapping
- **GitHub**: https://github.com/KIT-IBRS-Lab/lio-mapping

#### SLAM Toolbox
- **GitHub**: https://github.com/SteveMacenski/slam_toolbox
- **Description**: Modern ROS 2 SLAM tool
- **Features**: Synced/async modes, continuous mapping, map saving

### 1.3 RGB-D SLAM

#### RTAB-Map (Real-Time Appearance-Based Mapping)
- **Website**: https://introlab.github.io/rtabmap/
- **GitHub**: https://github.com/introlab/rtabmap
- **Paper**: Labbé, M., & Michaud, F. (2019). [RTAB-Map as an open-source lidar and visual simultaneous localization and mapping library for ROS and beyond](https://arxiv.org/abs/2103.00743). arXiv.
- **Features**:
  - RGB-D, stereo, LiDAR support
  - Loop closure detection (appearance-based)
  - Memory management for large-scale
  - ROS/ROS 2 integration

#### ElasticFusion
- **GitHub**: https://github.com/mp3guy/ElasticFusion
- **Paper**: Whelan, T., et al. (2015). [ElasticFusion: Real-time dense SLAM with elastic deformation](https://www.doc.ic.ac.uk/~sleutene/publications/elasticfusion.pdf). IJRR 2016.
- **Features**:
  - Dense 3D reconstruction
  - Surfel-based representation
  - Loop closure with deformation

#### KinectFusion
- **Original**: Newcombe, R. A., et al. (2011). [KinectFusion: Real-time dense surface mapping and tracking](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/kinectfusion-uist2011-newcombe.pdf). UIST 2011.
- **Features**:
  - RGB-D fusion
  - Truncated Signed Distance Function (TSDF)
  - Real-time 3D reconstruction

#### Kintinuous
- **GitHub**: https://github.com/mp3guy/Kintinuous
- **Description**: Extended KinectFusion with loop closure

#### BundleFusion
- **Paper**: Dai, A., et al. (2017). [BundleFusion: Real-time Globally Consistent 3D Reconstruction](https://arxiv.org/abs/1704.01060). SIGGRAPH 2017.
- **Features**: Global pose optimization, dynamic re-integration

#### InfiniTAM
- **GitHub**: https://github.com/victorprad/InfiniTAM
- **Paper**: Prisacariu, V. A., et al. (2012). [InfiniTAM: Real-time 3D Reconstruction](https://arxiv.org/abs/1510.05428)
- **Features**: CPU/GPU versions, mobile deployment

### 1.4 Visual-Inertial SLAM

#### VINS-Mono / VINS-Fusion
- **GitHub (Mono)**: https://github.com/HKUST-Aerial-Robotics/VINS-Mono
- **GitHub (Fusion)**: https://github.com/HKUST-Aerial-Robotics/VINS-Fusion
- **Paper**: Qin, T., Li, P., & Shen, S. (2018). [VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator](https://arxiv.org/abs/1708.03852). IEEE T-RO.
- **Features**:
  - Monocular + IMU fusion
  - Loop closure
  - External pose correction
  - ROS 2 support

#### OKVIS (Open Keyframe-based Visual-Inertial SLAM)
- **GitHub**: https://github.com/ethz-asl/okvis
- **Paper**: Leutenegger, S., et al. (2015). [Keyframe-based visual-inertial odometry using nonlinear optimization](https://arxiv.org/abs/1502.00627). IJRR 2015.
- **Features**:
  - Keyframe-based optimization
  - IMU preintegration
  - Multi-camera support

#### MSCKF (Multi-State Constraint Kalman Filter)
- **Original**: Mourikis, A. I., et al. (2007). [A Multi-State Constraint Kalman Filter for Vision-aided Inertial Navigation](https://www.ri.cmu.edu/publication_view.html?pub_id=5638). ICRA 2007.
- **ROS**: https://github.com/KumarRobotics/msckf_vio
- **Features**: EKF-based, computational efficiency

#### IMU-Preintegration
- **Paper**: Forster, C., Carlone, L., Dellaert, F., & Scaramuzza, D. (2015). [On-Manifold Preintegration for Real-Time Visual-Inertial Odometry](https://arxiv.org/abs/1512.02363). IEEE T-RO.
- **Library**: https://github.com/lihuang3/imu_preintegration

#### Basalt
- **GitHub**: https://github.com/daniilidis-group/basalt-mixed
- **Paper**: K糟er, V., et al. (2018). [BASALT: A Rock-Solid Foundation for Visual-Inertial Navigation](https://arxiv.org/abs/1904.11932)

#### Kimera
- **GitHub**: https://github.com/MIT-SPARK/Kimera
- **Paper**: Rosinol, A., et al. (2020). [Kimera: An Open-Source Library for Accurate, Robust, and Efficient Metric-Visual-Inertial SLAM](https://arxiv.org/abs/1910.02190). arXiv.
- **Features**: VIO, mesh reconstruction, semantic labels

### 1.5 SLAM Libraries & Datasets

#### OpenSLAM
- **Website**: https://openslam.org
- **Description**: Collection of SLAM algorithms and implementations

#### Datasets

| Dataset | Sensors | Environment | Link |
|---------|---------|-------------|------|
| **KITTI** | LiDAR, cameras, GPS | Outdoor driving | https://www.cvlibs.net/datasets/kitti |
| **EuRoC** | Stereo, IMU | Indoor drone | https://projects.asl.ethz.ch/datasets |
| **TUM-VIE** | RGB-D, IMU | Indoor | https://vision.in.tum.de/data/datasets |
| **Oxford RobotCar** | LiDAR, cameras | Outdoor driving | https://robotcar-dataset.robots.ox.ac.uk |
| **ford campus** | LiDAR, INS | Outdoor | https://data.kitware.com/#collection/59e6 |
| **Newer College** | LiDAR, IMU | Campus | https://www.newer-college-dataset.com |

---

## 2. Navigation Frameworks

### 2.1 ROS Navigation Stack

- **Website**: https://wiki.ros.org/navigation
- **GitHub**: https://github.com/ros-planning/navigation
- **Description**: Classic 2D navigation for differential drive robots

#### Architecture
```
┌──────────────────────────────────────────────────────────────┐
│                      Navigation Stack                         │
├──────────────────────────────────────────────────────────────┤
│  Move Base                 │  Recovery Behaviors             │
│  ├── Global Costmap        │  ├── Clear costmap             │
│  ├── Global Planner (A*)  │  ├── Rotate recovery           │
│  ├── Local Costmap        │  └── Backup                    │
│  └── Local Planner (DWA)  │                                │
├──────────────────────────────────────────────────────────────┤
│  Sensor Sources              │  Odometry Source              │
│  ├── LaserScan             │  ├── Odometry (wheel/visual)  │
│  ├── PointCloud            │  └── IMU                      │
│  └── Image                 │                              │
└──────────────────────────────────────────────────────────────┘
```

#### Costmaps
- **Costmap 2D**: https://wiki.ros.org/costmap_2d
- 2D grid with inflation for obstacles
- Layered architecture: Static, Obstacle, Inflation

### 2.2 Nav2 (ROS 2)

- **Website**: https://navigation.ros.org
- **GitHub**: https://github.com/ros-planning/navigation2
- **Paper**: Zheng, S., et al. (2023). [Nav2 v2: A Centralized Then Distributed Navigation System for Complex Robotic Operations](https://arxiv.org/abs/2309.16787). arXiv.
- **Current LTS**: Humble

#### Architecture
```
┌─────────────────────────────────────────────────────────────┐
│                    Nav2 Controller                          │
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐        │
│  │  Splitter   │→ │ Controller  │→ │ Progress    │        │
│  │  Server     │  │ Server      │  │ Checker     │        │
│  └─────────────┘  └─────────────┘  └─────────────┘        │
├─────────────────────────────────────────────────────────────┤
│                    Nav2 Planner                             │
│  ┌─────────────┐  ┌─────────────┐                          │
│  │  Planner    │  │  Path      │                          │
│  │  Server     │→ │  Manipulator│                          │
│  └─────────────┘  └─────────────┘                          │
├─────────────────────────────────────────────────────────────┤
│                    Nav2 Behavior Trees                      │
│  ┌─────────────────────────────────────────────────────┐   │
│  │  NavigateToPose → ComputePath → FollowPath → ...   │   │
│  └─────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────┘
```

#### Key Packages

| Package | Description |
|---------|-------------|
| `nav2_controller` | Path following and velocity control |
| `nav2_planner` | Global path planning |
| `nav2_behavior_tree` | BT execution framework |
| `nav2_costmap_2d` | 2D costmap generation |
| `nav2_waypoint_follower` | Waypoint execution |
| `nav2_map_server` | Map loading and storage |
| `nav2_amcl` | Adaptive Monte Carlo Localization |
| `nav2_bt_navigator` | BT-based navigation orchestrator |

#### BT Nodes (Behavior Tree)
- https://github.com/BehaviorTree/BehaviorTree.CPP
- https://github.com/micro-ROS/BehaviorTree

### 2.3 Local Planners

#### DWA (Dynamic Window Approach)
- **GitHub**: https://github.com/ros-planning/dwa_local_planner
- **Paper**: Fox, D., Burgard, W., & Thrun, S. (1997). [The dynamic window approach to collision avoidance](https://www.ri.cmu.edu/pub_files/pub/fox_david_1997_1/fox_david_1997_1.pdf). IEEE Robotics & Automation Magazine.
- **Features**: Velocity space sampling, dynamic constraints

#### TEB Local Planner
- **GitHub**: https://github.com/rst-tu-dortmund/teb_local_planner
- **Paper**: Rösmann, C., et al. (2012). [Trajectory modification considering dynamic constraints of autonomous robots](https://ais.in.formatik.de/forschung/publikationen/2012/roesmann12-trajectory.pdf). ROBOTIK 2012.
- **Features**:
  - Time-optimal trajectory
  - Ackermann and differential drive
  - Moving obstacle avoidance
  - Online trajectory adaptation

#### MPC Local Planner
- **GitHub**: https://github.com/rst-tu-dortmund/teb_local_planner (includes MPC)
- **ROS 2 MPC**: https://github.com/AprilRobotics/apriltag_navigation

#### RPP (Regulated Pure Pursuit)
- **GitHub**: https://github.com/ros-navigation/navigation2_tutorials
- **Description**: Pure pursuit with velocity regulation

#### EigenTrajectory
- **GitHub**: https://github.com/lekoook/EigenTrajectory

### 2.4 Global Planners

#### A* (A-Star)
- **Implementation**: `navfn` package
- **Features**: Grid-based optimal path
- **Variants**: Anytime A*, Lifelong Planning A*

#### Dijkstra
- **Implementation**: `navfn` package
- **Features**: Optimal cost path (no heuristic)

#### RRT* Global Planner
- **GitHub**: https://github.com/ros-planning/navigation2_tutorials
- **Features**: Optimal sampling-based planning

#### Theta*
- **Paper**: Nash, A., et al. (2007). [Theta*: Any-Angle Path Planning on Grids](https://arxiv.org/abs/1402.0561). AAAI 2007.
- **Features**: Any-angle path planning

#### Hybrid A*
- **Paper**: Dolgov, D., et al. (2010). [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1007/s10514-009-9140-6). IJRR 2010.
- **Features**: Ackermann kinematics, Hybrid A*

---

## 3. Kinematics & Inverse Kinematics

### 3.1 Forward Kinematics

Forward kinematics computes the end-effector pose from joint angles.

**DH Parameters (Denavit-Hartenberg)**:
```
θ = joint angle
d = link offset
a = link length
α = link twist
```

**Transformation Matrix**:
```python
# Homogeneous transformation
T = [[cos(θ), -sin(θ)*cos(α),  sin(θ)*sin(α), a*cos(θ)],
     [sin(θ),  cos(θ)*cos(α), -cos(θ)*sin(α), a*sin(θ)],
     [0,       sin(α),          cos(α),         d        ],
     [0,       0,                0,              1        ]]
```

### 3.2 Inverse Kinematics

Inverse kinematics computes joint angles to achieve a desired end-effector pose.

#### Analytical vs Numerical

| Method | Pros | Cons |
|--------|------|------|
| **Analytical** | Fast, exact | Robot-specific, complex derivation |
| **Numerical (Jacobian)** | General | Iterative, singularity sensitive |
| **CCD** | Simple, fast convergence | May not converge, local minima |
| **SVD** | Stable, handles singularities | Computationally expensive |
| **Damped Least Squares** | Stable near singularities | Introduces error |

#### Jacobian-Based IK

```python
# Damped Least Squares (DLS)
# θ_{k+1} = θ_k + J^T * error
# DLS: θ_{k+1} = θ_k + J^T * (J*J^T + λ²I)^{-1} * error
```

#### TRAC-IK
- **Website**: https://bitbucket.org/traclabs/trac_ik/src/master/
- **GitHub**: https://github.com/ros-planning/moveit_robots
- **Description**: Simultaneously runs multiple IK algorithms (SVD, Levenberg-Marquardt, SLSQP)
- **Advantage**: Handles kinematic singularities better than KDL

#### BioIK (Evolutionary)
- **GitHub**: https://github.com/Tesy/TEASY
- **Paper**: Rohmer, E., et al. (2015). [BioIK: Evolutionary Multi-Objective Inverse Kinematics](https://arxiv.org/abs/1509.04949)
- **Features**: Handles constraints, multiple solutions

### 3.3 Kinematics Libraries

#### KDL (Kinematics and Dynamics Library)
- **Website**: https://www.orocos.org/kdl
- **GitHub**: https://github.com/orocos/orocos_kinematics_dynamics
- **Description**: Part of Orocos project
- **Provides**:
  - Chain (serial links)
  - ChainFkSolver (forward kinematics)
  - ChainIkSolver (inverse kinematics)
  - ChainIkSolverPos_LMA (Levenberg-Marquardt)
  - ChainIkSolverVel_wdls (weighted damped least squares)
  - ChainDynParam (dynamics)

**Example**:
```cpp
#include <kdl/chain.hpp>
#include <kdl/chainfksolver.hpp>
#include <kdl/chainiksolver.hpp>

// Create chain from URDF
KDL::Chain chain;
if (!kdl_parser::treeFromParam("robot_description", tree)) error;
tree.getChain("base_link", "tip_link", chain);

// Forward kinematics
KDL::ChainFkSolverPos_recursive fk_solver(chain);
KDL::Frame pose;
fk_solver.JntToCart(joint_positions, pose);
```

#### IKFAST
- **Website**: https://www.ros.org/reps/rep-0103.html
- **GitHub**: https://github.com/robotics/ikfast
- **Description**: Generates analytic IK solvers from robot URDF
- **Advantage**: Exact, closed-form solutions (100x faster than numerical)

#### MoveIt IK
- **GitHub**: https://github.com/ros-planning/moveit2
- **Solvers**: KDL (default), TRAC-IK, BioIK, IKFAST

#### PyKinematics
- **GitHub**: https://github.com/清华大学/PyKinematics
- **Description**: Python kinematics for robot arms

#### Robotic Toolbox (MATLAB/Python)
- **MATLAB**: https://www.petercorke.com/robotics-toolbox
- **Python**: `roboticstoolbox-python`
- **GitHub**: https://github.com/petercorke/robotics-toolbox-python
- **Description**: Peter Corke's robotics toolbox with FK/IK, trajectories, dynamics

---

## 4. Motion Planning Algorithms

### 4.1 Sampling-Based Planning

#### RRT (Rapidly-Exploring Random Trees)
- **Original**: LaValle, S. M. (1998). [Rapidly-exploring random trees: A new tool for path planning](https://msl.cs.uiuc.edu/~lavalle/rrtaps.html). Technical Report.
- **Citation**: Kuffner, J. J., & LaValle, S. M. (2000). [RRT-Connect: An efficient approach to single-query path planning](https://msl.cs.uiuc.edu/~lavalle/papers/KufLav00b.pdf). ICRA 2000.

**Algorithm**:
```
1. Start with tree containing q_start
2. Sample random configuration q_rand
3. Find nearest neighbor q_near
4. Extend toward q_rand: q_new = q_near + epsilon * direction
5. If collision-free, add q_new to tree
6. Repeat until q_new within goal region
```

#### RRT* (Optimal RRT)
- **Paper**: Karaman, S., & Frazzoli, E. (2011). [Sampling-based algorithms for optimal motion planning](https://journals.sagepub.com/doi/abs/10.1177/0278364911406761). IJRR.
- **Key Feature**: Asymptotically optimal (rewiring neighbors)

#### RRT*-Smart
- **Improvement**: Bidirectional, smart sampling

#### PRM (Probabilistic Roadmap Method)
- **Paper**: Kavraki, L. E., et al. (1996). [Probabilistic roadmaps for path planning in high-dimensional configuration spaces](https://kavrakilab.org/Papers/kavraki96.tex). IEEE TRA.
- **Phase**: Learning (build graph) + Query (find path)

#### PRM*
- **Paper**: Karaman, S., & Frazzoli, E. (2011). Same as RRT* paper.
- **Key Feature**: Asymptotically optimal

#### BIT* (Batch Informed Trees)
- **Paper**: Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2015). [Batch Informed Trees (BIT*): Improved asymptotically-optimal kinodynamic motion planning](https://arxiv.org/abs/1405.5054). WAF 2015.
- **Features**: Informed sampling, works with dynamics

#### SST (Stable Sparse RRT)
- **Paper**: Li, Y., Littlefield, Z., & Bekris, K. E. (2016). [Asymptotically Optimal Sampling-based Kinodynamic Planning](https://arxiv.org/abs/1602.03576). IJRR.

### 4.2 Search-Based Planning

#### A* (A-Star)
- **Paper**: Hart, P. E., Nilsson, N. J., & Raphael, B. (1968). [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://ieeexplore.ieee.org/document/4082128). IEEE Trans. on SSC.
- **Algorithm**: f(n) = g(n) + h(n)

#### Dijkstra
- **Algorithm**: Uniform cost search (h(n) = 0)

#### Jump Point Search (JPS)
- **Paper**: Harabor, D., & Grastien, A. (2011). [Online Graph Pruning for Pathfinding on Grid Maps](https://arxiv.org/abs/1110.0337). AAAI 2011.
- **Features**: 3-10x faster than A* on grids

#### Hybrid A*
- **Paper**: Dolgov, D., et al. (2010). [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1007/s10514-009-9140-6). IJRR 2010.
- **Features**: Kinematic constraints, 3D planning

#### State Lattice Planning
- **Paper**: Pivtoraiko, M., Knepper, R. A., & Kelly, A. (2009). [Differentially constrained mobile robot motion planning in state lattices](https://www.ri.cmu.edu/publication_view.html?pub_id=6667). JFR 2009.
- **Features**: Kinematic constraints, state space discretization

### 4.3 Optimization-Based Planning

#### CHOMP (Covariant Hamiltonian Optimization)
- **GitHub**: https://github.com/ros-planning/moveit_chomp_planner
- **Paper**: Ratliff, N., Zucker, M., Bagnell, J. A., & Srinivasa, S. (2009). [CHOMP: Gradient Optimization Techniques for Efficient Motion Planning](https://www.ri.cmu.edu/pub_files/2009/9/Ratliff_2009_1.pdf). ICRA 2009.
- **Features**: Covariant gradient descent, obstacle avoidance

#### STOMP (Stochastic Trajectory Optimization)
- **Paper**: Kalakrishnan, M., et al. (2011). [STOMP: A stochastic trajectory optimization motion planning algorithm](https://www.ri.cmu.edu/pub_files/2011/3/Kalakrishnan11.pdf). IJRR 2011.
- **Features**: No gradient required, noisy exploration

#### TrajOpt (Trajectory Optimization)
- **GitHub**: https://github.com/aravind Rao5/trajopt_ros
- **Paper**: Schulman, J., et al. (2013). [Finding Locally Optimal, Collision-Free Trajectories with Sequential Convex Optimization](https://arxiv.org/abs/1211.0059). RSS 2013.
- **Features**: Sequential convex optimization, constraints

#### GNATS (Gradient-Based Online Trajectory)
- **Paper**: Zhou, X., et al. (2020). [GNATS: Gradient-Based Online Trajectory](https://arxiv.org/abs/2005.00969). IROS 2020.

### 4.4 Kinodynamic Planning

Kinodynamic planning considers system dynamics and physical constraints.

#### LQR-Assisted RRT
- Combines RRT sampling with LQR cost-to-go

#### RRT with Dynamics
- **Paper**: Kindel, O., et al. (2000). [Kinodynamic Motion Planning Bumping Up the Speed](https://www.ri.cmu.edu/pub_files/pub4/kindel_olaf_2000_1/kindel_olaf_2000_1.pdf). ICRA 2000.

#### S-TaRT (Structured Trajectory RRT)
- **Paper**: Li, Y., et al. (2022). [S-TaRT: A Scalable Architecture for Real-Time Motion Planning](https://arxiv.org/abs/2203.04022)

#### OMPL (Open Motion Planning Library)
- **Website**: https://ompl.kavrakilab.org
- **GitHub**: https://github.com/ompl/ompl
- **Citation**: Şucan, I. A., Moll, M., & Kavraki, L. E. (2012). [The Open Motion Planning Library](https://ompl.kavrakilab.org/citations.html). IEEE RAM 2012.
- **Algorithms**: RRT, RRT*, PRM, PRM*, EST, SBL, BIT*, KPIECE, etc.

---

## 5. Costmaps & Mapping

### 2D Costmaps

#### Layered Architecture
```
┌─────────────────────────────────────┐
│           Costmap 2D                │
├─────────────────────────────────────┤
│  Inflation Layer (obstacle inflation)│
│  Obstacle Layer (sensor data)      │
│  Static Layer (map)                │
└─────────────────────────────────────┘
```

#### ROS 2 Costmap
- **GitHub**: https://github.com/ros-planning/navigation2/tree/main/nav2_costmap_2d

### 3D Mapping

#### OctoMap
- **Website**: https://octomap.github.io
- **GitHub**: https://github.com/OctoMap/octomap
- **Paper**: Hornung, A., et al. (2013). [OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees](https://octomap.github.io/octomap/media/octomap_tro2013.pdf). Autonomous Robots.
- **Features**:
  - Volumetric 3D occupancy
  - Probabilistic updates
  - Efficient ray casting
  - ROS integration

#### Voxblox
- **GitHub**: https://github.com/ethz-asl/voxblox
- **Paper**: Oleynikova, H., et al. (2017). [Voxblox: Incremental 3D Voxel ELAS](https://arxiv.org/abs/1611.03628). ICRA 2017.
- **Features**: Euclidean Signed Distance Field (ESDF)

#### TSDF (Truncated Signed Distance Function)
- Used in dense 3D reconstruction (KinectFusion, ElasticFusion)
- **Paper**: Curless, B., & Levoy, M. (1996). [A Volumetric Method for Building Complex Models from Range Images](https://graphics.stanford.edu/papers/volumetric-sdf/volcap.pdf). SIGGRAPH 1996.

### Semantic Mapping

#### Semantic SLAM++
- **Paper**: Nicholson, L., et al. (2018). [Semantic SLAM++](https://arxiv.org/abs/1812.03532)
- **Features**: Object-level map

#### Semantic Scene Completion
- **Paper**: Song, S., et al. (2017). [Semantic Scene Completion from a Single Depth Image](https://cvpr2017.github.io/papers/1025.pdf). CVPR 2017.

---

## 6. Localization

### AMCL (Adaptive Monte Carlo Localization)
- **Website**: https://wiki.ros.org/amcl
- **GitHub**: https://github.com/ros-planning/navigation2/tree/main/nav2_amcl
- **Paper**: Fox, D. (2003). [Adapting the sample size in particle filters through KLD-sampling](https://robots.ostrale.de/papers/Fox03adapting.pdf). Autonomous Robots.
- **Description**: Particle filter for 2D robot localization
- **Features**:
  - KLD-sampling (adapts particle count)
  - Laser scan matching integration
  - Odometry motion model

### Particle Filters

**Algorithm**:
```
1. Initialize particles at known pose
2. Predict: particle motion based on odometry/control
3. Update: weight particles by sensor likelihood
4. Resample: draw new particles from distribution
5. Estimate: weighted mean of particles
```

### Kalman Filters

#### EKF (Extended Kalman Filter)
- **Paper**: Julier, S. J., & Uhlmann, J. K. (1997). [New Extension of the Kalman Filter to Nonlinear Systems](https://www.cs.unc.edu/~welch/kalman/media/ref/Julier1997.pdf). SPIE 1997.
- **Use**: Fusing sensor data for state estimation

#### UKF (Unscented Kalman Filter)
- **Paper**: Wan, E. A., & van der Merwe, R. (2000). [The Unscented Kalman Filter for Nonlinear Estimation](https://www.seas.harvard.edu/courses/281/papers/UKF_Wan_vanMerwe_2000.pdf). AS-SPCC 2000.
- **Use**: Highly nonlinear systems

### Scan Matching

#### ICP (Iterative Closest Point)
- **Paper**: Besl, P. J., & McKay, N. D. (1992). [A Method for Registration of 3-D Shapes](https://ieeexplore.ieee.org/document/121792). IEEE TPAMI.
- **Variants**: Point-to-point, point-to-plane, generalized ICP

#### NDT (Normal Distributions Transform)
- **Paper**: Biber, P., & Strasser, W. (2003). [The Normal Distributions Transform: A New Approach to Laser Scan Matching in Mobile Robotics](https://www.ri.cmu.edu/pub_files/pub4/biber_peter_2003_1/biber_peter_2003_1.pdf). IROS 2003.
- **Features**: Probabilistic registration, efficient

---

## 7. Control Systems

### PID Control
- **Website**: https://wiki.ros.org/PID
- **GitHub**: https://github.com/ros-controls/ros_controllers
- **Equation**: u(t) = K_p e(t) + K_i ∫e(t)dt + K_d de(t)/dt

**Tuning**:
```python
# Discrete PID
error = setpoint - measured
integral += error * dt
derivative = (error - prev_error) / dt
output = Kp * error + Ki * integral + Kd * derivative
prev_error = error
```

### ROS Control
- **GitHub**: https://github.com/ros-controls/ros_control
- **GitHub (ROS 2)**: https://github.com/ros-controls/ros2_control
- **Components**:
  - Controller Manager
  - Joint Trajectory Controller
  - Effort/Position/Velocity Command interfaces

### MPC (Model Predictive Control)

#### OSQP (Operator Splitting Quadratic Program)
- **Website**: https://osqp.org
- **GitHub**: https://github.com/osqp/osqp
- **Description**: Fast QP solver for MPC

#### acados
- **Website**: https://docs.acados.org
- **GitHub**: https://github.com/acados/acados
- **Description**: Optimized embedded optimal control

### LQR (Linear Quadratic Regulator)

```python
# SolveRiccati: P = A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A + Q
# Optimal gain: K = (R + B^T P B)^{-1} B^T P A
# Control: u = -K x
```

### Force Control

#### Impedance Control
- **Paper**: Hogan, N. (1985). [Impedance Control: An Approach to Manipulation](https://www.ri.cmu.edu/pub_files/pub2/hogan_neville_1985_2/hogan_neville_1985_2.pdf). ASME J. DSMC 1985.
- **Equation**: F = M(x_d - x) + B(ṋ_d - ẋ) + K(x_d - x)

---

## 8. Awesome References

### SLAM & Perception
| Resource | GitHub | Description |
|----------|--------|-------------|
| awesome-slam | https://github.com/kanster/awesome-slam |
| awesome-visual-slam | https://github.com/tzutalin/awesome-visual-slam |
| awesome-point-cloud-analysis | https://github.com/YinengL/awesome-pointcloud-analysis |
| awesome-semantic-segmentation | https://github.com/nightrome/awesome-semantic-segmentation |

### Motion Planning
| Resource | GitHub | Description |
|----------|--------|-------------|
| awesome-motion-planning | https://github.com/Ly0n/awesome-motion-planning |
| awesome-collision-detection | https://github.com/Ly0n/awesome-collision-detection |
| OMPL Algorithms | https://ompl.kavrakilab.org/algorithms.html |

### Navigation
| Resource | GitHub | Description |
|----------|--------|-------------|
| awesome-nav | https://github.com/rapyuta-robotics/awesome-nav |
| awesome-mobile-robot | https://github.com/paciano34/awesome-mobile-robot |
| ROS Navigation | https://wiki.ros.org/navigation |

### Kinematics
| Resource | GitHub | Description |
|----------|--------|-------------|
| robotics-toolbox-python | https://github.com/petercorke/robotics-toolbox-python |
| PyDy | https://github.com/pydy/pydy |
| RigidBodyDynamics.jl | https://github.com/JuliaRobotics/RigidBodyDynamics.jl |

---

## 9. Key Papers & Citations

### SLAM
1. Hess, W., et al. (2016). [Real-time loop closure in 2D LIDAR SLAM](https://research.google.com pubs/44706/). ICRA 2016.
2. Campos, C., et al. (2021). [ORB-SLAM3: An Accurate Open-Source SLAM System](https://arxiv.org/abs/2007.11898). IEEE T-RO.
3. Engel, J., et al. (2014). [LSD-SLAM: Large-Scale Direct Monocular SLAM](https://vision.in.tum.de/research/slam-research/lsd-slam). ECCV 2014.
4. Labbé, M., & Michaud, F. (2019). [RTAB-Map as an open-source lidar and visual SLAM library](https://arxiv.org/abs/2103.00743). arXiv.
5. Qin, T., et al. (2018). [VINS-Mono: A Robust Monocular Visual-Inertial State Estimator](https://arxiv.org/abs/1708.03852). IEEE T-RO.
6. Zhang, J., & Singh, S. (2014). [LOAM: Lidar Odometry and Mapping in Real-time](https://www.ros.org/papers/loam/). RSS 2014.

### Navigation
7. Zheng, S., et al. (2023). [Nav2 v2: A Centralized Then Distributed Navigation System](https://arxiv.org/abs/2309.16787). arXiv.
8. Rösmann, C., et al. (2012). [Trajectory modification considering dynamic constraints](https://ais.in.formatik.de/forschung/publikationen/2012/roesmann12-trajectory.pdf). ROBOTIK 2012.
9. Fox, D., et al. (1997). [The dynamic window approach to collision avoidance](https://www.ri.cmu.edu/pub_files/pub/fox_david_1997_1/fox_david_1997_1.pdf). IEEE RAM.

### Kinematics
10. Featherstone, R. (2014). [ Rigid Body Dynamics Algorithms](https://link.springer.com/book/10.1007/978-1-4899-7560-7). Springer.
11. Şucan, I. A., et al. (2012). [The Open Motion Planning Library](https://ompl.kavrakilab.org/citations.html). IEEE RAM.

### Motion Planning
12. LaValle, S. M. (1998). [Rapidly-exploring random trees: A new tool for path planning](https://msl.cs.uiuc.edu/~lavalle/rrtaps.html). Technical Report.
13. Karaman, S., & Frazzoli, E. (2011). [Sampling-based algorithms for optimal motion planning](https://journals.sagepub.com/doi/abs/10.1177/0278364911406761). IJRR.
14. Kuffner, J. J., & LaValle, S. M. (2000). [RRT-Connect: An efficient approach to single-query path planning](https://msl.cs.uiuc.edu/~lavalle/papers/KufLav00b.pdf). ICRA 2000.
15. Ratliff, N., et al. (2009). [CHOMP: Gradient Optimization Techniques for Efficient Motion Planning](https://www.ri.cmu.edu/pub_files/2009/9/Ratliff_2009_1.pdf). ICRA 2009.

### Localization
16. Fox, D. (2003). [Adapting the sample size in particle filters through KLD-sampling](https://robots.ostrale.de/papers/Fox03adapting.pdf). Autonomous Robots.

---

## Quick Reference

### Algorithms by Use Case

| Use Case | Algorithms |
|----------|------------|
| **Indoor 2D Navigation** | A* + DWA, A* + TEB |
| **Outdoor Navigation** | Hybrid A*, State Lattice |
| **Manipulation** | RRT*, CHOMP, STOMP, TrajOpt |
| **Drone Flight** | RRT*, BIT*, MPC |
| **Dense 3D Reconstruction** | KinectFusion, ElasticFusion |
| **Sparse SLAM** | ORB-SLAM3, LSD-SLAM, DSO |
| **LiDAR SLAM** | Cartographer, LOAM, LIO-SAM |
| **Visual-Inertial** | VINS-Mono, OKVIS, MSCKF |

### ROS Packages

| Task | ROS 1 Package | ROS 2 Package |
|------|---------------|---------------|
| SLAM | `slam_gmapping`, `cartographer` | `slam_toolbox`, `cartographer_ros` |
| Navigation | `navigation` | `navigation2` |
| Local Planner | `dwa_local_planner` | `nav2_controller` |
| Global Planner | `navfn` | `nav2_planner` |
| Localization | `amcl` | `nav2_amcl` |
| IK | `trac_ik`, `kdl_kinematics` | Same (via MoveIt) |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, simulations.md, ros_2.md*
