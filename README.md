# Open Robotics Research Repository

Comprehensive robotics research survey covering software, simulation, hardware, and applied research.

## Contents

| File | Lines | Description |
|------|-------|-------------|
| `robotics_research_survey.md` | 730 | Original 7-category survey with all hyperlinks and citations |
| `ros_2.md` | 931 | ROS 2 deep dive — DDS, RMW, QoS, navigation, manipulation |
| `simulations.md` | 1,215 | Physics engines (MuJoCo, PhysX, Bullet) and simulators |
| `planning.md` | 845 | Navigation, SLAM (ORB-SLAM3, Cartographer), motion planning |
| `behaviour_trees_planning.md` | 885 | Behavior Trees, HTN, PDDL, SMACH, TAMP, task planning |
| `calibration_estimation.md` | 989 | Robot calibration, hand-eye calibration, EKF/UKF/PF, sensor fusion |
| `medical_robotics.md` | 999 | Surgical robotics (da Vinci), rehabilitation, exoskeletons, prosthetics |
| `sim2real.md` | 716 | Domain randomization, RL, system ID, sim-to-real transfer |
| `ai_models.md` | 776 | AI Models, VLA, Embodied AI, Platforms |
| `hri.md` | 587 | Human-Robot Interaction, Social Robotics, Cobots |
| `control_theory.md` | 887 | Control Theory: PID, LQR, MPC, Impedance, Kalman |
| `aerial_robotics.md` | 880 | UAV, PX4, ArduPilot, flight dynamics, VIO, swarm |
| `legged_robotics.md` | 747 | Quadrupeds, humanoids, bipedal walking, Spot, ANYmal |
| `autonomous_vehicles.md` | 1006 | Self-driving, AV stacks, perception, CARLA, Waymo |
| `multi_robot.md` | 1004 | Swarm, formation control, multi-agent coordination, consensus |
| `esp32_robotics_research.md` | 366 | ESP32 in robotics — sensors, actuators, RTOS integration |
| `raspberry_pi_robotics_research.md` | 444 | Raspberry Pi in robotics — ROS nodes, computer vision |
| `jetson_robotics_research.md` | 466 | NVIDIA Jetson in robotics — edge AI, deep learning inference |

**Total**: 10 documents, ~7,000+ lines of structured robotics research

---

## Quick Links to External Resources

### Operating Systems & Middleware
- [ROS](https://www.ros.org) | [ROS2](https://www.ros.org) | [micro-ROS](https://micro.ros.org)
- [MoveIt](https://moveit.ros.org) | [OMPL](https://ompl.kavrakilab.org)
- [YARP](https://www.yarp.it) | [ROS Industrial](https://rosindustrial.org)

### SLAM & Navigation
- [Cartographer](https://cartographer.readthedocs.io) | [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)
- [RTAB-Map](https://introlab.github.io/rtabmap/) | [Nav2](https://navigation.ros.org)
- [KDL](https://www.orocos.org/kdl) | [OpenSLAM](https://openslam.org)

### Simulation
- [Gazebo](https://gazebosim.org) | [MuJoCo](https://mujoco.org) | [PyBullet](https://pybullet.org)
- [Isaac Sim](https://developer.nvidia.com/isaac-sim) | [Webots](https://www.cyberbotics.com)
- [AirSim](https://microsoft.github.io/AirSim/) | [Unity ML Agents](https://unity.com/machine-learning/unity-ml-agents)

### Computer Vision & ML
- [OpenCV](https://opencv.org) | [PCL](https://pointclouds.org) | [Intel RealSense](https://www.intelrealsense.com/developers)
- [PyTorch](https://pytorch.org) | [TensorFlow](https://www.tensorflow.org) | [JAX](https://jax.readthedocs.io)

### Control & Dynamics
- [Drake (MIT)](https://drake.mit.edu) | [CasADi](https://web.casadi.org) | [acados](https://docs.acados.org)

### Hardware
- [Dynamixel](https://www.robotis.us/dynamixel/) | [MAXON](https://www.maxongroup.com)
- [NVIDIA Jetson](https://developer.nvidia.com/embedded-computing)
- [Velodyne LiDAR](https://velodynelidar.com) | [Ouster](https://ouster.com)

### Open-Source Robots
- [TurtleBot](https://www.turtlebot.com) | [Robotis OP3](https://www.robotis.us/op3/)
- [Franka Panda](https://www.franka.de) | [WidowX](https://www.trossenrobotics.com/widowx)
- [MIT Cheetah](https://github.com/mit-biped-robotics/mit-biped-robotics.github.io) | [Spot](https://www.bostondynamics.com/spot)

### Research Labs
- [MIT CSAIL](https://www.csail.mit.edu) | [CMU RI](https://www.ri.cmu.edu)
- [Berkeley RAIL](https://sites.google.com/berkeley.edu/rail) | [ETH ASL](https://asl.ethz.ch)
- [Stanford IRIS](https://ori.ox.ac.uk) | [Oxford ORI](https://ori.ox.ac.uk)

### Key Conferences
- [ICRA](https://www.ieee-icra.org) | [IROS](https://iros.org)
- [RSS](https://www.robotics-science.org) | [CoRL](https://www.corl.org)

### Sim-to-Real Papers
- [Tobin et al. 2017](https://arxiv.org/abs/1703.06907) (Domain Randomization)
- [James et al. 2019](https://arxiv.org/abs/1810.01257) (Sim-to-Real Transfer)
- [Schulman et al. 2017](https://arxiv.org/abs/1707.06347) (PPO)
- [Haarnoja et al. 2018](https://arxiv.org/abs/1801.01290) (SAC)
- [Todorov et al. 2012](https://arxiv.org/abs/1201.9564) (MuJoCo)

### VLA Models & AI Robotics
- [RT-1 (Google)](https://arxiv.org/abs/2212.06817) | [RT-2 (Google DeepMind)](https://arxiv.org/abs/2307.15892)
- [PaLM-E (Google)](https://arxiv.org/abs/2303.03378) | [VoxPoser (Stanford)](https://arxiv.org/abs/2307.05973)
- [Open X-Embodiment](https://open-x-embodiment.github.io/) | [OXE Dataset](https://github.com/google-research/open_x_embodiment)
- [Physical Intelligence](https://www.physicalintelligence.com/) | [Covariant AI](https://www.covariant.ai/)

### Human-Robot Interaction
- [ACM/IEEE HRI Conference](https://humanrobotinteraction.org)
- [Stanford HRI Lab](https://hri.stanford.edu) | [CMU HRI Lab](https://hri.ri.cmu.edu)
- [PARO Therapeutic Robot](https://www.parorobots.com) | [NAO Robot](https://www.softbankrobotics.com/nao)
- [ISO 10218](https://www.iso.org) | [ISO/TS 15066](https://www.iso.org) (Collaborative Robot Safety)
