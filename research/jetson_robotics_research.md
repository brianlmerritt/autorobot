# NVIDIA Jetson for Robotics Research

A comprehensive survey of NVIDIA Jetson embedded AI platforms in robotics applications, covering software frameworks, libraries, repositories, and use cases.

---

## Table of Contents

1. [Overview](#1-overview)
2. [Official Resources](#2-official-resources)
3. [Use in Robotics](#3-use-in-robotics)
4. [Software Stack (JetPack SDK)](#4-software-stack-jetpack-sdk)
5. [ROS/ROS2 Support (Isaac ROS)](#5-rosros2-support-isaac-ros)
6. [Notable GitHub Repositories](#6-notable-github-repositories)
7. [Awesome Lists & Collections](#7-awesome-lists--collections)
8. [Edge ML Frameworks](#8-edge-ml-frameworks)
9. [Comparison with Other AI Accelerators](#9-comparison-with-other-ai-accelerators)

---

## 1. Overview

| Specification | Jetson Nano | Jetson Orin NX | Jetson AGX Orin |
|--------------|-------------|----------------|-----------------|
| **GPU** | 128-core Maxwell | 1024-core Ampere | 2048-core Ampere |
| **CPU** | 4-core Cortex-A57 | 8-core Cortex-A78AE | 12-core Cortex-A78AE |
| **RAM** | 4 GB LPDDR4 | 8/16 GB LPDDR5 | 8/16/32 GB LPDDR5 |
| **AI Performance** | 472 GFLOPS (FP16) | 100 TOPS (INT8) | 275 TOPS (INT8) |
| **CSI Cameras** | 2x (MIPI CSI-2) | 6x | 6x |
| **PCIe** | 1x Gen 2 | 1x Gen 4 | x8 Gen 4 |
| **Power** | 5-10W (Micro-USB) | 10-25W | 15-60W |
| **Price** | ~$99 (4GB) | ~$399-499 | ~$599-999 |
| **Robot Use** | Education, light vision | Perception + navigation | Full autonomy |

### Use Case Recommendations

| Application | Recommended | Alternative |
|-------------|-------------|-------------|
| **Education, line following** | Jetson Nano | Raspberry Pi 4 |
| **Autonomous vehicles, SLAM** | Orin NX 16GB | AGX Orin |
| **Manipulation, deep learning** | AGX Orin 32GB | Orin NX 16GB |
| **Drone AI, edge inference** | Orin NX 8GB | Nano (power limited) |
| **Warehouse AMRs** | AGX Orin | Orin NX |

---

## 2. Official Resources

### NVIDIA Jetson Developer
- **Main Page**: https://developer.nvidia.com/embedded/jetson-developer-hub
- **Jetson Catalog**: https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/
- **Embedded Systems Page**: https://developer.nvidia.com/embedded/jetson-modules

### JetPack SDK
- **JetPack Download**: https://developer.nvidia.com/jetpack
- **JetPack Documentation**: https://docs.nvidia.com/jetson/jetpack/
- **Release Notes**: https://docs.nvidia.com/jetson/jetpack/release-notes/

### Isaac Platform
- **Isaac ROS**: https://developer.nvidia.com/isaac/isaac-ros
- **Isaac Sim**: https://developer.nvidia.com/isaac/sim-simulation
- **Isaac Manipulator**: https://developer.nvidia.com/isaac/isaac-manipulator

### Community & Support
- **NVIDIA Forums**: https://forums.developer.nvidia.com/t/embedded-systems/
- **Jetson AI Projects**: https://developer.nvidia.com/embedded/community/jetson-projects
- **Jetson Zoo**: https://www.jetson-ai-lab.com

---

## 3. Use in Robotics

### Autonomous Vehicles
- **Self-driving cars**: Research platforms for perception, planning, and control
- **Warehouse robots**: Amazon's fulfillment automation uses Jetson-based systems
- **Delivery robots**: Last-mile delivery with sidewalk navigation
- **Agricultural robots**: Crop monitoring, autonomous tractors, harvesting

### Drones & Aerial Robotics
- **Mapping drones**: 3D reconstruction from aerial imagery
- **Inspection drones**: Power line, infrastructure, solar farm inspection
- **Precision agriculture**: NDVI analysis, targeted spraying
- **Autonomous flight**: Edge ML for obstacle avoidance

### Industrial Manipulation
- **Robotic arms**: Pick-and-place with vision-based control
- **Assembly robots**: Precise manipulation with force feedback
- **Quality inspection**: Automated visual inspection on assembly lines
- **Bin picking**: 3D perception for unstructured picking

### Humanoid & Legged Robots
- **Robotis OP3**: Humanoid research platform with Jetson compute
- **Fourier Intelligence**: Rehabilitation exoskeletons with AGX Orin
- **Agile Robots**: Commercial manipulation with Isaac ROS

### Service & Social Robots
- **Companion robots**: Elderly care, hospitality
- **Disinfection robots**: UV-C autonomous navigation
- **Retail robots**: Inventory management, customer assistance

---

## 4. Software Stack (JetPack SDK)

### JetPack Components Overview
```
JetPack 6.x
├── L4T (Linux for Tegra) - Ubuntu 22.04 base
├── CUDA Toolkit 12.x
├── cuDNN 9.x
├── TensorRT 10.x
├── DeepStream 7.x
├── VPI 4.x (Vision Programming Interface)
├── OpenCV 4.x (with CUDA)
├── ROS 2 Humble
└── Container Runtime (Docker, containerd)
```

### Core Components

#### CUDA Toolkit
- **Website**: https://developer.nvidia.com/cuda-toolkit
- **Documentation**: https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/
- **Version**: 12.x (JetPack 6.x)
- **Description**: Parallel computing platform for GPU-accelerated applications
- **Robotics Use**: GPU-accelerated perception, planning, and ML inference

#### cuDNN (CUDA Deep Neural Network Library)
- **Website**: https://developer.nvidia.com/cudnn
- **Documentation**: https://docs.nvidia.com/deeplearning/cudnn/
- **Description**: GPU-accelerated primitives for deep learning
- **Robotics Use**: Faster CNN inference for object detection, segmentation

#### TensorRT
- **Website**: https://developer.nvidia.com/tensorrt
- **Documentation**: https://docs.nvidia.com/tensorrt/
- **Description**: High-performance deep learning inference optimizer and runtime
- **Features**: INT8/FP16 quantization, layer fusion, batching
- **Robotics Use**: Real-time object detection (YOLO, SSD), pose estimation

#### DeepStream
- **Website**: https://developer.nvidia.com/deepstream-sdk
- **Documentation**: https://docs.nvidia.com/metropolis/deepstream/
- **Description**: Streaming analytics toolkit for video understanding
- **Robotics Use**: Multi-camera perception, video analytics pipelines

#### VPI (Vision Programming Interface)
- **Website**: https://developer.nvidia.com/vpi
- **Documentation**: https://docs.nvidia.com/vpi/
- **Description**: Computer vision and image processing library
- **Features**: Stereo disparity, Harris corner, Gaussian blur, perspective warp
- **Robotics Use**: Pre-processing for SLAM, calibration, feature tracking

#### OpenCV (with CUDA)
- **Website**: https://opencv.org
- **Installation**: Pre-installed with JetPack; CUDA-accelerated
- **Description**: Computer vision library with GPU support
- **Robotics Use**: Object detection, visual odometry, camera calibration

### Isaac ROS Packages

#### Isaac ROS Core
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_common
- **Description**: Common utilities, Docker infrastructure, launch files

#### Isaac ROS Image Pipeline
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_image_pipeline
- **Description**: Camera calibration, rectification, stereo processing

#### Isaac ROS Visual SLAM
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam
- **Description**: Stereo visual odometry and SLAM (based on Kimera)

#### Isaac ROS NvEngine (TensorRT)
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvengine
- **Description**: TensorRT integration for ROS 2

#### Isaac ROS Navigation
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_navigation
- **Description**: Path planning and navigation stack

#### Isaac ROS AprilTag
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_apriltag
- **Description**: AprilTags detection and localization

#### Isaac ROS DNN Inference
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_dnn_inference
- **Description**: DNN model loading and inference pipeline

#### Isaac ROS NITROS
- **Description**: NVIDIA Isaac Transport for ROS 2, using GPU acceleration for sensor processing

---

## 5. ROS/ROS2 Support (Isaac ROS)

### Supported Distributions
- **ROS 2 Humble Hawksbill** (Ubuntu 22.04) - Recommended
- **ROS 2 Iron Irwini** (Ubuntu 22.04)
- **ROS 2 Galactic** (Ubuntu 20.04) - EOL

### Installation Methods

#### Docker-Based (Recommended)
- **Isaac ROS Docker**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_common
- **Pattern**: `isaac_ros_common/scripts/run_dev.sh`
- **Benefit**: Consistent environment, no host dependency conflicts

#### Native Installation
- **Guide**: https://nvidia-isaac.github.io/isaac_ros/doc/installation.html
- **Steps**: Install JetPack, then ROS 2, then Isaac ROS packages

### Isaac Sim (Simulation)
- **Website**: https://developer.nvidia.com/isaac/sim-simulation
- **Documentation**: https://docs.omniverse.nvidia.com/isaacsim/
- **Description**: High-fidelity robotics simulation on Omniverse
- **Features**: PhysX physics, RTX rendering, ROS 2 connectors
- **Robotics Use**: Sim-to-real training, algorithm testing

### Nav2 on Jetson

#### Official Nav2 Documentation
- **Website**: https://navigation.ros.org
- **GitHub**: https://github.com/ros-planning/navigation2
- **Jetson Guide**: https://navigation.ros.org/_agents/nvidia/jetson/index.html

#### Navigation2 v2 Features
- **Behavior Trees**: Modular task decomposition
- **Server/Client Architecture**: Pluggable planners, controllers, bt_navigators
- **Lifecycle Management**: Node health and state management

---

## 6. Notable GitHub Repositories

### Official NVIDIA Repositories

#### jetson-containers
- **GitHub**: https://github.com/dusty-nv/jetson-containers
- **Stars**: ~4.5K
- **Description**: Docker containers for ML frameworks on Jetson (PyTorch, TensorFlow, ONNX, etc.)
- **Maintainer**: dusty-nv (NVIDIA)
- **Updated**: Active

#### jetson-reinforcement
- **GitHub**: https://github.com/dusty-nv/jetson-reinforcement
- **Description**: Reinforcement learning on Jetson with Gazebo, ROS, and NVIDIA RL
- **Features**: PPO, SAC, Q-Learning examples

#### jetson-inference
- **GitHub**: https://github.com/dusty-nv/jetson-inference
- **Stars**: ~5K
- **Description**: TensorRT inference engine with pre-trained models (DetectNet, classification)
- **Features**: MobileNet, ResNet, SSD, YOLO, PoseNet

#### jetson-utils
- **GitHub**: https://github.com/dusty-nv/j jetson-utils
- **Description**: CUDA utilities for camera, display, and image processing

#### NVIDIA-AI-IOT
- **GitHub**: https://github.com/NVIDIA-AI-IOT
- **Description**: NVIDIA AI IoT sample applications and reference implementations
- **Notable**: NVIDIA Metropolis for video analytics

### Community Repositories

#### jetsonhacks
- **GitHub**: https://github.com/jetsonhacks
- **Description**: Tutorials, setup scripts, and project examples
- **Popular**: jetsonhacks/jetsonGPIO, jetsonhacks/installJetPack

#### jetson-stats
- **GitHub**: https://github.com/rbtying/jetson-stats
- **Description**: Monitoring tool for Jetson (temperature, frequency, memory, processes)

#### jetson-electronic
- **GitHub**: https://github.com/铿禁 jtop? Actually: https://github.com/rbtying/jetson-stats

#### ros2_jetson_bringup
- **GitHub**: https://github.com/xyGuo竹/ros2_jetson_bringup
- **Description**: ROS 2 bringup utilities for Jetson platforms

### Robot-Specific Projects

#### Isaac ROS Carter
- **Description**: Reference platform for autonomous mobile robotics
- **Based on**: Clearpath Husky with NVIDIA sensors

#### Isaac ROS Hello World
- **GitHub**: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_hello_world
- **Description**: Minimal example to verify Isaac ROS installation

#### Oak-D-ROS2
- **GitHub**: https://github.com/luxonis/depthai-ros
- **Description**: Luxonis OAK-D camera ROS 2 drivers (works on Jetson)

#### realsense-ros
- **GitHub**: https://github.com/IntelRealSense/realsense-ros
- **Description**: Intel RealSense camera ROS 2 drivers (Jetson compatible)

### Perception & ML

#### TensorFlow Lite for Jetson
- **GitHub**: https://github.com/NVIDIA-AI-IOT/tensorflow_ltempo
- **Description**: TensorFlow Lite inference on Jetson with GPU acceleration

#### PyTorch for Jetson
- **Forum Thread**: https://forums.developer.nvidia.com/t/pytorch-for-jetson/72080
- **Description**: Pre-built PyTorch wheels for Jetson (JPytorch)
- **Note**: Check forum for latest wheel URLs

#### ONNX Runtime on Jetson
- **GitHub**: https://github.com/microsoft/onnxruntime
- **Description**: Cross-platform ML inference engine with CUDA execution provider

#### Triton Inference Server (Jetson)
- **Website**: https://developer.nvidia.com/nvidia-triton-inference-server
- **Description**: Production ML inference server, deployable on Jetson AGX Orin

---

## 7. Awesome Lists & Collections

### Awesome Jetson
- **GitHub**: https://github.com/jetsonhacks/awesome-jetson
- **Description**: Curated list of Jetson resources, projects, and tutorials
- **Sections**: Setup, projects, AI/ML, ROS, simulation

### Awesome Robotics
- **GitHub**: https://github.com/Kiloreux/awesome-robotics
- **Description**: General robotics resources including Jetson-based platforms

### Awesome ROS2
- **GitHub**: https://github.com/fkromer/awesome-ros2
- **Description**: ROS 2 ecosystem with Isaac ROS coverage

### NVIDIA Jetson Projects
- **Website**: https://developer.nvidia.com/embedded/community/jetson-projects
- **Description**: Gallery of community and commercial Jetson projects

### Jetson AI Lab
- **Website**: https://www.jetson-ai-lab.com
- **Description**: Tutorials and examples for AI on Jetson (LLMs, diffusion, robotics)

---

## 8. Edge ML Frameworks

### Native Support (JetPack)

#### TensorFlow (GPU)
- **Installation**: Pre-installed with JetPack; pip install tensorflow (verify GPU build)
- **Website**: https://www.tensorflow.org
- **Note**: Use NVIDIA's TF builds for GPU support

#### PyTorch (GPU)
- **Installation**: Download wheels from NVIDIA forums
- **Forum**: https://forums.developer.nvidia.com/t/pytorch-for-jetson/72080
- **Description**: TorchScript, ONNX export for inference

#### JAX on Jetson
- **GitHub**: https://github.com/google/jax
- **Installation**: `pip install jax` (CPU-only on Jetson currently)
- **Note**: No native GPU support yet for Jetson

### Quantization & Optimization

#### TensorRT
- **Description**: Converts FP32 models to INT8/FP16 for 2-10x speedup
- **Use Case**: Real-time inference on Jetson (YOLO, ResNet, MobileNet)

#### NVIDIA TAO Toolkit
- **Website**: https://developer.nvidia.com/tao-toolkit
- **Description**: Transfer learning toolkit for fine-tuning pre-trained models
- **Models**: PeopleNet, TrafficCamNet, DashCamNet, VehicleTypeNet

#### TensorRT-LLM
- **Website**: https://developer.nvidia.com/tensorrt-llm
- **Description**: Optimized LLM inference for Jetson AGX Orin
- **Note**: Large models (7B+) need AGX Orin 32GB

### On-Device ML

#### Edge Impulse
- **Website**: https://edgeimpulse.com
- **Jetson Support**: Yes (x86 + GPU; not native ARM)
- **Description**: TinyML platform for embedded AI

#### Qualcomm AI Engine
- **Note**: Not applicable to Jetson (Snapdragon)

#### OpenVINO (Intel)
- **Note**: Not optimized for NVIDIA Jetson; use TensorRT instead

---

## 9. Comparison with Other AI Accelerators

| Feature | Jetson Nano | Jetson Orin NX | Google Coral | Intel NCS2 |
|---------|-------------|----------------|--------------|------------|
| **Accelerator** | NVIDIA GPU | NVIDIA GPU | EdgeTPU | Movidius VPU |
| **AI Performance** | 472 GFLOPS | 100 TOPS | ~4 TOPS | ~4 TOPS |
| **Power Draw** | 5-10W | 10-25W | 2-7W | 1-2W |
| **ROS Support** | Excellent | Excellent | Good | Good |
| **TensorFlow** | Yes (GPU) | Yes (GPU) | Via EdgeTPU | Via OpenVINO |
| **PyTorch** | Yes (GPU) | Yes (GPU) | Limited | Limited |
| **CUDA Ecosystem** | Full | Full | No | No |
| **Price** | ~$99 | ~$499 | ~$60-160 | ~$70-100 |
| **Best For** | Learning, light vision | Perception stacks | Classification only | Classification only |

### Google Coral
- **Website**: https://coral.ai
- **Products**: Dev Board ($160), USB Accelerator ($75)
- **EdgeTPU**: Specialized for quantized inference
- **ROS Support**: `tflite_runtime`, minimal ROS integration

### Intel Neural Compute Stick 2
- **Website**: https://www.intel.com/content/www/us/en/developer/tools/neural-compute-stick.html
- **VPU**: Movidius Myriad X
- **ROS Support**: OpenVINO integration
- **Limitation**: No CUDA, different ecosystem

### Comparison Notes
- **Jetson wins for**: ROS integration, CUDA ecosystem, full ML pipeline
- **Coral wins for**: Power efficiency, simple classification tasks
- **NCS2 wins for**: Budget classification, OpenVINO users

---

## Key Papers & References

1. NVIDIA. (2024). JetPack SDK Documentation. https://docs.nvidia.com/jetson/jetpack/

2. NVIDIA. (2024). Isaac ROS Documentation. https://nvidia-isaac.github.io/isaac_ros/doc/

3. M. Johnson et al. (2019). NVIDIA Jetson: Embedded Computing for Robotics. NVIDIA GTC.

4. NVIDIA. (2024). Isaac Sim Documentation. https://docs.omniverse.nvidia.com/isaacsim/

5. Todorov, E., Erez, T., & Tassa, Y. (2012). MuJoCo: A physics engine for model-based control. IROS.

6. Maruyama, Y., et al. (2016). Exploring the use of ROS 2. ROSCon.

---

## Summary

NVIDIA Jetson platforms are the leading embedded AI solutions for robotics, offering:

- **GPU acceleration**: Native CUDA for perception, planning, and ML inference
- **JetPack SDK**: Complete software stack with optimized libraries (TensorRT, cuDNN, DeepStream)
- **Isaac ROS**: ROS 2 packages with GPU-accelerated sensor processing and DNN inference
- **Isaac Sim**: High-fidelity simulation for sim-to-real transfer
- **Scalable lineup**: Nano (education) to AGX Orin (full autonomy)

**Recommended selections**:
- **Jetson Nano**: Best for learning and budget robots with basic vision
- **Jetson Orin NX**: Best balance for autonomous vehicles and warehouse robots
- **Jetson AGX Orin**: Best for full autonomy, manipulation, and production deployment

**Key advantage over Raspberry Pi**: GPU compute enables real-time deep learning inference (object detection, semantic segmentation, pose estimation) without cloud dependency.

---

*Research compiled: 2025*
*Last updated: 2025*
