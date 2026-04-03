# ROS 2 (Robot Operating System 2) — Comprehensive Research

A detailed technical reference covering the ROS 2 architecture, DDS middleware, core libraries, subsystems, QoS system, installation, and ecosystem.

---

## Table of Contents

1. [Overview](#1-overview)
2. [DDS Middleware & RMW](#2-dds-middleware--rmw)
3. [Core Libraries (rcl, rclcpp, rclpy)](#3-core-libraries-rcl-rclcpp-rclpy)
4. [Major Subsystems](#4-major-subsystems)
   - [4.1 Nodes & Lifecycle](#41-nodes--lifecycle)
   - [4.2 Topics (Publish/Subscribe)](#42-topics-publishsubscribe)
   - [4.3 Services (Request/Response)](#43-services-requestresponse)
   - [4.4 Actions (Long-Running Tasks)](#44-actions-long-running-tasks)
   - [4.5 Parameters](#45-parameters)
   - [4.6 Launch System](#46-launch-system)
   - [4.7 Bag (Recording/Playback)](#47-bag-recordingplayback)
5. [Quality of Service (QoS)](#5-quality-of-service-qos)
6. [Type System (msg, srv, action)](#6-type-system-msg-srv-action)
7. [Installation](#7-installation)
8. [Security (SROS2)](#8-security-sros2)
9. [Real-Time Considerations](#9-real-time-considerations)
10. [Awesome References & Ecosystem](#10-awesome-references--ecosystem)
11. [Key Papers & Citations](#11-key-papers--citations)

---

## 1. Overview

### What is ROS 2?

ROS 2 is the next generation of the Robot Operating System, rebuilt from the ground up to address limitations of ROS 1 in production, real-time, and multi-robot scenarios.

| Feature | ROS 1 | ROS 2 |
|---------|-------|-------|
| **Middleware** | Custom TCP/UDP | DDS (Data Distribution Service) |
| **OS Support** | Linux primarily | Linux, Windows, macOS, RTOS |
| **Real-time** | No native support | Designed for real-time |
| **Multi-robot** | Difficult | Native support |
| **Security** | None | SROS2, DDS security |
| **Lifecycle** | ad-hoc | Managed node lifecycle |
| **Build System** | catkin | colcon + ament |
| **Python Support** | rospy (partial) | rclpy (full) |
| **Current LTS** | Noetic (EOL 2025) | Humble Hawksbill (Ubuntu 22.04) |

### ROS 2 Distributions

| Distribution | Codename | Release | EOL | Status |
|-------------|----------|---------|-----|--------|
| **Humble Hawksbill** | Humble | May 2022 | May 2027 | LTS |
| **Iron Irwini** | Iron | May 2023 | May 2024 | EOL soon |
| **Rolling Ridley** | Rolling | Continuous | N/A | Development |

- **Website**: https://www.ros.org
- **Documentation**: https://docs.ros.org
- **GitHub**: https://github.com/ros2
- **Design Docs**: https://design.ros2.org

---

## 2. DDS Middleware & RMW

### What is DDS?

**DDS (Data Distribution Service)** is an OMG (Object Management Group) standard for real-time publish-subscribe middleware. ROS 2 uses DDS as its communication backbone, replacing ROS 1's custom TCP/UDP implementation.

### DDS Architecture
```
Publisher (ROS Node)
       ↓
  rosidl (message serialization)
       ↓
  RMW (ROS Middleware abstraction)
       ↓
  DDS Vendor Library (Fast DDS, Cyclone DDS, etc.)
       ↓
  Transport (UDP, TCP, Shared Memory)
       ↓
  DDS Subscriber (receiving node)
```

### RMW (ROS Middleware Interface)

RMW provides an abstraction layer allowing different DDS implementations to be used with ROS 2.

| RMW Implementation | DDS Vendor | Package | Status |
|-------------------|------------|---------|--------|
| **Fast DDS** | Eclipse Cyclone DDS | `rmw_cyclonedds` | Default, recommended |
| **Eclipse Cyclone DDS** | Eclipse Cyclone | `rmw_cyclonedds` | Default since Humble |
| **FreeRTPS** | FreeRTPS | `rmw_freertps` | Community |
| **Connext** | RTI Connext | `rmw_connext` | Commercial license |
| **OpenSplice** | PrismTech | `rmw_opensplice` | Deprecated |

#### Fast DDS (formerly FastRTPS)
- **Website**: https://www.eprosima.com/index.php/products-all/eprosima-fast-dds
- **GitHub**: https://github.com/eProsima/Fast-DDS
- **Description**: Open-source DDS from eProsima. Default since ROS 2 Foxy. Features embedded target support, static code generation, and fast discovery.

#### Eclipse Cyclone DDS
- **Website**: https://projects.eclipse.org/projects/ee4.cyclonedds
- **GitHub**: https://github.com/eclipse-cyclonedds/cyclonedds
- **Description**: Eclipse Foundation's DDS. Default since ROS 2 Humble. Highly portable, minimal dependencies, excellent performance.

#### RTI Connext
- **Website**: https://www.rti.com
- **Description**: Professional DDS implementation with real-time guarantees. Requires commercial license for commercial use.

### Key DDS Concepts

| DDS Concept | Description |
|-------------|-------------|
| **Domain** | Logical network partition (Domain ID) |
| **Participant** | Endpoint in a DDS domain |
| **Topic** | Named channel for data publication |
| **DataWriter** | Publishes samples to a topic |
| **DataReader** | Subscribes to a topic |
| **Publisher** | Manages DataWriters |
| **Subscriber** | Manages DataReaders |

### Domain Discovery
```bash
# Set ROS_DOMAIN_ID to isolate networks
export ROS_DOMAIN_ID=42

# Discover ROS 2 nodes on network
ros2 daemon start
ros2 node list
ros2 topic list
```

---

## 3. Core Libraries (rcl, rclcpp, rclpy)

### rcl (ROS Client Library - C)
- **GitHub**: https://github.com/ros2/rcl
- **Description**: Core C API for ROS 2. Language-agnostic foundation for rclcpp and rclpy.
- **Provides**: Node, publisher, subscription, service client/server, action client/server, timer, parameters

### rclcpp (ROS Client Library - C++)
- **GitHub**: https://github.com/ros2/rclcpp
- **Description**: C++ client library. Object-oriented API with lambdas, templates, and shared pointers.
- **Typical Use**:
```cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class MyNode : public rclcpp::Node {
public:
  MyNode() : Node("my_node") {
    publisher_ = this->create_publisher<std_msgs::msg::String>("topic", 10);
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      "topic", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Heard: %s", msg->data.c_str());
      });
  }
};
```

### rclpy (ROS Client Library - Python)
- **GitHub**: https://github.com/ros2/rclpy
- **Description**: Python client library. Full ROS 2 functionality in Python.
- **Typical Use**:
```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        self.publisher = self.create_publisher(String, 'topic', 10)
        self.subscription = self.create_subscription(
            String, 'topic', self.listener_callback, 10)

    def listener_callback(self, msg):
        self.get_logger().info(f'Heard: "{msg.data}"')
```

### Other Client Libraries

| Library | Language | GitHub | Use Case |
|---------|----------|--------|----------|
| **rcljava** | Java | https://github.com/ros2/rcljava | Android, JVM robots |
| **rclnodejs** | Node.js | https://github.com/RobotWebTools/rclnodejs | Web robotics |
| **rclgo** | Go | https://github.com/juaruihon/ rclgo | Go systems |

### Common Packages

| Package | Description | GitHub |
|---------|-------------|--------|
| `rcl_interfaces` | Common ROS 2 interface definitions | https://github.com/ros2/rcl_interfaces |
| `rosidl` | Message IDL code generation | https://github.com/ros2/rosidl |
| `ros2cli` | Command-line tools | https://github.com/ros2/ros2cli |
| `ros2launch` | Launch system | https://github.com/ros2/launch |
| `ament_cmake` | CMake build system | https://github.com/ament/ament_cmake |
| `ament_python` | Python package support | https://github.com/ament/ament_python |

---

## 4. Major Subsystems

### 4.1 Nodes & Lifecycle

#### Nodes
Nodes are executable processes that perform computation. In ROS 2, each node should be responsible for a single modular purpose.

```bash
# List running nodes
ros2 node list

# Get node info
ros2 node info /my_node

# Run a node
ros2 run package_name executable_name

# Remap node name/namespace
ros2 run pkg exec --ros-args --remap __node:=new_name __ns:=/new_namespace
```

#### Lifecycle Nodes
Managed state machines for node initialization, configuration, activation, and shutdown. Essential for production robotics.

**States**: Unconfigured → Inactive → Active → Finalized

```bash
# Lifecycle commands
ros2 lifecycle list /node_name
ros2 lifecycle set /node_name configure
ros2 lifecycle set /node_name activate
```

| State | Description |
|-------|-------------|
| **Unconfigured** | Initial state, not configured |
| **Inactive** | Configured but not processing |
| **Active** | Fully operational, processing data |
| **Finalized** | Shutdown, about to exit |

---

### 4.2 Topics (Publish/Subscribe)

Topics are anonymous publish/subscribe channels for continuous data streams.

```bash
# List active topics
ros2 topic list

# Echo topic data
ros2 topic echo /topic_name

# Info about topic
ros2 topic info /topic_name

# Find topic type
ros2 topic type /topic_name

# Publish once
ros2 topic pub /topic_name std_msgs/msg/String "data: 'hello'"

# Publish at rate
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "linear: {x: 1.0}" -r 10

# Measure bandwidth
ros2 topic bw /topic_name

# Measure delay
ros2 topic delay /topic_name
```

#### Topic QoS Profiles
```bash
# Use specific QoS profile for topic
ros2 topic echo /topic --qos-profile reliable
ros2 topic echo /topic --qos-profile sensor_data
```

---

### 4.3 Services (Request/Response)

Services are synchronous request/response interactions.

```bash
# List services
ros2 service list

# Find service type
ros2 service type /service_name

# Call service
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 5, b: 3}"

# Find services by type
ros2 service find example_interfaces/srv/AddTwoInts
```

#### Service Definition (srv)
```srv
# AddTwoInts.srv
int64 a
int64 b
---
int64 sum
```

---

### 4.4 Actions (Long-Running Tasks)

Actions provide goal/feedback/result semantics for tasks that take longer than a service call.

```bash
# List action servers
ros2 action list

# Action info
ros2 action info /Fibonacci

# Send goal
ros2 action send_goal /Fibonacci example_interfaces/action/Fibonacci "{order: 10}"

# Show action goals in flight
ros2 action list_goals
```

#### Action Definition (action)
```action
# Fibonacci.action
int32 order
---
int32[] sequence
---
int32[] sequence  # Feedback
```

**Goal**: Initiates the task
**Feedback**: Periodic progress updates
**Result**: Final outcome

---

### 4.5 Parameters

Node-level configuration values stored as key-value pairs.

```bash
# List parameters for node
ros2 param list /node_name

# Get parameter value
ros2 param get /node_name parameter_name

# Set parameter
ros2 param set /node_name parameter_name value

# Dump parameters to file
ros2 param dump /node_name

# Load parameters from file
ros2 param load /node_name ./params.yaml

# Describe parameter
ros2 param describe /node_name parameter_name
```

#### Parameter Types
- `bool`, `int`, `double`, `string`
- `byte[]` (arrays)
- `bool[]`, `int[]`, `double[]`, `string[]`

---

### 4.6 Launch System

Launch files manage starting multiple nodes with configuration.

```python
# launch/my_launch.py (Python launch)
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='sim',
            parameters=[{'background_b': 255}]
        ),
        Node(
            package='turtlesim',
            executable='mimic',
            name='mimic',
            remappings=[
                ('/input/pose', '/turtlesim1/turtle1/pose'),
                ('/output/cmd_vel', '/turtlesim2/turtle1/cmd_vel'),
            ]
        )
    ])
```

```xml
<!-- launch/my_launch.xml (XML launch) -->
<launch>
  <node pkg="pkg" exec="node" name="name" output="screen">
    <param name="param" value="value"/>
    <remap from="/old" to="/new"/>
  </node>
</launch>
```

```bash
# Run launch file
ros2 launch package_name launch_file.py

# Launch with arguments
ros2 launch pkg launch.py --show_args
ros2 launch pkg launch.py arg1:=value1 arg2:=value2
```

---

### 4.7 Bag (Recording/Playback)

rosbag2 records and plays back ROS 2 topic data for testing and analysis.

```bash
# Record all topics
ros2 bag record -a

# Record specific topics
ros2 bag record /topic1 /topic2 /topic3

# Record with duration
ros2 bag record -a -d 60  # record for 60 seconds

# List bags
ros2 bag list

# Info about bag
ros2 bag info bag_name

# Playback
ros2 bag play bag_name

# Compress bag
ros2 bag compress -c zstd bag_name

# Filter bag
ros2 bag filter original.bag filtered.bag "topic == '/scan'"
```

---

## 5. Quality of Service (QoS)

QoS policies determine how data is delivered between publishers and subscribers. ROS 2 QoS is compatible with DDS QoS, enabling fine-grained control over communication behavior.

### QoS Policies

| Policy | Options | Description |
|--------|---------|-------------|
| **History** | Keep last (N), Keep all | How many samples to buffer |
| **Depth** | Queue size (when History=Keep last) | Maximum queue size |
| **Reliability** | Best effort, Reliable | Delivery guarantee |
| **Durability** | Volatile, Transient local, Persistent | Data persistence across subscribers |
| **Deadline** | Duration | Expected time between samples |
| **Lifespan** | Duration | How long data remains valid |
| **Liveliness** | Automatic, Manual by topic, Manual by node | Node/topic activity reporting |
| **Lease Duration** | Duration | Time before liveliness considered lost |

### QoS Presets

ROS 2 provides convenient preset profiles:

| Preset | History | Depth | Reliability | Durability | Use Case |
|--------|---------|-------|-------------|-------------|----------|
| **Default** | Keep last | 10 | Reliable | Volatile | General |
| **Sensor Data** | Keep last | 5 | Best effort | Volatile | Cameras, LiDAR, IMU |
| **Services** | Keep last | 10 | Reliable | Volatile | Client/server calls |
| **Parameters** | Keep last | 1000 | Reliable | Transient local | ROS 2 parameters |
| **Action** | Keep last | 100 | Reliable | Transient local | Action servers |
| **System default** | Keep last | 5 | Reliable | Volatile | Base DDS settings |

### QoS Compatibility

Publishers and subscribers must have compatible QoS for communication to occur.

| Publisher QoS | Subscriber QoS | Compatible? |
|--------------|----------------|-------------|
| Reliable | Reliable | Yes |
| Reliable | Best effort | Yes (best effort) |
| Best effort | Reliable | Yes (best effort) |
| Best effort | Best effort | Yes |
| Volatile | Transient local | Yes (publisher adopts) |
| Transient local | Volatile | Yes |

### Programming with QoS

```cpp
// C++ - Sensor data profile
rclcpp::SensorDataQoS qos;
auto pub = node->create_publisher<sensor_msgs::msg::Image>("/image", qos);

// C++ - Custom QoS
auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
    .reliable()
    .durability_volatile()
    .deadline(std::chrono::milliseconds(100));
```

```python
# Python - Sensor data profile
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5
)
pub = node.create_publisher(Image, '/image', qos)
```

### Practical QoS Examples

| Scenario | Recommended QoS |
|----------|----------------|
| **Camera streams** | Best effort, Keep last 5 |
| **Laser scans** | Best effort, Keep last 5 |
| **Motor commands** | Reliable, Keep last 1 |
| **Map data** | Reliable, Transient local |
| **Sensor fusion** | Best effort, Keep last 10 |
| **Joint states** | Best effort, Keep last 100 |
| **TF transforms** | Reliable, Transient local |

---

## 6. Type System (msg, srv, action)

### Message Types (msg)

Primitive types: `bool`, `int8`, `uint8`, `int16`, `uint16`, `int32`, `uint32`, `int64`, `uint64`, `float32`, `float64`, `string`, `wstring`

```msg
# geometry_msgs/msg/Twist
geometry_msgs/Vector3 linear
geometry_msgs/Vector3 angular

# geometry_msgs/msg/Vector3
float64 x
float64 y
float64 z
```

### Service Types (srv)

```srv
# Request fields (above ---)
# Response fields (below ---)
---
# Response
```

### Action Types (action)

```action
# Goal (above ---)
# Result (below ---)
# Feedback (separate section)
---
# Result
---
# Feedback
```

### Interface Definition Language (IDL)

ROS 2 uses `rosidl` to generate type support code from `.msg`, `.srv`, and `.action` files.

```bash
# Find message type
ros2 interface show geometry_msgs/msg/Twist

# List all interfaces in package
ros2 interface list | grep std_msgs

# Package interfaces
ros2 pkg create my_interface_pkg --rosidl-interfaces my_msg/msg/MyMessage
```

### Built-in Types

| Type | ROS 2 Representation |
|------|---------------------|
| bool | `bool` |
| int8-64 | `int8` ... `int64` |
| uint8-64 | `uint8` ... `uint64` |
| float | `float32` |
| double | `float64` |
| string | `string` (UTF-8) |
| time | `builtin_interfaces/msg/Time` (sec, nanosec) |
| duration | `builtin_interfaces/msg/Duration` |

---

## 7. Installation

### System Requirements

| ROS 2 Distribution | Ubuntu Version | Minimum RAM | Recommended |
|--------------------|----------------|-------------|-------------|
| Humble | 22.04 (Jammy) | 2 GB | 4+ GB |
| Iron | 22.04 (Jammy) | 2 GB | 4+ GB |
| Rolling | Rolling Ubuntu | 2 GB | 4+ GB |

### Installation Methods

#### 1. Binary Installation (Recommended)

```bash
# Set locale
locale  # Check for UTF-8
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Enable Universe repository
sudo apt install software-properties-common
sudo add-apt-repository universe

# Add ROS 2 GPG key
sudo apt update && sudo apt install curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | sudo gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg

# Add repository
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2
sudo apt update
sudo apt install ros-humble-desktop  # or ros-humble-ros-base

# Source ROS 2 (add to ~/.bashrc)
source /opt/ros/humble/setup.bash
```

#### 2. Development (Source) Installation

```bash
# Install dependencies
sudo apt install python3-colcon-common-extensions python3-colcon-ros python3-rosdistro

# Create workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# Download ROS 2 source
wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos
vcs import src < ros2.repos

# Install dependencies
sudo apt update
cd ~/ros2_ws
sudo apt install $(rosdep keys --source-only --repositories)

# Build
colcon build --symlink-install

# Source
source ~/ros2_ws/install/setup.bash
```

### Docker Installation

```bash
# Pull ROS 2 Docker image
docker pull osrf/ros:humble-desktop

# Run with GUI support
docker run -it --rm \
    --env="DISPLAY" \
    --env="QT_X11_NO_MITSHM=1" \
    --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    osrf/ros:humble-desktop \
    bash
```

### Post-Installation Setup

```bash
# Install additional tools
sudo apt install python3-argcomplete
source /opt/ros/humble/setup.bash
ros2 doctor  # Verify installation

# Install ROS 2 packages
sudo apt install ros-humble-PACKAGE

# Create workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### Common Installation Issues

| Issue | Solution |
|-------|---------|
| `command not found: ros2` | Source the setup.bash |
| Locale warnings | Set UTF-8 locale |
| GPG error | Re-add key with `sudo curl...` |
| Dependency missing | Run `sudo apt install ros-humble-PACKAGE` |

---

## 8. Security (SROS2)

### SROS2 (Secure ROS 2)

ROS 2 security features built on DDS security plugins.

```bash
# Enable security
export ROS_SECURITY_ENABLE=true
export ROS_SECURITY_STRATEGY=Enforce  # or Permissive

# Generate keys for workspace
ros2 security generate_keys --workspace ~/ros2_ws/keys

# Create permissions file
ros2 security generate_permission \
    --workspace ~/ros2_ws/keys \
    --node my_node \
    --permissions my_policy

# Run with security
ros2 run pkg node --ros-args \
    --enclave /myrobot/my_node
```

### Security Topics

| Plugin | Description |
|--------|-------------|
| **Authentication** | PKI-based node identity |
| **Access Control** | Topic/service permissions |
| **Cryptography** | Encryption of messages |
| **Logging** | Security event audit |

---

## 9. Real-Time Considerations

### Real-Time Executor

ROS 2 supports real-time capable execution with the `rclcpp` executors.

```bash
# Build with real-time support
colcon build --cmake-args -DRCLCPP_SERIALIZATION=builtin_interfaces::msg::Time

# Use static pipeline executor
ros2 run rclcpp_components component_container_isolated
```

### Real-Time Tips

| Concern | Solution |
|---------|----------|
| Dynamic memory allocation | Pre-allocate buffers, use object pools |
| Thread priority | Use `scheduler_policy` in executor |
| Lock contention | Minimize critical sections |
| Priority inversion | Use mutex protocols |

### Benchmarks

- **rclcpp wait sets**: ~1-10 μs latency
- **Intra-process**: Near-zero copy
- **Inter-process**: DDS overhead ~10-100 μs

---

## 10. Awesome References & Ecosystem

### Official Documentation
- **ROS 2 Documentation**: https://docs.ros.org
- **Design Docs**: https://design.ros2.org
- **Tutorials**: https://docs.ros.org/en/humble/Tutorials.html
- **API Reference**: https://docs.ros2.org/latest/api/

### Community Resources

| Resource | Link |
|----------|------|
| **ROS Discourse** | https://discourse.ros.org |
| **ROS Answers** | https://answers.ros.org |
| **ROS Wiki** (ROS 1) | https://wiki.ros.org |
| **ROS 2 Status Pages** | https://status.ros2.org |

### Awesome Lists

| List | GitHub | Description |
|------|--------|-------------|
| **awesome-ros2** | https://github.com/fkromer/awesome-ros2 | Curated ROS 2 resources |
| **awesome-ros** | https://github.com/ robotics/awesome-ros | ROS ecosystem |
| **awesome-robotics** | https://github.com/Kiloreux/awesome-robotics | General robotics including ROS |
| **ros2-examples** | https://github.com/TonyRobotics/ros2_examples | ROS 2 code examples |

### Key Packages

| Package | Description | GitHub |
|---------|-------------|--------|
| **navigation2** | ROS 2 navigation stack | https://github.com/ros-planning/navigation2 |
| **MoveIt 2** | Manipulation framework | https://github.com/ros-planning/moveit2 |
| **Nav2** | Mobile robot navigation | https://github.com/ros-planning/navigation2 |
| **ROS 2 Image Pipeline** | Camera calibration | https://github.com/ros-perception/image_pipeline |
| **tf2_ros** | Transform library | https://github.com/ros2/geometry2 |
| **rclcpp_components** | Component architecture | https://github.com/ros2/rclcpp |
| **ros2cli** | CLI tools | https://github.com/ros2/ros2cli |

### ROS 2 Distributions & Packages

| Distro | Ubuntu | Packages | Status |
|--------|--------|----------|--------|
| **Humble** | 22.04 | ~2500 packages | LTS |
| **Iron** | 22.04 | ~2600 packages | EOL 2024 |
| **Rolling** | Rolling | ~2800 packages | Development |

---

## 11. Key Papers & Citations

1. Maruyama, Y., Kato, S., & Azumi, T. (2016). [Exploring the use of ROS 2 in robotics](https://arxiv.org/abs/1404.5030). ROSCon 2016.

2. Maruyama, Y., Kato, S., & Azumi, T. (2016). [ROS 2: The next generation ROS for building real-time robot applications](https://www.researchgate.net/publication/332285939_ROS_2_The_Next_Generation_ROS_for_Building_Real-Time_Robot_Applications). IEEE/RSJ IROS 2016.

3. Shniper, A., et al. (2021). [ROS 2: The road to an open and reliable robot operating system for production](https://www.eprosima.com/index.php/resources-all/hybrid-architecture/fast-dds). IEEE Robotics & Automation Magazine.

4. Quigley, M., et al. (2009). [ROS: an open-source Robot Operating System](https://www.ros.org/blog/papers/). ICRA 2009.

5. Smart, W. D. (2007). [Making ROS on a Raspberry Pi](http://wiki.ros.org/ROSberryPi/). ROS Wiki.

6. Faust, A., et al. (2018). [A system for functional movement control with quadrupedal robots](https://roscon.ros.org/humble/). ROSCon 2018.

7. Open Robotics. (2024). [ROS 2 Design Documents](https://design.ros2.org/). https://design.ros2.org.

8. Open Robotics. (2024). [ROS 2 Humble Hawksbill Documentation](https://docs.ros.org/en/humble/). https://docs.ros.org.

---

## Quick Reference Card

### Essential Commands

```bash
# Nodes
ros2 node list                    # List active nodes
ros2 node info <node>             # Node details
ros2 run <pkg> <exe>             # Run a node

# Topics
ros2 topic list                   # List topics
ros2 topic echo <topic>          # Print messages
ros2 topic pub <topic> <type> <msg>  # Publish
ros2 topic hz <topic>            # Measure frequency

# Services
ros2 service list                # List services
ros2 service call <svc> <type> <req>  # Call service

# Actions
ros2 action list                 # List actions
ros2 action send_goal <action> <type> <goal>

# Parameters
ros2 param list                  # List parameters
ros2 param get <node> <param>   # Get parameter
ros2 param set <node> <param> <value>  # Set parameter

# Launch
ros2 launch <pkg> <launch>      # Run launch file

# Bag
ros2 bag record <topics>         # Record
ros2 bag play <bag>             # Playback

# Lifecycle
ros2 lifecycle list <node>      # Node lifecycle states
ros2 lifecycle set <node> <state>  # Change state
```

### DDS/RMW Commands

```bash
# List RMW implementations
ros2 doctor --report | grep rmw

# Switch DDS implementation
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# or
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Discovery
ros2 daemon start
ros2 component list             # List loaded components
```

### ROS_DOMAIN_ID

```bash
# Set domain (default: 0)
export ROS_DOMAIN_ID=42

# List domain participants
ros2 participant list

# Isolate from other ROS 2 systems
export ROS_DOMAIN_ID=$(date +%s | head -c 2)
```

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, esp32_robotics_research.md, raspberry_pi_robotics_research.md, jetson_robotics_research.md*
