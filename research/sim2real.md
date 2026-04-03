# Sim-to-Real Transfer — Comprehensive Research

A detailed technical reference covering domain randomization, domain adaptation, reinforcement learning, system identification, and successful sim-to-real deployments in robotics.

---

## Table of Contents

1. [Overview](#1-overview)
   - [1.1 The Sim-to-Real Gap](#11-the-sim-to-real-gap)
   - [1.2 Transfer Learning Taxonomy](#12-transfer-learning-taxonomy)
2. [Domain Randomization](#2-domain-randomization)
   - [2.1 Foundational Papers](#21-foundational-papers)
   - [2.2 Texture & Visual Randomization](#22-texture--visual-randomization)
   - [2.3 Physics Randomization](#23-physics-randomization)
   - [2.4 Dynamics Randomization](#24-dynamics-randomization)
3. [Domain Adaptation](#3-domain-adaptation)
   - [3.1 Pixel-Level Adaptation](#31-pixel-level-adaptation)
   - [3.2 Feature-Level Adaptation](#32-feature-level-adaptation)
   - [3.3 CycleGAN for Sim-to-Real](#33-cyclegand-for-sim-to-real)
4. [Reinforcement Learning for Sim-to-Real](#4-reinforcement-learning-for-sim-to-real)
   - [4.1 PPO (Proximal Policy Optimization)](#41-ppo-proximal-policy-optimization)
   - [4.2 SAC (Soft Actor-Critic)](#42-sac-soft-actor-critic)
   - [4.3 TD3 & DDPG](#43-td3--ddpg)
   - [4.4 On-Policy vs Off-Policy](#44-on-policy-vs-off-policy)
   - [4.5 RL Frameworks](#45-rl-frameworks)
5. [System Identification](#5-system-identification)
   - [5.1 Parameter Estimation](#51-parameter-estimation)
   - [5.2 Contact Dynamics](#52-contact-dynamics)
   - [5.3 Friction & Inertia Calibration](#53-friction--inertia-calibration)
6. [Imitation Learning](#6-imitation-learning)
   - [6.1 DAgger](#61-dagger)
   - [6.2 Third-Person Imitation](#62-third-person-imitation)
7. [Curriculum Learning](#7-curriculum-learning)
8. [Key Papers & Implementations](#8-key-papers--implementations)
   - [8.1 Berkeley RAIL Lab](#81-berkeley-rail-lab)
   - [8.2 Manipulation](#82-manipulation)
   - [8.3 Locomotion](#83-locomotion)
   - [8.4 Autonomous Vehicles](#84-autonomous-vehicles)
9. [Tools & Frameworks](#9-tools--frameworks)
10. [Successful Deployments](#10-successful-deployments)
11. [Awesome Lists & Resources](#11-awesome-lists--resources)
12. [Key Citations](#12-key-citations)

---

## 1. Overview

Sim-to-real transfer (also called sim-to-real) is the process of training policies or models in simulation and deploying them on physical robots with minimal or no additional training.

### 1.1 The Sim-to-Real Gap

The sim-to-real gap arises from differences between simulation and reality:

| Gap Category | Simulation | Reality | Effect |
|--------------|-----------|---------|--------|
| **Visual** | Perfect textures, lighting models | Noise, reflections,磨损 | Vision-based policies fail |
| **Physics** | Ideal contacts, rigid bodies | Deformation, friction, slip | Motion execution differs |
| **Sensors** | Noise models, perfect timing | Delays, calibration drift | State estimation errors |
| **Actuators** | Torque/position specs | Backlash, hysteresis, deadband | Control imprecisions |
| **Dynamics** | Perfect mass/inertia | Unknown parameters, wear | Trajectory tracking errors |

### 1.2 Transfer Learning Taxonomy

```
Transfer Learning in Robotics
├── Simulation → Real (Sim-to-Real)
│   ├── Domain Randomization (no real data)
│   ├── Domain Adaptation (uses real data)
│   ├── System Identification (tune sim to real)
│   └── Progressive / Curriculum Learning
│
├── Real → Simulation (Real-to-Sim)
│   ├── State Estimation for replay
│   ├── Trajectory reconstruction
│   └── Demonstration replay in sim
│
└── Domain Gap Mitigation
    ├── Transfer via representation
    ├── Task-agnostic transfer
    └── Task-specific fine-tuning
```

---

## 2. Domain Randomization

Domain randomization (DR) trains policies that are robust to variations in simulation, expecting that some variant will match reality.

### 2.1 Foundational Papers

#### Tobin et al. (2017) — Domain Randomization
- **Title**: Domain Randomization for Transferring Deep Neural Networks to Robots
- **Citation**: Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017). [Domain randomization for transferring deep neural networks to robots](https://arxiv.org/abs/1703.06907). IROS 2017.
- **arXiv**: https://arxiv.org/abs/1703.06907
- **Key Insight**: Randomize textures, lighting, camera parameters, object properties in simulation to train policies that generalize to reality.
- **Application**: Neural network policy for grasping, trained entirely in simulation with randomized rendering.

#### Sadeghi & Levine (2016) — CAD2RL
- **Title**: CAD2RL: Real Single-Image Flight Without a Single Real Image
- **Citation**: Sadeghi, F., & Levine, S. (2016). [CAD2RL: Real single-image flight without a single real image](https://arxiv.org/abs/1611.04201). arXiv preprint.
- **arXiv**: https://arxiv.org/abs/1611.04201
- **Key Insight**: Train collision avoidance policy entirely in simulation with randomized rendering (color, lighting, texture). Policy transfers to real MAVs without any real-world training.
- **Method**: Monte Carlo dropout for uncertainty, randomized simulation for robustness.

#### James et al. (2017) — Transporter Networks (Sim-to-Real Transfer)
- **Title**: Transferring End-to-End Visuomotor Control from Simulation to Real World
- **Citation**: James, S., Wohlhart, P., Kalakrishnan, M., Kalashnikov, D., Irpan, A., Ibarz, J., ... & Levine, S. (2019). [Transferring end-to-end visuomotor control from simulation to real world](https://arxiv.org/abs/1810.01257). CoRL 2017 (Best Paper).
- **arXiv**: https://arxiv.org/abs/1810.01257
- **Key Insight**: Progressive training: coarse randomization → fine-tuning with narrower distribution. Demonstrates successful transfer for manipulation tasks.

#### James & Johns (2016) — 3D Simulation
- **Title**: 3D Simulation for Robot Arm Control
- **Citation**: James, S., & Johns, E. (2016). [3D Simulation for Robot Arm Control](https://arxiv.org/abs/1604.07860). arXiv.

### 2.2 Texture & Visual Randomization

#### Types of Visual Randomization

| Randomization | Description | Example |
|--------------|-------------|---------|
| **Texture** | Surface material appearance | RGB values, patterns |
| **Lighting** | Direction, intensity, color | Sun position, ambient |
| **Camera** | Position, intrinsics, distortion | Focal length, principal point |
| **Background** | Scene background | Random images |
| **Object Properties** | Size, color, shape | Mass, friction coefficients |
| **Occlusion** | Random occluding objects | Placement of distractors |

#### Implementation (PyBullet)
```python
import pybullet as p
import random

def randomize_texture(body_id, randomize=True):
    if randomize:
        # Random RGB colors
        color = [random.uniform(0, 1) for _ in range(3)]
        p.changeVisualShape(body_id, -1, rgbaColor=color + [1])

def randomize_lighting(randomize=True):
    if randomize:
        p.configureDebugVisualizer(
            shadow=0,
            lightPosition=[random.uniform(-10, 10) for _ in range(3)],
            ambient=[random.uniform(0, 1) for _ in range(3)]
        )
```

#### Implementation (Isaac Gym)
```python
from isaacgym import gymapi

# Domain randomization parameters
dr_params = {
    'randomize_lighting': True,
    'randomize_camera': True,
    'randomize_textures': True,
    'light_intensity_range': (0.5, 1.5),
    'camera_noise': 0.01
}
```

### 2.3 Physics Randomization

#### Parameters to Randomize

| Category | Parameters | Range |
|----------|------------|-------|
| **Mass** | Link masses | ±20% |
| **Friction** | Surface friction coefficients | 0.5-2.0x |
| **Restitution** | Bounce coefficient | 0.0-0.5 |
| **Joint Limits** | Position limits | ±5° |
| **Damping** | Joint/linear damping | ±30% |
| **Controller Gain** | PID gains | ±20% |
| **Delay** | Communication delay | 0-50ms |

#### Implementation (MuJoCo)
```xml
<mujoco model="robot">
  <!-- Randomize inertia -->
  <compiler inertiafromgeom="false"/>
  
  <!-- Randomize physics -->
  <option>
    <flag contact="augment"/>
  </option>
  
  <!-- Use uncertainty distribution for friction -->
  <size memory="1M"/>
  
  <!-- Define ranges for randomization -->
  <worldbody>
    <geom type="plane" friction="1 0.005 0.0001" rgba="0.9 0.9 0.9 1"/>
  </worldbody>
</mujoco>
```

### 2.4 Dynamics Randomization

#### Deep Dynamics Randomization
- **Paper**: Reference from Yu et al. (2017), "Learning rapid bipedal locomotion skills with a modular system"
- **Approach**: Randomize physical parameters (masses, friction, damping) during training

#### Randomization Schedule
- **Curriculum**: Start with narrow range, gradually widen
- **Early training**: High randomization for exploration
- **Fine-tuning**: Narrow randomization for policy refinement

---

## 3. Domain Adaptation

Domain adaptation uses real-world data (often unlabeled) to reduce the sim-to-real gap by adapting the learned representation.

### 3.1 Pixel-Level Adaptation

#### Bousmalis et al. (2016) — Pixel-Level Adaptation
- **Title**: Combining Self-Supervised Learning and Adaptation for State-Based Reinforcement Learning
- **Citation**: Bousmalis, K., et al. (2016). [Unsupervised Pixel-Level Domain Adaptation with Image-to-Image Translation](https://arxiv.org/abs/1612.05424). arXiv.
- **arXiv**: https://arxiv.org/abs/1612.05424
- **Method**: Generative adversarial networks for pixel-level adaptation

#### Sim-to-Real via Pixel Adaptation
- **Paper**: Bousmalis, K., et al. (2017). [Using Simulation and Domain Adaptation to Improve Efficiency of Deep Robotic Grasping](https://arxiv.org/abs/1709.07857). arXiv.
- **arXiv**: https://arxiv.org/abs/1709.07857
- **Key Insight**: Train on simulated images, adapt to real images at pixel level using domain randomization + adaptation network

### 3.2 Feature-Level Adaptation

#### Feature Normalization
- **Method**: Align feature distributions between sim and real using:
  - Batch normalization statistics
  - Instance normalization
  - Domain-specific normalization layers

#### Corl — GAN-Based Adaptation
- **Paper**: Shrivastava, A., et al. (2017). [Learning from Simulated and Unsupervised Images through Adversarial Training](https://arxiv.org/abs/1612.07828). CVPR 2017.
- **arXiv**: https://arxiv.org/abs/1612.07828
- **Method**: Simulated+Unsupervised (S+U) learning with GANs

### 3.3 CycleGAN for Sim-to-Real

#### CycleGAN Architecture
```
Sim Image → Generator → Real-like Image
                           ↓
Real Image ← Generator ← Real-like Image
     ↓
Cycle Consistency Loss
```

#### Papers
- **Zhu et al. (2017)**: [Unpaired Image-to-Image Translation using Cycle-Consistent Adversarial Networks](https://arxiv.org/abs/1703.10593). ICCV 2017.
- **Alghonaim &couto (2020)**: [Benchmarking Domain Adaptation Techniques for Vision-Based Manipulation](https://arxiv.org/abs/2008.13172)

---

## 4. Reinforcement Learning for Sim-to-Real

### 4.1 PPO (Proximal Policy Optimization)

- **Original Paper**: Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017). [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347). arXiv.
- **arXiv**: https://arxiv.org/abs/1707.06347
- **Implementation**: https://github.com/openai/spinningup/tree/master/spinup/algos/pytorch/ppo

**Algorithm**:
```
for iteration:
    for actor in workers:
        collect trajectories
    compute advantages (GAE)
    for epoch in epochs:
        for batch in data:
            # Clipped surrogate objective
            ratio = π_new(a|s) / π_old(a|s)
            clipped = clip(ratio, 1-ε, 1+ε)
            L = min(ratio * A, clipped * A)
    update policy with L
```

**Key Properties**:
- Trust region constraint prevents policy collapse
- Works well in continuous action spaces
- Sample efficient (compared to REINFORCE)
- Robust to hyperparameters

### 4.2 SAC (Soft Actor-Critic)

- **Original Paper**: Haarnoja, T., Zhou, A., Abbeel, P., & Levine, S. (2018). [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor](https://arxiv.org/abs/1801.01290). ICML 2018.
- **arXiv**: https://arxiv.org/abs/1801.01290
- **Implementation**: https://github.com/haarnoja/sac
- **Implementation**: https://github.com/DLR-RM/stable-baselines3

**Algorithm**:
```
# Maximum entropy objective
J(π) = E[Σ r(s,a) + α H(π)]
# α: temperature parameter for entropy bonus
```

**Key Properties**:
- Off-policy (sample efficient)
- Maximum entropy for exploration
- Entropy temperature auto-tuned
- Excellent for continuous control

### 4.3 TD3 & DDPG

#### DDPG (Deep Deterministic Policy Gradient)
- **Paper**: Lillicrap, T. P., et al. (2015). [Continuous Control with Deep Reinforcement Learning](https://arxiv.org/abs/1509.02971). ICLR 2016.
- **arXiv**: https://arxiv.org/abs/1509.02971
- **Method**: Actor-critic with deterministic policy, off-policy

#### TD3 (Twin Delayed DDPG)
- **Paper**: Fujimoto, S., van Hoof, H., & Meger, D. (2018). [Addressing Function Approximation Error in Actor-Critic Methods](https://arxiv.org/abs/1802.09477). ICML 2018.
- **arXiv**: https://arxiv.org/abs/1802.09477
- **Improvements**:
  - Twin Q-networks (clipped double Q)
  - Delayed policy updates
  - Target policy smoothing

### 4.4 On-Policy vs Off-Policy

| Property | On-Policy (PPO, A3C) | Off-Policy (SAC, DDPG, TD3) |
|----------|---------------------|----------------------------|
| **Data reuse** | Limited (requires new samples) | Extensive (replay buffer) |
| **Sample efficiency** | Lower | Higher |
| **Stability** | More stable | Less stable (needs replay) |
| **Sim-to-Real suitability** | Good for on-board learning | Better for batch training |
| **Parallelization** | Easy (multiple workers) | Moderate |

### 4.5 RL Frameworks

#### Stable Baselines3 (SB3)
- **GitHub**: https://github.com/DLR-RM/stable-baselines3
- **Documentation**: https://stable-baselines3.readthedocs.io
- **Algorithms**: PPO, SAC, TD3, DDPG, A2C, HER
- **Env Interface**: Gymnasium, Gym

```python
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env

# Train
model = PPO("MlpPolicy", env, verbose=1)
model.learn(total_timesteps=1000000)

# Evaluate
obs = env.reset()
for _ in range(1000):
    action, _ = model.predict(obs)
    obs, _, _, _ = env.step(action)
```

#### RLlib (Ray)
- **GitHub**: https://github.com/ray-project/ray
- **Documentation**: https://docs.ray.io
- **Scalability**: Multi-node, multi-GPU
- **Algorithms**: PPO, SAC, TD3, IMPALA, Ape-X

#### OpenAI Baselines
- **GitHub**: https://github.com/openai/baselines
- **Algorithms**: PPO, DDPG, A2C, GAIL, HER

#### Spinning Up (OpenAI)
- **GitHub**: https://github.com/openai/spinningup
- **Educational**: Clear implementations in PyTorch

---

## 5. System Identification

System identification tunes simulation parameters to match real-world robot behavior.

### 5.1 Parameter Estimation

#### Methods

| Method | Description | Papers |
|--------|-------------|--------|
| **Black-box** | Treat robot as unknown system | Chebotar et al. |
| **White-box** | Model-based with known structure | RSS 2015 |
| **Gray-box** | Partial model with unknown params | Hartley et al. |

#### Chebotar et al. (2017) — Black-Box SysID
- **Title**: Learning Data-Driven Simulation for Real World Object Manipulation
- **Paper**: Chebotar, Y., et al. (2017). [Closing the Sim-to-Real Loop: Imitating the Whole Motion with Raw Object Recognition](https://arxiv.org/abs/1810.07113).arXiv.
- **Method**: Adapt simulation to match real observations

#### M. Zhou et al. (2019)
- **Title**:粘度 adaptation for contact-rich manipulation
- **Paper**: [Sim-to-Real via Sim-to-Sim](https://arxiv.org/abs/1910.07113)

### 5.2 Contact Dynamics

#### Key Parameters
- Friction coefficients (Coulomb model)
- Restitution (bounce)
- Contact stiffness and damping
- Surface roughness

#### Measurement
- Force/torque sensors
- Motion capture
- Motor current sensing

### 5.3 Friction & Inertia Calibration

#### Friction Models
- **Coulomb**: F = μN * sign(v)
- **Viscous**: F = cv
- **Stiction**: Breakaway force + Coulomb

#### Inertia Estimation
- **CAD**: Theoretical from design
- **Identification**: Experimental via motion

#### Papers
- **Peng et al. (2018)**: [DeepLoco: Dynamic Locomotion Skills Using Hierarchical Deep Reinforcement Learning](https://arxiv.org/abs/1707.01011)
- **Yu et al. (2018)**: [Sim-to-Real: Learning Agile Locomotion for Quadruped Robots](https://arxiv.org/abs/1804.10332)

---

## 6. Imitation Learning

### 6.1 DAgger (Dataset Aggregation)

- **Paper**: Ross, S., Gordon, G., & Bagnell, D. (2011). [A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning](https://www.ri.cmu.edu/pub_files/2011/4/RossAndrewsBagnell2011.pdf). AISTATS 2011.
- **Method**:
```
1. Train π_θ from expert demonstrations D
2. Run π_θ on real robot, collect (s, a) pairs
3. Ask expert to label with correct actions
4. Aggregate: D = D ∪ {(s, a_expert)}
5. Repeat
```

**Variants**:
- DAgger (noisy expert)
- AggreVaTe (action-conditional)
- DAgger+ (with importance sampling)

### 6.2 Third-Person Imitation

- **Paper**: Stadie, B. C., Abbeel, P., & Sutskever, I. (2017). [Third-Person Imitation Learning](https://arxiv/abs/1703.01703). ICLR 2017.
- **arXiv**: https://arxiv.org/abs/1703.01703
- **Method**: Domain confusion between first and third person perspectives

---

## 7. Curriculum Learning

Curriculum learning presents tasks in increasing difficulty, enabling the policy to bootstrap from simple behaviors.

### Approaches

| Method | Description | Papers |
|--------|-------------|--------|
| **Manual** | Hand-designed difficulty progression | Florensa et al. |
| **Automatic** | Automatically generated curriculum | OpenAI |
| **Poached** | Select tasks based on agent competence | 

#### Florensa et al. (2017) — Automatic Curriculum
- **Paper**: Florensa, C., et al. (2017). [Reverse Curriculum Generation for Reinforcement Learning](https://arxiv.org/abs/1707.05300). CoRL 2017.
- **arXiv**: https://arxiv.org/abs/1707.05300
- **Method**: Start from goal, work backwards to easier states

#### OpenAI (2019) — Robot Baselines
- **Paper**: H出, I., et al. (2019). [Learning Dexterous In-Hand Manipulation](https://arxiv.org/abs/1808.00177). IJRR 2019 (Best of IEEE Robotics & Automation).
- **Method**: Progressive curriculum with domain randomization

---

## 8. Key Papers & Implementations

### 8.1 Berkeley RAIL Lab (Sergey Levine)

#### Key Papers
1. **Domain Randomization (Tobin 2017)**: https://arxiv.org/abs/1703.06907
2. **Sim-to-Real Manipulation (James 2019)**: https://arxiv.org/abs/1810.01257
3. **Learning Deep Visuomotor Policies**: https://arxiv.org/abs/1509.06113
4. **Dex-Net**: https://arxiv.org/abs/1710.00715

#### GitHub Repositories
- **RL Bench**: https://github.com/stepjam/RLBench
- **dairlab**: https://github.com/berkeleydeeprlhomeworks

### 8.2 Manipulation

#### Dex-Net (Berkeley)
- **Paper**: Mahler, J., et al. (2017). [Dex-Net 2.0: Deep Learning to Plan Robust Grasps with Synthetic Point Clouds and Analytic Gripper Models](https://arxiv.org/abs/1710.00715). arXiv.
- **Website**: https://berkeleyautomation.github.io/dex-net/
- **GitHub**: https://github.com/BerkeleyAutomation/dex-net

#### Foundation Pose (Google)
- **Paper**: Wang, G., et al. (2024). [FoundationPose: Unified 6D Object Pose Estimation under Common Transform](https://arxiv.org/abs/2401.01682)
- **Website**: https://foundationposedemo.github.io/

#### CLIPper (Columbia)
- **Paper**: crowds manipulation with CLIP embeddings

#### UniGrasp (Stanford)
- **Paper**: [UniGrasp: Learning 6-DOF Grasping](https://ai.stanford.edu/~manips/uni-grasp)

### 8.3 Locomotion

#### MIT Cheetah
- **Paper**: [MIT Cheetah 3: Agile Robot Locomotion](https://news.mit.edu/2018/mit-cheetah-3-heavy-pushes-recovery-0724)
- **GitHub**: https://github.com/mit-biped-robotics/mit-biped-robotics.github.io

#### ANYmal (ETH Zurich)
- **Paper**: Hwangbo et al. (2019). [Learning Agile Locomotion for Quadruped Robots](https://arxiv.org/abs/1804.10332)
- **arXiv**: https://arxiv.org/abs/1804.10332
- **Key**: Transfer from simulation to ANYmal robot

#### Stanford Doggo
- **GitHub**: https://github.com/NHBR/Stanford-Doggo-Project

#### Unitree Robots
- **Website**: https://www.unitree.com
- **GitHub**: https://github.com/unitreerobotics

### 8.4 Autonomous Vehicles

#### Waymo
- **Research**: Simulation for autonomous driving validation
- **Papers**: Richter et al. (2016) on simulated to real transfer

#### CARLA Simulator
- **Website**: https://carla.org
- **GitHub**: https://github.com/carla-simulator/carla
- **Paper**: Dosovitskiy, A., et al. (2017). [CARLA: An Open Urban Driving Simulator](https://arxiv.org/abs/1711.10639). CoRL 2017.

---

## 9. Tools & Frameworks

### NVIDIA Isaac Gym
- **Website**: https://developer.nvidia.com/isaac-gym
- **Description**: GPU-accelerated physics environment for RL
- **Key Feature**: Train thousands of policies in parallel on single GPU
- **Robots**: ANYmal, Humanoid, Shadow Hand, Franka

### NVIDIA Isaac Sim
- **Website**: https://developer.nvidia.com/isaac-sim
- **Description**: High-fidelity simulation with RTX rendering
- **Features**: ROS/ROS 2 connectors, sensor simulation, domain randomization

### PyBullet
- **Website**: https://pybullet.org
- **GitHub**: https://github.com/bulletphysics/bullet3
- **Description**: Python-friendly physics with domain randomization

### DeepMind Control Suite
- **GitHub**: https://github.com/deepmind/dm_control
- **Paper**: Tassa, Y., et al. (2018). [DeepMind Control Suite](https://arxiv.org/abs/1801.00690). arXiv.
- **Physics**: MuJoCo
- **Tasks**: 30+ control tasks

### RL Bench
- **GitHub**: https://github.com/stepjam/RLBench
- **Paper**: James, S., et al. (2020). [RLBench: The Robot Learning Benchmark](https://arxiv.org/abs/1909.12271). IROS 2020.
- **Tasks**: 100+ manipulation tasks
- **Physics**: PyBullet

### Stable Baselines3
- **GitHub**: https://github.com/DLR-RM/stable-baselines3
- **Documentation**: https://stable-baselines3.readthedocs.io
- **Algorithms**: PPO, SAC, TD3, DDPG, HER, A2C

### Ray/RLlib
- **GitHub**: https://github.com/ray-project/ray
- **Documentation**: https://docs.ray.io
- **Scalability**: Multi-node, multi-GPU distributed RL

---

## 10. Successful Deployments

### Warehouse Robots
| Company | Robot | Method |
|---------|-------|--------|
| Amazon | Proteus, Cardinal | Simulation-trained |
| Covariant | AI picking | Sim-to-real RL |
| Dexterity | Parcel picking | RL + sim |

### Manipulation
| System | Institution | Task |
|--------|-------------|------|
| Dex-Net | Berkeley | Grasp planning |
| Foundation Pose | Google | 6D pose |
| RT-1 | Google Robotics | Mobile manipulation |
| RT-2 | Google/Stanford | Vision-language-action |

### Locomotion
| Robot | Institution | Method |
|-------|-------------|--------|
| ANYmal | ETH Zurich | Sim-to-real RL |
| MIT Cheetah 3 | MIT | Learning locomotion |
| Spot | Boston Dynamics | Model-based control |

### Autonomous Vehicles
| Company | Application | Simulation Use |
|---------|-------------|----------------|
| Waymo | Self-driving | Massive simulation fleet |
| Cruise | Robotaxi | CARLA + custom sim |
| Nuro | Delivery | Simulation validation |

---

## 11. Awesome Lists & Resources

### Awesome Lists

| Resource | GitHub | Description |
|----------|--------|-------------|
| **awesome-sim-to-real** | https://github.com/厅沧海/awesome-sim-to-real | Papers, code, resources |
| **awesome-domain-randomization** | https://github.com/aravindra97/awesome-domain-randomization | Domain randomization |
| **awesome-robot-learning** | https://github.com/tanyeeeu/awesome-robot-learning | RL for robotics |
| **awesome-deep-reinforcement-learning** | https://github.com/briansemih/awesome-deep-reinforcement-learning | Deep RL algorithms |

### Datasets

| Dataset | Link | Description |
|---------|------|-------------|
| **Dex-Net** | https://berkeleyautomation.github.io/dex-net/ | Grasping |
| **KIT** | https://www.cvlibs.net/datasets/kitti | Autonomous driving |
| **GRAS** | https://sites.google.com/site/graspingdatabase | Grasp database |
| **YCB** | http://ycb-benchmarks.org | Object models |

---

## 12. Key Citations

### Foundational Sim-to-Real

1. Tobin, J., et al. (2017). [Domain randomization for transferring deep neural networks to robots](https://arxiv.org/abs/1703.06907). IROS 2017.

2. Sadeghi, F., & Levine, S. (2016). [CAD2RL: Real single-image flight without a single real image](https://arxiv.org/abs/1611.04201). arXiv.

3. James, S., et al. (2019). [Transferring end-to-end visuomotor control from simulation to real world](https://arxiv.org/abs/1810.01257). CoRL 2017 (Best Paper).

4. Bousmalis, K., et al. (2017). [Using Simulation and Domain Adaptation to Improve Efficiency of Deep Robotic Grasping](https://arxiv.org/abs/1709.07857). arXiv.

### Reinforcement Learning

5. Schulman, J., et al. (2017). [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347). arXiv.

6. Haarnoja, T., et al. (2018). [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning](https://arxiv.org/abs/1801.01290). ICML 2018.

7. Lillicrap, T. P., et al. (2015). [Continuous Control with Deep Reinforcement Learning](https://arxiv.org/abs/1509.02971). ICLR 2016.

8. Fujimoto, S., et al. (2018). [Addressing Function Approximation Error in Actor-Critic Methods](https://arxiv.org/abs/1802.09477). ICML 2018.

### Locomotion

9. Hwangbo, J., et al. (2019). [Learning Agile Locomotion for Quadruped Robots](https://arxiv.org/abs/1804.10332). arXiv.

10. Tan, J., et al. (2018). [Sim-to-Real: Learning Agile Locomotion for Quadruped Robots](https://arxiv.org/abs/1804.10332). arXiv.

### Manipulation

11. Mahler, J., et al. (2017). [Dex-Net 2.0: Deep Learning to Plan Robust Grasps](https://arxiv.org/abs/1710.00715). arXiv.

12. Kalakrishnan, M., et al. (2019). [Learning from the Dexterity Network](https://arxiv.org/abs/1909.05728). arXiv.

### Domain Adaptation

13. Zhu, J.-Y., et al. (2017). [Unpaired Image-to-Image Translation using Cycle-Consistent Adversarial Networks](https://arxiv.org/abs/1703.10593). ICCV 2017.

14. Shrivastava, A., et al. (2017). [Learning from Simulated and Unsupervised Images through Adversarial Training](https://arxiv.org/abs/1612.07828). CVPR 2017.

### System Identification

15. Chebotar, Y., et al. (2019). [Closing the Sim-to-Real Loop: Imitating the Whole Motion with Raw Object Recognition](https://arxiv.org/abs/1810.07113). arXiv.

16. Zhou, M., et al. (2019). [VisuoMotor Learning with Object Recognition](https://arxiv.org/abs/1910.07113). arXiv.

---

## Quick Reference

### Sim-to-Real Strategy Selection

| Scenario | Recommended Approach |
|----------|---------------------|
| Visual task, no real data | Domain randomization (Tobin, CAD2RL) |
| Manipulation, some real demos | Imitation learning + fine-tuning |
| Locomotion, accurate physics | Domain randomization + system ID |
| Complex contact dynamics | MuJoCo + domain randomization |
| Mass deployment | Curriculum + domain randomization |

### Key Hyperparameters

| Algorithm | Key Hyperparameters |
|-----------|---------------------|
| **PPO** | clip_ratio (0.1-0.2), lr (3e-4), n_steps (2048), batch_size |
| **SAC** | lr (3e-4), gamma (0.99), tau (0.005), target_entropy |
| **TD3** | lr (3e-4), gamma (0.99), tau (0.005), policy_noise |

### ROS 2 Integration

```bash
# Install ROS 2 compatible RL
sudo apt install ros-humble-ros2-control
sudo apt install ros-humble-moveit

# Use Isaac Gym with ROS 2
docker run --gpus all -it nvcr.io/nvidia/isaac-sim:latest
```

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, simulations.md, planning.md*
