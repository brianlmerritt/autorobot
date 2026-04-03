# AI Models & Platforms for Robotics — Comprehensive Research

A detailed technical reference covering vision-language-action models, embodied reasoning, generalization techniques, and the major AI robotics platforms.

---

## Table of Contents

1. [VLA (Vision-Language-Action) Models](#1-vla-vision-language-action-models)
   - [1.1 RT-1: Robotics Transformer](#11-rt-1-robotics-transformer)
   - [1.2 RT-2: Vision-Language-Action Models](#12-rt-2-vision-language-action-models)
   - [1.3 RT-X: Open X-Embodiment](#13-rt-x-open-x-embodiment)
   - [1.4 PaLM-E: Embodied Multimodal Language Model](#14-palm-e-embodied-multimodal-language-model)
   - [1.5 VoxPoser: Composable 3D Value Maps](#15-voxposer-composable-3d-value-maps)
   - [1.6 OK-Robot: Open Knowledge Robot Manipulation](#16-ok-robot-open-knowledge-robot-manipulation)
   - [1.7 AnyGrasp: Robust Grasp Perception](#17-anygrasp-robust-grasp-perception)
   - [1.8 MARCO: Multilingual Action Representation](#18-marco-multilingual-action-representation)
2. [Embodied Reasoning](#2-embodied-reasoning)
   - [2.1 Embodied AI Frameworks](#21-embodied-ai-frameworks)
   - [2.2 Visual Reasoning](#22-visual-reasoning)
   - [2.3 Physical Reasoning](#23-physical-reasoning)
   - [2.4 Common Sense Reasoning](#24-common-sense-reasoning)
3. [Generalization in Robotics](#3-generalization-in-robotics)
   - [3.1 Zero-Shot Generalization](#31-zero-shot-generalization)
   - [3.2 Few-Shot Learning](#32-few-shot-learning)
   - [3.3 Transfer Learning](#33-transfer-learning)
   - [3.4 Language-Conditioned Policies](#34-language-conditioned-policies)
4. [AI Robotics Platforms](#4-ai-robotics-platforms)
   - [4.1 Google DeepMind Robotics](#41-google-deepmind-robotics)
   - [4.2 Physical Intelligence (PI)](#42-physical-intelligence-pi)
   - [4.3 Covariant AI](#43-covariant-ai)
   - [4.4 Tesla Optimus](#44-tesla-optimus)
   - [4.5 Figure AI](#45-figure-ai)
   - [4.6 Agility Robotics](#46-agility-robotics)
   - [4.7 Sanctuary AI](#47-sanctuary-ai)
   - [4.8 1X Technologies](#48-1x-technologies)
   - [4.9 Boston Dynamics](#49-boston-dynamics)
5. [Key Research Labs](#5-key-research-labs)
   - [5.1 Stanford RAIL](#51-stanford-rail)
   - [5.2 Stanford HRI](#52-stanford-hri)
   - [5.3 Berkeley RAIL](#53-berkeley-rail)
   - [5.4 MIT CSAIL](#54-mit-csail)
   - [5.5 Meta AI (FAIR)](#55-meta-ai-fair)
   - [5.6 NVIDIA AI & Robotics](#56-nvidia-ai--robotics)
6. [Key Datasets](#6-key-datasets)
   - [6.1 Open X-Embodiment (OXE)](#61-open-x-embodiment-oxe)
   - [6.2 Bridge Data](#62-bridge-data)
   - [6.3 Kuka & Franka Datasets](#63-kuka--franka-datasets)
7. [Key Papers & GitHub Repositories](#7-key-papers--github-repositories)
8. [Benchmarks](#8-benchmarks)
9. [Quick Reference Tables](#9-quick-reference-tables)

---

## 1. VLA (Vision-Language-Action) Models

VLA models combine vision, language understanding, and robotic action generation into a unified policy.

### 1.1 RT-1: Robotics Transformer

- **Paper**: [RT-1: Robotics Transformer for Real-World Control at Scale](https://arxiv.org/abs/2212.06817)
- **arXiv**: https://arxiv.org/abs/2212.06817
- **Authors**: Brojt, Florence, et al. (Google Robotics)
- **GitHub**: https://github.com/google-research/robotics_transformer

**Key Features**:
- 13B parameter vision-language-action model
- Trained on 130K+ robotic demonstrations
- Language-conditioned manipulation policies
- Real-world generalization across tasks, objects, and backgrounds
- FiLM layers for efficient vision-language fusion
- Deployed on Everyday Robots mobile manipulators

### 1.2 RT-2: Vision-Language-Action Models

- **Paper**: [RT-2: Vision-Language-Action Models](https://robotics-transformer2.github.io/assets/rt2-paper.pdf)
- **arXiv**: https://arxiv.org/abs/2307.15892
- **Authors**: Chen, D. et al. (Google DeepMind)

**Key Features**:
- Co-fine-tuned vision-language models (VLMs) with robotic action data
- Transfers web knowledge to robotic control
- Chain-of-thought reasoning for complex tasks
- Semantic reasoning, symbol manipulation, human recognition
- Demonstrated zero-shot generalization to novel tasks

**Note**: Developed after Google consolidated robotics teams into DeepMind.

### 1.3 RT-X: Open X-Embodiment

- **Paper**: [Open X-Embodiment: Robot Learning with 1M+ Real-World Demonstrations](https://open-x-embodiment.github.io/)
- **arXiv**: https://arxiv.org/abs/2310.03020
- **GitHub**: https://github.com/google-research/open_x_embodiment

**Key Features**:
- 1M+ trajectories from 60+ robot types
- 527 unique skills across diverse embodiments
- Pretrained policies for zero-shot and few-shot transfer
- Collaborative effort across 22 research institutions
- Enables cross-embodiment generalization

**Scale**:
| Metric | Value |
|--------|-------|
| Trajectories | 1M+ |
| Robot Types | 60+ |
| Skills | 527 |
| Institutions | 22 |

### 1.4 PaLM-E: Embodied Multimodal Language Model

- **Paper**: [PaLM-E: An Embodied Multimodal Language Model](https://palm-e.github.io/)
- **arXiv**: https://arxiv.org/abs/2303.03378
- **Authors**: Driess et al. (Google)
- **GitHub**: https://github.com/google-research/google-research/tree/master/palm-e

**Key Features**:
- 562B parameter model (PaLM-E-562B)
- Integrates language, images, and robot state
- Sequential decision-making tasks
- Combines deep learning with symbolic planning
- Real-world mobile manipulation tasks

### 1.5 VoxPoser: Composable 3D Value Maps

- **Paper**: [VoxPoser: Composable 3D Value Maps for Monocular Manipulation with Large Language Models](https://arxiv.org/abs/2307.05973)
- **arXiv**: https://arxiv.org/abs/2307.05973
- **Authors**: M. Liu et al. (Stanford HAI)
- **GitHub**: https://github.com/ZhouYichuan-99/VoxPoser

**Key Features**:
- Zero-shot composition of 3D affordances from free-form language
- Combines VLM with LLM for grounded planning
- Generates 3D value maps for robot manipulation
- Sim-to-real transfer with dynamics models
- End-to-end: perception → planning → control

### 1.6 OK-Robot: Open Knowledge Robot Manipulation

- **Project Page**: https://ok-robot.github.io/
- **Authors**: Carnegie Mellon University

**Key Features**:
- Open-vocabulary pick-and-place system
- Combines CLIP for recognition, OVMM for navigation
- Integrates language models, vision models, and motion planning
- Zero-shot generalization to novel environments
- Uses Mobile ALOHA hardware platform

### 1.7 AnyGrasp: Robust Grasp Perception

- **Paper**: [AnyGrasp: Robust and Efficient Grasp Perception in Cluttered Scenes](https://arxiv.org/abs/2109.06670)
- **arXiv**: https://arxiv.org/abs/2109.06670

**Key Features**:
- 6-DOF grasping from depth point clouds
- Works in highly cluttered scenes
- High success rate with arbitrary objects
- RGB-D input processing
- Applications to warehouse automation

### 1.8 MARCO: Multilingual Action Representation

- **Paper**: [MARCO: Multilingual Action Models for Cross-lingual Robotic Manipulation](https://arxiv.org/abs/2311.16276)
- **arXiv**: https://arxiv.org/abs/2311.16276
- **Authors**: Microsoft Research

**Key Features**:
- Language-agnostic action representations
- Cross-lingual transfer for robotic manipulation
- Addresses data scarcity in non-English languages
- Multilingual policy learning

### 1.9 Additional Foundation Models

| Model | Institution | Key Feature | Paper |
|-------|-------------|-------------|-------|
| **GATO** | DeepMind | Multi-task generalist agent | https://arxiv.org/abs/2205.06175 |
| **Perceiver-Actor** | MIT | Language-conditioned manipulation | Project page |
| **BC-Z** | Google/Berkeley | Zero-shot task generalization | https://arxiv.org/abs/2208.07856 |
| **FMB** | NVIDIA | Foundational Manipulation Model | https://arxiv.org/abs/2309.07193 |
| **FoundationPose** | NVIDIA | Unified 6-DoF pose estimation | https://arxiv.org/abs/2401.02182 |
| **RH20T** | Stanford | Robot Human 20K demonstrations | HuggingFace |

### 1.10 Survey Papers

- [Foundations and Trends in Robot Learning: Foundation Models for Robotics](https://arxiv.org/abs/2304.01135)
- [A Survey on Language-based Robot Manipulation](https://arxiv.org/abs/2310.20064)

---

## 2. Embodied Reasoning

Embodied AI focuses on agents that perceive and act within physical environments.

### 2.1 Embodied AI Frameworks

#### Habitat (Meta AI / Stanford)
- **GitHub**: https://github.com/facebookresearch/habitat-sim
- **Paper**: https://arxiv.org/abs/1904.01201
- **Description**: Simulator for embodied AI research with photo-realistic 3D scenes
- **Benchmarks**: HM3D, ObjectNav, PointNav
- **Scenes**: HM3D (1200+ homes), Gibson (144 spaces)

#### iGibson (Stanford)
- **GitHub**: https://github.com/StanfordVL/iGibson
- **Paper**: https://arxiv.org/abs/2003.00448
- **Description**: Interactive physics-enabled simulation
- **Features**: 500+ annotated 3D scenes, physics simulation
- **Scenes**: Fully interactive Gibson environments

#### SAPIEN (UCSB / NVIDIA)
- **GitHub**: https://github.com/facebookresearch/sapien
- **Description**: Part-aware simulation for articulated objects
- **Features**: Realistic physics, vision-based tasks

#### Matterport3D
- **Website**: https://matterport3d.github.io/
- **Description**: RGB-D dataset of building-scale spaces
- **Use**: Navigation, scene understanding

### 2.2 Visual Reasoning

| Task | Description | Key Papers |
|------|-------------|------------|
| **Object Detection** | Localize objects in scenes | YOLO, DETR, Segment Anything |
| **6-DOF Pose** | Estimate object pose | FoundationPose, XMem++ |
| **Semantic Seg** | Pixel-level classification | SAM, Grounded SAM |
| **Scene Graph** | Object relationships | Scene graphs for robotics |

**Key Projects**:
- [Grounded SAM](https://github.com/IDEA-Research/Grounded-SAM): Segment Anything meets language
- [Segment Anything Model (SAM)](https://segment-anything.com/): Meta's foundation model

### 2.3 Physical Reasoning

| Topic | Description | Key Papers |
|-------|-------------|------------|
| **Dynamics Prediction** | Model physical interactions | Model-based RL, World Models |
| **Contact Rich** | Manipulation with contacts | Isaac Gym, MuJoCo |
| **Deformable** | Soft objects, cloth, rope | Deformable_gym |
| **Intuitive Physics** | Commonsense physics | Physion benchmark |

**Key Papers**:
- [Physion: Evaluating Physical Reasoning in Objects](https://arxiv.org/abs/2107.12562)
- [Where am I? Cross-domain place recognition](https://arxiv.org/abs/2401.04426)

### 2.4 Common Sense Reasoning

| Approach | Description | Paper |
|---------|-------------|-------|
| **Code as Policies** | LMP for Robot Control | https://code-as-policies.github.io/ |
| **Inner Monologue** | LLM feedback for robots | https://arxiv.org/abs/2204.01691 |
| **VoxPoser** | LLM grounded in 3D physics | https://arxiv.org/abs/2307.05973 |
| **ProgPrompt** | Generating robot programs | https://arxiv.org/abs/2109.00535 |
| **LM-Nav** | Navigation with LMs | Stanford |

---

## 3. Generalization in Robotics

### 3.1 Zero-Shot Generalization

**Definition**: Ability to perform tasks without any task-specific training data.

**Key Approaches**:
1. Language-conditioned policies (RT-2, RT-1)
2. Foundation model fine-tuning (PaLM-E, VoxPoser)
3. Semantic abstraction for novel object categories
4. Web pre-training with vision-language models

**Key Papers**:
- [Zero-Shot Generalization in Robotic Manipulation](https://arxiv.org/abs/2304.01135)
- [CLIP Surg: CLIP for surgical robotics](https://arxiv.org/abs/2111.10775)

### 3.2 Few-Shot Learning

**Definition**: Learning new tasks from 1-10 demonstrations.

**Key Papers**:
- [One-Shot Imitation Learning](https://arxiv.org/abs/1703.07326)
- [Meta-Learning for Manipulation](https://arxiv.org/abs/2205.05048)
- [RT-1/2**: Fine-tuning on new tasks with few examples

### 3.3 Transfer Learning

| Type | Description | Key Papers |
|------|-------------|------------|
| **Sim-to-Real** | Bridge simulation to reality | Domain Randomization (Tobin 2017) |
| **Cross-Embodiment** | Transfer across robot types | RT-X (OXE) |
| **Cross-Domain** | Adapt between domains | Domain Adaptation methods |

**Key Papers**:
- [Sim-to-Real Transfer in Robotics: Survey](https://arxiv.org/abs/2303.08723)
- [Domain Randomization for Transfer](https://arxiv.org/abs/1703.06907)

### 3.4 Language-Conditioned Policies

| Model | Description | Link |
|-------|-------------|------|
| **RT-1** | Google robotics transformer | https://arxiv.org/abs/2212.06817 |
| **RT-2** | VLA with web knowledge | https://arxiv.org/abs/2307.15892 |
| **BC-Z** | Zero-shot generalization | https://arxiv.org/abs/2208.07856 |
| **CLIP-Fields** | Language as instructions | https://clip-fields.github.io/ |
| **LM-Nav** | Navigation with LMs | Stanford |
| **ProgPrompt** | Program generation | https://arxiv.org/abs/2109.00535 |

---

## 4. AI Robotics Platforms

### 4.1 Google DeepMind Robotics

**Note**: In 2023, Google consolidated Everyday Robots into Google DeepMind. The RT series research continues under DeepMind.

**Current Focus**:
- RT-2: Vision-language-action deployment
- RT-X: Cross-embodiment generalization
- Foundation models for robotics
- Web knowledge transfer to robots

**Key Publications**:
- RT-1, RT-2, RT-X
- Socratic Models
- Physical intelligence research

**Website**: https://deepmind.google/research/publications/

### 4.2 Physical Intelligence (PI)

- **Founded**: 2023 by Karol Hausman, Chelsea Finn, Sergey Levine (Stanford/Berkeley alumni)
- **Website**: https://www.physicalintelligence.com/
- **Funding**: $70M+ Series A

**Key Work**:
- π₀ (pi-zero): General-purpose robot policy
- Language-conditioned manipulation
- Diffusion-based action models
- Foundation model for robotics (similar to GPT for language)

### 4.3 Covariant AI

- **Website**: https://www.covariant.ai/
- **Founded**: Pieter Abbeel and Berkeley alumni
- **Focus**: AI for warehouse automation and robotic manipulation

**Products**:
- Covariant Brain: AI platform for robotic picking
- RFlex: Integration with warehouse robotics
- Deployed with major logistics providers worldwide

### 4.4 Tesla Optimus

- **Developer**: Tesla, Inc.
- **Website**: https://www.tesla.com/optimus

**Specifications**:
| Spec | Value |
|------|-------|
| Height | 5'8" (173 cm) |
| Weight | ~125 lbs (57 kg) |
| Arm DOF | 22 |
| Hand DOF | 27 |
| Battery | 2.3 kWh |

**Capabilities**:
- Humanoid gait (continuously improving)
- In-hand object manipulation
- Autonomous navigation
- FSD AI hardware repurposed

**Timeline**: Beta production; 2025-2026 target

### 4.5 Figure AI

- **Founded**: 2021 by Brett Adcock
- **Website**: https://www.figure.ai/
- **Funding**: $90M+ Series B

**Product**: Figure 01 - General-purpose humanoid robot

**Specifications**:
| Spec | Value |
|------|-------|
| Height | 5'6" |
| Runtime | 5 hours |
| Hand DOF | 16 |

**Partnerships**:
- BMW: Manufacturing applications
- Microsoft: Azure AI integration
- OpenAI: GPT models integration

### 4.6 Agility Robotics

- **Website**: https://www.agilityrobotics.com/
- **Origin**: Spun out from Oregon State University
- **Product**: Digit - Bipedal humanoid for logistics

**Key Features**:
- First commercially deployed humanoid robot
- Bipedal locomotion
- Warehouse tasks (tote handling)
- Deployed with Amazon, other logistics companies

### 4.7 Sanctuary AI

- **Website**: https://www.sanctuaryai.com/
- **Product**: Phoenix - General-purpose humanoid

**Unique Approach**:
- Remote human operators ("carbon-based AI")
- Teleoperation for training data collection
- Scalable to full autonomy over time

### 4.8 1X Technologies

- **Website**: https://www.1x.tech/
- **Founded**: 2014 (originally Halodi)
- **Origin**: Norway
- **Funding**: $125M Series B (2024)
- **Key Investor**: OpenAI

**Products**:
- NEO: Full-body humanoid (in development)
- Eve: Mobile manipulator (commercial deployment)

### 4.9 Boston Dynamics

- **Owner**: Hyundai Motor Group (acquired 2020)
- **Website**: https://www.bostondynamics.com/

**Products**:

#### Atlas (Humanoid)
- **Actuation**: Hydraulic (legacy) → All-Electric (2024)
- **Capabilities**: Parkour, backflips, construction work, dancing
- **Status**: Research platform
- **New Electric Atlas (2024)**: Fully electric, improved mobility

#### Spot (Quadruped)
- **Status**: Commercially available
- **Payloads**: 50+ official payloads
- **Applications**: Inspection, public safety, research
- **Deployments**: 1,000+ facilities worldwide

#### Stretch (Warehouse)
- **Function**: Box-moving robot
- **Status**: Commercial deployment since 2022

---

## 5. Key Research Labs

### 5.1 Stanford RAIL (Robotics and AI Lab)

- **Website**: https://rail.stanford.edu/
- **Location**: Stanford University

**Faculty**:
- Fei-Fei Li (Co-director)
- Jiajun Wu (Director)
- Chelsea Finn (Faculty)
- Roberto Martin-Martin

**Key Research**:
- VoxPoser
- Habitat simulator (with Meta)
- Generalizable manipulation
- Language-conditioned policies
- Physical reasoning

### 5.2 Stanford HRI (Human-Robot Interaction)

- **Website**: https://hri.stanford.edu/
- **Location**: Stanford University

**Faculty**:
- Dr. Wendy Hart (Co-director)
- Dr. Cynthia M.

**Focus**:
- Human-robot collaboration
- Social robotics
- Robot assisted activities

### 5.3 Berkeley RAIL (Robot Learning Lab)

- **Website**: https://rll.berkeley.edu/
- **Location**: UC Berkeley

**Faculty**:
- Pieter Abbeel (Director)
- Sergey Levine (Director)
- Ken Goldberg

**Key Research**:
- Imitation learning
- RL for manipulation
- Bridge Data
- Diffusion policy
- Transfer learning (RT-X)

**Affiliates**:
- Covariant AI (cofounder: Pieter Abbeel)
- Physical Intelligence (cofounder: Sergey Levine)

**Key Papers**:
- [BC-Z: Zero-Shot Task Generalization](https://arxiv.org/abs/2208.07856)
- [Bridge Data: Multi-task data for manipulation](https://bridge-data.github.io/)

### 5.4 MIT CSAIL

- **Website**: https://www.csail.mit.edu/
- **Location**: Massachusetts Institute of Technology

**Key Groups**:

#### MIT PRanks (Russ Tedrake)
- Manipulation and locomotion
- Model-based control
- Atlas hardware development (previously)
- Drake toolbox

#### MIT CVG (Pietro Perona)
- Computer vision for robotics

#### MIT HCIM (Julie Shah)
- Human-robot interaction
- Workflow optimization

**Key Papers**:
- [Perceiver-Actor](https://perceiver-actor.github.io/)
- [Implicit 3D Understanding](https://arxiv.org/abs/2211.15126)

### 5.5 Meta AI (FAIR)

- **Website**: https://ai.meta.com/research/
- **Focus**: Embodied AI, Habitat simulator

**Key Projects**:
- Habitat-Sim: Embodied AI simulator
- Habitat 3.0: Social AI for human-robot collaboration
- HSSD: Home environment dataset
- ReHabitat: Self-supervised RL

**Key Researchers**:
- Dhruv Batra
- Oleksandr Maksymets
- Andrew Owens

### 5.6 NVIDIA AI & Robotics

- **Website**: https://developer.nvidia.com/isaac-sim

**Key Platforms**:
- Isaac Sim: Robotics simulation (Omniverse)
- Isaac Lab: Robot learning framework
- GR00T: Humanoid robot foundation model (2024)

**Key Research**:
- FoundationPose (6-DoF pose estimation)
- FMB (Foundational Manipulation Model)
- CLIP-Fields
- Multi-view 3D detection

**Key Papers**:
- [FoundationPose](https://arxiv.org/abs/2401.02182)
- [FMB](https://arxiv.org/abs/2309.07193)

---

## 6. Key Datasets

### 6.1 Open X-Embodiment (OXE)

- **Website**: https://open-x-embodiment.github.io/
- **GitHub**: https://github.com/google-research/open_x_embodiment
- **Paper**: https://arxiv.org/abs/2310.03020

**Scale**:
| Metric | Value |
|--------|-------|
| Trajectories | 1M+ |
| Robot Types | 60+ |
| Skills | 527 |
| Institutions | 22 |

**Robot Types**: Mobile manipulators, arms (Kuka, Franka, WidowX), quadrupeds (ANYmal, Spot)

### 6.2 Bridge Data

- **Website**: https://bridge-data.github.io/
- **Paper**: https://arxiv.org/abs/2211.15897

**Scale**:
- 7,200+ demonstrations
- 41 manipulation tasks
- Diverse objects and scenes

**Purpose**: Multi-task manipulation dataset for generalization research

### 6.3 Kuka & Franka Datasets

#### Kuka IIWA
- 7 DOF collaborative arm
- Widely used in research

**Datasets**:
- [Kuka Multifold](https://arxiv.org/abs/1803.09956)
- [Kuka Graspnet](https://arxiv.org/abs/1804.03873)

#### Franka Emika Panda
- 7 DOF research robot with torque sensing
- Acquired by Therbot in 2023

**Datasets**:
- [FrankaPy](https://github.com/UT-RAM/FrankaPy)
- Ravens (Google)
- ACT (Action Chunking with Transformers)

### 6.4 Other Key Datasets

| Dataset | Tasks | Robots | Link |
|---------|-------|--------|------|
| **Robocook** | 10 | WidowX | https://arxiv.org/abs/2308.12952 |
| **RH20T** | 20K | Franka | HuggingFace |
| **DAP** | 50 | WidowX | arXiv |
| **GraspNet** | 88 | Any | graspnet.net |
| **ContactGraspNet** | 17M | PointNet | GitHub |

---

## 7. Key Papers & GitHub Repositories

### VLA Models

| Paper | arXiv | GitHub |
|-------|-------|--------|
| RT-1 | https://arxiv.org/abs/2212.06817 | https://github.com/google-research/robotics_transformer |
| RT-2 | https://arxiv.org/abs/2307.15892 | N/A |
| RT-X | https://arxiv.org/abs/2310.03020 | https://github.com/google-research/open_x_embodiment |
| PaLM-E | https://arxiv.org/abs/2303.03378 | https://github.com/google-research/google-research/tree/master/palm-e |
| VoxPoser | https://arxiv.org/abs/2307.05973 | https://github.com/ZhouYichuan-99/VoxPoser |
| GATO | https://arxiv.org/abs/2205.06175 | N/A |

### Embodied AI

| Paper | arXiv | GitHub |
|-------|-------|--------|
| Habitat | https://arxiv.org/abs/1904.01201 | https://github.com/facebookresearch/habitat-sim |
| iGibson | https://arxiv.org/abs/2003.00448 | https://github.com/StanfordVL/iGibson |
| Gibson | https://arxiv.org/abs/1808.10654 | https://github.com/StanfordVL/Gibson |

### Policy Learning

| Paper | arXiv | GitHub |
|-------|-------|--------|
| BC-Z | https://arxiv.org/abs/2208.07856 | N/A |
| Diffusion Policy | https://arxiv.org/abs/2303.03747 | https://github.com/columbia-robocycles/diffusion_policy |
| ACT | https://arxiv.org/abs/2304.13705 | https://github.com/Stanford-RLJ/ACT |

### Grasping

| Paper | arXiv | GitHub |
|-------|-------|--------|
| AnyGrasp | https://arxiv.org/abs/2109.06670 | N/A |
| ContactGraspNet | https://arxiv.org/abs/2205.05578 | https://github.com/虚拟-操纵/ContactGraspNet |
| GraspNet | https://arxiv.org/abs/1912.04454 | https://graspnet.net/ |

### Reasoning

| Paper | arXiv | GitHub |
|-------|-------|--------|
| Code as Policies | https://arxiv.org/abs/2204.01691 | https://code-as-policies.github.io/ |
| Inner Monologue | https://arxiv.org/abs/2204.01691 | N/A |
| CLIP-Fields | N/A | https://clip-fields.github.io/ |

### NVIDIA

| Paper | arXiv | GitHub |
|-------|-------|--------|
| FoundationPose | https://arxiv.org/abs/2401.02182 | N/A |
| FMB | https://arxiv.org/abs/2309.07193 | N/A |

---

## 8. Benchmarks

| Benchmark | Domain | Tasks | Link |
|-----------|--------|-------|------|
| **CALVIN** | Manipulation | 34 | calvin |
| **RLBench** | Manipulation | 100+ | https://github.com/stepjam/RLBench |
| **HabitatEval** | Embodied AI | 3 | habitat-sim |
| **ManiSkill** | Manipulation | 20 | https://github.com/haosulab/ManiSkill |
| **OVMM** | Open-vocab | Various | openmani |
| **HM3D** | Navigation | Various | habitat-sim |

---

## 9. Quick Reference Tables

### VLA Models Comparison

| Model | Parameters | Training Data | Key Feature |
|-------|-----------|---------------|-------------|
| RT-1 | 13B | 130K demos | Scalable, deployed |
| RT-2 | 55B (VLM) | RT-1 + web | Web knowledge transfer |
| RT-X | 550M-2B | 1M+ diverse | Cross-embodiment |
| PaLM-E | 562B | Multimodal | Reasoning |
| VoxPoser | VLM+LLM | LLM+VLM | Grounded 3D |

### Humanoid Robots Comparison

| Robot | Developer | Actuation | Status |
|-------|-----------|-----------|--------|
| Atlas | Boston Dynamics | Hydraulic → Electric | Research |
| Optimus | Tesla | Electric | Prototype |
| Figure 01 | Figure AI | Electric | Development |
| Digit | Agility | Electric | Commercial |
| Phoenix | Sanctuary AI | Electric | Development |
| NEO | 1X | Electric | Development |

### Simulator Comparison

| Simulator | Developer | Physics | Fidelity | ROS Support |
|-----------|-----------|---------|----------|--------------|
| Isaac Sim | NVIDIA | PhysX | High | Native |
| Gazebo | Open Robotics | ODE/Bullet/Simbody | Mid | Native |
| MuJoCo | DeepMind | Custom (LCP) | High | Via bindings |
| PyBullet | Erwin Coumans | Bullet | Low | Via bindings |
| Habitat | Meta | Kinematic | Photo | No |
| iGibson | Stanford | Bullet | High | No |

### Key Conferences

| Venue | Focus |
|-------|-------|
| **RSS** | Robotics: Science and Systems |
| **ICRA** | International Conference on Robotics and Automation |
| **IROS** | Intelligent Robots and Systems |
| **CoRL** | Conference on Robot Learning |
| **NeurIPS** | Neural Information Processing Systems |
| **CVPR** | Computer Vision and Pattern Recognition |
| **IJRR** | International Journal of Robotics Research |
| **TRO** | IEEE Transactions on Robotics |

---

## Key Citations

1. Brojt, A., et al. (2022). RT-1: Robotics Transformer for Real-World Control at Scale. arXiv:2212.06817.

2. Chen, D., et al. (2023). RT-2: Vision-Language-Action Models. arXiv:2307.15892.

3. Open X-Embodiment Collaboration (2023). Open X-Embodiment: Robot Learning with 1M+ Real-World Demonstrations. arXiv:2310.03020.

4. Driess, D., et al. (2023). PaLM-E: An Embodied Multimodal Language Model. arXiv:2303.03378.

5. Liu, M., et al. (2023). VoxPoser: Composable 3D Value Maps. arXiv:2307.05973.

6. Florence, P., et al. (2022). RT-1: Robotics Transformer. arXiv:2212.06817.

7. Tobin, J., et al. (2017). Domain Randomization for Transfer. IROS 2017.

8. Schulman, J., et al. (2017). Proximal Policy Optimization. arXiv:1707.06347.

9. Haarnoja, T., et al. (2018). Soft Actor-Critic. ICML 2018.

10. Tassa, Y., et al. (2018). DeepMind Control Suite. arXiv:1801.00690.

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, simulations.md, planning.md, sim2real.md*
