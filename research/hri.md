# Human-Robot Interaction (HRI) — Comprehensive Research

A detailed technical reference covering the foundations, modalities, platforms, safety standards, and applications of human-robot interaction.

---

## Table of Contents

1. [Foundations of HRI](#1-foundations-of-hri)
   - [1.1 Definition & Scope](#11-definition--scope)
   - [1.2 Historical Timeline](#12-historical-timeline)
   - [1.3 Key Challenges](#13-key-challenges)
2. [Collaborative Robotics (Cobots)](#2-collaborative-robotics-cobots)
   - [2.1 Safety Standards](#21-safety-standards)
   - [2.2 Workspace Sharing](#22-workspace-sharing)
   - [2.3 Force-Limited Robots](#23-force-limited-robots)
3. [Social Robotics](#3-social-robotics)
   - [3.1 Companion Robots](#31-companion-robots)
   - [3.2 Service Robots](#32-service-robots)
   - [3.3 Entertainment Robots](#33-entertainment-robots)
4. [Affective Computing & Emotion](#4-affective-computing--emotion)
   - [4.1 Emotion Recognition](#41-emotion-recognition)
   - [4.2 Emotional Expression](#42-emotional-expression)
   - [4.3 Empathic Robots](#43-empathic-robots)
5. [Human State Estimation](#5-human-state-estimation)
   - [5.1 Intention & Motion Prediction](#51-intention--motion-prediction)
   - [5.2 Gaze & Eye Tracking](#52-gaze--eye-tracking)
   - [5.3 Physiological Signals](#53-physiological-signals)
6. [Communication Modalities](#6-communication-modalities)
   - [6.1 Natural Language Dialogue](#61-natural-language-dialogue)
   - [6.2 Gesture Recognition](#62-gesture-recognition)
   - [6.3 Touch & Haptic Interaction](#63-touch--haptic-interaction)
   - [6.4 Multimodal Interaction](#64-multimodal-interaction)
7. [Key Research Platforms](#7-key-research-platforms)
8. [Key Research Labs](#8-key-research-labs)
9. [Applications](#9-applications)
   - [9.1 Healthcare & Therapy](#91-healthcare--therapy)
   - [9.2 Education](#92-education)
   - [9.3 Assistive Robotics](#93-assistive-robotics)
   - [9.4 Retail & Hospitality](#94-retail--hospitality)
10. [Ethics & Safety](#10-ethics--safety)
11. [Key Papers & GitHub Repositories](#11-key-papers--github-repositories)
12. [Datasets & Benchmarks](#12-datasets--benchmarks)

---

## 1. Foundations of HRI

### 1.1 Definition & Scope

**Human-Robot Interaction (HRI)** is the study of how humans interact with robots, encompassing the design, implementation, and evaluation of robotic systems that interact with people.

**Core Dimensions**:
- **Physical HRI**: Direct physical contact and workspace sharing
- **Social HRI**: Social interaction, communication, and relationship building
- **Cognitive HRI**: Trust, acceptance, decision-making, and collaboration

### 1.2 Historical Timeline

| Year | Milestone |
|------|----------|
| **1940s** | Isaac Asimov's Three Laws of Robotics |
| **1960s** | Shakey (SRI) - first mobile robot with perception |
| **1970s** | Mori's "Uncanny Valley" hypothesis |
| **1980s** | Johns Hopkins "Beast" - neural control |
| **1990s** | MIT Media Lab begins social robotics (Cynthia Breazeal) |
| **2000s** | Pepper, NAO commercialization; Roomba adoption |
| **2010s** | Cobots (Baxter, Sawyer, Universal Robots); Jibo, Kuri |
| **2020s** | LLM integration; social telepresence; therapeutic robots |

### 1.3 Key Challenges

| Challenge | Description |
|-----------|-------------|
| **Trust Calibration** | Appropriate trust based on robot capabilities |
| **Acceptance** | Long-term user adoption and engagement |
| **Transparency** | Explainable robot behavior and decisions |
| **Social Norms** | Culturally appropriate behavior |
| **Safety** | Physical and psychological safety |
| **Privacy** | Data collection and surveillance concerns |
| **Ethics** | Deception, manipulation, dependency |

---

## 2. Collaborative Robotics (Cobots)

Collaborative robots (cobots) work alongside humans in shared workspaces with physical interaction.

### 2.1 Safety Standards

#### ISO 10218-1/2 (Industrial Robot Safety)
- **ISO 10218-1**: Safety requirements for industrial robots
- **ISO 10218-2**: Robot system and integration
- **Publisher**: ISO (International Organization for Standardization)
- **Website**: https://www.iso.org

#### ISO/TS 15066 (Collaborative Robots)
- **Title**: Robots and robotic devices — Safety requirements for collaborative robots
- **Key Parameters**:
  - Contact forces and pressures
  - Safety function categories
  - Power and force limiting
- **Payload Velocity Limits**:
  | Scenario | Max Speed | Max Force |
  |----------|-----------|-----------|
  | Face | 0.2 m/s | 130 N |
  | Body | 0.25 m/s | 210 N |
  | Shoulder | 0.3 m/s | 250 N |

### 2.2 Workspace Sharing

| Method | Description | Standard |
|--------|-------------|----------|
| **Safety-Rated Monitored Stop** | Robot stops when human enters | ISO 10218 |
| **Speed & Separation Monitoring** | Robot slows/stops based on distance | ISO/TS 15066 |
| **Hand Guiding** | Human guides robot by hand | ISO 10218 |
| **Power & Force Limiting** | Inherently safe operation | ISO/TS 15066 |
| **Adaptive Workspace** | Dynamic safety zones | Implementation |

### 2.3 Force-Limited Robots

#### Key Cobot Platforms

| Robot | Manufacturer | Payload | Key Feature |
|-------|-------------|---------|-------------|
| **UR3e** | Universal Robots | 3 kg | Compact tabletop |
| **UR5e** | Universal Robots | 5 kg | Flexible automation |
| **UR10e** | Universal Robots | 10 kg | Medium payload |
| **UR16e** | Universal Robots | 16 kg | Heavy automation |
| **YuMi** | ABB | 0.5 kg | Dual-arm assembly |
| **LBR iiwa** | KUKA | 7/14 kg | Torque sensing |
| **Sawyer** | Rethink Robotics | 4 kg | Force sensing |
| **Frank a Emika Panda** | Franka Emika | 3 kg | 7-DOF torque control |

#### Torque Sensing & Compliance
- Joint torque sensors for collision detection
- Impedance/admittance control for safe contact
- Remote Center of Compliance (RCC) devices

---

## 3. Social Robotics

### 3.1 Companion Robots

#### PARO (Therapeutic Seal)
- **Manufacturer**: AIST (Japan)
- **Website**: https://www.parorobots.com
- **Description**: Robotic seal for dementia therapy
- **Impact**: Clinically proven to reduce stress and medication use

#### AIBO (Sony)
- **Website**: https://electronics.sony.com/aibo
- **Description**: Robot dog companion with AI personality
- **Features**: Emotional bonding, adaptive personality

#### Joy for All (Ageless Innovation)
- **Website**: https://www.agelessinnovation.com
- **Products**: Robot cats and dogs for elderly companionship

#### ElliQ (Intuition Robotics)
- **Website**: https://www.elliq.com
- **Description**: AI companion for seniors
- **Features**: Proactive engagement, cognitive support

### 3.2 Service Robots

#### Pepper (SoftBank Robotics)
- **Website**: https://www.softbankrobotics.com/pepper
- **Height**: 1.2m (4 ft)
- **Platform**: NAOqi OS, ROS-compatible
- **Applications**: Retail (1,000+ stores in Japan), healthcare, education
- **Status**: Over 35,000 units worldwide

#### NAO (SoftBank Robotics / Aldebaran)
- **Website**: https://www.softbankrobotics.com/nao
- **Height**: 0.57m (22 inches)
- **DOF**: 25 degrees of freedom
- **Platform**: NAOqi OS, Python, ROS
- **Use**: Research (1,000+ universities), education, autism therapy

#### Toyota HSR (Human Support Robot)
- **Website**: https://global.toyota/en/robotics
- **Payload**: 0.37 kg arm
- **Use**: Domestic assistance, elderly care
- **Features**: Assistive arm, ROS integration

#### Samsung Bot
- **Products**: Bot Care (healthcare), Bot Air (purification), Bot Handy (home)
- **Description**: Consumer service robots for home assistance

### 3.3 Entertainment Robots

#### Jibo
- **Developer**: Jibo, Inc. (MIT Media Lab spin-off)
- **Status**: Launched 2017, company acquired 2018
- **Features**: Social AI, rotating body, expressive eyes

#### Kuri (Mayfield Robotics)
- **Developer**: Mayfield Robotics
- **Status**: Discontinued 2018
- **Features**: Autonomous home companion, expressive eyes, personality

#### Anki Cozmo/Vector
- **Developer**: Anki (acquired by Digital Dream Labs 2019)
- **Features**: Compact design, expressive personality, AI personality

---

## 4. Affective Computing & Emotion

### 4.1 Emotion Recognition

| Modality | Sensors | Key Approaches |
|----------|---------|----------------|
| **Facial** | RGB camera | CNN, FERNet, OpenFace |
| **Vocal** | Microphone | Speech prosody, MFCC, Wav2Vec |
| **Gestural** | RGB-D | Body pose, hand gestures |
| **Physiological** | ECG, GSR, EEG | HRV, skin conductance |

**Key Papers**:
- Picard, R. (2000). Affective Computing. MIT Press.
- Contact: https://affect.media.mit.edu

### 4.2 Emotional Expression

#### Expression Modalities
| Modality | Implementation | Examples |
|----------|----------------|----------|
| **Face** | LED arrays, screens, animatronic | Jibo, Sophia |
| **Body** | Gestures, posture, movement | NAO, Pepper |
| **Voice** | Prosody, synthesis | All conversational robots |
| **Lights** | LED colors, patterns | Cozmo, Vector eyes |
| **Movement** | Kinetic expressions, breathing | Paro, AIBO |

#### Facial Action Coding System (FACS)
- Framework for describing facial expressions
- Used in robot facial design
- Emotional states mapped to action unit combinations

### 4.3 Empathic Robots

**Key Concept**: Robots that recognize and respond to human emotional states

**Applications**:
- Therapeutic interaction (PARO, QTrobot)
- Social skill training (Kaspar, Robokind)
- Elder care companions

---

## 5. Human State Estimation

### 5.1 Intention & Motion Prediction

| Problem | Methods | Key Metrics |
|---------|---------|-------------|
| **Trajectory Prediction** | Social Force, LSTM, Transformer | ADE, FDE |
| **Activity Recognition** | Pose detection, skeleton tracking | Accuracy, latency |
| **Gaze Estimation** | Eye tracking, head pose | Fixation accuracy |
| **Intent Classification** | EEG, motion patterns | Precision, recall |

**Key Papers**:
- Ruder, S. (2017). [Human Trajectory Prediction](https://arxiv.org/abs/1905.06140)

### 5.2 Gaze & Eye Tracking

**Social Functions of Gaze**:
- Joint attention
- Reference pointing
- Turn-taking signaling
- Emotional expression
- Deception detection

**Key Behaviors**:
- **Gaze Aversion**: Looking away during processing
- **Mutual Gaze**: Direct eye contact
- **Gaze Following**: Looking where human looks

### 5.3 Physiological Signals

| Signal | Measure | Application |
|--------|---------|-------------|
| **ECG/EKG** | Heart rate variability | Stress detection |
| **GSR (Galvanic Skin Response)** | Skin conductance | Emotional arousal |
| **EEG** | Brain activity | Mental state, BCI control |
| **EMG** | Muscle activity | Gesture intent |
| **Respiration** | Breathing rate | Relaxation detection |
| **PPG** | Blood volume pulse | Heart rate |

---

## 6. Communication Modalities

### 6.1 Natural Language Dialogue

| Component | Technologies | Frameworks |
|-----------|-------------|------------|
| **ASR** | Whisper, Vosk, Google Speech | SpeechRecognition |
| **NLU** | spaCy, BERT, GPT models | Rasa, Dialogflow |
| **Dialog Management** | FSM, Belief tracking | ROS 2 dialog interfaces |
| **Response Generation** | GPT, T5, BART | Custom, Cloud APIs |
| **TTS** | Coqui, MaryTTS, AWS Polly | pyttsx3 |

**ROS Integration**:
```bash
# pocketsphinx for ASR
sudo apt install ros-humble-pocketsphinx

# dialogue management
ros2 run dialogue_nodes dialogue_server
```

### 6.2 Gesture Recognition

| Type | Description | Technologies |
|------|-------------|--------------|
| **Deictic** | Pointing, showing | Hand tracking |
| **Iconic** | Pictorial gestures | Pose estimation |
| **Beat** | Rhythmic emphasis | Motion analysis |
| **Emblem** | Culturally specific | Cultural models |

**Technologies**:
- OpenPose (CMU)
- MediaPipe (Google)
- Depth sensors (RealSense, Azure Kinect)

### 6.3 Touch & Haptic Interaction

| Type | Application | Devices |
|------|-------------|---------|
| **Tactile Sensing** | Texture, temperature | SynTouch, BioTac |
| **Haptic Feedback** | Response, confirmation | LRA, vibration motors |
| **Physical Guidance** | Hand guidance | Cobot force control |
| **Affective Touch** | Comfort, care | Soft actuators |

### 6.4 Multimodal Interaction

**Fusion Approaches**:
| Approach | Description |
|---------|-------------|
| **Early Fusion** | Raw sensor fusion |
| **Late Fusion** | Decision-level fusion |
| **Attention Fusion** | Learned weighting |

**Key Systems**:
- SEMAINE API: Multimodal conversational agents
- COMPARE: Multiparty interaction corpus

---

## 7. Key Research Platforms

### Humanoid Social Robots

| Robot | Developer | DOF | Weight | Platform |
|-------|-----------|-----|--------|----------|
| **Pepper** | SoftBank | 17 | 28 kg | NAOqi |
| **NAO** | Aldebaran | 25 | 5.4 kg | NAOqi |
| **iCub** | IIT | 53 | 22 kg | YARP |
| **Romeo** | Aldebaran/Sony | 37 | 40 kg | NAOqi |
| **Kibo** | NTT DoCoMo | N/A | N/A | Research |

### Mobile Manipulators

| Robot | Use Case | ROS Support |
|-------|----------|-------------|
| **Fetch** | Research, warehouse | Full |
| **TurtleBot** | Education | Full |
| **Jackal** | Outdoor research | Full |
| **Husky** | Outdoor research | Full |
| **Spot** | Inspection | SDK available |

### Research Platforms

| Platform | Research Focus | GitHub |
|---------|---------------|--------|
| **PR2** | Manipulation, navigation | https://github.com/PR2 |
| **Baxter** | Cobot HRI | Intera SDK |
| **TurtleBot 3** | Education | https://github.com/turtlebot |

---

## 8. Key Research Labs

### Stanford HRI Lab
- **Website**: https://hri.stanford.edu
- **Director**: Jeremy L. M. Gibson, Wendy Hart
- **Focus**: Human-robot collaboration, social navigation, proxemics
- **Key Work**: Social Force Model, personal space, human-aware planning

### MIT Media Lab (Cynthia Breazeal)
- **Website**: https://www.media.mit.edu/groups/personal-robots
- **Director**: Cynthia Breazeal
- **Focus**: Social robots, emotional computation, Jibo, Kuri development
- **Key Work**: Jibo, foundational social robotics research

### CMU Human-Robot Interaction Lab
- **Website**: https://hri.ri.cmu.edu
- **Director**: Sarah Ro
- **Focus**: Trust, collaboration, robot transparency
- **Key Work**: Trust calibration, human-robot teamwork

### Yale Social Robotics Lab (Brian Scassellati)
- **Website**: https://scazlab.yale.edu
- **Director**: Brian Scassellati
- **Focus**: Theory of mind, autism therapy robots
- **Key Work**: Robots for autism, social cognitive development

### USC RAISE Lab (Maja Mataric)
- **Website**: https://raise.usc.edu
- **Director**: Maja Mataric
- **Focus**: Socially assistive robotics, healthcare
- **Key Work**: Rehabilitation, elder care, autism therapy

### Cornell Social Robots Lab (Guy Hoffman)
- **Website**: https://socialroboticslab.org
- **Director**: Guy Hoffman
- **Focus**: Expressive robotics, animation principles
- **Key Work**: Body language, robot personality, entrainment

---

## 9. Applications

### 9.1 Healthcare & Therapy

| Application | Robot | Key Studies |
|-------------|-------|-------------|
| **Dementia Care** | PARO | Reduced medication, improved mood |
| **Autism Therapy** | NAO, QTrobot, Kaspar | Social skill development |
| **Physical Rehab** | Baxter, exoskeletons | Motor recovery |
| **Surgical Assistance** | da Vinci | Minimally invasive surgery |
| **Hospital Logistics** | Tug, Xenon | Supply delivery |

### 9.2 Education

| Application | Robot | Platform |
|-------------|-------|---------|
| **STEM Learning** | NAO, Pepper | Classroom |
| **Programming** | Dash & Dot, Ozobot | K-12 |
| **Language Learning** | NAO | Universities |
| **Research Training** | TurtleBot, PR2 | Higher ed |

### 9.3 Assistive Robotics

| Application | Robot | Function |
|-------------|-------|----------|
| **Mobility** | Wheelchair, exoskeletons | Movement assistance |
| **Manipulation** | ARM, Jaco | Object grasping |
| **Communication** | AAC devices | Speech assistance |
| **Daily Living** | HSR, Bot Handy | Household tasks |

### 9.4 Retail & Hospitality

| Sector | Robot | Application |
|--------|-------|-------------|
| **Retail** | Pepper, NAO | Customer service, directions |
| **Hotels** | Connie (IBM), Relay | Concierge, delivery |
| **Restaurants** | BellaBot, PUDU | Food delivery |
| **Banking** | Pepper | Customer service |

---

## 10. Ethics & Safety

### Key Ethical Concerns

| Concern | Description | Mitigation |
|---------|-------------|------------|
| **Privacy** | Surveillance, data collection | Consent, encryption |
| **Deception** | Anthropomorphism, emotional attachment | Transparency, disclosure |
| **Dependency** | Over-reliance, skill atrophy | Appropriate use, education |
| **Employment** | Job displacement | Reskilling, new roles |
| **Bias** | Unequal treatment | Diverse data, testing |
| **Autonomy** | Decision-making authority | Human oversight |

### Regulatory Frameworks

| Standard | Scope | Key Requirements |
|----------|-------|------------------|
| **ISO 10218** | Industrial robots | Safety requirements |
| **ISO/TS 15066** | Collaborative robots | Contact limits |
| **IEC 61508** | Functional safety | SIL ratings |
| **GDPR** | Data protection | Privacy by design |
| **IEEE 7000** | Ethical design | Value alignment |

---

## 11. Key Papers & GitHub Repositories

### Foundational Papers

| Paper | Citation | Link |
|-------|----------|------|
| Affective Computing | Picard, R. (2000) | https://mitpress.mit.edu/books/affective-computing |
| Social Robotics Foundations | Breazeal, C. (2003) | MIT Press |
| Uncanny Valley | Mori, M. (1970) | https://doi.org/10.1007/bf03017568 |
| Social Force Model | Helbing & Molnar (1995) | https://journals.aps.org/rmp/abstract/10.1103/RevModPhys.73.1067 |

### Key 2020s Papers

| Topic | Paper | arXiv |
|-------|-------|-------|
| LLM Robots | [RT-2](https://arxiv.org/abs/2307.15892) | 2307.15892 |
| Social Navigation | [SNet](https://arxiv.org/abs/2103.01517) | 2103.01517 |
| Trust Calibration | [Trust in HRI](https://arxiv.org/abs/2303.00268) | 2303.00268 |
| Emotion Recognition | [FERNet](https://arxiv.org/abs/1907.07324) | 1907.07324 |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/facebookresearch/habitat-sim | Embodied AI simulation |
| https://github.com/StanfordVL/iGibson | Interactive Gibson |
| https://github.com/cmubtg/openface | Facial action recognition |
| https://github.com/CMU-perceptual-computing-lab/openpose | Pose estimation |
| https://github.com/google-research/google-research/tree/master/palm-e | Embodied language |
| https://github.com/facebookresearch/sam | Segment Anything Model |

---

## 12. Datasets & Benchmarks

### HRI Datasets

| Dataset | Description | Link |
|---------|-------------|------|
| **SEMAINE** | Dyadic conversations | https://semaine-database.eu |
| **MozART** | Multiparty conversations | Available upon request |
| **M3** | Multimodal mobile manipulation | https://m3dataset.github.io |
| **MUGE** | HRI gesture corpus | Research labs |

### Social Navigation

| Benchmark | Description | Link |
|-----------|-------------|------|
| **Social GAN** | Trajectory prediction | GitHub |
| **ETH/UCY** | Pedestrian datasets | Benchmark |
| **SDD** | Stanford Drone Dataset | https://cvgl.stanford.edu/sdd |

### Emotion Recognition

| Dataset | Modality | Link |
|---------|-----------|------|
| **FER2013** | Facial expression | Kaggle |
| **IEMOCAP** | Audio-visual | USC |
| **RAVDESS** | Audio-visual | Zenodo |
| **AU-COUNTERFACTUAL** | Causal facial actions | Research |

---

## Quick Reference Tables

### HRI Conferences

| Conference | Scope | Website |
|------------|-------|---------|
| **ACM/IEEE HRI** | Human-Robot Interaction | https://humanrobotinteraction.org |
| **RSS** | Robotics: Science and Systems | https://www.robotics-science.org |
| **ICRA** | Robotics and Automation | https://www.ieee-icra.org |
| **IROS** | Intelligent Robots | https://iros.org |
| **JAR** | Autonomous Robots (Journal) | Springer |

### Key Journals

| Journal | Publisher | Focus |
|---------|-----------|-------|
| **ACM THRI** | ACM | HRI Transactions |
| **IJSR** | Springer | Social Robotics |
| **Autonomous Robots** | Springer | Robot systems |
| **RO-MAN** | IEEE | Robot-Human Communication |

### ROS Packages for HRI

| Package | Function | GitHub |
|---------|----------|--------|
| `social_navigation_layers` | Social navigation | https://github.com/SocialNavigation |
| `people_tracking` | Person tracking | https://github.com/wg-perception/people |
| `face_detector` | Face detection | ROS package |
| `speech_recognition` | ASR integration | ROS package |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: robotics_research_survey.md, ai_models.md, planning.md*
