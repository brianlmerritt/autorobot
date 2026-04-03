# Behavior Trees & Task Planning — Comprehensive Research

A detailed technical reference covering behavior trees, task planning, robot executive systems, task-level programming, and plan execution and monitoring.

---

## Table of Contents

1. [Introduction to Task-Level Planning](#1-introduction-to-task-level-planning)
   - [1.1 Hierarchy of Robot Planning](#11-hierarchy-of-robot-planning)
   - [1.2 Task vs Motion Planning](#12-task-vs-motion-planning)
2. [Behavior Trees (BT)](#2-behavior-trees-bt)
   - [2.1 BT Fundamentals](#21-bt-fundamentals)
   - [2.2 Node Types](#22-node-types)
   - [2.3 Control Flow Nodes](#23-control-flow-nodes)
   - [2.4 Decorators](#24-decorators)
   - [2.5 Execution Models](#25-execution-models)
3. [Task Planning](#3-task-planning)
   - [3.1 Symbolic Planning](#31-symbolic-planning)
   - [3.2 Planning Domain Definition Language (PDDL)](#32-planning-domain-definition-language-pddl)
   - [3.3 Hierarchical Task Networks (HTN)](#33-hierarchical-task-networks-htn)
   - [3.4 Task and Motion Planning (TAMP)](#34-task-and-motion-planning-tamp)
4. [State Machines & Executive Frameworks](#4-state-machines--executive-frameworks)
   - [4.1 SMACH](#41-smach)
   - [4.2 FlexBE](#42-flexbe)
   - [4.3 Executive Frameworks](#43-executive-frameworks)
5. [Plan Execution & Monitoring](#5-plan-execution--monitoring)
   - [5.1 Plan Execution Systems](#51-plan-execution-systems)
   - [5.2 Plan Repair & Replanning](#52-plan-repair--replanning)
   - [5.3 Mission Management](#53-mission-management)
6. [Key Libraries & Tools](#6-key-libraries--tools)
   - [6.1 Behavior Tree Libraries](#61-behavior-tree-libraries)
   - [6.2 Task Planning Tools](#62-task-planning-tools)
   - [6.3 ROS Integration](#63-ros-integration)
7. [Applications](#7-applications)
8. [Key Papers & GitHub Repositories](#8-key-papers--github-repositories)

---

## 1. Introduction to Task-Level Planning

### 1.1 Hierarchy of Robot Planning

**Planning Hierarchy**:

| Level | Time Scale | Description | Examples |
|-------|-------------|-------------|----------|
| **Mission** | Minutes-hours | High-level objectives | "Pick up all boxes" |
| **Task** | Seconds-minutes | Symbolic actions | "Go to table", "Grasp box" |
| **Motion** | Milliseconds-seconds | Continuous trajectories | RRT*, trajectories |
| **Control** | Milliseconds | Low-level feedback | PID, MPC |
| **Reactive** | Real-time | Immediate responses | Obstacle avoidance |

### 1.2 Task vs Motion Planning

| Aspect | Task Planning | Motion Planning |
|--------|----------------|-----------------|
| **Domain** | Symbolic, discrete | Continuous, geometric |
| **State space** | Logical predicates | Configuration space |
| **Actions** | High-level (pick, place) | Low-level (joint angles) |
| **Complexity** | Combinatorial | PSPACE-complete |
| **Tools** | PDDL, HTN | RRT*, PRM, optimization |
| **Output** | Action sequence | Collision-free trajectory |

**Hybrid Planning**: Combines symbolic task planning with geometric motion planning (TAMP).

---

## 2. Behavior Trees (BT)

### 2.1 BT Fundamentals

**Behavior Trees** originated in game industry (Halo 2, 2004) as an alternative to finite state machines for AI control.

**Advantages over FSM**:
| Feature | FSM | Behavior Tree |
|---------|-----|---------------|
| **Modularity** | Poor | Excellent |
| **Reusability** | Low | High (subtrees) |
| **Readability** | Medium | High (visual) |
| **Execution Model** | Concurrent | Tick-based |
| **Failure Handling** | Manual | Built-in |
| **Scaling** | Complex | Hierarchical |

**BT Structure**:
```
        [Root]
           │
    ┌──────┴──────┐
    ▼             ▼
 [Selector]    [Sequence]
    │             │
 ┌──┴──┐       ┌──┴──┐
 ▼     ▼       ▼     ▼
Child1 Child2 Child3 Child4
```

**Tick Execution**:
- Root ticks at fixed frequency (10-100 Hz)
- Tick propagates down tree
- Child succeeds/fails/running → parent processes
- Execution state returned

### 2.2 Node Types

#### Execution States

| State | Description | Symbol |
|-------|-------------|--------|
| **Running** | Currently executing | 🔄 |
| **Success** | Completed successfully | ✅ |
| **Failure** | Completed with failure | ❌ |

#### Node Categories

| Category | Description |
|----------|-------------|
| **Root** | Ticks tree, defines execution frequency |
| **Action** | Execute behavior, return success/failure/running |
| **Condition** | Check predicate, return success/failure |
| **Control** | Control flow (Selector, Sequence, etc.) |
| **Decorator** | Modify child behavior |

### 2.3 Control Flow Nodes

#### Sequence (→)
- Executes children in order
- **Succeeds** if ALL children succeed
- **Fails** if ANY child fails
- **Running** if current child running

```
S1 → [A, B, C]
A SUCCESS → tick B
B SUCCESS → tick C
C SUCCESS → return SUCCESS
Any FAIL → return FAIL
```

#### Selector (?)
- Executes children in order
- **Succeeds** if ANY child succeeds
- **Fails** if ALL children fail
- **Running** if current child running

```
S2 ? [A, B, C]
A SUCCESS → return SUCCESS
A FAIL → tick B
B SUCCESS → return SUCCESS
B FAIL → tick C
C FAIL → return FAIL
```

#### Parallel (∥)
- Executes ALL children simultaneously
- Success/Failure policy varies

| Policy | Success | Failure |
|--------|---------|---------|
| **AND** | All succeed | Any fails |
| **OR** | Any succeeds | All fail |

#### Parallel Success (∥ₛ)
- **Success**: N successes (N specified)
- **Failure**: N-M failures (if M failures exceed threshold)

### 2.4 Decorators

**Decorators** modify the behavior of a single child.

| Decorator | Description | Example |
|-----------|-------------|---------|
| **Inverter** | Inverts child result (success↔failure) | |
| **Succeeder** | Always returns success | Retry |
| **Failer** | Always returns failure | |
| **Repeat N** | Repeats child N times | |
| **Retry N** | Retries child N times on failure | |
| **Until Success** | Repeat until child succeeds | |
| **Until Failure** | Repeat until child fails | |
| **Timeout** | Fails if child exceeds time | |
| **Rate Controller** | Limits tick frequency | |
| **Run Delta** | Executes child only on tick | |

### 2.5 Execution Models

#### Synchronous vs Asynchronous

| Model | Description |
|-------|-------------|
| **Synchronous** | Child completes before next tick |
| **Asynchronous** | Child runs in background, state persists |

#### Memory Models

| Model | Description |
|-------|-------------|
| **Stateless** | Child state reset each tick |
| **Stateful** | Child maintains state across ticks |

**Stateful Sequence**:
```
SequenceWithMemory [A, B, C]
Tick 1: A Running → return Running
Tick 2: B Running → return Running (A already done)
Tick 3: C Success → return Success
```

**Stateless Sequence** (re-evaluates):
```
Sequence [A, B, C]
Each tick: Start from A
```

---

## 3. Task Planning

### 3.1 Symbolic Planning

**Classical Planning Problem**:
```
Σ = (S, A, γ, s₀, Sɢ)

S = finite state set
A = finite action set
γ(s, a) = state transition function
s₀ = initial state
Sɢ = goal states
```

**STRIPS Representation**:
```
Action: pickup(box)
  PRECONDITIONS: at(robot, box) ∧ empty(robot)
  EFFECTS: holding(robot, box) ∧ ¬at(robot, box) ∧ ¬empty(robot)
```

**State Representation**:
```python
# Propositional logic
state = {
    'at_robot_table': True,
    'holding_robot': False,
    'on_box_table': True,
    'on_box_floor': False
}

# First-order (lifted)
state = {
    'at(robot, table)',
    '¬holding(robot)',
    'on(box, table)'
}
```

### 3.2 Planning Domain Definition Language (PDDL)

**PDDL Structure**:
```pddl
(define (domain robot_domain)
  (:requirements :strips :typing)
  (:types location object robot)
  (:predicates
    (at ?obj - object ?loc - location)
    (holding ?robot - robot ?obj - object)
    (empty ?robot - robot)
    (on ?obj - object ?loc - location))
  
  (:action pickup
    :parameters (?r - robot ?b - object ?l - location)
    :precondition (and (at ?r ?l) (at ?b ?l) (empty ?r))
    :effect (and (holding ?r ?b) (not (at ?b ?l)) (not (empty ?r))))
)
```

**PDDL 2.1 (Temporal)**:
```pddl
(:durative-action drive
  :parameters (?r - robot ?from ?to - location)
  :duration (= ?duration (travel_time ?from ?to))
  :condition (at start (at ?r ?from))
  :effect (at end (and (at ?r ?to) (not (at ?r ?from))))
)
```

**Planning Engines**:

| Planner | GitHub | Features |
|---------|--------|----------|
| **Fast Downward** | https://github.com/aibasel/downward | Classical, heuristic search |
| **FF (FastForward)** | https://fai.cs.uni-saarland.de/ending/ | Planning graphs |
| **Optic** | https://github.com/krl-metalearning/optic | OPTIC, PDDL 3.0 |
| **LPG (Local Search)** | - | Local search planning |
| **Symbolic LAMA** | - | Fast planning |

### 3.3 Hierarchical Task Networks (HTN)

**HTN vs Classical Planning**:

| Aspect | Classical | HTN |
|--------|----------|-----|
| **Goal** | State goal | Task network |
| **Methods** | None | Decomposition methods |
| **Expressiveness** | Less | More (some tasks only) |
| **Plan quality** | Heuristic | Method selection |

**HTN Structure**:
```pddl
(:task pickup_object ?obj - object ?loc - location)

(:method pickup_on_floor
  :precondition (on_floor ?obj)
  :tasks (go_to ?loc)
        (reach ?obj)
        (grasp ?obj))

(:method pickup_on_shelf
  :precondition (on_shelf ?obj)
  :tasks (go_to ?loc)
        (move_arm_to_shelf)
        (reach ?obj)
        (grasp ?obj)
        (retract_arm))
```

**HTN Planners**:

| Planner | Description |
|---------|-------------|
| **SHOP/SHOP2** | Simple Hierarchical Ordered planner |
| **UMAD** | Universal Partial Order planner |
| **PANDA** | Planning with hierarchical action networks |
| **pyhop** | Python HTN planner |

### 3.4 Task and Motion Planning (TAMP)

**TAMP Problem**:
```
TAMP = (D, O, C, q₀, φ)

D = symbolic domain (actions, predicates)
O = objects
C = configuration space
q₀ = initial configuration
φ = goal specification
```

**Approaches**:

| Approach | Description | Tools |
|----------|-------------|-------|
| **Logical Filtering** | Sample configs, filter by symbolic feasibility | CRATES |
| **Geometric Backtracking** | Backtrack geometric solutions | TAMP |
| **Learning** | Learn geometric feasibility | Neural TAMP |
| **Continuous Optimization** | Optimize continuous params | iLQG, Newton |

**TAMP Systems**:

| System | Description | GitHub |
|--------|-------------|--------|
| **CRATES** | Continuous RRT with logical constraints | Research |
| **HAMP** | Hybrid ATAMA | - |
| **FAST-DOWNWARD** | With motion predicates | - |

**Plan Verification**:
```python
# Verify symbolic plan geometrically
for action in symbolic_plan:
    motion_plan = motion_plan(action.preconditions, action.effects)
    if not motion_plan:
        # Backtrack, replan geometrically
        backtrack()
```

---

## 4. State Machines & Executive Frameworks

### 4.1 SMACH

**SMACH** (State Machine) is ROS's library for building hierarchical state machines.

**Features**:
- Hierarchical states (can nest SMACH containers)
- Introspection server (visualize state machine)
- ROS actionlib integration

**SMACH Structure**:
```python
import smach

# Define states
class PickUp(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['success', 'failure'])

    def execute(self, userdata):
        if pick_up_object():
            return 'success'
        else:
            return 'failure'

class PlaceDown(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['success', 'failure'])

    def execute(self, userdata):
        if place_object():
            return 'success'
        else:
            return 'failure'

# Create state machine
sm = smach.StateMachine(outcomes=['success', 'failure'])
with sm:
    smach.StateMachine.add('PICKUP', PickUp(), 
                           transitions={'success': 'PLACE',
                                        'failure': 'failure'})
    smach.StateMachine.add('PLACE', PlaceDown(), 
                           transitions={'success': 'success',
                                        'failure': 'failure'})

# Execute
outcome = sm.execute()
```

**SMACH Containers**:
| Container | Description |
|-----------|-------------|
| **StateMachine** | Sequential states with transitions |
| **Concurrence** | Parallel execution |
| **Iterator** | Loop until condition |
| **wrapper** | Monitor state externally |

### 4.2 FlexBE

**FlexBE** (Flexible Behavior Engine) is a ROS-based executive for hierarchical state machines with autonomy control.

**Features**:
- Runtime autonomy control (decide which level executes)
- Graphical editor (YAML-based)
- Online editing
- ROS 2 version available

**FlexBE Architecture**:
```
┌─────────────────────────────────────────┐
│           FlexBE Main Loop               │
├─────────────────────────────────────────┤
│  Userlevel    │ Autonomy │   Outcome    │
│  (Manual)     │ Engine   │  Evaluation  │
├─────────────────────────────────────────┤
│         State Machine Engine             │
│  (Hierarchical FSM with BT elements)    │
└─────────────────────────────────────────┘
```

### 4.3 Executive Frameworks

**ROS Executive Options**:

| Framework | Language | Features |
|-----------|----------|----------|
| **SMACH** | Python | ROS-native, simple |
| **FlexBE** | Python | ROS, autonomy levels |
| **BT_EXEC** | C++ | Behavior trees |
| **ROSPlan** | C++/Python | PDDL integration |
| **SMACC** | C++ | State machine, ROS2 |

**ROSPlan** (PDDL Integration):
```bash
# Install
sudo apt install ros-humble-rosplan

# Launch
roslaunch rosplan Planning scene.launch
```

**ROSPlan Components**:
| Component | Description |
|-----------|-------------|
| **Planning Server** | Calls external planner (Fast Downward) |
| **Knowledge Base** | PDDL facts and goals |
| **Plan Dispatch** | Execute actions sequentially |
| **Plan Parser** | Parse PDDL plan to ROS messages |

---

## 5. Plan Execution & Monitoring

### 5.1 Plan Execution Systems

**Execution Architecture**:
```
┌─────────────────────────────────────────────┐
│              Task Planner                    │
│         (Symbolic, HTN, or BT)              │
└─────────────────┬───────────────────────────┘
                  │ Plan
                  ▼
┌─────────────────────────────────────────────┐
│           Plan Executor                      │
│  (Dispatch, monitor, handle failures)       │
└─────────────────┬───────────────────────────┘
                  │ Action
                  ▼
┌─────────────────────────────────────────────┐
│           Motion Planner                     │
│         (Trajectories, RRT*)                 │
└─────────────────┬───────────────────────────┘
                  │
                  ▼
┌─────────────────────────────────────────────┐
│           Robot Controller                    │
│           (PID, MPC, torque)                 │
└─────────────────────────────────────────────┘
```

**Action Execution Model**:
```python
class ActionExecutor:
    def execute_action(self, action):
        # 1. Validate preconditions
        if not self.check_preconditions(action):
            return 'precondition_failed'
        
        # 2. Start execution (async)
        self.start_action(action)
        
        # 3. Monitor during execution
        while not action.is_complete():
            if action.is_failing():
                self.handle_failure(action)
                return 'action_failed'
            if action.is_stalled():
                self.handle_stall(action)
            sleep(0.1)
        
        # 4. Verify effects
        if self.check_effects(action):
            return 'success'
        else:
            return 'effects_not_achieved'
```

### 5.2 Plan Repair & Replanning

**Failure Handling Strategies**:

| Strategy | Description | Use Case |
|----------|-------------|----------|
| **Retry** | Re-execute failed action | Transient failures |
| **Replan** | Generate new plan | Structural failure |
| **Repair** | Modify current plan | Minor failures |
| **Fallback** | Use alternative plan | Primary plan fails |
| **Abort** | Stop mission | Critical failure |

**Plan Repair Types**:
```python
# Local repair: Fix only failing part
def repair_plan(plan, failed_action):
    # Find alternative for failed action
    alternatives = get_alternative_methods(failed_action)
    for alt in alternatives:
        new_plan = replace_action(plan, failed_action, alt)
        if validate_plan(new_plan):
            return new_plan
    return None  # Need full replan

# Full replan: Start from current state
def replan(current_state, goal):
    return run_planner(current_state, goal)
```

### 5.3 Mission Management

**Mission Management Architecture**:
```
┌─────────────────────────────────────────────┐
│           Mission Commander                  │
│  (High-level goals, priorities, deadlines) │
└─────────────────┬───────────────────────────┘
                  │
                  ▼
┌─────────────────────────────────────────────┐
│           Task Dispatcher                     │
│    (Select tasks, manage dependencies)       │
└─────────────────┬───────────────────────────┘
                  │
                  ▼
┌─────────────────────────────────────────────┐
│           Resource Manager                   │
│      (Allocate robots, sensors, time)         │
└─────────────────────────────────────────────┘
```

**Mission Specification**:
```yaml
# Mission YAML
mission: warehouse_pickup
robots:
  - robot1
  - robot2
tasks:
  - id: pickup_1
    type: pickup
    object: box_A
    location: shelf_1
    assigned_to: robot1
  - id: place_1
    type: place
    object: box_A
    location: conveyor
    assigned_to: robot1
    depends_on: [pickup_1]
  - id: inventory_scan
    type: scan
    location: warehouse_B
    assigned_to: robot2
```

---

## 6. Key Libraries & Tools

### 6.1 Behavior Tree Libraries

| Library | Language | ROS | GitHub | Features |
|---------|----------|-----|--------|----------|
| **BehaviorTree.CPP** | C++ | ROS1/2 | https://github.com/BehaviorTree/BehaviorTree.CPP | Most used, industrial |
| **py_trees** | Python | ROS1 | https://github.com/splintered-reality/py_trees | ROS-native |
| **BT-SQL** | C++ | None | Research | Database integration |
| **py_bt** | Python | No | https://github.com/Ar-Ray-code/py_bt | Lightweight |
| **gbt** | Go | No | https://github.com/m Nal gbt | Go language |
| **behaviortree.rs** | Rust | No | https://github.com/ DocRustock/behaviortree.rs | Rust implementation |

**BehaviorTree.CPP Example**:
```cpp
#include <behaviortree_cpp_v3/behavior_tree.h>

// Define tree in XML
static const std::string xml_tree = R"(
<root main_tree_to_execute = "MainTree">
  <BehaviorTree ID="MainTree">
    <Sequence name="root">
      <Condition ID="IsObjectVisible"/>
      <Action ID="GraspObject"/>
      <Action ID="PlaceObject" target="basket"/>
    </Sequence>
  </BehaviorTree>
</root>
)";

// Execute
BT::BehaviorTreeFactory factory;
factory.registerSimpleAction("GraspObject", [&](){ return grasp(); });
auto tree = factory.createTreeFromText(xml_tree);
tree.tickRoot();
```

**py_trees Example**:
```python
import py_trees

# Create tree
root = py_trees.Sequence(name="Root")
check = py_trees.Condition(name="ObjectVisible", condition=is_visible)
grasp = py_trees.Action(name="Grasp", action=grasp_object)

root.add_child(check)
root.add_child(grasp)

# Tick
for tick in range(10):
    root.tick_once()
    print(py_trees.display.ascii_tree(root))
```

### 6.2 Task Planning Tools

| Tool | Type | GitHub | Description |
|------|------|--------|-------------|
| **Fast Downward** | Classical | https://github.com/aibasel/downward | Heuristic search planner |
| **SHOP/SHOP2** | HTN | http://、指/shop/ | Python HTN planner |
| **pyhop** | HTN | https://github.com/h通/pyhop | Simple HTN |
| **ROSPlan** | PDDL | https://github.com/KCL-Planning/ROSPlan | ROS integration |
| **CRATES** | TAMP | Research | Continuous RRT |
| **PDDL Parser** | Parser | https://github.com/potassco/pddl | PDDL parsing |

**pyhop Example**:
```python
from pyhop import pyhop

# Define operators (like actions in PDDL)
def op_pickup(state, obj):
    if state.at_robot == obj.location and state.holding == None:
        state.holding = obj
        state.at[obj] = state.at_robot
        return state
    return False

pyhop.register_operator(op_pickup, 'pickup')

# Define methods (HTN decomposition)
def method_get_object(state, obj):
    return [('go_to', obj.location), ('pickup', obj)]

pyhop.register_method('get_object', method_get_object, 'get')

# Call planner
state = State()
state.at_robot = 'table'
plan = pyhop.pyhop(state, [('get_object', 'box1')])
```

### 6.3 ROS Integration

**BehaviorTree.ROS Integration**:
```bash
# Install
sudo apt install ros-humble-behaviortree-cpp

# Create BT from XML
ros2 run behavior_tree example
```

**ROS Action Integration**:
```cpp
// Execute ROS action as BT node
class GripperAction BT : public BT::ActionNodeBase
{
    rclcpp_action::Client<GripperAction>::SharedPtr client_;
    
    void execute_callback() override {
        auto goal = GripperGoal();
        goal.command = "close";
        client_->async_send_goal(goal);
        // Wait for result...
        set_output("gripper_state", result->success);
    }
};
```

**SMACH with ROS Actions**:
```python
import smach_ros

class MonitorObject(smach_ros.SimpleActionState):
    def __init__(self):
        smach_ros.SimpleActionState.__init__(
            self, '/detect_object',
            DetectObjectAction,
            goal=DetectObjectGoal(target='box'),
            result_cb=self.result_cb)
    
    def result_cb(self, userdata, status, result):
        if result.found:
            userdata.object_pose = result.pose
```

---

## 7. Applications

### 7.1 Service Robotics

| Application | Framework | BT/HTN Use |
|-------------|-----------|-------------|
| **Home assistance** | Fetch/BT | Task sequencing |
| **Warehouse** | HTN + BT | Pick/place planning |
| **Office delivery** | BT | Navigation + interaction |
| **Kitchen robots** | HTN | Cooking tasks |

### 7.2 Industrial Robotics

| Application | Framework | Use |
|-------------|-----------|-----|
| **Assembly** | TAMP | Pick-place sequences |
| **Quality inspection** | BT | Decision trees |
| **Packaging** | HTN | Box selection, packing |
| **Machine tending** | BT + HTN | Load/unload |

### 7.3 Aerial Robotics

| Application | Framework | Use |
|-------------|-----------|-----|
| **Search & rescue** | BT | Decision making |
| **Autonomous landing** | State machine | Phase transitions |
| **Swarm coordination** | HTN | Task allocation |

### 7.4 Autonomous Vehicles

| Application | Framework | Use |
|-------------|-----------|-----|
| **Decision making** | BT | Lane change, turns |
| **Mission planning** | HTN | Route planning |
| **Behavior planning** | BT + ML | Prediction + action |

---

## 8. Key Papers & GitHub Repositories

### Behavior Trees

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **BT Origins** | Isla 2005 (GDC) | Halo 2 game AI |
| **BT Formalization** | Colledanchise 2015 | BT theory |
| **BT in Robotics** | Craft 2015 | Survey |

### Task Planning

| Paper | Citation | Key Contribution |
|-------|----------|------------------|
| **PDDL** | McDermott 1998 | Planning language |
| **HTN** | Erol 1994 | HTN complexity |
| **SHOP** | Nau 2003 | HTN planner |
| **TAMP** | Kaelbling 2010 | Task + motion |

### GitHub Repositories

| Repository | Description |
|------------|-------------|
| https://github.com/BehaviorTree/BehaviorTree.CPP | Industrial BT library |
| https://github.com/splintered-reality/py_trees | ROS Python BT |
| https://github.com/aibasel/downward | Fast Downward planner |
| https://github.com/KCL-Planning/ROSPlan | ROS + PDDL |
| https://github.com/potassco/pddl | PDDL parser |
| https://github.com/ros-planning/smach | SMACH state machines |
| https://github.com/behavior tree-labs/FlexBE | FlexBE executive |
| https://github.com/ros-planning/tamp | TAMP algorithms |

### Key Conferences & Journals

| Venue | Focus |
|-------|-------|
| **ICRA** | Robotics |
| **IROS** | Robotics |
| **RSS** | Robotics Science |
| **AAMAS** | Agents & Multi-agent |
| **AAAI** | AI Planning |
| **IJCAI** | AI general |
| **JAIR** | AI Research |

---

## Quick Reference Tables

### BT vs FSM vs HTN

| Feature | FSM | Behavior Tree | HTN |
|---------|-----|--------------|-----|
| **Modularity** | Low | High | High |
| **Reusability** | Low | Very High | High |
| **Failure Handling** | Manual | Built-in | Built-in |
| **Planning** | None | None | Yes |
| **Expressiveness** | Medium | Medium | High |
| **Execution** | Event-driven | Tick-driven | Goal-driven |
| **Complexity** | O(n) | O(n) | Exponential |

### BT Node Summary

| Node Type | Symbol | Behavior |
|-----------|--------|----------|
| **Sequence** | → | All succeed = succeed |
| **Selector** | ? | Any succeed = succeed |
| **Parallel** | ∥ | All execute |
| **Decorator** | D | Modifies child |
| **Action** | ▢ | Executes behavior |
| **Condition** | ?= | Checks predicate |

### Common BT Libraries

| Library | Language | ROS | Best For |
|---------|----------|-----|----------|
| **BehaviorTree.CPP** | C++ | 1/2 | Industrial, research |
| **py_trees** | Python | 1 | ROS1 projects |
| **bt_stubs** | C++ | 2 | ROS2 integration |

---

*Research compiled: 2025*
*Last updated: 2025*
*Related documents: planning.md, control_theory.md, ros_2.md*
