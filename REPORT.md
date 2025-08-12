# MoveIt Task Constructor (MTC) Evaluation for Pick & Place

## Abstract

Evaluated MoveIt Task Constructor (MTC) for a realistic pick-and-place pipeline in Gazebo Sim, using a UR10 arm with a Robotiq 2F-85 gripper. All tests were conducted with the existing `neo_mpo_moveit2` package and the `neo_mpo_700-2` package, using MPO-700 as the mobile base. Developed a working example where the robot arranges four Coke cans on a shelf, testing both vertical and horizontal pick-and-place operations. Vertical pick was more straightforward after tuning orientations and parameters, while horizontal pick worked but lacked repeatability. Created a new package to support this workflow, which can be integrated as two launch file nodes in the `neo_ur_moveit.launch.py` of the `neo_mpo_moveit2` package. Additionally, implemented an extended Gazebo detachable joint plugin to attach/detach any models in the Gazebo world to the gripper via ROS 2 services, planned as an open-source contribution to the Gazebo Sim repository. After thorough testing and documenting observed issues with MTC, I conclude that while MTC is a decent starting point, it is far from a viable production solution due to fundamental issues, reliance on open contributions, lack of funding, and an ever-growing backlog of problems. More robust alternatives should be explored, or a dedicated fork of MTC with API changes, reliable features, and improved error handling should be developed—though this would increase maintenance complexity.

## Introduction

**MTC** breaks down complex manipulation tasks into interdependent subtasks called `stages` chained in containers. The three major types of stages are:

1. **Generator**
2. **Propagator** 
3. **Connector**

Details about this have been well documented [here](https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/moveit_task_constructor.html).

Each stage shares data via an `InterfaceStage` object. Compared to monolithic state machines, MTC graphs are easier to visualize but can be deterministic only if random `seeds` are fixed. This means that the same plan is generated each time and the objects to pick cannot move from their current place.

## Research and State of the Art (SOTA)

### Traditional Approach

Within MoveIt, there are extensions like `MoveIt Deep Grasps`, which integrate algorithms such as `Dex-Net` and `GPD – Grasp Pose Detection`. Both approaches rely on neural networks, requiring powerful GPU hardware and adding computational complexity. ([tutorial link](https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/moveit_task_constructor.html)) 

`cuTAMP` ([GITHUB](https://cutamp.github.io/)) ([arXiv](https://arxiv.org/pdf/2411.11833)) is an interesting and impressive approach that doesn't rely on modern learning-based algorithms, but rather leverages `GPU` infrastructure for parallel processing. They propose a two-tiered (bilevel) planning which includes:
- High-level task planner - `skeletons` (similar to MTC stages)  
- Low-Level Optimizer
  
&emsp; `cuTAMP` searches over multiple skeletons in parallel, then refines thousands of continuous parameter sets simultaneously using GPU-powered optimization. So, it still uses a sampling-based approach, but combines it with `differentiable optimization methods`. This makes it well suited for long-horizon and tightly constrained planning tasks.

### Industrial and Commercial Solutions

Beyond MoveIt and traditional approaches, the research also explored existing industrial and academic approaches to manipulation:
- **Jacobi** – Uses advanced `optimization` combined with `deep learning` to achieve sub-millisecond motion planning with high-level task abstraction. They also have a deep learning based solution for multi-SKU palletizing
- **Sereact** – Provides a Zero-Shot Autonomy solution using `Vision transformers` with 3D and color modalities for precise grasping
- **PickNik MoveIt Pro** – Commercial MoveIt with `behavior-trees`, `hybrid planning`, and 200+ pre-built behaviors. They also support `reactive execution`(that the current MTC lacks) and `digital twin` integration.
- **NVIDIA Isaac** – Provide a ROS2-based workflow with `cuMotion` that runs multiple trajectory optimizations in parallel via `cuRobo`. They also utilize a zero-shot 6D pose estimator trained on millions of synthetic images so it can estimate novel object poses `without re-training`.([Docs](https://nvidia-isaac-ros.github.io/reference_workflows/isaac_manipulator/reference_architecture.html))

### Academic Research

#### Transformer-Based Approaches

- **Robot Agent** ([IEEE paper](https://ieeexplore.ieee.org/document/10611293)) proposes `MT-ACT` – multi-task action-chunking transformers. This is still classic `imitation learning` (behavior cloning) that uses `language-conditioned Transformer` that predicts short action chunks instead of tiny per-step commands. Their most valuable proposal is however `semantic augmentation` of data which smartly introduces variations in the object and environment separately and gives the robot more training data with a small dataset.

- **R3M**  — ([arXiv](https://arxiv.org/abs/2203.12601)) proposes a `universal visual representation for robot manipulation` It learns a `visual encoder` from huge amounts of human egocentric video (Ego4D) which can serve as a reliable `perception backbone` for any manipulator arm.

- **Manipulate-by-Seeing** — ([arXiv](https://arxiv.org/abs/2303.08135)) uses the above `R3M` as the starting backbone and turns it into a `goal-directed controller` without retraining a full end-to-end policy. They introduce the concept of `latent space` to predict future states of the scene. The aim is to minimize the measured "distance" between the predicted latent and the goal latent.

#### Vision-Language-Action Models

However, a lot of the recent works are moving completely towards using LLMs for both planning and execution. The most impressive instance of that to date, and the most cited, is `Google RT-2 Gemini Robots`. They combine robotics control with large `vision-language-action (VLA)` models. RT-2(Robotics Transformer 2)([Paper](https://robotics-transformer2.github.io/assets/rt2.pdf)) processes natural language instructions and visual context to perform manipulation tasks without extensive retraining: ([Blog](https://deepmind.google/discover/blog/rt-2-new-model-translates-vision-and-language-into-action/))

### Industry Evolution

Moreover, there are companies like **Generalist AI** ([Website](https://generalistai.com/)) that use deep neural networks to generalize manipulation of arms for everyday tasks with high dexterity. They also emphasize the need for `high-frequency control` for real-time behaviors and decision making.

The latest advances like these show a clear trajectory toward integrating `high-level semantic understanding with low-level control done by traditional algorithms` or completely learned trajectories. But for deterministic pick and place tasks, the traditional algorithms sometimes combined hybridly with a learning algorithm is still preferred.

## Implementation

I have built a pick-and-place pipeline using MTC for cylindrical or box-shaped objects, supporting both vertical and horizontal grasps. These orientations can be configured for each target object via a parameters file. The pipeline demonstrates picking these objects and placing them on a shelf sequentially.

### Gazebo Plugin Development

I initially started with the GZ detachable joint plugins and tested it on simple cubes in `gz sim`. I extended the existing dynamic detachable joint plugin in Gazebo Sim, which was previously limited. I added the ability to define an end-effector link and attach any model in the world to it based on a proximity value, and detach it using a simple ROS 2 service at runtime without modifying the SDF. The issue is discussed here: https://github.com/gazebosim/gz-sim/issues/2362

![Initial testing with simple cubes in Gazebo Sim](placeholder_image_1.png)
*Initial testing of detachable joint plugin with simple cubes*

### Initial MoveIt Implementation

Then I moved on to implementing the MoveIt pick and place node all into a single file initially with a simple setup of placing two cylindrical cans into a bin. The vertical pick and place was tested and worked successfully but the offsets were not tuned and orientation still not intuitive. So I had to clean up and move on to a different scenario which gave freedom to test both horizontal and vertical pick and place.
![neo_waypoint_follower](https://github.com/user-attachments/assets/02c27bda-f1bc-4ca3-ad10-00a70c7917a8)

![Early pick and place testing with two cylindrical cans](placeholder_image_2.png)
*Early implementation testing vertical pick and place with two cans*

### Code Refactoring and Modularization

Later, I refactored the code and organized into reusable modules that can be fitted together when needed, allowing for future improvements and for testing options other than MoveIt Task Constructor. The pick and place sequences are decoupled, and a task builder combines them. This design allows for sequential picking of multiple targets.

![Refactored modular architecture diagram](placeholder_image_3.png)
*Modular architecture showing decoupled pick and place sequences*

### Final Test Setup

The final setup included placing 4 cans on a shelf directly in front of the robot. I have also added a fallback to retry the entire task for a single object based on the number specified through a params file.

![Final setup with 4 cans arranged on shelf](placeholder_image_4.png)
*Final test scenario with 4 cans being placed on shelf sequentially*

### Tested Configuration

1. **Ubuntu 24.04**
2. **ROS 2 Rolling/Jazzy** (also tested with Jazzy, except the Gazebo plugin which is in Rolling)
3. **MTC** (ROS 2 branch)
4. **Gazebo Sim 9 Ionic**
5. **Other packages used**:
   - [`neo_mpo_700-2`](https://github.com/neobotix/neo_mpo_700-2)
   - [`neo_mpo_moveit2`](https://github.com/neobotix/neo_mpo_moveit2) 
   - [`neo_gz_worlds`](https://github.com/neobotix/neo_gz_worlds)




## Issues Faced and Solutions in Chronological Order

![Gripper orientation and frame convention demonstration](placeholder_gif_1.gif)
*Image: Demonstrating the starting orientation and frame convention of the gripper used to determine correct offset values*

### 1. Gazebo Plugin Development

#### Dynamic Detachable Joint Issues
**Problem**: Needed to create detachable joint instances without modifying the world SDF per target object.

**Solution**: 
- Understood Gazebo's ECS (Entity/Component/System), where a joint is represented by an Entity that becomes valid when the correct component set is attached
- Implemented a ROS2 service based approach for attach/detach instead of per-link plugin parameters that had to be added to the SDF
- Initial control method: Tested via Gazebo Transport (`gz::transport` + Protobuf messages). Later switched to ROS 2 services
- The Gazebo topic was bridged to ROS 2, requiring a custom Protobuf message and conversion in the Gazebo bridge config

**URDF Implementation**:
```xml
<gazebo>
  <plugin filename="gz-sim-dynamic-detachable-joint-system"
          name="gz::sim::systems::DynamicDetachableJoint">
    <parent_link>robotiq_85_left_finger_tip_link</parent_link>
    <service_name>/payload/attach_detach</service_name>
    <output_topic>/child_state</output_topic>
    <attach_distance>0.25</attach_distance>
  </plugin>
</gazebo>
```

**Testing**: Implemented attach/detach and initially tested using cubes in the Gazebo world via `/payload/attach` and `/payload/detach` service calls.

![Gazebo plugin testing with cubes](placeholder_gif_2.gif)
*GIF: Testing the extended detachable joint plugin with cubes in Gazebo*

#### Relay Node Implementation
After the initial tests, the plugin was integrated to work with the MTC Pick and Place task using a relay node. This relay node was designed for the new and updated `ParallelGripperCommand` (since the older `GripperActionController` path was deprecated but poorly documented in ROS2 Rolling as of August 2, 2025: https://github.com/moveit/moveit2/issues/3017).

Using this gave the ability to control the gripper through ROS 2 actions, since MoveIt Task Constructor does not natively support calling ROS2 actions. All this was achieved without changing any of the internal API and hence removing the need to maintain these packages separately. Since Neobotix robots support various grippers from different vendors, mostly controlled via actions, this approach allows for more flexibility, customizability and easier maintenance. The current version can work with any other gripper that supports ROS 2 actions.

### 2. Build and Dependency Issues with MoveIt 2

**Problem**: MTC depends on multiple MoveIt core components; building it in the same workspace or using the incorrect branch can break builds or cause system to crash.

**Implementation**:
- Created a dedicated workspace (`~/moveit_ws`) for MoveIt + MTC to isolate from my main project workspace
- Cloned:
```bash
git clone -b ros2 https://github.com/ros-planning/moveit_task_constructor.git
```
- For MoveIt, followed the official tutorial: [MoveIt 2 Source Build - Linux](https://moveit.picknik.ai/main/doc/tutorials/getting_started/getting_started.html)
- Checked out compatible branches for Gazebo dependencies: `sdformat15`, `gz-common6`, `gz-sim9`, `gz-msgs11`
- Installed `py_binding_tools` to fix missing dependency errors:
```bash
git clone -b ros2 https://github.com/moveit/py_binding_tools.git
```
- Built with:
```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 1
```
- Sourced `install/setup.bash` into my main Rolling workspace for integration

### 3. Controller Mapping Failures

**Issue**: Planning succeeded but execution failed due to mismatched controller/action namespaces.

**Cause**: `ros2_controllers` deprecated `position_controllers/GripperActionController` and its `control_msgs/GripperCommand` action.

**Implementation**:
- Replaced `GripperCommand` action stages in MTC with `ParallelGripperCommand`
- Built a relay node to translate MoveIt's gripper goal messages to the actual gripper controller's namespace and format
- Integrated relay node into the launch file so it starts automatically with `move_group`
- Reference: MoveIt controller configuration tutorial and [MoveIt2 issue #3017](https://github.com/moveit/moveit2/issues/3017)

### 4. Gripper Collision Errors

**Issue**: "Waypoint is in collision" when closing the gripper.

**Cause**: SRDF gripper open/close joint values didn't match the URDF's physical limits.

**Implementation**:
- Noted actual Robotiq 2F-85 opening from website specs and mapped to joint radians (0.0 = 85mm open, 0.7929 rad = fully closed)
- Added helper function in code to convert target object width → required joint closure:
```cpp
double closure_rad = max_joint_limit * ((max_opening - object_width) / max_opening);
```
- Updated `MoveTo` stages for closing/opening hand to use computed joint goals instead of fixed values

### 5. Cartesian Path Failures

**Issue**: `min_fraction` not met in Cartesian approach. This is mainly due to the wrong direction passed to this stage due to the randomness in gripper orientations while picking or placing the object.

**Implementation**:
- Reduced `min_distance` in Cartesian planners for approach/retreat stages
- Ensured direction vectors are defined either in the link's local frame or world frame where needed after trial and error
- Added grasp clearance slightly to avoid unintended collisions

### 6. Orientation and IK Issues

**Issue**: Incorrect tool offsets and axis mapping caused IK to fail, which in turn broke downstream stages. This was the most painful part to debug as the stages keep failing but you cannot figure out the failing stage due to how MoveIt Task Constructor executes the plan and the limited feedback it provides.

![IK failure debugging in RViz](placeholder_image_5.png)
*Figure 5: Debugging IK failures - stages failing with limited feedback from MTC*

**Learning**:
- In RViz, +Z axis for the gripper link always points along the finger closing direction
- The gripper's approach offset requires a rotation about local Y. This is still non-intuitive for the vertical grasp since a 180 degree offset would not be needed since the gripper was already facing the object during vertical orientation. But after trial and error this offset only seemed to work

**Implementation**:
The final orientation offset did not obey the theoretical rule above and failed in practice, causing stage failures. I switched to a trial-and-error approach to determine working offsets:
- **Vertical grasp**: 180° rotation around Y-axis - looks unnecessary but without it, the entire planning failed
- **Horizontal grasp**: −90° rotation around Y-axis
- Translation offsets were more intuitive and worked as expected
- Created parameterized offset functions for both vertical and horizontal grasps
- Used `ComputeIK` with these offsets to generate grasp/place poses
- Validated by moving the robot to generated grasp pose in RViz before running the full MTC pipeline

### 7. Execution Failures After Planning

**Issue**: Planning succeeded but execution failed silently.

**Cause**: Missing `ExecuteTaskSolutionCapability` in `move_group` node.

**Implementation**:
- Added to `move_group` node params:
```
    move_group_capabilities = {"capabilities": "move_group/ExecuteTaskSolutionCapability"}
```
- Verified execution path by manually triggering a task solution in RViz
- **Lesson learned**: Always confirm controller/action namespaces match exactly; avoid leading `/` in controller names unless explicitly required. Poor Documentation

**Additional note**: MTC issue #126 highlights the importance of `stage->setMonitoredStage(some_stage_ptr)`, which tells MTC: "Only generate solutions for this stage if the monitored stage has successful solutions."

## MTC Pick-Place Stages Order

```
MTC Pick-Place Task Pipeline
├── current
├── open hand
├── move to pick
├── PICK CONTAINER
│   ├── approach object
│   ├── grasp orientation fallback
│   │   ├── generate vertical grasp
│   │   └── generate horizontal grasp
│   ├── allow collision (hand,object)
│   ├── close hand
│   ├── allow collision (object,table)
│   ├── attach object
│   ├── lift object
│   └── forbid collision (object,scene)
├── move to place
├── PLACE CONTAINER
│   ├── allow collision (object,scene)
│   ├── lower object
│   ├── place orientation fallback
│   │   ├── generate vertical place pose
│   │   └── generate horizontal place pose
│   ├── open hand
│   ├── forbid collision (hand,object)
│   ├── detach object
│   ├── forbid collision (object,scene)
│   └── retreat
└── return home

