# MoveIt Task Constructor (MTC) Evaluation for Pick & Place
<p align="center">
  <img src="https://github.com/user-attachments/assets/9365a546-2f56-46b7-a75e-6b4a7664f83e" 
       alt="Final Pick and Place" width="80%">
  <br>
  <em>Final Pick and Place</em>
</p>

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

`cuTAMP` ([Website](https://cutamp.github.io/)) ([arXiv](https://arxiv.org/pdf/2411.11833)) is an interesting and impressive approach that doesn't rely on modern learning-based algorithms, but rather leverages `GPU` infrastructure for parallel processing. They propose a two-tiered (bilevel) planning which includes:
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

<table>
<tr>
<td><img src="https://github.com/user-attachments/assets/6c324716-7cf4-411a-8c8d-54b05b964240" alt="GZ Plugin" width="100%"></td>
<td><img src="https://github.com/user-attachments/assets/5b810ba0-9ba4-4e0f-b5ac-2a8e07b7417e" alt="GZ Plugin" width="100%"></td>
</tr>
<tr>
<td colspan="2" align="center"><em>Initial testing of detachable joint plugin with simple cubes</em></td>
</tr>
</table>


### Initial MoveIt Implementation

Then I moved on to implementing the MoveIt pick and place node all into a single file initially with a simple setup of placing two cylindrical cans into a bin. The vertical pick and place was tested and worked successfully but the offsets were not tuned and orientation still not intuitive. So I had to clean up and move on to a different scenario which gave freedom to test both horizontal and vertical pick and place.

<p align="center">
  <img src="https://github.com/user-attachments/assets/d6aa805e-a0fa-4dc1-b508-545ab4cd82d4" 
       alt="Early pick and place testing with two cylindrical cans" width="60%">
  <br>
  <em>Early pick and place testing with two cylindrical cans</em>
</p>


### Code Refactoring and Modularization

Later, I refactored the code and organized into reusable modules that can be fitted together when needed, allowing for future improvements and for testing options other than MoveIt Task Constructor. The pick and place sequences are decoupled, and a task builder combines them. This design allows for better sequential picking of multiple targets.


<p align="center">
  <img src="https://github.com/user-attachments/assets/3c4ede01-6cb3-4faf-9313-fef9ef39118e" 
       alt="Pick and Place on shelf" width="60%">
  <br>
  <em>Pick and Place on shelf</em>
</p>

### Final Test Setup

The final setup included placing 4 cans on a shelf directly in front of the robot. I have also added a fallback to retry the entire task for a single object based on the number specified through a params file.

<p align="center">
  <img src="https://github.com/user-attachments/assets/926921b2-081e-4639-95cd-04de7ab0d925" 
       alt="Pick and Place on shelf" width="60%">
  <br>
  <em>Pick and Place on updated shelf</em>
</p>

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
<p align="center">
  <img src="https://github.com/user-attachments/assets/14be2bf0-21f5-4277-9ed3-e11498972964" 
       alt="Waypoint in Collision" width="60%">
  <br>
  <em>Waypoint in Collision</em>
</p>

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

### 6. Orientation, IK and Offset Issues
<table>
<tr>
<td><img src="https://github.com/user-attachments/assets/d183c11b-0577-44fd-b252-f055b9a1c111" alt="Offset Issue" width="75%"></td>
<td><img src="https://github.com/user-attachments/assets/f89e2cbf-5a95-420f-8d7c-29598b03f79b" alt="Orientation Issue" width="100%"></td>
</tr>
<tr>
<td colspan="2" align="center"><em>Orientation and Offset Issues</em></td>
</tr>
</table>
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

**Additional note**: MTC issue ([#126](https://github.com/moveit/moveit_task_constructor/issues/126#issuecomment-582384210)) highlights the importance of `stage->setMonitoredStage(some_stage_ptr)`, which tells MTC: "Only generate solutions for this stage if the monitored stage has successful solutions."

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
```

## Tests
- Apart from all the above-mentioned tests, I specifically ran close to 50 runs of the task on the final setup. Sadly, there wasn't any common pattern except for the fact that the vertical orientation pick was successful on most attempts, but the horizontal one mostly failed. I attributed this to the difficulty in the place positions, and hence increased the place solutions but that changed nothing. Increasing the horizontal z offset in the params file did give a few successes but that too was random and I couldn't replicate it again. I have added some of the runs below.

<p align="center">
  <img src="https://github.com/user-attachments/assets/95609e0c-c72f-4766-aaa4-f2fe76a6ecb7" 
       alt="All 4 tasks" width="60%">
  <br>
  <em>All 4 tasks succeed. But, the first task takes extremely long to plan and there seems to be an unnecessary rotation the base of the robot does for the third target. This also leads to a thought whether the sequential tasks depend on the previous task, since after the first task, the rest plan quickly</em>
</p>

<p align="center">
  <img src="https://github.com/user-attachments/assets/59c845db-db3b-41c4-af0b-ec0405b1dd11" 
       alt="1,2,4" width="60%">
  <br>
  <em>Here the third task fails. We can also note how the GZ Dynamic Detachable Joint Plugin fails, since it doesn't keep track of the failed tasks.</em>
</p>

<p align="center">
  <img src="https://github.com/user-attachments/assets/895ef847-5364-46fd-a86e-838b00b299d6" 
       alt="1,2,3" width="60%">
  <br>
  <em>Note how quickly tasks 1 2 and 3 plan and execute. But task 4, which was succesfull in the previous example fails here. This is the kind of extreme non-deterministic behaviour noticed</em>
</p>

<p align="center">
  <img src="https://github.com/user-attachments/assets/7ec990a5-ed8d-4431-be70-2d932d9b5d10" 
       alt="1,2" width="60%">
  <br>
  <em>Here only task 1 and 2 execute. The robot then freezes for more than a minute and the remaining 2 tasks also fail subsequently</em>
</p>


## Learnings

- **Stage order matters**: Generators → Propagators → Connectors. I still am not completely certain about the exact order especially when it comes to collision stages. A lot of the stages had to be tested in trial and error to figure out their behaviors and due to the nature of MTC it was extremely hard to find the right order for the expected behavior.

- **Treat grasp as a transform**: Don't aim the wrist frame at the object center. The offset value will vary for each object and the axis of variation is extremely important as it will be extremely difficult to debug and find out the correct one.

- **Explicit collision windows**: `allowCollisions(hand, object)` only around close & attach; forbid before/after.

- **Simplify the startup pose** of the robot else there will be issues with returning home stage.

- **Introspection should always be on** and publish failed solutions so you can see why a stage died. Even then due to the poor logging in MTC, some failed stages are not shown. This is usually caused by some orientation mistakes. Hard to debug.

- **Controller mapping is execution-time**: Stages don't care about the gripper or other joint controllers. `TrajectoryExecutionManager` is what calls the controllers for execution. The dummy gripper controller has to be explicitly mentioned in the params since `ros2_control` doesn't create an action server for it like it does for other controllers since this is not the same name as that in the controllers yaml for `ros2_control`. This instead acts like an adapter that can be used with any gripper and the gripper bridge node and its parameter file handles that.

### Common Issues Encountered

**Collision detection problems**:
```
Robot collides: attach object (0/11): simple_table colliding with small_cube
Problem: Non-deterministic planning, collision detection race conditions
```
Collision issues like these show mistakes in offsets and stage order.

**Unnecessary motions**: Robot doing unnecessary 360-degree rotations at base joints or wrist joints during some executions and taking long motions even with min cost path condition:
```cpp
task.setCostTerm(std::make_unique<moveit::task_constructor::cost::PathLength>());
```

**Asymmetric behavior**: There was a weird behavior from the robot where it was unable to pick up a can that was placed to its left which it successfully planned the task for a can at the same distance and level to its right. The reason for that is still unknown but I suspect for UR arms, going to y>0 vs y<0 often requires a different wrist roll / elbow configuration to reach the same TCP pose.

## Limitations

**Planning vs Execution Gap**: Stages do planning only. Execution happens later via MoveIt's capabilities. This makes it difficult to handle and detect changes in the environment in real time or get real time feedback. This could maybe be implemented in the future using fallbacks and/or could be handled by a behavior tree. But even then it is limited.

**Non-determinism**: Same input, different output every time. From all my tests, one key observation was that a pick and place that works flawlessly once doesn't work the same way again

**Execution monitoring gap**: Default `ExecuteTaskSolution` route doesn't give me robust collision monitoring with auto-replan during execution.

**Backlog & resourcing**: Community-driven pace means bug backlog grows.

**No Collision Detection During Execution**: MTC execution bypasses collision monitoring that `allowReplanning` relies on. Hence, we can't detect humans entering workspace or dynamic obstacles  

**Constraints**: I tried implementing constraints like keeping the target's orientation straight when moving. But there was no documentation regarding this, and the exact implementations given in a demo example when followed gave me a new set of errors. On further introspection there seem to be some porting issues for constraints on ROS2 ([#619](https://github.com/moveit/moveit_task_constructor/issues/619), [#2143](https://github.com/moveit/moveit2/issues/2143)).

**Poor Error Handling and Documentation** Each bug leads to rabbit hole ending in dead end. It was extremely time consuming and difficult to debug the real issues causing a particular behavior.

**Limited to simulation testing**: My approach is limited just to testing in simulations. The planning times could be possibly better on a real robot with a dedicated CPU.

**Joint limit errors**: 
```
"Command of at least one joint is out of limits (throttled log). %s with desired"
```
I got this error when running `gz sim` and the MoveIt MTC. I tried changing all possible values in controller yaml and modify the limits and allowing stalling still throws up, it doesn't affect the planning though.

**Dynamic Detachable Joint Plugin**: When an object fails to get picked in MTC, this plugin also fails in Gazebo since we are incrementing the targets sequentially only. A feature to pass the specific target name/ID directly to the plugin can be added to maintain synchronization between MTC task execution and Gazebo attachment operations.

## Future Work

### Immediate Improvements

1. **Refactor this demo** to a [cuTAMP](https://arxiv.org/pdf/2411.11833) ([website](https://cutamp.github.io/)) similar approach
2. **Integrate Perception Pipeline** to dynamically pick targets during runtime based on what the robot sees.
3. **MoveIt Servo** could be tested for tracking a target frame and to handle real time changes
4. **BT.CPP or SMACC2** could be used for scheduling and making the higher level decisions
5. **Test it intensively** with different gripper types and on the real robot

### Key Requirements for Robust System

- **Determinism**: Use optimization-based planners (TrajOpt) instead of sampling
- **Real-time Reactivity**: MoveIt Servo for continuous collision scaling  
- **Re-planning Triggers**: Stop and re-plan when collision scaling drops below threshold
- **Vision Integration**: RGB-D tracking at high frequency for dynamic environments
- **More testing** with boxes, different shapes, different environments, different arms and gripper types

## Conclusion

**MTC is a decent research and learning tool. It's not suited, as of now, for a reliable and robust execution in real time, nor is it a plug and play package.**

