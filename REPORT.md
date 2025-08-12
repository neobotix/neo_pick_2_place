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

`cuTAMP` (https://cutamp.github.io/) (https://arxiv.org/pdf/2411.11833) is an interesting and impressive approach that doesn't rely on modern learning-based algorithms, but rather leverages `GPU` infrastructure for parallel processing. They propose a two-tiered (bilevel) planning which includes:
- High-level task planner - `skeletons` (similar to MTC stages)  
- Low-Level Optimizer
  
&emsp; `cuTAMP` searches over multiple skeletons in parallel, then refines thousands of continuous parameter sets simultaneously using GPU-powered optimization. So, it still uses a sampling-based approach, but combines it with `differentiable optimization methods`. This makes it well suited for long-horizon and tightly constrained planning tasks.

### Industrial and Commercial Solutions

Beyond MoveIt and traditional approaches, the research also explored existing industrial and academic approaches to manipulation:
- **Jacobi** – Uses advanced `optimization` combined with `deep learning` to achieve sub-millisecond motion planning with high-level task abstraction. They also have a deep learning based solution for multi-SKU palletizing
- **Sereact** – Provides a Zero-Shot Autonomy solution using `Vision transformers` with 3D and color modalities for precise grasping
- **PickNik MoveIt Pro** – Commercial MoveIt with `behavior-trees`, `hybrid planning`, and 200+ pre-built behaviors. They also support `reactive execution`(that the current MTC lacks) and `digital twin` integration.
- **NVIDIA Isaac** – Provide a ROS2-based workflow with `cuMotion` that runs multiple trajectory optimizations in parallel via `cuRobo`. They also utilize a zero-shot 6D pose estimator trained on millions of synthetic images so it can estimate novel object poses `without re-training`.(https://nvidia-isaac-ros.github.io/reference_workflows/isaac_manipulator/reference_architecture.html)

### Academic Research

#### Transformer-Based Approaches

**Robot Agent** ([IEEE paper](https://ieeexplore.ieee.org/document/10611293)) proposes `MT-ACT` – multi-task action-chunking transformers. This is still classic `imitation learning` (behavior cloning) that uses `language-conditioned Transformer` that predicts short action chunks instead of tiny per-step commands. Their most valuable proposal is however `semantic augmentation` of data which smartly introduces variations in the object and environment separately and gives the robot more training data with a small dataset.

**R3M**  — ([arXiv](https://arxiv.org/abs/2203.12601)) proposes a `universal visual representation for robot manipulation` It learns a `visual encoder` from huge amounts of human egocentric video (Ego4D) which can serve as a reliable `perception backbone` for any manipulator arm.

**Manipulate-by-Seeing** — ([arXiv](https://arxiv.org/abs/2303.08135)) uses the above `R3M` as the starting backbone and turns it into a `goal-directed controller` without retraining a full end-to-end policy. They introduce the concept of `latent space` to predict future states of the scene. The aim is to minimize the measured "distance" between the predicted latent and the goal latent.

#### Vision-Language-Action Models

However, a lot of the recent works are moving completely towards using LLMs for both planning and execution. The most impressive instance of that to date, and the most cited, is `Google RT-2 Gemini Robots`. They combine robotics control with large `vision-language-action (VLA)` models. RT-2(Robotics Transformer 2)(https://robotics-transformer2.github.io/assets/rt2.pdf) processes natural language instructions and visual context to perform manipulation tasks without extensive retraining: https://deepmind.google/discover/blog/rt-2-new-model-translates-vision-and-language-into-action/

### Industry Evolution

Moreover, there are companies like **Generalist AI** (https://generalistai.com/) that use deep neural networks to generalize manipulation of arms for everyday tasks with high dexterity. They also emphasize the need for `high-frequency control` for real-time behaviors and decision making.

The latest advances like these show a clear trajectory toward integrating `high-level semantic understanding with low-level control done by traditional algorithms` or completely learned trajectories. But for deterministic pick and place tasks, the traditional algorithms sometimes combined hybridly with a learning algorithm is still preferred.
