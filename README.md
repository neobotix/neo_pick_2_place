# neo_pick_2_place

This package provides a MoveIt Task Constructor (MTC) based pick-and-place pipeline for the MPO-700 mobile robot with a UR10 arm and Robotiq 2F-85 gripper in GZ Sim. It includes configuration files, launch files, and a custom Gazebo plugin for dynamic detachable joints, enabling the robot to pick up and place objects (such as Coke cans) on a shelf in simulation. The package was designed for research and evaluation of MTC-based manipulation workflows using Neobotix mobile manipulators.

For a detailed evaluation, implementation notes, and limitations, see [REPORT.md](./REPORT.md).

## Usage

First, launch the simulation with the robot and world:

```
ros2 launch neo_mpo_700-2 bringup_sim.launch.py arm_type:=ur10 gripper_type:=2f_85 world:=depot
```

Then, in a new terminal, launch the MoveIt configuration with MTC enabled:

```
ros2 launch neo_ur_moveit_config neo_ur_moveit.launch.py robot_type:=mpo_700 arm_type:=ur10 prefix:=ur10 gripper_type:=2f_85 use_gz:=True use_sim_time:=True enable_mtc:=True
```
See [PROJECT_STRUCTURE.md](./PROJECT_STRUCTURE.md) for an overview of the package layout.
