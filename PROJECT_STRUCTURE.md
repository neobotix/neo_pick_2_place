## Package Structure

```
neo_moveit_task_constructor/
├── CMakeLists.txt
├── package.xml
├── configs/
│   ├── gripper_bridge.yaml
│   ├── mtc_params.yaml
│   ├── planning_scene.yaml
│   └── targets.yaml
├── include/
│   └── neo_moveit_task_constructor/
│       ├── config_types.hpp
│       ├── mtc_pick_place_node.hpp
│       └── task_factories.hpp
└── src/
    ├── config_types.cpp
    ├── gripper_bridge_node.cpp
    ├── main.cpp
    ├── mtc_pick_place_node.cpp
    └── task_factories.cpp
```

## File Functionality Tables

### Main Source Files

| File | Functionality |
|------|---------------|
| `main.cpp` | Entry point for the MTC pick and place application |
| `mtc_pick_place_node.cpp` | Main ROS2 node managing task execution and planning scene setup |
| `task_factories.cpp` | Factory classes for creating MTC stages (planners, pick/place containers) |
| `config_types.cpp` | Configuration data structures and YAML loading utilities |
| `gripper_bridge_node.cpp` | Bridge node for gripper control and object/task configuration management |

### Configuration Files

| File | Purpose |
|------|---------|
| `gripper_bridge.yaml` | Gripper control parameters and bridge settings |
| `mtc_params.yaml` | MTC robot parameters (arm groups, frames, velocities) |
| `planning_scene.yaml` | Static collision objects and scene definition |
| `targets.yaml` | Task objects, their properties, and pick/place target definitions |
