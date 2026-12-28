# unitree_moveit2

A complete **ROS 2 MoveIt 2** kinematics and motion planning repository for the **Unitree G1 (29-DOF)** humanoid robot, developed for the **X-Challenge** robotics competition.

It includes the robot's SRDF/MoveIt configurations (with dedicated move groups), a high-level C++ interface for arm control, collision scene management, and obstacle removal utilities.

[![Demo Video](https://img.youtube.com/vi/ErM8fduGZB0/0.jpg)](https://www.youtube.com/watch?v=ErM8fduGZB0)

## Repository Structure

```text
unitree_moveit2/
├── g1_moveit/              # MoveIt 2 configuration package for Unitree G1
│   ├── config/             # SRDFs, URDF/Xacro, kinematics, controllers, OMPL/Pilz configs, RViz
│   └── launch/             # move_group launch files (simulation & real robot)
├── unitree_arms/           # C++ control library and MoveIt interface
│   ├── include/unitree_moveit2/
│   │   ├── unitree_moveit_interface.hpp
│   │   ├── arm_controller.hpp
│   │   └── collision_manager.hpp
│   ├── launch/             # environment_tf.launch.py
│   └── src/                # Implementations + logic_node_test.cpp
└── obstacle_remover_node/  # Node for clearing/removing obstacles from the planning scene
    ├── config/
    ├── include/
    ├── launch/
    └── src/
```

## Packages Overview

### 1. `g1_moveit`
MoveIt 2 configuration package defining the kinematics and key move groups for the Unitree G1 robot.
* **SRDF Configurations:** Contains `g1_29dof.srdf` as well as task-specific variants (`g1_29dof_task_1.srdf`, `g1_29dof_task_2.srdf`).
* **Planning & Sensors:** Includes `kinematics.yaml`, `joint_limits.yaml`, `moveit_controllers.yaml`, `ompl_planning.yaml`, `pilz_cartesian_limits.yaml`, and 3D sensor configs (`sensors_3d.yaml`, `sensors_3d_task_2.yaml`).
* **Launch Files:** `move_group.launch.py` and `move_group_real.launch.py`.

### 2. `unitree_arms`
Core C++ package wrapping MoveIt 2 functionality into clean abstractions for robotic manipulation.
* **`UnitreeMoveItInterface` (`unitree_moveit_interface`):** High-level interface class designed to allow the robot's logic node to communicate with and command the arms using simple functions.
* **`ArmController` (`arm_controller`):** Low-level MoveIt and `move_group` functions handling motion planning and execution.
* **`CollisionManager` (`collision_manager`):** Manages the MoveIt planning scene and collision objects—specifically adding the table and cubes used in **Task 1** of the **X-Challenge** competition.
* **`logic_node_test.cpp`:** Test node demonstrating usage of the interface.

### 3. `obstacle_remover_node`
Auxiliary ROS 2 node for managing and removing obstacles from the planning scene, configured via `obstacle_remover.yaml` and launched with `obstacle_remover.launch.py`.

## Requirements

* **ROS 2** (with `colcon`)
* **MoveIt 2**

## Build

1. Clone this repository into your ROS 2 workspace `src` directory:
   ```bash
   cd ~/ros2_ws/src
   git clone <repository-url>
   ```

2. Build the packages:
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select g1_moveit unitree_arms obstacle_remover_node
   source install/setup.bash
   ```

## Usage

Launch the MoveIt `move_group` node (use `move_group_real.launch.py` when running on the physical robot):
```bash
ros2 launch g1_moveit move_group.launch.py
```

Launch environment TF or obstacle remover if needed:
```bash
ros2 launch unitree_arms environment_tf.launch.py
ros2 launch obstacle_remover_node obstacle_remover.launch.py
```
