# closed_loop_kinematics (`clk`)

A MoveIt 2 `kinematics::KinematicsBase` plugin for closed-loop (parallel) robots defined with ARDF `<constraint>` elements, backed by [`robot_model`](https://github.com/HIT-Robotics/robot_model).

## Overview

Standard MoveIt kinematics plugins (such as `KDLKinematicsPlugin`) assume an open serial kinematic chain and cannot evaluate loop-closure constraints or passive joint limits. `clk/ClosedLoopKinematicsPlugin` bridges MoveIt 2 and `robot_model` by:

1. Reading the raw `robot_description` XML parameter directly so `<constraint>` tags are preserved.
2. Solving **Forward Kinematics (`getPositionFK`)** after projecting the full mechanism onto the closed-loop manifold via `robot_model::levenbergMarquardt`.
3. Solving **Inverse Kinematics (`getPositionIK` / `searchPositionIK`)** via a fast two-stage pipeline:
   - **Stage 1:** Serial-chain pose IK using `robot_model::inverseKinematics` (which also returns the chain's `ee_mask`).
   - **Stage 2:** A single `robot_model::levenbergMarquardt(..., ee_mask, ...)` call to close all `<constraint>` loops and compute the actuated/passive joint angles, followed by `isStateValid` limit checking.

## Build

Inside your ROS 2 Jazzy workspace/container:

```bash
colcon build --packages-select closed_loop_kinematics
source install/setup.bash
```

## Configuration

1. Add `<exec_depend>closed_loop_kinematics</exec_depend>` to your MoveIt config package's `package.xml`.
2. Set `clk/ClosedLoopKinematicsPlugin` in your MoveIt `config/kinematics.yaml`:

```yaml
ee:
  kinematics_solver: clk/ClosedLoopKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.05
```

### Optional Parameters

These parameters can be set on the node (e.g. `move_group` / `rviz2`) to tune solver behavior:

| Parameter | Default | Description |
|---|---|---|
| `ik_tolerance` | `1e-5` | Task-space `SE(3)` pose error norm tolerance for `inverseKinematics`. |
| `ik_damping` | `1e-6` | Initial damping passed to `robot_model::inverseKinematics`. |
| `max_ik_iterations` | `100` | Maximum iterations for `robot_model::inverseKinematics`. |
| `constraint_tolerance` | `1e-6` | Loop-closure residual tolerance passed to `levenbergMarquardt`. |
| `max_lm_iterations` | `100` | Maximum Levenberg–Marquardt iterations for loop closure. |
| `max_step_line_search` | `10` | Line-search steps passed to `levenbergMarquardt`. |

## Scope & Limitations

- Expects a single tip frame (`tip_frames.size() == 1`) and 1-DoF joints in the MoveIt planning group.
- Covers **FK and IK** (`KinematicsBase`). Full-body collision checking of passive links during OMPL planning additionally requires updating MoveIt's `PlanningScene` / `StateValidityChecker` with the solved passive joint angles.
