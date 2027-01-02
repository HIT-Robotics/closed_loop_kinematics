# closed_loop_kinematics (`clk`)

MoveIt 2 plugins for closed-loop (parallel) robots defined with ARDF `<constraint>` elements, backed by [`robot_model`](https://github.com/HIT-Robotics/robot_model):

- **`clk/ClosedLoopKinematicsPlugin`** (`kinematics::KinematicsBase`): Two-stage FK/IK solver for non-chain closed-loop planning groups.
- **`clk/CloseLoopTrajectoryAdapter`** (`planning_interface::PlanningResponseAdapter`): Closes kinematic loops on every planned trajectory waypoint so passive joints follow the mechanism manifold and RViz previews the full closed-loop motion.

## Overview

Standard MoveIt kinematics plugins (such as `KDLKinematicsPlugin`) assume an open serial kinematic chain and cannot evaluate loop-closure constraints or passive joint limits. `closed_loop_kinematics` bridges MoveIt 2 and `robot_model` by:

1. Reading the raw `robot_description` XML from the node parameter (falling back to the transient-local `/robot_description` topic) so `<constraint>` tags are preserved.
2. **Forward Kinematics (`getPositionFK`):** Evaluates the closed-loop pose of the mechanism.
3. **Inverse Kinematics (`getPositionIK` / `searchPositionIK`):**
   - **Stage 1:** Serial-chain pose IK to the group's tip link using `robot_model::inverseKinematics` (which also returns the chain's `ee_mask`).
   - **Stage 2:** A single `robot_model::solveConstraints(..., ee_mask, ...)` call to close all `<constraint>` loops and compute the actuated and passive joint angles, followed by `isStateValid` limit checking.
4. **Trajectory Loop Closure (`CloseLoopTrajectoryAdapter`):**
   - Reads MoveIt's SRDF `<passive_joint>` flags via `JointModel::isPassive()`.
   - Holds all non-passive (actuated) joints fixed at the planned waypoint values and solves all passive joints via `robot_model::solveConstraints` so the full mechanism remains closed throughout the trajectory.

## Build

Inside your ROS 2 Jazzy workspace/container:

```bash
colcon build --packages-select closed_loop_kinematics
source install/setup.bash
```

## Intended Configuration

The intended setup puts **all joints of the parallel mechanism** in a single non-chain MoveIt planning group and marks **every joint except the actuated ones** as `<passive_joint>` in the SRDF:

1. **Dependencies (`package.xml`):**
   Add `<exec_depend>closed_loop_kinematics</exec_depend>` to your MoveIt config package.

2. **SRDF (`config/<robot>.srdf`):**
   - Define a non-chain group (e.g. `robot`) listing **all** actuated, passive, and virtual/tool joints of the mechanism, plus the tip link (`<link name="tool0"/>`). Do **not** use `<chain .../>`; `ClosedLoopKinematicsPlugin` rejects serial chain groups.
   - Define an `<end_effector>` referencing `parent_group="robot"` and `parent_link="tool0"` (plus a tip group containing `tool0`). `ClosedLoopKinematicsPlugin` extracts `parent_link` automatically as the tip frame and RViz attaches the interactive marker there.
   - Mark **all non-actuated joints** (passive chain joints and virtual/tool joints) as `<passive_joint name="..."/>`. `CloseLoopTrajectoryAdapter` uses this to keep only the actuated joints fixed while solving all passive joints.

   ```xml
   <group name="robot">
     <!-- Actuated joints -->
     <joint name="Chain1_1"/>
     ...
     <!-- Passive & tool-chain joints -->
     <joint name="Chain1_2_1"/>
     ...
     <joint name="tool_joint_0"/>
     ...
     <link name="tool0"/>
   </group>
   <group name="tool_tip">
     <link name="tool0"/>
   </group>
   <end_effector name="tool_ee" parent_link="tool0" group="tool_tip" parent_group="robot"/>

   <!-- Mark every joint except the actuated ones as passive -->
   <passive_joint name="Chain1_2_1"/>
   ...
   <passive_joint name="tool_joint_0"/>
   ...
   ```

3. **Kinematics (`config/kinematics.yaml`):**
   ```yaml
   robot:
     kinematics_solver: clk/ClosedLoopKinematicsPlugin
     ik_tolerance: 1.0e-5
     ik_damping: 1.0e-6
     max_ik_iterations: 100
     constraint_tolerance: 1.0e-6
     lm_damping: 1.0e-6
     max_lm_iterations: 100
     tip_link: tool0
   ```

4. **Planning Pipeline (`config/ompl_planning.yaml`):**
   Add `clk/CloseLoopTrajectoryAdapter` to `response_adapters` after time parameterization and before `ValidateSolution`:
   ```yaml
   response_adapters:
     - default_planning_response_adapters/AddTimeOptimalParameterization
     - clk/CloseLoopTrajectoryAdapter
     - default_planning_response_adapters/ValidateSolution
   constraint_tolerance: 1.0e-5
   lm_damping: 1.0e-6
   max_lm_iterations: 20
   ```

5. **Joint Limits & Controllers:**
   - **`config/joint_limits.yaml`:** Define velocity and acceleration limits for **all** joints in the group (including passive joints), as `AddTimeOptimalParameterization` requires them.
   - **`config/moveit_controllers.yaml`:** List **only the actuated joints** on the execution controller (e.g. `forward_position_controller`).

### Optional Parameters

These parameters can be set on the node (e.g. `move_group` / `rviz2`) to tune solver behavior:

| Parameter | Default | Description |
|---|---|---|
| `tip_link` | SRDF `end_effector` `parent_link` (fallback `tool0`) | Tip frame used for Stage 1 IK and RViz interactive markers. |
| `ik_tolerance` | `1e-5` | Task-space `SE(3)` pose error norm tolerance for `inverseKinematics`. |
| `ik_damping` | `1e-6` | Initial damping passed to `robot_model::inverseKinematics`. |
| `max_ik_iterations` | `100` | Maximum iterations for `robot_model::inverseKinematics`. |
| `constraint_tolerance` | `1e-6` | Loop-closure residual tolerance passed to `solveConstraints`. |
| `lm_damping` | `1e-6` | Initial damping passed to `solveConstraints`. |
| `max_lm_iterations` | `100` | Maximum Levenberg–Marquardt iterations for loop closure. |
| `max_init_iterations` | `50` | Maximum iterations for computing the initial closed-loop seed via `calcValidMotionState`. |

`CloseLoopTrajectoryAdapter` reads the same `constraint_tolerance` (default `1e-5`), `lm_damping` (default `1e-6`), `max_lm_iterations` (default `100`), and `max_init_iterations` (default `50`) parameters from the planning pipeline namespace (e.g. `ompl_planning.yaml`).

Both plugins also read optional `closed_loop_seed.<joint_name>` parameters on the node (e.g. from `config/closed_loop_seed.yaml`) to select the initial closed-loop branch before calling `calcValidMotionState`. If none are set, they fall back to `neutralMotionConfiguration()`.

## Scope & Limitations

- Rejects serial `<chain>` planning groups (`JointModelGroup::isChain()`); expects a non-chain group of 1-DoF joints and an SRDF `<end_effector>` (or `tip_link` parameter).
- Covers **FK/IK** (`KinematicsBase`) and **post-planning trajectory loop closure** (`PlanningResponseAdapter`). Full-body collision checking of passive links during OMPL sampling additionally requires updating MoveIt's `PlanningScene` / `StateValidityChecker` with the solved passive joint angles.
