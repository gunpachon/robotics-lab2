# Lab 2 — ROS2 control and Inverse Kinematics

DT512A / DT148G Introduction to Robotics, Group 7.

This repo holds the `lab02` ROS2 package (Parts 3 and 4 of the lab). Part 2 (the state
controller) is done inside the course's `my_simple_controllers` package, not here.

## Who does what

| Person | Task | Where |
|---|---|---|
| 1 | Part 2 — State Controller (10 pts) | `my_simple_controllers/src/state_controller.cpp` |
| 2 | Part 3 — Jacobians (5 pts) + report outline | `lab02/src/test_jacobians.cpp` |
| 3 | Part 4 — IK Solver (15 pts) | `lab02/src/test_ik.cpp` (to be created) |

Each person writes the report sections for their own part.

## Setup

1. Clone this repo and copy `lab02/` into the course workspace:
   ```bash
   git clone git@github.com:gunpachon/robotics-lab2.git
   cp -R robotics-lab2/lab02 <path-to>/robotteknik/workspace/src/
   ```
2. Inside the Docker container:
   ```bash
   cd /ros2_ws
   colcon build --packages-select lab02
   source install/setup.bash
   ```
3. Run the Jacobian test node (rrbot):
   ```bash
   ros2 launch lab02 test_jacobians.launch.py
   ```

The launch file runs xacro on the rrbot URDF, writes it to `/tmp/rrbot.urdf` and passes the path
as the `urdf_file` parameter (same approach as lab 1). The end-effector frame is the `ee_frame`
parameter (default `tool_link`).

## Package layout

```
lab02/
├── include/lab02/kdl_helper.hpp   shared helper (use this in Part 4)
├── src/kdl_helper.cpp
├── src/test_jacobians.cpp         Part 3 node
├── launch/test_jacobians.launch.py
├── CMakeLists.txt                 test_ik target is already there, commented out
└── package.xml
```

## The shared helper: `lab02::KdlHelper`

Loads a URDF into a KDL Tree and gives FK and Jacobians as Eigen types.

```cpp
#include "lab02/kdl_helper.hpp"

lab02::KdlHelper kdl(lab02::readFile(urdf_file));

Eigen::VectorXd q = kdl.randomConfig();              // uniform within joint limits
Eigen::Isometry3d T = kdl.fk(q, "tool_link");        // pose of the frame in the root frame
Eigen::MatrixXd J = kdl.jacobian(q, "tool_link");    // 6 x n
```

| Method | Returns |
|---|---|
| `numJoints()` | number of movable joints in the tree |
| `jointNames()` | `jointNames()[i]` is the joint for `q[i]` — use for `JointState.name` |
| `lowerLimits()`, `upperLimits()` | joint limits from the URDF (continuous joints: ±π) |
| `rootFrame()` | root of the tree (`world` for rrbot) |
| `fk(q, frame)` | `Eigen::Isometry3d`, pose of `frame` in the root frame |
| `jacobian(q, frame)` | `Eigen::MatrixXd` 6 × n, rows `[vx vy vz wx wy wz]` |
| `randomConfig()` | random `q` within the joint limits |

Things to know:

- **Everything is expressed in the root frame, which is `world` for rrbot (not `base_link`).**
  Give desired IK poses in that frame too.
- **The Jacobian** is expressed in the root frame, and its reference point is the origin of
  the requested frame. The first 3 rows are linear velocity and the last 3 are angular velocity.
- **`q` covers every joint in the tree.** On the Panda this includes the finger joints. Joints
  that aren't on the path to your frame just have zero Jacobian columns.

## Part 4 checklist (Person 3)

1. Create `src/test_ik.cpp`, then uncomment the `test_ik` lines in `CMakeLists.txt` and add
   `test_ik` to `install(TARGETS ...)`.
2. Set up the node:
   - Advertise a service that takes a frame name and a 6DOF pose and returns a `JointState`.
   - Add a `JointState` publisher.
   - Declare parameters for λ, damping and the convergence thresholds.
3. In the service callback, loop:
   - Start from `randomConfig()`.
   - Get the current pose with `fk()` and compute the pose error to the goal (position and
     orientation). Stop if it is below the thresholds.
   - Turn the error into a twist `v` (Δt = 1) and get `J = jacobian()`.
   - Update `q += λ · J⁺ · v` and publish `q`.
4. Add a launch file that remaps `robot_state_publisher` to your `JointState` topic, so you can
   watch the robot converge in RViz.
5. Extras:
   - Damped least squares.
   - Experiments with different initial guesses and values of λ.
   - Test on the Panda from `franka_gazebo`.

## Status

- [x] Shared KDL helper
- [x] `test_jacobians` skeleton (prints FK + Jacobian for test configurations)
- [ ] Part 3: compare with analytical Jacobian, answer theory questions
- [ ] Part 4: `test_ik`
- [ ] Report
