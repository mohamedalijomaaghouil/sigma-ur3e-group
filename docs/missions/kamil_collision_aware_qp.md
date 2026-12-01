# Collision-aware PBVS and Kamil's mission

## Answer 1 — QP-based collision avoidance

**Yes, I would go with Option A: QP-based PBVS with velocity-damper constraints.** It is a much more systematic solution than simply restricting the elbow angle or repositioning the cube.

It also makes our project more interesting from a robotics control perspective: instead of implementing standard PBVS with reactive collision stopping, we develop **collision-aware PBVS with constrained differential inverse kinematics**.

However, I would make some adjustments to CC's proposal.

### 1. How our PBVS controller will evolve

#### Current controller

$$
v_c=f_{\text{PBVS}}(T,T^*)
$$

$$
\dot q=J_c^\#v_c
$$

The controller attempts to achieve the desired camera velocity without considering the geometry of the entire robot.

Our collision checker only intervenes when a potentially dangerous configuration is reached.

#### Proposed controller

We preserve the existing PBVS control law but replace the unconstrained damped pseudoinverse with a quadratic program (QP):

$$
\boxed{
\dot q^*=
\underset{\dot q}{\arg\min}
\left(
\frac{1}{2}\|J_c(q)\dot q-v_c\|_W^2+
\frac{\mu^2}{2}\|\dot q\|^2
\right)
}
$$

Subject to:

$$
\begin{aligned}
A_{\text{collision}}\dot q &\leq b_{\text{collision}}\\
\dot q_{\min}\leq\dot q&\leq\dot q_{\max}\\
\ddot q_{\min}\leq\ddot q&\leq\ddot q_{\max}
\end{aligned}
$$

The optimization finds the joint velocities that best achieve the PBVS objective while respecting collision, velocity and acceleration constraints.

This approach is well established in reactive robotic motion control. ([ietresearch.onlinelibrary.wiley.com](https://ietresearch.onlinelibrary.wiley.com/doi/full/10.1049/cim2.70031?utm_source=chatgpt.com))

### 2. Self-collision avoidance

The important difference between obstacle avoidance and self-collision avoidance is that **both bodies can move**.

For example, the gripper and upper arm are both moving as the robot changes its joint configuration.

Let $p_A$ and $p_B$ be the closest points on two robot collision bodies.

Their separation is:

$$
d=\|p_A-p_B\|
$$

The unit separation vector is:

$$
n=\frac{p_A-p_B}{\|p_A-p_B\|}
$$

The rate of change of distance is:

$$
\boxed{
\dot d=n^T(J_A-J_B)\dot q
}
$$

Where $J_A$ and $J_B$ are the translational Jacobians of the two closest points.

We can then impose the velocity-damper constraint:

$$
\boxed{
n^T(J_A-J_B)\dot q
\geq
-\xi\frac{d-d_s}{d_i-d_s}
}
$$

This progressively restricts motions that bring the two bodies closer together. ([pmc.ncbi.nlm.nih.gov](https://pmc.ncbi.nlm.nih.gov/articles/PMC9968835/?utm_source=chatgpt.com))

| Distance | Controller behaviour |
|---|---|
| $d>d_i$ | No active collision constraint |
| $d_s<d\leq d_i$ | Progressively restrict approaching motion |
| $d=d_s$ | Only tangential or separating motion permitted by the constraint |
| $d<d_s$ | Unsafe-margin violation; trigger the appropriate stop/recovery policy |

The actual safety distances must account for model accuracy, communication latency and physical stopping distance.

### 3. Do we need to develop our own collision geometry?

Not necessarily.

CC mentioned that MoveIt only provides binary collision information. **That is not entirely correct.**

MoveIt 2 Humble's underlying FCL collision environment already exposes self-collision distance queries through `distanceSelf()`. ([moveit.picknik.ai](https://moveit.picknik.ai/humble/api/html/classcollision__detection_1_1CollisionEnvFCL.html?utm_source=chatgpt.com))

We should investigate two approaches:

| Approach | Advantages | Limitations |
|---|---|---|
| Capsule-based model | Fast, lightweight, easy to test and differentiate | Requires accurate conservative geometry |
| MoveIt/FCL distance queries | Uses existing robot collision geometry | Potential integration and computational overhead |

I would start by investigating FCL distance queries before implementing a duplicate collision engine.

If we use capsules, the camera, camera mount and gripper should preferably have separate collision primitives that conservatively cover their actual dimensions.

### 4. Updated controller architecture

```text
          D435 RGB — 60 Hz
                  │
          ArUco detection
                  │
          3D pose estimation
                  │
          Current / desired pose
                  │
             PBVS law
                  │
          Desired camera twist
                  │
                  ▼
       ┌──────────────────────────┐
       │   QP velocity solver     │
       │                          │
       │  Camera Jacobian         │
       │  Self-collision distances│◄── Robot geometry
       │  Obstacle distances      │◄── Environment
       │  Joint limits            │◄── Joint states
       │  Velocity limits         │
       │  Acceleration limits     │
       └────────────┬─────────────┘
                    │
          Constrained joint velocities
                    │
          Independent collision monitor
                    │
                   UR3e
```

The existing independent collision checker must remain active. Neither the QP nor the software collision monitor should be treated as a replacement for the robot's protective safety functions.

### 5. What about the six degrees of freedom?

CC made an important observation.

| PBVS objective | Controlled DOF | Nominal remaining redundancy |
|---|---:|---:|
| Full position and orientation | 6 | 0 |
| Position and marker-normal alignment | 5 | 1 |
| Position only | 3 | 3 |

For our current cube experiment, if yaw alignment is not essential, we can leave rotation around the optical axis free.

We still achieve:

- Camera centered above the cube.
- Distance of 200 mm.
- Camera perpendicular to the marker.

This gives the controller additional freedom to avoid folding the arm.

However, even with all six DOFs controlled, the QP can prioritize collision constraints by temporarily sacrificing tracking accuracy.

It is important to understand that a reactive QP cannot guarantee finding a collision-free path to every reachable pose. It can become blocked in a local minimum even when an alternative path exists.

### 6. Tell Claude Code

#### Implement collision-aware PBVS using QP

Yes, let's proceed with Option A: QP-based PBVS with velocity-damper collision avoidance.

Preserve our current PBVS controller as the baseline. We want to improve the differential inverse kinematics layer rather than replace the visual servoing law.

Before implementing a new collision geometry engine, investigate the existing MoveIt/FCL distance queries, particularly distanceSelf(), and determine whether we can obtain the required distances and closest points efficiently.

If capsules are more appropriate for our 100 Hz controller, use conservative collision primitives based on the actual robot, gripper, camera and mounting geometry. Keep the existing MoveIt collision monitor as an independent backstop.

For self-collision constraints, account for the movement of both bodies using the relative closest-point Jacobian:

```text
d_dot = n.T @ (J_A - J_B) @ q_dot
```

Implement the QP with:

- PBVS camera velocity tracking objective.
- Damping regularization.
- Self-collision velocity-damper constraints.
- Environmental collision constraints.
- Joint position limits.
- Joint velocity limits.
- Joint acceleration limits.

Collision constraints should be hard constraints. PBVS tracking should be a soft objective.

Ensure that subsequent velocity filtering or acceleration limiting cannot invalidate the QP constraints.

Handle infeasible QPs, solver failures, stale robot states, target loss and missed control deadlines explicitly. Do not silently fall back to unconstrained PBVS.

Keep yaw optional so that we can compare 5-DOF and 6-DOF PBVS.

Use the joint configurations from today's collision stops as regression test cases.

Validate the implementation offline first:

1. Verify collision distances against MoveIt.
2. Verify distance Jacobians using finite differences.
3. Replay today's recorded joint states.
4. Simulate the original folding scenario.
5. Compare standard PBVS and collision-aware PBVS.
6. Test multiple initial configurations and blocked or unreachable targets.
7. Test stopping behaviour, constraint violations and solver timing.

Record minimum collision distance, active constraints, translation and orientation errors, joint velocities, convergence time, QP computation time and robot trajectories.

Distinguish local blockage from confirmed target infeasibility.

Do not command the physical robot yet. Show me the simulation results first.

Keep the implementation modular so that the same constrained velocity solver can later be reused for IBVS and hybrid visual servoing.

### 7. Experimental comparison for our report

This gives us a meaningful additional experiment:

| Metric | Standard PBVS | Collision-aware PBVS |
|---|---|---|
| Convergence time | To measure | To measure |
| Final translation error | To measure | To measure |
| Final orientation error | To measure | To measure |
| Minimum gripper–arm distance | To measure | To measure |
| Collision-triggered stops | To measure | To measure |
| Joint trajectory smoothness | To measure | To measure |
| Target visibility | To measure | To measure |
| Computation time | To measure | To measure |

**The biggest advantage is that this collision-avoidance layer can be shared by PBVS, IBVS and hybrid visual servoing.** We develop it once and improve all three controllers.

For now, keep the physical robot disarmed while developing and validating this solution.

---

## Answer 2 — Kamil's mission and division of responsibilities

Good. This fits Kamil's responsibility for robot control and visual servoing infrastructure.

We should treat **collision-aware control as a shared module for PBVS, IBVS and hybrid visual servoing**, rather than a PBVS-specific implementation.

### Kamil's mission

Develop a collision-aware differential inverse kinematics controller based on quadratic programming (QP) and velocity-damper constraints.

Objectives:

- Prevent self-collisions, particularly between the gripper, camera and robot arm.
- Avoid collisions with environmental obstacles.
- Preserve the desired Cartesian velocity tracking as much as possible.
- Respect joint position, velocity and acceleration limits.
- Handle infeasible commands and solver failures safely.
- Maintain the existing independent collision monitor.
- Ensure compatibility with PBVS, IBVS and hybrid visual servoing.
- Validate through simulation before physical deployment.

Input: desired Cartesian twist and current robot state.

Output: constrained joint velocities.

Deliverables: ROS2-compatible control module, automated tests, simulation benchmarks, experimental results and technical documentation.

### Division of responsibilities

| Component | Responsibility |
|---|---|
| Camera acquisition | Common — completed |
| ArUco perception | Our work — completed |
| Metric pose estimation | Our work — completed |
| PBVS desired pose | Our work |
| PBVS control law and validation | Our work |
| Collision-aware QP solver | **Kamil** |
| Robot velocity control | Kamil |
| Intrinsic and hand-eye calibration | Calibration team |
| IBVS | IBVS subgroup |

### What we continue working on

While Kamil develops the collision-aware solver, we can focus on PBVS convergence, controller gain tuning, orientation regulation, target visibility, pose accuracy and robustness.

The interface between our work and Kamil's should remain simple:

```text
Our PBVS controller
        │
 Desired camera twist
        │
 Kamil's constrained QP solver
        │
 Safe joint velocity commands*
        │
       UR3e
```

*Subject to independent collision monitoring and hardware safety checks.*

**This allows both of us to work in parallel without duplicating effort.** Until Kamil's module is validated, we should retain the existing collision monitor and avoid repeating the unsafe folding scenario on the physical robot.

---

## Handover notes (state of the code on 01/12/2026)

1. **MoveIt distances.** FCL's `distanceSelf()` (with nearest points) exists in the MoveIt **C++** API. The ROS service the servo uses today, `/check_state_validity`, returns **contacts only, no distances**, and a Python path on Humble has not been verified. To decide first: a small C++ node or plugin exposing distances and nearest points, or Python capsules. Current collision geometry: [COLLISION_MODEL.md](../COLLISION_MODEL.md). The tool is one attached object, `ur3e_tool` (2FG7 meshes + D435 box); split it if separate gripper and camera constraints are needed.
2. **The QP output must be final.** Today `ur3e_pbvs/core/object_servo_controller.py` applies its own speed and acceleration limiting after the damped pseudo-inverse (`_apply_velocity_safety`). With the QP, remove that step from the path or turn it into QP constraints. Otherwise it can invalidate the collision constraints.
3. **The command path is not velocity control.** `pbvs_servo` (default `command_mode: blend`) sends, every 0.4 s, a trajectory piece to `scaled_joint_trajectory_controller`: cruise at `dq` for 0.5 s, then decelerate to rest over 0.3 s. Streaming 0.1 s pieces every 10 ms did **not** move the robot. Constrained joint velocities can plug into `send_blend(dq)`; any other path (e.g. `forward_velocity_controller`) is a decision to take together. Evidence: `experiments/pbvs/2026-11-30_pbvs_first_trial/notes.md`, [PBVS_CONTROLLER.md](../PBVS_CONTROLLER.md) §9.
4. **Regression cases: the 4 collision stops of `run_vs_3` (01/12/2026).**
   - At each of these states the MoveIt look-ahead (+1.5 s) predicted `upper_arm_link / ur3e_tool`, and the servo disarmed before any contact.
   - Joint order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3. `dq` is the joint speed PBVS was commanding.
   - Cube twin (45 mm) at about (−0.02, 0.30, 0.02) m in `base_link`; PBVS target 200 mm in front of the marker, yaw not controlled.

   | # | q [rad] | dq [deg/s] |
   | --- | --- | --- |
   | 1 | −0.4660, −0.5442, −1.6330, 3.9624, 1.5349, −2.3229 | 0.86, 0.97, −4.00, 1.62, 0.02, 0.91 |
   | 2 | −0.4631, −0.5410, −1.6441, 3.9671, 1.5350, −2.3199 | 0.85, 0.93, −4.00, 1.64, 0.01, 0.90 |
   | 3 | −0.4601, −0.5378, −1.6559, 3.9724, 1.5352, −2.3167 | 0.84, 0.91, −4.00, 1.69, 0.05, 0.89 |
   | 4 | −0.4570, −0.5345, −1.6680, 3.9780, 1.5354, −2.3134 | 0.83, 0.88, −4.00, 1.72, 0.09, 0.88 |

   The pattern: the cube is close to the base (~30 cm), so PBVS closes the elbow (−4 deg/s, the speed limit) while lifting the shoulder, and the tool folds back toward the upper arm.
5. **Raw logs are local only.** The full 100 Hz logs of the trial are in `data/pbvs/2026-11-30_pbvs_first_trial/` on the dev laptop, which git ignores; ask for a copy, they are to be put on the shared Drive. Per-run settings and metrics are in git.
6. **Calibration ownership.** The installed hand-eye (`ur3e_bringup/config/calibration/handeye_tool0_camera.calib`) was computed on 30/11 (`experiments/calibration/2026-11-30_handeye`, 13 samples, leave-one-out 1.9 mm). If the calibration team owns it, they should validate it or redo it.
