# DexArm Vision Studio — Upgrade Architecture & Workflow Plan

## 1. Overview & Objectives
This document tracks the architecture, mathematical models, and implementation workflow for upgrading **DexArm Vision Studio** with:
1. **Accurate 3D Digital Twin (`DexArm.urdf`)** — Exact URDF forward/inverse kinematics matching `DexArm.urdf` resting geometry, crisp studio shadow frustum (eliminating base blur), and live TCP/target visualization.
2. **Kinematic-Aware 1-Block "Touch-the-Block" Calibration Wizard** — Replaces multi-panel manual alignment with a single guided 3-step modal (`Detect Block` → `Touch Block Top` → `Test Grasp`) using eye-in-hand yaw rotation coupling.
3. **Autonomous Detection, Kalman Tracking (SORT) & PD Visual Servoing** — Lets the user click any detected block to lock its `Track ID`, then run **Static Sort**, **Track & Follow**, or **Track & Auto-Pick**.

---

## 2. 3D Digital Twin Kinematics Fix (`DexArm.urdf`)
From `app/public/urdf/DexArm.urdf`:
- Shoulder pivot (`B_Rot -> In_1`) sits at `(r0 = 20 mm, z0 = 130 mm)`, axis `+X`, `b ∈ [0, 1.57] rad`.
- Upper arm (`In_1 -> Join`) has vector `(0, -11.2, 150) mm` (`L1 = 150.4 mm`), rotating `+Z` toward `-Y` (forward) as `b` increases.
- Forearm (`In_2 -> EE`) has vector `(0, -138, -58) mm` (`L2 = 149.7 mm`, resting angle `α_rest = atan2(58, 138) = 22.8°` below horizontal).
  - Rotating `+c` around `+X` pitches the forearm **downward** (`Δz = -58 cos(c) - 138 sin(c)`).
  - Rotating `-c` pitches the forearm **upward**.
- Soft Gripper mount + fingers offset from `EE`: `r_tool ≈ +110 mm`, `z_tool ≈ -75 mm`.
- Home `(X=0, Y=300, Z=0)` places the gripper tip at `z_table ≈ 165 mm` above the base plate (`y=0` in Three.js), keeping `In_1` nearly upright (`b ≈ 11°`) and `In_2` extending cleanly forward (`c ≈ -10°`) without intersecting the base or floor.

---

## 3. Kinematic Eye-in-Hand Calibration Model
Because the camera and rotary soft gripper share the moving `05-EE` carriage, their offset vector is constant in the **end-effector local frame** `(d_radial, d_lateral)`, which rotates with the base yaw $\theta = \operatorname{atan2}(Y_{\text{arm}}, X_{\text{arm}})$:

$$\Delta x_{\text{cam}} = \frac{u - c_x}{s_x(Z)}, \qquad \Delta y_{\text{cam}} = \frac{v - c_y}{s_y(Z)}$$

$$\begin{bmatrix} X_{\text{grip}} \\ Y_{\text{grip}} \end{bmatrix} = \begin{bmatrix} X_{\text{arm}} \\ Y_{\text{arm}} \end{bmatrix} + \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix} \begin{bmatrix} d_{\text{radial}} + \Delta x_{\text{cam}} \\ d_{\text{lateral}} + \Delta y_{\text{cam}} \end{bmatrix}$$

### 3-Step Touch-the-Block Wizard
1. **Detect Calibration Block**: Captures centroid `(u0, v0)` and pixel width `w_px` of a known block (`block_size_mm`, default `25 mm`) to derive `px_per_mm = w_px / block_size_mm` and camera offset `(dx_cam, dy_cam)`.
2. **Touch Block Top (Embedded Mini-Jog)**: User jogs closed gripper tip (`M1001`) to touch the top center of that block `(X_touch, Y_touch, Z_touch)`. Backend inverts $R(\theta_{\text{obs}})$ to save `(d_radial, d_lateral)` and automatically computes:
   - `z_pick = Z_touch - block_size_mm / 2`
   - `z_safe = Z_touch + 35.0`
3. **1-Click Test Grasp**: Lifts to `z_safe`, opens (`M1000`), moves to `(X_touch, Y_touch, z_pick)`, grips (`M1001`), lifts, and releases (`M1000`).

---

## 4. Real-Time Tracking & PD Visual Servoing Architecture

```
[Camera 30 FPS] --> [HSV + Contour + minAreaRect] --> [4-State Kalman + Assignment (SORT)]
                                                                |
                                                     Locked TrackedBlock (u, v, vx, vy)
                                                                |
[Marlin Serial] <-- [12-15 Hz Servo Loop: Kinematic R(theta) + PD + Deadband + R_clamp]
```

### Safeguards
- **Planner Buffer Anti-Saturation**: Vision runs at ~30 FPS while the servo loop runs at 12–15 Hz, sending the next incremental `G1` only after the previous `ok` arrives.
- **Anti-Oscillation PD + Deadband**: Errors `< 2.5 mm` are ignored; per-tick displacement is clamped to `Δ_max = 12 mm`.
- **Annular Workspace Clamping**: Every commanded `(X, Y, Z)` is clamped to `R ∈ [140, 320] mm`, `|yaw| <= 110°`, `Z ∈ [-60, 160] mm`.

### Operating Modes
- **Static Sort**: Batch pick-and-place of all matching blocks.
- **Track & Follow**: Smoothly hovers at `z_safe` keeping the gripper centered over the locked block as it moves.
- **Track & Auto-Pick**: Follows the moving block, waits `0.75 s` once settled (`speed < 6 mm/s`), then automatically grasps (`M1001`), transports to drop zone, and releases (`M1000`).

---

## 5. Progress Tracker
- [x] Architecture & workflow plan documented
- [x] Fix 3D URDF IK (`compute_ik_theta`) & Three.js shadow frustum/materials
- [x] Implement kinematic eye-in-hand calibration math & 3-step Touch Wizard API
- [x] Implement 4-state Kalman SORT tracker & PD visual servoing engine
- [x] Upgrade `VisionPanel.tsx` with clickable Track IDs, mode toggle & Touch Calibration modal
- [x] Run full end-to-end verification & rebuild Electron app
- [ ] **Next Phase:** MuJoCo Physics Engine & Residual PPO ML Pipeline — see [MUJOCO_ML_PLAN.md](./MUJOCO_ML_PLAN.md)
