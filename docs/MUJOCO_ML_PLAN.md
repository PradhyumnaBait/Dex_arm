# MuJoCo Physics Engine & Residual ML Implementation Plan

**Target Engine:** `google-deepmind/mujoco` + `gymnasium` + `stable-baselines3` (PPO) + `onnxruntime`  
**Base Hardware & Assets:** [DexArm.urdf](file:///c:/Users/Pradhyumna/DexArm/app/public/urdf/DexArm.urdf) + 17 STL meshes in `app/public/urdf/STL/`

---

## 1. Architectural Principle: Residual Learning Over Kinematic Baseline
Rather than training a neural network from scratch to learn raw motor torques from pixels, we keep our calibrated **Kinematic Eye-in-Hand + Kalman SORT + PD Visual Servoing** controller as the reliable baseline ($\mathbf{a}_{\text{base}}$) and train a lightweight **Residual Policy** ($\pi_\theta$) in MuJoCo to output bounded corrections ($\Delta \mathbf{a}$):

$$\mathbf{a}_{\text{final}} = \mathbf{a}_{\text{base}} + \operatorname{clip}(\Delta \mathbf{a}, -\Delta_{\max}, +\Delta_{\max})$$

- **Baseline ($\mathbf{a}_{\text{base}}$):** `(X_pick, Y_pick, Z_pick, wrist_angle)` from `vision_engine.py` + `tracker.py`.
- **Learned Residual ($\Delta \mathbf{a}$):** `(ΔX, ΔY, ΔZ, Δθ)` clamped safely to `ΔX, ΔY ∈ [-8, +8] mm`, `ΔZ ∈ [-4, +4] mm`, `Δθ ∈ [-10°, +10°]`.
- **Why this works:** Day-1 accuracy starts at the kinematic baseline (~85–90%), MuJoCo cannot command dangerous out-of-bounds moves, and the policy focuses strictly on velocity lead compensation, soft-finger grasp centering, and table-tilt/Z adaptation.

---

## 2. MuJoCo Model Conversion Strategy (`DexArm.urdf` → `sim/dexarm_scene.xml`)

Standard URDF cannot natively express DexArm's closed 4-bar linkages or compliant silicone fingers. Our MuJoCo MJCF model (`sim/dexarm_scene.xml`) addresses this cleanly:

1. **Mesh & Linkage Setup:**
   - Reuse the binary STL meshes directly from `app/public/urdf/STL/` (`00-B_Fix.stl` through `07-Out_2.stl`, `M02-GripperMount.stl`, `M02-GripperAxis.stl`, `M02-GripperFinger1..5.stl`).
   - Replace `<mimic>` URDF tags with native MuJoCo `<equality>` constraints (`<joint>` equality for `In_1->Join = -B_Rot->In_1`, `In_2->EE = -Join->In_2`, `Join->Out_1 = B_Rot->In_1`, and parallel finger curl constraints across `GripperFingerA/B/C`).
2. **Soft Gripper Contact Physics:**
   - Configure finger tip geoms (`GripperFinger*5`) with compliant `solref="0.02 1.0"`, `solimp="0.8 0.95 0.002"`, and high-friction silicone parameters (`friction="1.4 0.02 0.001"`) so blocks deform/seat realistically rather than bouncing out on grasp.
   - Model `M1000` (open) / `M1001` (close) via tendon/position actuators driving all 3 finger chains synchronously.
3. **Top-Down Eye-in-Hand Camera:**
   - Attach a `<camera name="ee_cam">` rigidly to the `EE` body matching the physical camera's `(d_radial, d_lateral)` offset and FOV so MuJoCo can render realistic synthetic frames for both vision dataset generation and end-to-end verification.

---

## 3. Staged Implementation Roadmap

### Stage 1 — Automated Self-Evaluation & Experience Logging (Real Hardware)
**Goal:** Collect labeled `(state, action, outcome)` episodes automatically during normal runs without user labeling.

- **Files to add/update:**
  - `backend/experience_logger.py` (new): Writes episodes to `dataset/episodes.jsonl` + pre/post PNG frames in `dataset/frames/`.
  - `backend/automation_engine.py`:
    - Capture `frame_before` at `view_pos` before picking.
    - After `M1001` (pick) + lifting to `safe_z`, capture a quick verification check (or return briefly to `view_pos` / check gripper optical area): if the target block is no longer at `(target_x, target_y)` on the table, auto-label `success = 1`, else `success = 0`.
    - Record `{timestamp, color, block_uv, block_vel_px, block_angle, arm_pose, a_base, delta_a, a_final, success}`.
  - `backend/main.py` & `VisionPanel.tsx`:
    - Add `GET /api/ml/stats` (total episodes, rolling success rate, model loaded status) and a clean **Experience Log** pill in the Vision toolbar.

### Stage 2 — MuJoCo Gymnasium Environment & Residual PPO Training
**Goal:** Train a fast residual grasp policy in MuJoCo across thousands of randomized scenarios and export to ONNX (`backend/models/residual_policy.onnx`).

- **Files to add (`sim/`):**
  - `sim/dexarm_scene.xml`: MJCF scene with DexArm, Rotary Soft Gripper, workbench mat, colored target blocks (`20–30 mm`), and drop bin.
  - `sim/dexarm_env.py`: `gymnasium.Env` wrapping `mujoco.MjModel` / `mujoco.MjData`:
    - **Observation Space (12-D normalized float32):**
      `[u_err, v_err, vx_px, vy_px, block_angle, arm_x, arm_y, arm_z, yaw_cos, yaw_sin, d_radial, d_lateral]`
    - **Action Space (4-D continuous in `[-1, 1]`):**
      Mapped to bounded residual `[ΔX, ΔY, ΔZ, Δθ]`.
    - **Domain Randomization (per episode):**
      - Random block start pose `(X, Y)` inside annular reach `[150..310] mm`
      - Random block sliding velocity `(0..25 mm/s)` for moving-target lead learning
      - Random block size (`22..28 mm`), mass, and surface friction (`0.5..1.2`)
      - Simulated pixel noise (`±2.5 px`) & calibration perturbation (`±3 mm`)
    - **Reward Function:**
      - `+10.0` for successful lift > `35 mm` above table and holding for `0.5 s`
      - `-0.5 * center_distance_mm` shaping penalty (encourages dead-center finger wrap)
      - `-2.0` table collision penalty (if gripper tips hit table plane)
      - `-0.1 * ||Δa||^2` smoothness penalty (prevents wild corrections when baseline is already accurate)
  - `sim/train_residual_ppo.py`: Trains `stable_baselines3.PPO` (`MlpPolicy`, 2x64 hidden layers, ~100k–300k steps on CPU in minutes), evaluates grasp success rate, and exports `backend/models/residual_policy.onnx`.
  - `sim/render_dataset.py` (optional vision booster): Renders randomized lighting/shadow MuJoCo frames into `dataset/synthetic/` for future `YOLO11n` block detector training if room lighting varies too much for HSV.

### Stage 3 — ONNX Inference & Continuous Online Fine-Tuning
**Goal:** Run the trained residual policy live in `DexArm Vision Studio` and improve it from real-world failed episodes.

- **Files to add/update:**
  - `backend/ml_policy.py` (new): Lightweight `onnxruntime` (or pure-NumPy exported MLP fallback) wrapper exposing `predict_residual(obs) -> (dx, dy, dz, dangle)`.
  - `backend/automation_engine.py`:
    - When `ml_assist` is enabled and `residual_policy.onnx` exists, compute `delta_a = ml_policy.predict_residual(obs)`, log both `a_base` and `delta_a`, and execute `a_final`.
  - `sim/finetune_from_real.py`: Loads `dataset/episodes.jsonl`, prioritizes failed/near-miss real episodes (DAgger / offline RL fine-tuning mixed 50/50 with MuJoCo rollouts to prevent catastrophic forgetting), and updates `backend/models/residual_policy.onnx`.
  - `VisionPanel.tsx`: Add **ML Assist (`ON/OFF`)** toggle, live **Success Rate** badge, and **Fine-Tune Policy** action button (`POST /api/ml/finetune`).

---

## 4. Python Dependency Compatibility Note (Windows / Python 3.14)
Before installing Stage 2 packages into `.venv`:
- Verify wheel availability on **Python 3.14** for `mujoco`, `gymnasium`, `stable-baselines3`, `torch`, and `onnxruntime`.
- If any ML wheel (such as `torch` or `mujoco`) lacks a `cp314` binary wheel on Windows, create a dedicated `sim/.venv-sim` using **Python 3.11 or 3.12** for MuJoCo training while keeping the main `backend/` runtime ultra-lightweight (`onnxruntime` or pure NumPy MLP weights!).

---

## 5. Implementation Checklist
- [x] **Phase 1:** Implement `backend/experience_logger.py`, post-lift verification hook in `automation_engine.py`, and `/api/ml/stats` UI badge.
- [x] **Phase 2:** Verify `mujoco` / `gymnasium` / `stable-baselines3` wheel support (all installed in `.venv` on Python 3.14).
- [x] **Phase 3:** Build `sim/dexarm_scene.xml` from `DexArm.urdf` + STLs with `<equality>` loop constraints & compliant soft-finger contacts.
- [x] **Phase 4:** Implement `sim/dexarm_env.py` + `sim/train_residual_ppo.py` and verify MuJoCo domain-randomized eval (`80.0%` at 4096 steps).
- [x] **Phase 5:** Export `backend/models/residual_policy.onnx`, wire `backend/ml_policy.py` into `automation_engine.py`, and add the **ML Assist** toggle & **Fine-Tune** workflow to `VisionPanel.tsx`.
