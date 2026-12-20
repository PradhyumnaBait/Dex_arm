"""
Kinematic Jacobian, Manipulability, Euler-Lagrange Dynamics, and Cubic Polynomial
Trajectory Planning for the 3-DOF + Rotary Wrist DexArm.

Formulations adapted from:
  - Rotrics DexArm Specifications (L1=150mm, L2=150mm, Reach=380mm, Max Speed=500mm/s,
    Max Joint Speed=100 deg/s, Max Payload=500g / Pneumatic=400g, Total Mass=2.4kg)
  - Rotrics Coordinate System Update (+X right, +Y forward along arm, +Z up, Origin at shoulder)
  - Ramish, S. B. Hussain, F. Kanwal, "Design of a 3 DoF Robotic Arm"
"""

import math
from typing import Any, Dict, List, Tuple

# Physical parameters (SI units: meters, kilograms, seconds)
LINK_1_M = 0.150
LINK_2_M = 0.150
TOOL_OFFSET_M = 0.122  # ROTARY_MODULE_OFFSET (109.5mm) + OFFSET_ROT (12.5mm)
GRAVITY_M_S2 = 9.81

# Distributed masses consistent with 2.4 kg DexArm total weight & slender aluminum links
MASS_LINK1_KG = 0.28
MASS_LINK2_KG = 0.24
MASS_EE_TOOL_KG = 0.22  # 05-EE + M02 Rotary Soft Gripper + Camera module

# Center-of-mass fractions along each link
COM1_M = 0.070
COM2_M = 0.075

# Link planar moments of inertia (kg*m^2)
I1_ZZ = (1.0 / 12.0) * MASS_LINK1_KG * (LINK_1_M**2)
I2_ZZ = (1.0 / 12.0) * MASS_LINK2_KG * (LINK_2_M**2)

# Hardware joint & speed specifications
MAX_CARTESIAN_SPEED_MM_S = 500.0
MAX_JOINT_SPEED_DEG_S = 100.0
MAX_PAYLOAD_G = 500.0
MAX_SHOULDER_TORQUE_NM = 2.8  # Peak holding/driving torque budget per stepper + gear stage


def marlin_to_planar_angles(b_marlin_deg: float, c_marlin_deg: float) -> Tuple[float, float]:
    """
    Converts Marlin calibration-relative (B, C) angles into world-referenced
    arm elevation angles matching forward_kinematics_DEXARM:
      - alpha_1 = START_B_ANGLE - B_marlin (upper arm angle above horizontal)
      - alpha_2 = START_C_ANGLE + C_marlin (forearm angle measured clockwise from +Z)
    """
    alpha_1 = math.radians(105.24 - b_marlin_deg)
    alpha_2 = math.radians(99.60 + c_marlin_deg)
    return alpha_1, alpha_2


def compute_jacobian_3x3(
    a_marlin_deg: float,
    b_marlin_deg: float,
    c_marlin_deg: float,
    dexarm_offset_mm: float = 122.0,
) -> List[List[float]]:
    """
    Computes the 3x3 linear velocity Jacobian J_v mapping joint rates
    [dtheta_A, dalpha_1, dalpha_2]^T (rad/s) to Cartesian end-effector velocity
    [vx, vy, vz]^T (m/s) in the updated Rotrics coordinate frame (+X right, +Y fwd, +Z up).

    From Marlin forward kinematics:
      r(alpha_1, alpha_2) = L1 cos(alpha_1) + L2 sin(alpha_2) + d_off
      z(alpha_1, alpha_2) = L1 sin(alpha_1) - L2 cos(alpha_2)
      x = r * sin(theta_A),  y = r * cos(theta_A)
    """
    theta_a = math.radians(a_marlin_deg)
    alpha_1, alpha_2 = marlin_to_planar_angles(b_marlin_deg, c_marlin_deg)
    d_off = dexarm_offset_mm / 1000.0

    c_a, s_a = math.cos(theta_a), math.sin(theta_a)
    c_1, s_1 = math.cos(alpha_1), math.sin(alpha_1)
    c_2, s_2 = math.cos(alpha_2), math.sin(alpha_2)

    r = LINK_1_M * c_1 + LINK_2_M * s_2 + d_off

    # Partial derivatives of (r, z) w.r.t. (alpha_1, alpha_2)
    dr_d1 = -LINK_1_M * s_1
    dr_d2 = LINK_2_M * c_2
    dz_d1 = LINK_1_M * c_1
    dz_d2 = LINK_2_M * s_2

    # Note: B_marlin decreases when alpha_1 increases -> d/dB = -d/d(alpha_1)
    return [
        [r * c_a, -dr_d1 * s_a, dr_d2 * s_a],
        [-r * s_a, -dr_d1 * c_a, dr_d2 * c_a],
        [0.0, -dz_d1, dz_d2],
    ]


def compute_manipulability(j_mat: List[List[float]]) -> Dict[str, Any]:
    """
    Evaluates Yoshikawa's manipulability index w = |det(J_v)| (since J_v is 3x3),
    normalized against the optimal mid-workspace value, to flag singularity proximity.
    """
    a, b, c = j_mat[0]
    d, e, f = j_mat[1]
    g, h, i = j_mat[2]
    det_j = (
        a * (e * i - f * h)
        - b * (d * i - f * g)
        + c * (d * h - e * g)
    )
    w = abs(det_j)
    # Peak 3x3 |det(J_v)| over R=[135..380]mm (~0.36m * 0.15m * 0.15m) is ~0.0081-0.0086
    w_max_ref = 0.0086
    dexterity_pct = max(0.0, min(100.0, (w / w_max_ref) * 100.0))

    if dexterity_pct < 22.0:
        status = "singular_near"
    elif dexterity_pct < 45.0:
        status = "boundary"
    else:
        status = "optimal"

    return {
        "manipulability": round(w, 6),
        "dexterity_pct": round(dexterity_pct, 1),
        "singularity_status": status,
    }


def compute_euler_lagrange_dynamics(
    b_marlin_deg: float,
    c_marlin_deg: float,
    payload_g: float = 0.0,
    qdot_deg_s: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    qddot_deg_s2: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Dict[str, Any]:
    """
    Euler-Lagrange equations of motion D(q) qddot + C(q, qdot) qdot + g(q) = tau
    for the DexArm base yaw, parallel upper-arm actuator, and forearm actuator.

    Returns gravity torques, dynamic inertial torques, total joint torques (N*m),
    and percentage of stepper torque rating.
    """
    alpha_1, alpha_2 = marlin_to_planar_angles(b_marlin_deg, c_marlin_deg)
    m_pay = max(0.0, min(MAX_PAYLOAD_G, float(payload_g))) / 1000.0
    m_tip = MASS_EE_TOOL_KG + m_pay

    c_1 = math.cos(alpha_1)
    s_2 = math.sin(alpha_2)

    # Effective horizontal lever arms to center of mass
    # Link 1 gravity torque around shoulder pivot
    tau1_grav = (
        MASS_LINK1_KG * COM1_M
        + (MASS_LINK2_KG + m_tip) * LINK_1_M
    ) * GRAVITY_M_S2 * c_1

    # Forearm + End-effector + Payload gravity torque around elbow actuator (measured from vertical)
    tau2_grav = (
        MASS_LINK2_KG * COM2_M
        + m_tip * (LINK_2_M + 0.065)  # +65mm EE/gripper CG overhang
    ) * GRAVITY_M_S2 * s_2

    # Diagonal inertia terms D_ii(q)
    r_tip = LINK_1_M * c_1 + LINK_2_M * s_2 + TOOL_OFFSET_M
    d_aa = (
        0.008  # Base rotor + housing inertia
        + MASS_LINK1_KG * (COM1_M * c_1) ** 2
        + MASS_LINK2_KG * (LINK_1_M * c_1 + COM2_M * s_2) ** 2
        + m_tip * (r_tip ** 2)
    )
    d_11 = I1_ZZ + MASS_LINK1_KG * (COM1_M ** 2) + (MASS_LINK2_KG + m_tip) * (LINK_1_M ** 2)
    d_22 = I2_ZZ + MASS_LINK2_KG * (COM2_M ** 2) + m_tip * (LINK_2_M ** 2)

    # Inertial + light viscous contribution
    qa_dot, qb_dot, qc_dot = (math.radians(v) for v in qdot_deg_s)
    qa_ddot, qb_ddot, qc_ddot = (math.radians(v) for v in qddot_deg_s2)

    tau_a = d_aa * qa_ddot + 0.015 * qa_dot
    tau_b = tau1_grav + d_11 * qb_ddot + 0.02 * qb_dot
    tau_c = tau2_grav + d_22 * qc_ddot + 0.02 * qc_dot

    peak_tau = max(abs(tau_a), abs(tau_b), abs(tau_c))
    load_pct = max(0.0, min(100.0, (peak_tau / MAX_SHOULDER_TORQUE_NM) * 100.0))

    return {
        "torques_nm": {
            "a": round(tau_a, 3),
            "b": round(tau_b, 3),
            "c": round(tau_c, 3),
        },
        "gravity_torques_nm": {
            "b": round(tau1_grav, 3),
            "c": round(tau2_grav, 3),
        },
        "inertia_diag": {
            "a": round(d_aa, 4),
            "b": round(d_11, 4),
            "c": round(d_22, 4),
        },
        "torque_load_pct": round(load_pct, 1),
        "payload_g": round(payload_g, 1),
    }


def plan_cubic_trajectory(
    q_start: Tuple[float, float, float],
    q_end: Tuple[float, float, float],
    duration_s: float = 0.0,
    max_joint_speed_deg_s: float = MAX_JOINT_SPEED_DEG_S,
    num_samples: int = 25,
) -> Dict[str, Any]:
    """
    Generates a synchronized Section V-A Cubic Polynomial Trajectory:
      q(t) = a0 + a2*t^2 + a3*t^3   (with qdot(0) = qdot(tf) = 0)
    Automatically computes minimum duration tf if duration_s <= 0 so peak angular velocity
    (1.5 * |dq| / tf) respects DexArm's 100 deg/s joint speed specification.
    """
    deltas = [qf - q0 for q0, qf in zip(q_start, q_end)]
    max_delta = max(abs(d) for d in deltas)
    min_tf = (1.5 * max_delta / max(1.0, max_joint_speed_deg_s)) if max_delta > 1e-4 else 0.1
    tf = max(min_tf, duration_s, 0.1)

    n = max(2, int(num_samples))
    samples = []
    for k in range(n):
        t = tf * (k / (n - 1))
        s = t / tf
        s2 = s * s
        # Normalized cubic basis: h01 = 3s^2 - 2s^3, dh01/dt = (6s - 6s^2)/tf, d2h01/dt2 = (6 - 12s)/tf^2
        pos_w = 3.0 * s2 - 2.0 * s2 * s
        vel_w = (6.0 * s - 6.0 * s2) / tf
        acc_w = (6.0 - 12.0 * s) / (tf * tf)
        samples.append({
            "t": round(t, 4),
            "q": [round(q_start[i] + deltas[i] * pos_w, 3) for i in range(3)],
            "qdot": [round(deltas[i] * vel_w, 2) for i in range(3)],
            "qddot": [round(deltas[i] * acc_w, 2) for i in range(3)],
        })

    peak_vel = max(1.5 * abs(d) / tf for d in deltas)
    return {
        "duration_s": round(tf, 4),
        "peak_vel_deg_s": round(peak_vel, 2),
        "samples": samples,
    }


def compute_arm_dynamics(
    a_marlin_deg: float,
    b_marlin_deg: float,
    c_marlin_deg: float,
    dexarm_offset_mm: float = 122.0,
    payload_g: float = 0.0,
) -> Dict[str, Any]:
    """Single-call bundle of Jacobian manipulability and Euler-Lagrange torque telemetry."""
    j_mat = compute_jacobian_3x3(a_marlin_deg, b_marlin_deg, c_marlin_deg, dexarm_offset_mm)
    manip = compute_manipulability(j_mat)
    dyn = compute_euler_lagrange_dynamics(b_marlin_deg, c_marlin_deg, payload_g=payload_g)
    return {
        **manip,
        **dyn,
    }
