"""Forward Kinematics (DH) and Analytical Inverse Kinematics for the 4-DOF Robotic Arm.

Link Dimensions (Assignment 3 specification, in metres):
  - Base height : 0.071 m  (7.1 cm from working plane)
  - L1          : 0.100 m  (10.0 cm from base to shoulder joint2)
  - L2          : 0.128 m  (12.8 cm shoulder to elbow)
  - L3          : 0.070 m  (7.0 cm elbow to wrist)
  - End effector: 0.110 m  (11.0 cm wrist to gripper tip)

Joint Convention (matches robotic_arm.urdf):
  - joint1 (q1): Base yaw around +Z, range [-pi/2, +pi/2]
  - joint2 (q2): Shoulder pitch around +Y, range [-pi/2, +pi/2]
  - joint3 (q3): Elbow pitch around +Y, range [-pi/2, +pi/2]
  - joint4 (q4): Wrist pitch around +Y, range [-pi/2, +pi/2]
  At q = [0, 0, 0, 0], the arm points straight up along +Z with ee_tip at
  (0.0, 0.0, 0.071 + 0.100 + 0.128 + 0.070 + 0.110) = (0.0, 0.0, 0.479) m.
"""

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

# Exact link dimensions from Lab 3 PDF (metres)
BASE_HEIGHT = 0.071
L1 = 0.100
D1 = BASE_HEIGHT + L1  # 0.171 m (shoulder height from working plane)
L2 = 0.128
L3 = 0.070
L_EE = 0.110

MAX_REACH = L2 + L3 + L_EE  # 0.308 m from shoulder joint2
JOINT_MIN = -math.pi / 2.0  # -1.5708 rad
JOINT_MAX = math.pi / 2.0   # +1.5708 rad
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Standard Denavit-Hartenberg 4x4 homogeneous transformation matrix:
    T = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
    """
    ct = math.cos(theta)
    st = math.sin(theta)
    ca = math.cos(alpha)
    sa = math.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ], dtype=float)


def forward_kinematics_matrix(joints: Sequence[float]) -> np.ndarray:
    """Compute the full 4x4 transformation matrix T_total = T01 * T12 * T23 * T34 * T4E.

    DH Table (Standard DH):
      i |   a_i  | alpha_i |  d_i  | theta_i
      --+--------+---------+-------+--------------
      1 |  0.0   |  -pi/2  | 0.171 | q1
      2 |  0.128 |   0.0   | 0.0   | q2 - pi/2
      3 |  0.070 |   0.0   | 0.0   | q3
      4 |  0.0   |   0.0   | 0.0   | q4
      E |  0.110 |   0.0   | 0.0   | 0.0
    """
    if len(joints) != 4:
        raise ValueError(f'Expected 4 joint angles, got {len(joints)}')

    q1, q2, q3, q4 = (float(v) for v in joints)
    t01 = dh_transform(0.0, -math.pi / 2.0, D1, q1)
    t12 = dh_transform(L2, 0.0, 0.0, q2 - math.pi / 2.0)
    t23 = dh_transform(L3, 0.0, 0.0, q3)
    t34 = dh_transform(0.0, 0.0, 0.0, q4)
    t4e = dh_transform(L_EE, 0.0, 0.0, 0.0)
    return t01 @ t12 @ t23 @ t34 @ t4e


def forward_kinematics(joints: Sequence[float]) -> Tuple[float, float, float]:
    """Return end-effector tip position (x, y, z) in metres from base/world frame."""
    t_total = forward_kinematics_matrix(joints)
    return (float(t_total[0, 3]), float(t_total[1, 3]), float(t_total[2, 3]))


def euclidean_distance_m(p1: Sequence[float], p2: Sequence[float]) -> float:
    """Euclidean distance between two 3D points in metres."""
    return math.sqrt(
        (p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2 + (p1[2] - p2[2]) ** 2
    )


def euclidean_distance_mm(p1: Sequence[float], p2: Sequence[float]) -> int:
    """Euclidean distance between two 3D points in integer millimetres."""
    return int(round(euclidean_distance_m(p1, p2) * 1000.0))


def _within_limits(q: Sequence[float], eps: float = 1e-6) -> bool:
    return all((JOINT_MIN - eps) <= val <= (JOINT_MAX + eps) for val in q)


def _clamp_joints(q: Sequence[float]) -> List[float]:
    return [max(JOINT_MIN, min(JOINT_MAX, float(v))) for v in q]


def _solve_planar_2link(
    r_w: float,
    z_w: float,
    phi: float,
) -> List[Tuple[float, float, float]]:
    """Analytical 2-link IK for (q2, q3) reaching wrist (r_w, z_w) with links L2, L3,
    followed by q4 = phi - q2 - q3. Returns up to 2 valid (q2, q3, q4) branches."""
    d_sq = r_w * r_w + z_w * z_w
    d = math.sqrt(d_sq)
    if d > (L2 + L3 + 1e-9) or d < (abs(L2 - L3) - 1e-9) or d < 1e-9:
        return []

    cos_q3 = (d_sq - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
    cos_q3 = max(-1.0, min(1.0, cos_q3))
    acos_val = math.acos(cos_q3)

    solutions: List[Tuple[float, float, float]] = []
    # Try both elbow branches (+acos_val and -acos_val)
    for sign in (1.0, -1.0):
        q3 = sign * acos_val
        # r_w = L2*sin(q2) + L3*sin(q2+q3) = (L2 + L3*cos(q3))*sin(q2) + (L3*sin(q3))*cos(q2)
        # z_w = L2*cos(q2) + L3*cos(q2+q3) = (L2 + L3*cos(q3))*cos(q2) - (L3*sin(q3))*sin(q2)
        k1 = L2 + L3 * math.cos(q3)
        k2 = L3 * math.sin(q3)
        q2 = math.atan2(r_w, z_w) - math.atan2(k2, k1)
        # Normalize angles to (-pi, pi]
        q2 = math.atan2(math.sin(q2), math.cos(q2))
        q4 = phi - q2 - q3
        q4 = math.atan2(math.sin(q4), math.cos(q4))
        solutions.append((q2, q3, q4))
    return solutions


def inverse_kinematics(
    target_xyz: Sequence[float],
    current_joints: Optional[Sequence[float]] = None,
    preferred_pitch: Optional[float] = None,
) -> Optional[List[float]]:
    """Compute analytical Inverse Kinematics for target end-effector position (x, y, z).

    Uses geometric decomposition:
      1. Base yaw q1 from atan2(y, x), with overhead-singularity and back-reach handling.
      2. Wrist decoupling: (r_w, z_w) = (r - L_EE*sin(phi), dz - L_EE*cos(phi)).
      3. Closed-form 2-link analytical IK for (q2, q3) and wrist pitch q4 = phi - q2 - q3.

    Returns [q1, q2, q3, q4] in radians if reachable within joint limits, else None.
    """
    x, y, z = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))
    dz = z - D1
    r_horiz = math.hypot(x, y)

    # Workspace boundary check (sphere of radius L2 + L3 + L_EE centered at shoulder)
    dist_from_shoulder = math.hypot(r_horiz, dz)
    if dist_from_shoulder > MAX_REACH + 1e-6:
        return None

    # Candidate (q1, signed_r) pairs: handle overhead singularity and back-reach
    base_candidates: List[Tuple[float, float]] = []
    if r_horiz < 1e-6:
        # Overhead singularity along Z-axis: preserve current q1 if available
        q1_hold = float(current_joints[0]) if current_joints is not None else 0.0
        q1_hold = max(JOINT_MIN, min(JOINT_MAX, q1_hold))
        base_candidates.append((q1_hold, 0.0))
    else:
        q1_fwd = math.atan2(y, x)
        if JOINT_MIN - 1e-6 <= q1_fwd <= JOINT_MAX + 1e-6:
            base_candidates.append((q1_fwd, r_horiz))
        # Also allow reaching behind by flipping base yaw by pi and using negative r
        q1_back = q1_fwd - math.pi if q1_fwd > 0.0 else q1_fwd + math.pi
        if JOINT_MIN - 1e-6 <= q1_back <= JOINT_MAX + 1e-6:
            base_candidates.append((q1_back, -r_horiz))

    if not base_candidates:
        return None

    # Build candidate end-effector pitch angles phi (angle from +Z toward +r)
    if preferred_pitch is not None:
        phi_candidates = [float(preferred_pitch)]
    else:
        # Sweep pitch angles at 2-degree increments for complete analytical coverage
        phi_candidates = [math.radians(deg) for deg in range(-180, 181, 2)]

    ref_joints = list(current_joints) if current_joints is not None else [0.0, 0.0, 0.0, 0.0]

    best_q: Optional[List[float]] = None
    best_cost = float('inf')

    for q1, r_signed in base_candidates:
        radial_pitch = math.atan2(r_signed, dz)
        for phi in phi_candidates:
            r_w = r_signed - L_EE * math.sin(phi)
            z_w = dz - L_EE * math.cos(phi)

            for q2, q3, q4 in _solve_planar_2link(r_w, z_w, phi):
                cand = [q1, q2, q3, q4]
                if not _within_limits(cand):
                    continue
                cand = _clamp_joints(cand)

                # Verify FK accuracy
                fk_pos = forward_kinematics(cand)
                err = euclidean_distance_m(fk_pos, (x, y, z))
                if err > 5e-4:
                    continue

                # Elbow height (prefer elbow-up above working plane)
                z_elbow = D1 + L2 * math.cos(cand[1])
                z_wrist = z_elbow + L3 * math.cos(cand[1] + cand[2])
                if z_elbow < 0.02 or z_wrist < 0.02:
                    # Avoid colliding links into the working plane
                    continue

                # Cost: smooth motion + comfortable posture + avoid singularity (q3 ~ 0)
                motion_cost = sum((cand[i] - ref_joints[i]) ** 2 for i in range(4))
                limit_margin_cost = sum((cand[i] / JOINT_MAX) ** 4 for i in range(4))
                singularity_penalty = 0.05 / (abs(math.sin(cand[2])) + 0.05)
                # Gentle preference for keeping pitch aligned with natural reach
                pitch_diff = math.atan2(
                    math.sin(phi - radial_pitch), math.cos(phi - radial_pitch)
                )
                posture_cost = 0.15 * (pitch_diff ** 2) - 0.5 * z_elbow

                total_cost = (
                    0.5 * motion_cost
                    + 0.3 * limit_margin_cost
                    + singularity_penalty
                    + posture_cost
                )
                if total_cost < best_cost:
                    best_cost = total_cost
                    best_q = cand

    return best_q
