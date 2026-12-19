"""
Shared math for the ring-and-wire haptic feedback.

Everything here is plain numpy (no ROS), so it can be imported by any script
and tested on a laptop. It covers:

  * WireCurve      - the wire centerline as a smooth B-spline, built from the
                     wire mesh (the "mesh method"), with closest-point lookup
  * load_gains     - reads haptics_gains.yaml
  * force / torque - spring and damping terms that pull the ring back onto the
                     wire and line its axis up with the wire direction

All positions are in the wire's local frame and in scene units. The AMBF scene
is scaled up by SCENE_SCALE relative to real metres, so 1 scene unit = 0.1 m.
"""

import os
import sys

import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(HERE, 'mesh_to_curve_tools'))
from find_mesh_centerline import extract_bspline_from_obj, basis_values  # noqa: E402

# Scene geometry (ADF meshes, positions) is scaled by this factor relative to real metres.
SCENE_SCALE = 10.0

# Wire meshes used to build the centerline, one per AMBF environment.
# The name is what you pass to --wire; it must match the environment loaded in AMBF.
REPO_ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
WIRES = {
    'original': os.path.join(REPO_ROOT, 'ADF', 'Phantoms', 'ring_wire_env',
                             'high_res', 'wire_visual.OBJ'),         # launch #17
    'smooth': os.path.join(REPO_ROOT, 'ADF', 'Phantoms', 'ring_wire_env_smooth',
                           'high_res', 'wire_visual.OBJ'),           # launch #18
}
DEFAULT_WIRE = 'original'
DEFAULT_WIRE_MESH = WIRES[DEFAULT_WIRE]
DEFAULT_GAINS_FILE = os.path.join(HERE, 'haptics_gains.yaml')

# Tilt of the MTM console relative to the camera view (radians). Used to turn
# wire-frame forces into the MTM frame, and MTM motions into camera motions.
MTM_BASE_TILT_RAD = 0.865


# ---------------------------------------------------------------------------
# Wire centerline
# ---------------------------------------------------------------------------

def wire_mesh_path(wire):
    """Mesh file for a --wire value: a name from WIRES, or a path to an .OBJ."""
    if wire in WIRES:
        return WIRES[wire]
    if os.path.isfile(wire):
        return wire
    raise ValueError(f"Unknown wire '{wire}'. Use one of {sorted(WIRES)} or a path to an .OBJ file.")


class WireCurve:
    """The wire centerline as a B-spline, parameterised by t from 0 to 1."""

    def __init__(self, mesh_path=DEFAULT_WIRE_MESH, num_slices=100):
        control_points, self.knots, self.degree = extract_bspline_from_obj(
            mesh_path, num_slices=num_slices)
        self.control_points = np.asarray(control_points, dtype=float)

    def point(self, t):
        """Point on the centerline at parameter t."""
        weights = basis_values(t, self.degree, self.knots, len(self.control_points))
        return np.asarray(weights) @ self.control_points

    def tangent(self, t, epsilon=0.001):
        """Unit tangent at t, pointing in the direction of increasing t."""
        t = min(max(t, epsilon), 1.0 - epsilon)
        direction = self.point(t + epsilon) - self.point(t - epsilon)
        norm = np.linalg.norm(direction)
        if norm < 1e-6:
            print("Warning: wire tangent is near zero at t =", t)
            return np.array([1.0, 0.0, 0.0])
        return direction / norm

    def closest_point(self, position, coarse_samples=100):
        """
        Closest point on the centerline to `position`.

        Does a coarse search over evenly spaced t values, then refines around
        the best one. Returns (t, distance, point_on_wire).
        """
        position = np.asarray(position, dtype=float)

        best_t, best_dist = 0.0, float('inf')
        for i in range(coarse_samples + 1):
            t = i / coarse_samples
            dist = np.linalg.norm(self.point(t) - position)
            if dist < best_dist:
                best_t, best_dist = t, dist

        def distance_at(t_array):
            t = min(max(float(t_array[0]), 0.0), 1.0)
            return np.linalg.norm(self.point(t) - position)

        result = minimize(
            distance_at, x0=[best_t], method='L-BFGS-B',
            bounds=[(max(0.0, best_t - 0.1), min(1.0, best_t + 0.1))])

        t = float(np.clip(result.x[0], 0.0, 1.0))
        point = self.point(t)
        return t, float(np.linalg.norm(point - position)), point


# ---------------------------------------------------------------------------
# Gains
# ---------------------------------------------------------------------------

GAIN_NAMES = ['max_force', 'max_torque', 'kp_pos', 'kd_pos',
              'kp_rot', 'kd_rot', 'linear_deadband', 'angular_deadband']


def load_gains(path=DEFAULT_GAINS_FILE):
    """
    Read haptics_gains.yaml into a dict.

    Values stay in the file's units (linear_deadband in real metres); convert
    linear_deadband with SCENE_SCALE before comparing it to scene distances.
    """
    import yaml
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    return {name: float(data[name]) for name in GAIN_NAMES}


# ---------------------------------------------------------------------------
# Translational feedback (keeps the ring centred on the wire)
# ---------------------------------------------------------------------------

def linear_spring_force(distance, wire_point, ring_com, kp_pos, deadband):
    """
    Spring force pulling the ring centre toward the closest wire point.

    Returns (force, direction) where direction is the unit vector from the ring
    to the wire (zeros inside the deadband). kp_pos is in N/m of real distance.
    """
    if distance <= deadband:
        return np.zeros(3), np.zeros(3)
    direction = (wire_point - ring_com) / np.linalg.norm(wire_point - ring_com)
    force = (kp_pos / SCENE_SCALE) * (distance - deadband) * direction
    return force, direction


def linear_damping(mtm_linear_velocity, kd_pos, direction):
    """Damping along the ring-to-wire direction, from the MTM's linear velocity."""
    v = np.asarray(mtm_linear_velocity, dtype=float)
    return kd_pos * np.dot(v, direction) * direction


# ---------------------------------------------------------------------------
# Rotational feedback (keeps the ring's axis lined up with the wire)
# ---------------------------------------------------------------------------

def rotational_error(curve, t, ring_z_axis):
    """
    Angle (degrees) between the ring's Z axis and the wire direction at t.

    The ring has no front or back, so the angle is folded into 0-90 degrees.
    Returns (angle_deg, wire_tangent).
    """
    # The ring travels along decreasing t (start of the task is at high t).
    tangent = -curve.tangent(t)
    dot = abs(np.clip(float(np.dot(tangent, ring_z_axis)), -1.0, 1.0))
    return float(np.degrees(np.arccos(dot))), tangent


def alignment_torque(angle_deg, wire_tangent, ring_z_axis, kp_rot, deadband_deg):
    """Spring torque that rotates the ring's Z axis toward the wire tangent."""
    if angle_deg < deadband_deg:
        return np.zeros(3)
    ring_z = np.asarray(ring_z_axis, dtype=float)
    if np.dot(ring_z, wire_tangent) < 0:
        ring_z = -ring_z
    axis = np.cross(ring_z, wire_tangent)
    norm = np.linalg.norm(axis)
    if norm < 1e-6:
        return np.zeros(3)
    return kp_rot * np.radians(angle_deg - deadband_deg) * (axis / norm)


def angular_damping(mtm_angular_velocity, kd_rot):
    """Damping torque from the MTM's angular velocity."""
    return kd_rot * np.asarray(mtm_angular_velocity, dtype=float)


# ---------------------------------------------------------------------------
# Output limits
# ---------------------------------------------------------------------------

def clip_vector(v, limit):
    """Clip each component of v to [-limit, limit]."""
    return np.clip(np.asarray(v, dtype=float), -limit, limit)
