"""Right-arm grasp-centre kinematics for the Webots V5 NAO."""
from __future__ import annotations

import math

import numpy as np


ARM_JOINTS = ("RShoulderPitch", "RShoulderRoll", "RElbowYaw", "RElbowRoll", "RWristYaw")


def _rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((1., 0., 0.), (0., c, -s), (0., s, c)))


def _ry(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, 0., s), (0., 1., 0.), (-s, 0., c)))


def _rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))


def grasp_center(angles):
    """Estimate the open right hand's grasp centre in the robot frame, in metres."""
    shoulder_pitch, shoulder_roll, elbow_yaw, elbow_roll, wrist_yaw = angles
    shoulder = _ry(shoulder_pitch) @ _rz(shoulder_roll)
    elbow = shoulder @ _rx(elbow_yaw) @ _rz(elbow_roll)
    return (np.array((0., -0.098, 0.1))
            + shoulder @ np.array((0.105, -0.015, 0.))
            + elbow @ (np.array((0.05595, 0., 0.))
                       + _rx(wrist_yaw) @ np.array((0.067, 0., -0.015))))


def solve_grasp_center(target, current, limits, tolerance=0.01):
    """Find a bounded arm configuration, or return None for an unreachable target."""
    target = np.asarray(target, dtype=float)
    current = np.asarray(current, dtype=float)
    bounds = np.asarray(limits, dtype=float)
    if (target.shape != (3,) or current.shape != (5,) or bounds.shape != (5, 2)
            or not np.isfinite(target).all() or not np.isfinite(current).all()
            or not np.isfinite(bounds).all() or np.any(bounds[:, 0] > bounds[:, 1])
            or not math.isfinite(tolerance) or tolerance <= 0):
        raise ValueError("invalid reach target, joint positions, limits, or tolerance")
    if np.any(current < bounds[:, 0] - 1e-4) or np.any(current > bounds[:, 1] + 1e-4):
        raise ValueError("measured arm position is outside its motor limits")

    q = np.clip(current, bounds[:, 0], bounds[:, 1])
    for _ in range(120):
        point = grasp_center(q)
        error = target - point
        if np.linalg.norm(error) <= tolerance:
            return q.tolist()
        jacobian = np.column_stack([
            (grasp_center(q + np.eye(5)[i] * 1e-5) - point) / 1e-5
            for i in range(5)
        ])
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-4 * np.eye(3), error)
        delta = np.clip(delta, -0.15, 0.15)
        improved = False
        for scale in (1., 0.5, 0.25, 0.125):
            candidate = np.clip(q + scale * delta, bounds[:, 0], bounds[:, 1])
            if np.linalg.norm(target - grasp_center(candidate)) < np.linalg.norm(error) - 1e-9:
                q = candidate
                improved = True
                break
        if not improved:
            break
    return None


def wrist_point(angles):
    """Right wrist joint position in the robot frame (the palm sits around it), in metres."""
    shoulder_pitch, shoulder_roll, elbow_yaw, elbow_roll, _ = angles
    shoulder = _ry(shoulder_pitch) @ _rz(shoulder_roll)
    elbow = shoulder @ _rx(elbow_yaw) @ _rz(elbow_roll)
    return (np.array((0., -0.098, 0.1)) + shoulder @ np.array((0.105, -0.015, 0.))
            + elbow @ np.array((0.05595, 0., 0.)))


_HIGH_WRIST_SEEDS = tuple(
    (sp, sr, ey, er, wy)
    for sp in (0.3, 1.0, 1.6) for sr in (-1.2, -0.6) for ey in (-1.5, 0.0, 1.5)
    for er in (0.5, 1.3) for wy in (-1.0, 0.0, 1.0))


def solve_grasp_center_high_wrist(target, limits, extra_seeds=(), tolerance=0.01):
    """Like solve_grasp_center, but among the solutions found from many seeds return the one whose wrist is highest.
    The model only fixes the grasp centre; a low wrist puts the palm under a tabletop next to a low box."""
    bounds = np.asarray(limits, dtype=float)
    best, best_z = None, -math.inf
    for seed in tuple(extra_seeds) + _HIGH_WRIST_SEEDS:
        seed = np.clip(np.asarray(seed, dtype=float), bounds[:, 0], bounds[:, 1]).tolist()
        solution = solve_grasp_center(target, seed, limits, tolerance)
        if solution is None:
            continue
        z = float(wrist_point(solution)[2])
        if z > best_z:
            best, best_z = solution, z
    return best


def hand_frame(angles):
    """(grasp centre, hand axis, palm normal) of the right hand in the robot frame. The hand axis runs from the wrist
    toward the fingertips; the palm normal points from the hand's back to the side the grasp centre lies on."""
    shoulder_pitch, shoulder_roll, elbow_yaw, elbow_roll, wrist_yaw = angles
    shoulder = _ry(shoulder_pitch) @ _rz(shoulder_roll)
    elbow = shoulder @ _rx(elbow_yaw) @ _rz(elbow_roll)
    wrist = elbow @ _rx(wrist_yaw)
    return grasp_center(angles), elbow[:, 0], wrist @ np.array((0., 0., -1.))


_ORIENT_SEEDS = tuple(
    (sp, sr, ey, er, wy)
    for sp in (-0.5, 0.2, 0.8, 1.4) for sr in (-0.9, -0.3, 0.2) for ey in (-1.6, 0.0, 0.9, 1.8)
    for er in (0.4, 1.0, 1.45) for wy in (-1.5, 0.0, 1.5))


def solve_oriented(target, axis, palm, limits, extra_seeds=(), tolerance=0.008, min_alignment=0.8):
    """Among grasp-centre solutions from many seeds, the one whose hand axis and palm normal best match `axis` and
    `palm` (robot frame unit vectors; `palm` may be None). None if nothing reaches the target with alignment
    (mean cosine) of at least `min_alignment`."""
    axis = np.asarray(axis, dtype=float); axis /= np.linalg.norm(axis)
    if palm is not None:
        palm = np.asarray(palm, dtype=float); palm /= np.linalg.norm(palm)
    bounds = np.asarray(limits, dtype=float)
    best, best_score = None, -math.inf
    for seed in tuple(extra_seeds) + _ORIENT_SEEDS:
        seed = np.clip(np.asarray(seed, dtype=float), bounds[:, 0], bounds[:, 1]).tolist()
        q = solve_grasp_center(target, seed, limits, tolerance)
        if q is None:
            continue
        _, hand_axis, hand_palm = hand_frame(q)
        score = float(hand_axis @ axis) if palm is None else (float(hand_axis @ axis) + float(hand_palm @ palm)) / 2
        if score > best_score:
            best, best_score = q, score
    return best if best is not None and best_score >= min_alignment else None


# Sideways pinch, the only right-hand grip measured live to hold a 2.5 cm chocolate box: the arm reaches forward nearly
# straight, the wrist is turned (yaw 1.5) so the palm faces left, and the hand comes straight down beside the box with the
# box a little ahead of the grasp centre and on the palm side. Only shoulder pitch, shoulder roll and elbow roll move;
# elbow yaw stays 0 and wrist yaw 1.5, so the hand keeps that orientation up to a small turn about the vertical.
PINCH_ELBOW_YAW, PINCH_WRIST_YAW = 0.0, 1.5
PINCH_NOMINAL = (0.253, 0.0, PINCH_ELBOW_YAW, 0.0, PINCH_WRIST_YAW)
PINCH_BOX_OFFSET = (0.025, 0.013, 0.0)      # robot frame, at PINCH_NOMINAL: box centre minus grasp centre (measured live)
PINCH_YAW_RANGE_DEG = (-1.0, 11.0)     # hand turned inward (left) by up to ~10 deg still grips; turned outward it misses


def _hand_basis(angles):
    _, axis, palm = hand_frame(angles)
    return np.column_stack((axis, palm, np.cross(axis, palm)))


PINCH_BOX_COEFFS = tuple(np.linalg.solve(_hand_basis(PINCH_NOMINAL), np.array(PINCH_BOX_OFFSET)).tolist())


def pinch_angles(pitch, roll, elbow_roll):
    return (pitch, roll, PINCH_ELBOW_YAW, elbow_roll, PINCH_WRIST_YAW)


def pinch_box_point(angles, coeffs=PINCH_BOX_COEFFS):
    """Where a box held in the sideways pinch has its centre (robot frame), for coefficients along the hand axis, palm
    normal and their cross product."""
    return grasp_center(angles) + _hand_basis(angles) @ np.asarray(coeffs, dtype=float)


def pinch_yaw_deg(angles):
    _, axis, _ = hand_frame(angles)
    return math.degrees(math.atan2(axis[1], axis[0]))


def solve_pinch(box_point, limits, coeffs=PINCH_BOX_COEFFS, tolerance=0.002, yaw_range=PINCH_YAW_RANGE_DEG):
    """Arm angles of the sideways pinch that put a held box's centre at `box_point` (robot frame), or None."""
    target = np.asarray(box_point, dtype=float)
    bounds = np.asarray(limits, dtype=float)
    if target.shape != (3,) or bounds.shape != (5, 2) or not np.isfinite(target).all():
        raise ValueError("invalid pinch target or limits")
    lo, hi = bounds[[0, 1, 3], 0], bounds[[0, 1, 3], 1]
    if not (bounds[2, 0] <= PINCH_ELBOW_YAW <= bounds[2, 1] and bounds[4, 0] <= PINCH_WRIST_YAW <= bounds[4, 1]):
        return None

    def point(x):
        return pinch_box_point(pinch_angles(*x), coeffs)

    best = None
    for seed in ((0.25, 0.0, 0.15), (0.25, -0.2, 0.45), (0.25, -0.4, 0.85), (0.0, 0.0, 0.15), (0.5, -0.1, 0.3)):
        x = np.clip(np.array(seed, dtype=float), lo, hi)
        for _ in range(60):
            error = target - point(x)
            if np.linalg.norm(error) <= tolerance:
                break
            jacobian = np.column_stack([(point(x + np.eye(3)[i] * 1e-5) - point(x)) / 1e-5 for i in range(3)])
            delta = np.clip(jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-5 * np.eye(3), error), -0.2, 0.2)
            x = np.clip(x + delta, lo, hi)
        if np.linalg.norm(target - point(x)) > tolerance:
            continue
        q = pinch_angles(*x.tolist())
        yaw = pinch_yaw_deg(q)
        if yaw_range[0] <= yaw <= yaw_range[1] and (best is None or abs(yaw - 4) < best[0]):
            best = (abs(yaw - 4), q)
    return list(best[1]) if best else None
