"""Rigid-transform helpers shared by LEO replay and the Kinetic adapter."""

import math

import numpy as np


def rotation(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError("Invalid quaternion")
    x, y, z, w = q / norm
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def rotation_yaw(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


def pose(rot, xyz):
    result = np.eye(4)
    result[:3, :3] = rot
    result[:3, 3] = xyz
    return result


def base_from_camera(x, y, z, rpy_degrees):
    roll, pitch, yaw = np.radians(rpy_degrees)
    cx, cy, cz = np.cos([roll, pitch, yaw])
    sx, sy, sz = np.sin([roll, pitch, yaw])
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    optical_axes = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    return pose(rz.dot(ry).dot(rx).dot(optical_axes), [x, y, z])


def planar_pose(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return pose([[c, -s, 0], [s, c, 0], [0, 0, 1]], [x, y, 0])


def flatten(matrix):
    return planar_pose(matrix[0, 3], matrix[1, 3], rotation_yaw(matrix))


def planar_difference(first, second):
    translation = float(np.linalg.norm(first[:2, 3] - second[:2, 3]))
    angle = rotation_yaw(first) - rotation_yaw(second)
    return translation, abs(math.atan2(math.sin(angle), math.cos(angle)))
