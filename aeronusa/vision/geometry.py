"""
Geometry helpers shared by the vision detectors:
  * centering_error - normalized image-space offset of a target from center.
  * camera_matrix_from_fov - approximate pinhole intrinsics (until calibration).
  * solve_square_pose - camera-frame pose/distance of a known-size square.
"""

import math

import cv2
import numpy as np


def centering_error(point, frame_shape):
    """Normalized offset of a pixel point from the image center, ~[-1, 1].

    ex > 0 -> target RIGHT of center; ey > 0 -> target BELOW center.
    Resolution-independent so PID gains don't change with frame size. A caller
    decides how ex/ey map onto body axes.
    """
    h, w = frame_shape[0], frame_shape[1]
    half_w = w / 2.0
    half_h = h / 2.0
    return (point[0] - half_w) / half_w, (point[1] - half_h) / half_h


def camera_matrix_from_fov(width, height, hfov_deg):
    """Approximate pinhole intrinsics from frame size + horizontal FOV.

    PLACEHOLDER until a real cv2.calibrateCamera is done - distances from
    solve_square_pose are rough (good enough for relative approach, not survey).
    """
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    fy = fx  # assume square pixels
    return np.array([[fx, 0.0, width / 2.0],
                     [0.0, fy, height / 2.0],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def solve_square_pose(corners, side_m, camera_matrix, dist_coeffs=None):
    """Pose of a planar square (side_m, meters) from its 4 image corners.

    Args:
        corners: (4, 2) in TL, TR, BR, BL order (see color.order_corners).
        side_m: physical side length in meters (e.g. gate opening 1.5).
    Returns:
        (rvec, tvec, distance_m) or None on failure. distance_m is the
        camera->square-center range.
    """
    if dist_coeffs is None:
        dist_coeffs = np.zeros((4, 1))
    half = side_m / 2.0
    obj = np.array([[-half, half, 0.0], [half, half, 0.0],
                    [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float64)
    img = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    flags = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok, rvec, tvec = cv2.solvePnP(obj, img, camera_matrix, dist_coeffs,
                                  flags=flags)
    if not ok:
        return None
    return rvec, tvec, float(np.linalg.norm(tvec))
