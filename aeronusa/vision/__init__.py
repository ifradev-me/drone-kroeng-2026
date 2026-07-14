"""
Vision: interpret camera frames into control-ready offsets and poses.

Blok 1 (classical HSV): gate, line, and color targets on the orange/green
field, plus ArUco markers and shared geometry. Detectors are isolated and
swappable - callers consume offsets/poses, never raw frames. Detectors here do
no device I/O; frames come from aeronusa.sensors.camera.
"""

from aeronusa.vision.color import HSVColor
from aeronusa.vision.geometry import (camera_matrix_from_fov, centering_error,
                                      solve_square_pose)
from aeronusa.vision.aruco import ArucoDetector, ArucoMarker
from aeronusa.vision.gate import GateDetection, GateDetector, GateTypeTracker
from aeronusa.vision.line import LineDetection, LineDetector
from aeronusa.vision.target import TargetDetection, TargetDetector

__all__ = [
    "HSVColor",
    "camera_matrix_from_fov", "centering_error", "solve_square_pose",
    "ArucoDetector", "ArucoMarker",
    "GateDetector", "GateDetection", "GateTypeTracker",
    "LineDetector", "LineDetection",
    "TargetDetector", "TargetDetection",
]
