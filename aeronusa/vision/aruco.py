"""
ArUco marker detection (bottom camera): WP1/WP4 waypoints, and a reusable
building block for the drop/landing phases.

CRITICAL (project rule #4): the Jetson ships OpenCV 4.1.1, so we use the OLD
ArUco API only -- cv2.aruco.Dictionary_get + cv2.aruco.detectMarkers. Do NOT
switch to the 4.7+ cv2.aruco.ArucoDetector class; the dev laptop is pinned to
opencv 4.6.0.66 so this code runs identically on both.
"""

from collections import namedtuple

import cv2
import numpy as np

# A single detected marker. 'corners' is a (4, 2) float array; 'center' is the
# (x, y) pixel centroid (handy for geometry.centering_error()).
ArucoMarker = namedtuple("ArucoMarker", ["id", "corners", "center"])

# Friendly names -> old-API dictionary constants. Add more as needed.
_DICTS = {
    "4x4_50": cv2.aruco.DICT_4X4_50,
    "4x4_100": cv2.aruco.DICT_4X4_100,
    "5x5_100": cv2.aruco.DICT_5X5_100,
    "5x5_250": cv2.aruco.DICT_5X5_250,
    "6x6_250": cv2.aruco.DICT_6X6_250,
}


class ArucoDetector(object):

    def __init__(self, dictionary="4x4_50"):
        if dictionary not in _DICTS:
            raise ValueError("unknown ArUco dictionary %r; have %s"
                             % (dictionary, sorted(_DICTS)))
        self.dictionary_name = dictionary
        self._dict = cv2.aruco.Dictionary_get(_DICTS[dictionary])      # OLD API
        self._params = cv2.aruco.DetectorParameters_create()           # OLD API

    def detect(self, frame):
        """Detect all markers in a BGR (or already-gray) frame.

        Returns a list of ArucoMarker, empty if none found.
        """
        if frame.ndim == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = frame
        corners, ids, _ = cv2.aruco.detectMarkers(                     # OLD API
            gray, self._dict, parameters=self._params)

        markers = []
        if ids is not None:
            for corner, marker_id in zip(corners, ids.flatten()):
                pts = corner.reshape(4, 2)
                center = (float(pts[:, 0].mean()), float(pts[:, 1].mean()))
                markers.append(ArucoMarker(int(marker_id), pts, center))
        return markers

    def find(self, frame, marker_id):
        """Return the ArucoMarker matching marker_id, or None."""
        for marker in self.detect(frame):
            if marker.id == marker_id:
                return marker
        return None

    def estimate_pose(self, frame, marker_id, marker_length_m, camera_matrix):
        """Return (rvec, tvec, distance_m) for a specific marker, or None."""
        from aeronusa.vision.geometry import solve_square_pose
        marker = self.find(frame, marker_id)
        if marker is None:
            return None
        return solve_square_pose(marker.corners, marker_length_m, camera_matrix)

    def draw(self, marker_id, side_px=200, border_px=None):
        """Render a marker image WITH a white quiet-zone border (for printing
        test targets). The quiet zone is mandatory: without surrounding white
        space, detectMarkers cannot find the marker. Uses the OLD drawMarker
        API (renamed to generateImageMarker in 4.7+)."""
        marker = cv2.aruco.drawMarker(self._dict, marker_id, side_px)
        if border_px is None:
            border_px = max(1, side_px // 5)
        size = side_px + 2 * border_px
        canvas = np.full((size, size), 255, dtype=np.uint8)
        canvas[border_px:border_px + side_px,
               border_px:border_px + side_px] = marker
        return canvas

    @staticmethod
    def annotate(frame, markers):
        """Draw detected marker outlines + centers onto a BGR frame (debug)."""
        for m in markers:
            pts = m.corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
            cx, cy = int(m.center[0]), int(m.center[1])
            cv2.circle(frame, (cx, cy), 4, (0, 0, 255), -1)
            cv2.putText(frame, str(m.id), (cx + 6, cy - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return frame
