"""
Gate detection (front camera) - classical HSV path.

Owns gate POSITION + approach/alignment. Finds the orange gate opening, reports
a normalized centering offset (for lateral/heading correction on approach) and
a rough distance via solvePnP on the known 1500x1500 mm opening.

Gate TYPE (single/double/triple) is structure, not color, so it is classified
GEOMETRICALLY (count the gate openings). Escalate to the YOLO path (Blok 2)
ONLY if this proves unreliable in field tests.
"""

from collections import namedtuple

import cv2

from aeronusa.vision import color as colormod
from aeronusa.vision.geometry import centering_error, solve_square_pose

# center: (x,y) px; corners: (4,2) or None; area: px^2; offset: (ex,ey);
# distance_m: float or None (needs camera_matrix + a clean 4-corner fit).
GateDetection = namedtuple(
    "GateDetection", ["center", "corners", "area", "offset", "distance_m"])

_TYPE_BY_COUNT = {1: "single", 2: "double", 3: "triple"}


class GateDetector(object):

    def __init__(self, hsv_color, min_area_frac=0.01, opening_m=1.5,
                 camera_matrix=None):
        self.color = hsv_color
        self.min_area_frac = min_area_frac
        self.opening_m = opening_m
        self.camera_matrix = camera_matrix

    def _min_area(self, frame):
        h, w = frame.shape[0], frame.shape[1]
        return self.min_area_frac * (w * h)

    def _to_detection(self, contour, frame):
        centroid = colormod.contour_centroid(contour)
        if centroid is None:
            return None
        corners = colormod.quad_corners(contour)
        distance = None
        if corners is not None and self.camera_matrix is not None:
            pose = solve_square_pose(corners, self.opening_m, self.camera_matrix)
            if pose is not None:
                distance = pose[2]
        return GateDetection(centroid, corners, cv2.contourArea(contour),
                             centering_error(centroid, frame.shape), distance)

    def detect(self, frame):
        """Best (largest) gate opening as a GateDetection, or None."""
        contour = colormod.largest_contour(self.color.mask(frame),
                                            self._min_area(frame))
        if contour is None:
            return None
        return self._to_detection(contour, frame)

    def detect_all(self, frame):
        """All gate-like openings (for type classification), largest first."""
        contours = colormod.contours_by_area(self.color.mask(frame),
                                             self._min_area(frame))
        out = []
        for c in contours:
            det = self._to_detection(c, frame)
            if det is not None:
                out.append(det)
        return out

    def classify_type(self, frame):
        """Geometric gate-type guess from the number of openings seen.

        Returns 'single' | 'double' | 'triple' | 'unknown'. Heuristic - VALIDATE
        in the field; if unreliable, switch to the YOLO classifier (Blok 2).
        """
        return _TYPE_BY_COUNT.get(len(self.detect_all(frame)), "unknown")


class GateTypeTracker(object):
    """Temporal smoothing for gate-type classification (Finding #10 fix).

    Requires ``min_consecutive`` frames with the same classification before
    committing to a type. This guards against single-frame misclassifications
    caused by shadows, partial occlusion, or contour fragmentation.

    Usage::

        tracker = GateTypeTracker(min_consecutive=5)
        for frame in camera_stream:
            raw = gate_detector.classify_type(frame)
            stable = tracker.update(raw)
            # stable is the last committed type (or 'unknown')
    """

    def __init__(self, min_consecutive=5):
        self.min_consecutive = min_consecutive
        self._streak_type = None
        self._streak_count = 0
        self._committed = "unknown"

    def update(self, raw_type):
        """Feed a per-frame raw classification; return the stable type.

        Returns the committed (stable) type. Only changes when ``raw_type``
        matches for ``min_consecutive`` frames in a row.
        """
        if raw_type == self._streak_type:
            self._streak_count += 1
        else:
            self._streak_type = raw_type
            self._streak_count = 1

        if self._streak_count >= self.min_consecutive:
            self._committed = self._streak_type
        return self._committed

    def reset(self):
        """Clear the streak and committed type."""
        self._streak_type = None
        self._streak_count = 0
        self._committed = "unknown"

    @property
    def committed(self):
        """The current stable gate type."""
        return self._committed
