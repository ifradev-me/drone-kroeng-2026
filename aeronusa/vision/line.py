"""
Line-following (bottom camera) - classical HSV path.

Finds the path line (KRTI Misi 4 line is BLACK dashed; the color is configurable
via the HSVColor you pass in) and reports two errors for the controller:
  * offset  : normalized lateral position of the line vs image center (body-y).
  * angle   : line tilt off vertical, radians (+ = top leans right) -> yaw.

A vertical, centered line means offset~0 and angle~0 (perfectly on track).
Works on a dashed line too: fitLine spans the gaps across all line pixels.
"""

from collections import namedtuple
import math

import cv2
import numpy as np

from aeronusa.vision.geometry import centering_error

# found: bool; offset: (ex,ey); angle_rad: tilt off vertical.
LineDetection = namedtuple("LineDetection", ["found", "offset", "angle_rad"])

_NOT_FOUND = LineDetection(False, (0.0, 0.0), 0.0)


class LineDetector(object):

    def __init__(self, hsv_color, min_pixels=200, roi_top_frac=0.0):
        self.color = hsv_color
        self.min_pixels = min_pixels
        # Ignore the top fraction of the frame to look only near the drone.
        self.roi_top_frac = roi_top_frac

    def detect(self, frame):
        mask = self.color.mask(frame)
        if self.roi_top_frac > 0.0:
            cut = int(frame.shape[0] * self.roi_top_frac)
            mask[:cut, :] = 0

        ys, xs = np.where(mask > 0)
        if xs.size < self.min_pixels:
            return _NOT_FOUND

        centroid = (float(xs.mean()), float(ys.mean()))
        offset = centering_error(centroid, frame.shape)

        points = np.column_stack((xs, ys)).astype(np.float32)
        vx, vy, _, _ = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
        # Make the direction point "up" the image (toward travel), then measure
        # tilt off vertical: 0 when (0,-1); positive when the top leans right.
        if vy > 0:
            vx, vy = -vx, -vy
        angle = math.atan2(vx, -vy)
        return LineDetection(True, offset, float(angle))
