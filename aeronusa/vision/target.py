"""
Solid-color blob targets (bottom camera) - classical HSV path.

Same detector, different color:
  * Red box  -> payload drop target  (TargetDetector(HSVColor(settings.HSV_RED)))
  * Landing pad -> solid red OR blue  (build with the pad's actual color)

Reports whether the target is found, its centroid, the normalized centering
offset (feed to lateral/forward PID), and its area (a crude approach/altitude
proxy: bigger = closer).
"""

from collections import namedtuple

import cv2

from aeronusa.vision import color as colormod
from aeronusa.vision.geometry import centering_error

# found: bool; center: (x,y) px; offset: (ex,ey); area: px^2.
TargetDetection = namedtuple("TargetDetection",
                             ["found", "center", "offset", "area"])

_NOT_FOUND = TargetDetection(False, (0.0, 0.0), (0.0, 0.0), 0.0)


class TargetDetector(object):

    def __init__(self, hsv_color, min_area_frac=0.005):
        self.color = hsv_color
        self.min_area_frac = min_area_frac

    def detect(self, frame):
        h, w = frame.shape[0], frame.shape[1]
        min_area = self.min_area_frac * (w * h)
        contour = colormod.largest_contour(self.color.mask(frame), min_area)
        if contour is None:
            return _NOT_FOUND
        centroid = colormod.contour_centroid(contour)
        if centroid is None:
            return _NOT_FOUND
        return TargetDetection(True, centroid,
                               centering_error(centroid, frame.shape),
                               cv2.contourArea(contour))
